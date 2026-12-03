// SPDX-License-Identifier: GPL-2.0-only
/*
 * PMU of the Apple iPod touch (1st generation), N45: an NXP PCF50633 on
 * I2C1 at 0x73. First, read-only support: battery voltage (ADC), USB power
 * presence and the chip's registers in debugfs (regmap). Charging stays as
 * the boot loader set it: on the N45 the charger is switched with SoC GPIOs
 * (openiBoot plat-s5l8900 pmu.c, pmu_charge_settings()), not by this chip.
 *
 * Register map: NXP PCF50633 data sheet and openiBoot (hardware/pmu.h).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define PCF50633_VERSION	0x00
#define PCF50633_VARIANT	0x01
#define PCF50633_INT1		0x02	/* INT1..INT5: cleared by reading */
#define PCF50633_INT5		0x06
#define PCF50633_MBCS1		0x4b
#define PCF50633_MBCS1_USBPRES	BIT(0)	/* openiBoot: USBOK */
#define PCF50633_MBCS1_ADAPTPRES BIT(2)
#define PCF50633_ADCC3		0x52
#define PCF50633_ADCC2		0x53
#define PCF50633_ADCC1		0x54
#define PCF50633_ADCC1_START	BIT(0)
#define PCF50633_ADCC1_AVG16	(3 << 2)
#define PCF50633_ADCC1_MUX(x)	((x) << 4)
#define PCF50633_ADCS1		0x55	/* result bits 9:2 */
#define PCF50633_ADCS3		0x57	/* bits 1:0 = result bits 1:0 */
#define PCF50633_ADCS3_RDY	BIT(7)
#define PCF50633_MAX_REG	0x7f

#define PCF50633_ADC_BATSNS_DIV	0	/* battery voltage, divided */

struct n45_pmu {
	struct device *dev;
	struct regmap *regmap;
	struct mutex adc_lock;
	struct power_supply *bat, *usb;
};

static bool n45_pmu_precious(struct device *dev, unsigned int reg)
{
	/* reading would acknowledge interrupts: keep debugfs dumps away */
	return reg >= PCF50633_INT1 && reg <= PCF50633_INT5;
}

static const struct regmap_config n45_pmu_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = PCF50633_MAX_REG,
	.precious_reg = n45_pmu_precious,
	.cache_type = REGCACHE_NONE,
};

/*
 * One ADC conversion, as openiBoot's query_adc(): 10 bits, 16 samples
 * averaged, full scale 6000 mV on the divided battery input. Returns mV.
 */
static int n45_pmu_adc_mv(struct n45_pmu *pmu, unsigned int mux)
{
	unsigned int hi, lo;
	int ret;

	mutex_lock(&pmu->adc_lock);
	ret = regmap_write(pmu->regmap, PCF50633_ADCC3, 0);
	if (!ret)
		ret = regmap_write(pmu->regmap, PCF50633_ADCC2, 0);
	if (!ret)
		ret = regmap_write(pmu->regmap, PCF50633_ADCC1,
				   PCF50633_ADCC1_START | PCF50633_ADCC1_AVG16 |
				   PCF50633_ADCC1_MUX(mux));
	if (!ret)
		ret = regmap_read_poll_timeout(pmu->regmap, PCF50633_ADCS3, lo,
					       lo & PCF50633_ADCS3_RDY,
					       2000, 100000);
	if (!ret)
		ret = regmap_read(pmu->regmap, PCF50633_ADCS1, &hi);
	mutex_unlock(&pmu->adc_lock);
	if (ret)
		return ret;

	return ((hi << 2) | (lo & 3)) * 6000 / 1023;
}

static int n45_pmu_bat_get(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct n45_pmu *pmu = power_supply_get_drvdata(psy);
	int mv;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		mv = n45_pmu_adc_mv(pmu, PCF50633_ADC_BATSNS_DIV);
		if (mv < 0)
			return mv;
		val->intval = mv * 1000;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property n45_pmu_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};

static const struct power_supply_desc n45_pmu_bat_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = n45_pmu_bat_props,
	.num_properties = ARRAY_SIZE(n45_pmu_bat_props),
	.get_property = n45_pmu_bat_get,
};

static int n45_pmu_usb_get(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct n45_pmu *pmu = power_supply_get_drvdata(psy);
	unsigned int mbcs1;
	int ret;

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	ret = regmap_read(pmu->regmap, PCF50633_MBCS1, &mbcs1);
	if (ret)
		return ret;
	val->intval = !!(mbcs1 & PCF50633_MBCS1_USBPRES);
	return 0;
}

static const enum power_supply_property n45_pmu_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc n45_pmu_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = n45_pmu_usb_props,
	.num_properties = ARRAY_SIZE(n45_pmu_usb_props),
	.get_property = n45_pmu_usb_get,
};

static int n45_pmu_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	unsigned int version, variant, mbcs1;
	struct n45_pmu *pmu;
	int ret, mv;

	pmu = devm_kzalloc(dev, sizeof(*pmu), GFP_KERNEL);
	if (!pmu)
		return -ENOMEM;
	pmu->dev = dev;
	mutex_init(&pmu->adc_lock);

	pmu->regmap = devm_regmap_init_i2c(client, &n45_pmu_regmap);
	if (IS_ERR(pmu->regmap))
		return PTR_ERR(pmu->regmap);

	ret = regmap_read(pmu->regmap, PCF50633_VERSION, &version);
	if (!ret)
		ret = regmap_read(pmu->regmap, PCF50633_VARIANT, &variant);
	if (!ret)
		ret = regmap_read(pmu->regmap, PCF50633_MBCS1, &mbcs1);
	if (ret)
		return dev_err_probe(dev, ret, "no answer at 0x%02x\n", client->addr);

	mv = n45_pmu_adc_mv(pmu, PCF50633_ADC_BATSNS_DIV);
	dev_info(dev, "PCF50633 version 0x%02x variant 0x%02x, MBCS1 0x%02x (USB %s%s), battery %d mV\n",
		 version, variant, mbcs1,
		 mbcs1 & PCF50633_MBCS1_USBPRES ? "present" : "absent",
		 mbcs1 & PCF50633_MBCS1_ADAPTPRES ? ", adapter present" : "",
		 mv);

	cfg.drv_data = pmu;
	cfg.fwnode = dev_fwnode(dev);
	pmu->bat = devm_power_supply_register(dev, &n45_pmu_bat_desc, &cfg);
	if (IS_ERR(pmu->bat))
		return PTR_ERR(pmu->bat);
	cfg.fwnode = NULL;
	pmu->usb = devm_power_supply_register(dev, &n45_pmu_usb_desc, &cfg);
	return PTR_ERR_OR_ZERO(pmu->usb);
}

static const struct of_device_id n45_pmu_of_match[] = {
	{ .compatible = "apple,n45-pmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, n45_pmu_of_match);

static struct i2c_driver n45_pmu_driver = {
	.driver = {
		.name = "apple-n45-pmu",
		.of_match_table = n45_pmu_of_match,
	},
	.probe = n45_pmu_probe,
};
module_i2c_driver(n45_pmu_driver);

MODULE_DESCRIPTION("Apple iPod touch 1G (N45) PMU: PCF50633 battery and USB power");
MODULE_LICENSE("GPL");
