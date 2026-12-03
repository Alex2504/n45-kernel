// SPDX-License-Identifier: GPL-2.0-only
/*
 * PMU of the Apple iPod touch (1st generation), N45: an NXP PCF50633 on
 * I2C1 at 0x73. Battery voltage (ADC), USB power presence, the real-time
 * clock, power-off, and the chip's registers in debugfs (regmap). Charging
 * stays as the boot loader set it: on the N45 the charger is switched with
 * SoC GPIOs (openiBoot plat-s5l8900 pmu.c, pmu_charge_settings()), not by
 * this chip.
 *
 * Register map: NXP PCF50633 data sheet and openiBoot (hardware/pmu.h).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/bcd.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define PCF50633_VERSION	0x00
#define PCF50633_VARIANT	0x01
#define PCF50633_INT1		0x02	/* INT1..INT5: cleared by reading */
#define PCF50633_INT5		0x06
#define PCF50633_OOCSHDWN	0x0c
#define PCF50633_OOCSHDWN_GOSTBY BIT(0)	/* go to standby: power off */
#define PCF50633_OOCSHDWN_TOTRST BIT(1)	/* with a total reset of the chip's state machine */
#define PCF50633_OOCWAKE	0x0d	/* what wakes the chip from standby */
#define PCF50633_OOCWAKE_ONKEY	BIT(0)
#define PCF50633_OOCTIM2	0x0f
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
#define PCF50633_RTCSC		0x59	/* RTCSC..RTCYR: the date clock, BCD */
#define PCF50633_RTC_LEN	7
/* General-purpose memory, kept while the battery lasts (0x67..0x76) */
#define PCF50633_GPMEM_RTC_OFF	0x6b	/* 4 bytes: xnu's RTC offset */
#define PCF50633_GPMEM_IBOOT	0x76	/* iBoot's state byte */
#define PCF50633_MAX_REG	0x7f

#define PCF50633_ADC_BATSNS_DIV	0	/* battery voltage, divided */

struct n45_pmu {
	struct device *dev;
	struct regmap *regmap;
	struct mutex adc_lock;
	struct power_supply *bat, *usb;
	struct i2c_client *client;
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

/*
 * The real-time clock, as xnu keeps it (openiBoot pmu.c, pmu_get_epoch()):
 * the chip's date clock (BCD, years 2000 to 2099) runs on untouched, and
 * the time is the date clock plus a signed offset in seconds, kept in
 * general-purpose memory at 0x6b (four bytes, little-endian). Setting the
 * time writes the offset only, so the clock never has to be stopped and
 * reloaded. Both keep running from the battery while the iPod is off; they
 * start again from 2000-01-01 and 0 when the battery has run completely flat.
 */
static int n45_pmu_rtc_date(struct regmap *regmap, time64_t *t)
{
	struct rtc_time tm = { };
	u8 a[PCF50633_RTC_LEN], b[PCF50633_RTC_LEN];
	int i, ret;

	/* the clock may tick between the bytes: read until two reads agree */
	for (i = 0; i < 5; i++) {
		ret = regmap_bulk_read(regmap, PCF50633_RTCSC, a, sizeof(a));
		if (!ret)
			ret = regmap_bulk_read(regmap, PCF50633_RTCSC, b, sizeof(b));
		if (ret)
			return ret;
		if (!memcmp(a, b, sizeof(a)))
			break;
	}
	if (i == 5)
		return -EIO;

	tm.tm_sec = bcd2bin(a[0] & 0x7f);
	tm.tm_min = bcd2bin(a[1] & 0x7f);
	tm.tm_hour = bcd2bin(a[2] & 0x3f);
	/* a[3]: day of the week, not needed */
	tm.tm_mday = bcd2bin(a[4] & 0x3f);
	tm.tm_mon = bcd2bin(a[5] & 0x1f) - 1;
	tm.tm_year = bcd2bin(a[6]) + 100;
	if (rtc_valid_tm(&tm))
		return -EINVAL;
	*t = rtc_tm_to_time64(&tm);
	return 0;
}

static int n45_pmu_rtc_read(struct device *dev, struct rtc_time *tm)
{
	struct n45_pmu *pmu = dev_get_drvdata(dev);
	__le32 off;
	time64_t t;
	int ret;

	ret = n45_pmu_rtc_date(pmu->regmap, &t);
	if (!ret)
		ret = regmap_bulk_read(pmu->regmap, PCF50633_GPMEM_RTC_OFF, &off, 4);
	if (ret)
		return ret;
	rtc_time64_to_tm(t + (s32)le32_to_cpu(off), tm);
	return 0;
}

static int n45_pmu_rtc_set(struct device *dev, struct rtc_time *tm)
{
	struct n45_pmu *pmu = dev_get_drvdata(dev);
	time64_t t, diff;
	__le32 off;
	int ret;

	ret = n45_pmu_rtc_date(pmu->regmap, &t);
	if (ret)
		return ret;
	diff = rtc_tm_to_time64(tm) - t;
	if (diff < S32_MIN || diff > S32_MAX)
		return -ERANGE;
	off = cpu_to_le32((u32)(s32)diff);
	return regmap_bulk_write(pmu->regmap, PCF50633_GPMEM_RTC_OFF, &off, 4);
}

static const struct rtc_class_ops n45_pmu_rtc_ops = {
	.read_time = n45_pmu_rtc_read,
	.set_time = n45_pmu_rtc_set,
};

/*
 * Power off as xnu does (openiBoot pmu.c, pmu_poweroff()): only the power
 * button wakes the chip again, after being held 2 s; iBoot's state byte
 * gets bit 7, then standby. Runs with interrupts off, so straight I2C
 * transfers (the adapter has an atomic path) and no regmap lock.
 */
static int n45_pmu_power_off(struct sys_off_data *data)
{
	struct n45_pmu *pmu = data->cb_data;

	i2c_smbus_write_byte_data(pmu->client, PCF50633_OOCWAKE,
				  PCF50633_OOCWAKE_ONKEY);
	i2c_smbus_write_byte_data(pmu->client, PCF50633_OOCTIM2, 0x07);
	i2c_smbus_write_byte_data(pmu->client, PCF50633_GPMEM_IBOOT, 0x80);
	i2c_smbus_write_byte_data(pmu->client, PCF50633_OOCSHDWN,
				  PCF50633_OOCSHDWN_GOSTBY |
				  PCF50633_OOCSHDWN_TOTRST);
	mdelay(1000);

	return NOTIFY_DONE;
}

static int n45_pmu_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	unsigned int version, variant, mbcs1;
	struct rtc_device *rtc;
	struct n45_pmu *pmu;
	struct rtc_time tm;
	int ret, mv;

	pmu = devm_kzalloc(dev, sizeof(*pmu), GFP_KERNEL);
	if (!pmu)
		return -ENOMEM;
	pmu->dev = dev;
	pmu->client = client;
	i2c_set_clientdata(client, pmu);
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
	if (IS_ERR(pmu->usb))
		return PTR_ERR(pmu->usb);

	if (of_device_is_system_power_controller(dev->of_node)) {
		ret = devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
						    SYS_OFF_PRIO_DEFAULT,
						    n45_pmu_power_off, pmu);
		if (ret)
			return ret;
	}

	rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc))
		return PTR_ERR(rtc);
	rtc->ops = &n45_pmu_rtc_ops;
	/* what a signed 32-bit offset reaches from the date clock's years */
	rtc->range_min = 0;				/* set_time checks the offset */
	rtc->range_max = 4102444799LL + S32_MAX;	/* 2099-12-31 plus 68 years */
	ret = devm_rtc_register_device(rtc);
	if (ret)
		return ret;
	if (!n45_pmu_rtc_read(dev, &tm))
		dev_info(dev, "RTC %ptRr\n", &tm);
	return 0;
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

MODULE_DESCRIPTION("Apple iPod touch 1G (N45) PMU: PCF50633 battery, USB power, RTC, power-off");
MODULE_LICENSE("GPL");
