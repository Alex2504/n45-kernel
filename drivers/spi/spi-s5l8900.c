// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPI controller driver for the Samsung/Apple S5L8900 (iPod touch 1st
 * generation, iPhone, iPhone 3G)
 *
 * The S5L8900's SPI blocks are an older version of the S5L8720's
 * (spi-s5l8720.c): 8-word FIFOs whose levels sit lower in STATUS, the clock
 * source and word size lower in SETUP, and no TX length register or
 * per-transfer enable bits; the receive and transmit paths stay enabled
 * (SETUP bits 5-10 = 0x3d, as openiBoot's plat-s5l8900/spi.c sets them).
 *
 * Every transfer is run full duplex: the controller is told how many words
 * to clock (RXCNT) and the TX FIFO is fed (zeros when there is nothing to
 * send) while the RX FIFO is drained (thrown away when nothing is wanted).
 * Polled PIO: the users so far (the touch controller) move a few dozen bytes
 * at a time, or a firmware image of some tens of KiB once. Chip selects are
 * GPIOs (cs-gpios).
 *
 * The clock divider follows openiBoot: with the chip ID's SPI clock type
 * (0x3e500004 bits 24-27) non-zero, as on the N45 (type 2), the bus clock is
 * the source clock / divider (2 at least); the other formula, for type 0,
 * is not supported.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>

#define SPI_CONTROL		0x00
#define SPI_SETUP		0x04
#define SPI_STATUS		0x08
#define SPI_PIN			0x0c
#define SPI_TXDATA		0x10
#define SPI_RXDATA		0x20
#define SPI_CLKDIV		0x30
#define SPI_RXCNT		0x34

#define CONTROL_RUN		BIT(0)
#define CONTROL_RESET_TX	BIT(2)
#define CONTROL_RESET_RX	BIT(3)

#define SETUP_CPHA		BIT(1)	/* "last clock edge missing" */
#define SETUP_CPOL		BIT(2)	/* "active low" */
#define SETUP_MASTER		(3 << 3)
#define SETUP_PATHS		(0x3d << 5)	/* RX and TX on (openiBoot) */
#define SETUP_CLKSRC		BIT(12)	/* 1: fixed clock (NCLK), 0: PCLK */
#define SETUP_WORDSIZE		GENMASK(14, 13)	/* 0: 8, 1: 16, 2: 32 bits */

#define STATUS_TXLVL		GENMASK(7, 4)
#define STATUS_RXLVL		GENMASK(11, 8)

#define S5L8900_SPI_FIFO	8U
#define S5L8900_SPI_MAXDIV	0x3ff
#define S5L8900_SPI_MAXWORDS	0xffffU

struct s5l8900_spi {
	void __iomem *base;
	unsigned long clk_rate;
};

static u32 s5l8900_spi_div(struct s5l8900_spi *s, u32 hz)
{
	u32 div = DIV_ROUND_UP(s->clk_rate, hz);	/* never faster than asked */

	return clamp(div, 2U, (u32)S5L8900_SPI_MAXDIV);
}

/* Write one word of @wsz bytes from @buf (or zero) to the TX FIFO. */
static void s5l8900_spi_put(struct s5l8900_spi *s, const u8 *buf, unsigned int i,
			    unsigned int wsz)
{
	u32 v = 0;

	if (buf) {
		buf += i * wsz;
		v = wsz == 1 ? *buf : wsz == 2 ? *(const u16 *)buf : *(const u32 *)buf;
	}
	writel(v, s->base + SPI_TXDATA);
}

static void s5l8900_spi_get(struct s5l8900_spi *s, u8 *buf, unsigned int i,
			    unsigned int wsz)
{
	u32 v = readl(s->base + SPI_RXDATA);

	if (!buf)
		return;
	buf += i * wsz;
	if (wsz == 1)
		*buf = v;
	else if (wsz == 2)
		*(u16 *)buf = v;
	else
		*(u32 *)buf = v;
}

static int s5l8900_spi_transfer_one(struct spi_controller *ctlr,
				    struct spi_device *spi,
				    struct spi_transfer *t)
{
	struct s5l8900_spi *s = spi_controller_get_devdata(ctlr);
	unsigned int wsz = DIV_ROUND_UP(t->bits_per_word, 8);
	unsigned int words, sent = 0, got = 0;
	u32 setup, div, word_ns;
	ktime_t deadline;

	if (wsz == 3)
		wsz = 4;
	words = t->len / wsz;
	if (!words)
		return 0;
	if (words > S5L8900_SPI_MAXWORDS)
		return -EINVAL;

	div = s5l8900_spi_div(s, t->speed_hz);
	t->effective_speed_hz = s->clk_rate / div;
	word_ns = DIV_ROUND_UP_ULL((u64)NSEC_PER_SEC * t->bits_per_word,
				   t->effective_speed_hz);

	setup = SETUP_MASTER | SETUP_PATHS | SETUP_CLKSRC |
		FIELD_PREP(SETUP_WORDSIZE, ilog2(wsz));
	if (spi->mode & SPI_CPHA)
		setup |= SETUP_CPHA;
	if (spi->mode & SPI_CPOL)
		setup |= SETUP_CPOL;

	/*
	 * As openiBoot's spi_set_baud() and spi_txrx(): set up while stopped,
	 * enable, then empty the FIFOs with the enable bit kept on (a disabled
	 * block drops what is written to its TX FIFO).
	 */
	writel(0, s->base + SPI_CONTROL);
	writel(div, s->base + SPI_CLKDIV);
	writel(setup, s->base + SPI_SETUP);
	writel(0, s->base + SPI_PIN);
	writel(CONTROL_RUN, s->base + SPI_CONTROL);
	writel(CONTROL_RUN | CONTROL_RESET_TX, s->base + SPI_CONTROL);
	writel(CONTROL_RUN | CONTROL_RESET_TX | CONTROL_RESET_RX, s->base + SPI_CONTROL);
	writel(readl(s->base + SPI_STATUS), s->base + SPI_STATUS);

	while (sent < min(words, S5L8900_SPI_FIFO))
		s5l8900_spi_put(s, t->tx_buf, sent++, wsz);
	writel(words, s->base + SPI_RXCNT);
	writel(CONTROL_RUN, s->base + SPI_CONTROL);

	/* the whole transfer's time on the wire, twice over, and 10 ms */
	deadline = ktime_add_ns(ktime_get(), 2ULL * words * word_ns + 10 * NSEC_PER_MSEC);

	while (got < words) {
		u32 st = readl(s->base + SPI_STATUS);
		unsigned int rx = FIELD_GET(STATUS_RXLVL, st);
		unsigned int tx = FIELD_GET(STATUS_TXLVL, st);

		while (rx-- && got < words)
			s5l8900_spi_get(s, t->rx_buf, got++, wsz);

		/* refill, keeping no more than a FIFO's worth in flight (RX) */
		while (sent < words && tx < S5L8900_SPI_FIFO &&
		       sent - got < S5L8900_SPI_FIFO) {
			s5l8900_spi_put(s, t->tx_buf, sent++, wsz);
			tx++;
		}

		if (got == words)
			break;
		if (ktime_after(ktime_get(), deadline)) {
			dev_err(&ctlr->dev,
				"timeout: %u of %u words (status 0x%08x)\n",
				got, words, readl(s->base + SPI_STATUS));
			writel(0, s->base + SPI_CONTROL);
			return -ETIMEDOUT;
		}
		/* slow buses (83 kHz: ~100 us a byte): sleep, not spin */
		if (word_ns > 20 * NSEC_PER_USEC)
			usleep_range(word_ns / NSEC_PER_USEC, 2 * word_ns / NSEC_PER_USEC);
		else
			cpu_relax();
	}

	writel(0, s->base + SPI_CONTROL);
	return 0;
}

static int s5l8900_spi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct s5l8900_spi *s;
	struct clk *clk;

	ctlr = devm_spi_alloc_host(dev, sizeof(*s));
	if (!ctlr)
		return -ENOMEM;
	s = spi_controller_get_devdata(ctlr);

	s->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->base))
		return PTR_ERR(s->base);

	/* the fixed source clock (NCLK); its gate is left on by iBoot for now */
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");
	s->clk_rate = clk_get_rate(clk);
	if (!s->clk_rate)
		return dev_err_probe(dev, -EINVAL, "clock rate is 0\n");

	writel(0, s->base + SPI_CONTROL);

	ctlr->dev.of_node = dev->of_node;
	ctlr->bus_num = -1;
	ctlr->num_chipselect = 1;
	ctlr->use_gpio_descriptors = true;
	ctlr->mode_bits = SPI_CPOL | SPI_CPHA | SPI_CS_HIGH;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8) | SPI_BPW_MASK(16) |
				   SPI_BPW_MASK(32);
	ctlr->min_speed_hz = DIV_ROUND_UP(s->clk_rate, S5L8900_SPI_MAXDIV);
	ctlr->max_speed_hz = s->clk_rate / 2;
	ctlr->transfer_one = s5l8900_spi_transfer_one;

	return devm_spi_register_controller(dev, ctlr);
}

static const struct of_device_id s5l8900_spi_of_match[] = {
	{ .compatible = "apple,s5l8900-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5l8900_spi_of_match);

static struct platform_driver s5l8900_spi_driver = {
	.probe = s5l8900_spi_probe,
	.driver = {
		.name = "s5l8900-spi",
		.of_match_table = s5l8900_spi_of_match,
	},
};
module_platform_driver(s5l8900_spi_driver);

MODULE_DESCRIPTION("Samsung/Apple S5L8900 SPI controller driver");
MODULE_LICENSE("GPL");
