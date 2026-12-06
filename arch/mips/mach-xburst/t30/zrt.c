// SPDX-License-Identifier: GPL-2.0+
/*
 * Ingenic T30: the SoC's side of the Zeratul falcon boot in the SPL.
 *
 * A falcon boot never reaches U-Boot proper, which on the vendor and
 * Thingino trees applies gpio_default from the environment: the boards
 * expect their IR-cut and LED pins set early.
 *
 * The write-back window: the SPL runs write-through so that no dirty line
 * reaches the L2 the boot ROM leaves uninitialised (see soc.c). By the time
 * the system loads the L2 has been washed, so the loader may run
 * write-back, as long as both levels are written back before it returns to
 * write-through.
 */

#include <asm/io.h>
#include <asm/mipsregs.h>
#include <mach/t30.h>
#include <mach/zrt.h>

#if IS_ENABLED(CONFIG_XBURST_ZRT_UNPACK_WRITEBACK)
static u32 zrt_config0;

void zrt_writeback_begin(void)
{
	zrt_config0 = read_c0_config();
	write_c0_config((zrt_config0 & ~CONF_CM_CMASK) |
			CONF_CM_CACHABLE_NONCOHERENT);
	__asm__ __volatile__("ehb");
}

void zrt_writeback_end(void)
{
	xburst_flush_cache_all();
	write_c0_config(zrt_config0);
	__asm__ __volatile__("ehb");
}
#endif

/*
 * Thingino gpio_default syntax: the GPIO number followed by o (output
 * low), O (output high) or i (input), e.g. "72O 73O 89o 10i".
 */
static void t30_zrt_gpio_default(const char *p)
{
	while (*p) {
		unsigned int n = 0, port, bit;
		void __iomem *g = (void __iomem *)GPIO_BASE;
		char mode;

		while (*p == ' ')
			p++;
		if (*p < '0' || *p > '9')
			break;
		while (*p >= '0' && *p <= '9')
			n = n * 10 + (*p++ - '0');
		mode = *p ? *p++ : 'i';
		while (*p && *p != ' ')
			p++;
		port = n / 32;
		bit = BIT(n % 32);
		if (port > 3)
			continue;
		writel(bit, g + GPIO_PXINTC(port));
		writel(bit, g + GPIO_PXMSKS(port));
		if (mode == 'o' || mode == 'O') {
			writel(bit, g + (mode == 'O' ? GPIO_PXPAT0S(port) :
						       GPIO_PXPAT0C(port)));
			writel(bit, g + GPIO_PXPAT1C(port));
		} else {
			writel(bit, g + GPIO_PXPAT1S(port));
		}
	}
}

void xburst_zrt_spl_init(void)
{
	t30_zrt_gpio_default(CONFIG_XBURST_ZRT_GPIO_DEFAULT);
}

bool xburst_zrt_flash_slower(void)
{
	return t30_spl_sfc_slow();
}

void xburst_zrt_prepare_for_linux(void)
{
	t30_spl_linux_cached();
}
