// SPDX-License-Identifier: GPL-2.0+
/*
 * Ingenic T30: the SoC's side of the Zeratul falcon boot in the SPL.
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

bool xburst_zrt_flash_slower(void)
{
	return t30_spl_sfc_slow();
}

void xburst_zrt_prepare_for_linux(void)
{
	t30_spl_linux_cached();
}
