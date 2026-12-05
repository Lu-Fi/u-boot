// SPDX-License-Identifier: GPL-2.0+
/*
 * Ingenic Zeratul: boot the tag's system straight from SPL.
 *
 * Any failure returns an error, which makes SPL go on to load U-Boot.
 */

#include <image.h>
#include <malloc.h>
#include <mapmem.h>
#include <spl.h>
#include <asm/io.h>
#include <linux/lzo.h>
#include <lzma/LzmaTools.h>
#include <gzip.h>
#include <mach/lzma.h>
#include <mach/zrt.h>
#include <time.h>
#include <u-boot/crc.h>
#include <asm/cacheops.h>
#include <asm/mipsregs.h>
#include <asm/cache.h>

#if IS_ENABLED(CONFIG_XBURST_T30_CONSOLE_UART0)
void t30_spl_puts(const char *s);
/* straight to the UART0 the TPL set up, past the DM console */
#define ZDBG(fmt, ...)	do { char _b[128]; \
	snprintf(_b, sizeof(_b), "zrt %lu ms: " fmt "\n", get_timer(0), ##__VA_ARGS__); \
	t30_spl_puts(_b); } while (0)
#else
#define ZDBG(fmt, ...)	do { } while (0)
#endif
#if IS_ENABLED(CONFIG_SOC_T30)
#include <mach/t30.h>
#endif

/*
 * The CPM scratch register outlives a reset. The running system stores a
 * request there for the next boot to stop in U-Boot, and the loader answers.
 */
#define CPM_CPSPR		((void __iomem *)0xb0000034)
#define CPM_CPSPPR		((void __iomem *)0xb0000038)
#define CPSPPR_UNLOCK		0x5a5a
#define CPSPR_BOOT_UBOOT	0x1a1a
#define CPSPR_BOOT_UBOOT_ACK	0x3535

#define ZRT_MAX_ARGS		256

static char **zrt_argv;
static int zrt_argc;
static bool zrt_want_uboot;

int spl_start_uboot(void)
{
	if (readl(CPM_CPSPR) == CPSPR_BOOT_UBOOT) {
		writel(CPSPPR_UNLOCK, CPM_CPSPPR);
		writel(CPSPR_BOOT_UBOOT_ACK, CPM_CPSPR);
		writel(0, CPM_CPSPPR);
		zrt_want_uboot = true;
	}

	return zrt_want_uboot;
}

#if IS_ENABLED(CONFIG_SOC_T30)
void t30_vpll_init(u32 mnod);
void t30_epll_init(u32 mnod);
#endif

void spl_board_prepare_for_linux(void)
{
#if IS_ENABLED(CONFIG_SOC_T30)
	t30_vpll_init(CONFIG_XBURST_ZRT_T30_VPLL);
	t30_epll_init(CONFIG_XBURST_ZRT_T30_EPLL);
	ZDBG("vpll %08x epll %08x", readl((void __iomem *)0xb00000e0),
	     readl((void __iomem *)0xb0000058));
#endif
	ZDBG("jumping to Linux");
	zrt_fast_start_handover();
#if IS_ENABLED(CONFIG_XBURST_ZRT_JUMP_WRITEBACK)
	/*
	 * Hand Linux a write-back KSEG0: Linux 3.10 applies cca= only at the
	 * end of setup_arch, so its BSS clear and memory init would otherwise
	 * run write-through. The stores before this point are in memory
	 * already; the cache holds no stale data for what follows.
	 */
	write_c0_config((read_c0_config() & ~CONF_CM_CMASK) |
			CONF_CM_CACHABLE_NONCOHERENT);
	__asm__ __volatile__("ehb");
#endif
}

void spl_mips_linux_legacy_args(int *argc, char ***argv)
{
	*argc = zrt_argc;
	*argv = zrt_argv;
}

/* Split in place at blanks outside double quotes; argv[0] stays empty */
static int zrt_split_args(char *args)
{
	bool quoted = false;

	zrt_argv = calloc(ZRT_MAX_ARGS, sizeof(*zrt_argv));
	if (!zrt_argv)
		return -ENOMEM;

	zrt_argc = 1;
	while (*args && zrt_argc < ZRT_MAX_ARGS) {
		while (*args == ' ')
			args++;
		if (!*args)
			break;
		zrt_argv[zrt_argc++] = args;
		for (; *args && (quoted || *args != ' '); args++) {
			if (*args == '"')
				quoted = !quoted;
		}
		if (*args)
			*args++ = '\0';
	}

	return 0;
}

#if IS_ENABLED(CONFIG_XBURST_ZRT_UNPACK_WRITEBACK)
/* index write-back + invalidate of a whole cache level */
static void zrt_cache_blast(int op, unsigned long size, unsigned long line)
{
	unsigned long a;

	for (a = CKSEG0; a < CKSEG0 + size; a += line)
		mips_cache(op, (void *)a);
}

static u32 zrt_writeback_begin(void)
{
	u32 c0 = read_c0_config();

	write_c0_config((c0 & ~CONF_CM_CMASK) | CONF_CM_CACHABLE_NONCOHERENT);
	__asm__ __volatile__("ehb");
	return c0;
}

static void zrt_writeback_end(u32 c0)
{
	u32 c1 = read_c0_config1(), c2 = read_c0_config2();
	unsigned long line, size;

	line = 2UL << ((c1 >> MIPS_CONF1_DL_SHF) & 7);
	size = (64UL << ((c1 >> MIPS_CONF1_DS_SHF) & 7)) * line *
	       (((c1 >> MIPS_CONF1_DA_SHF) & 7) + 1);
	zrt_cache_blast(INDEX_WRITEBACK_INV_D, size, line);
	__asm__ __volatile__("sync" : : : "memory");
	if ((c2 >> 4) & 0xf) {		/* L2 present: SL != 0 */
		line = 2UL << ((c2 >> 4) & 0xf);
		size = (64UL << ((c2 >> 8) & 0xf)) * line * (((c2 >> 0) & 0xf) + 1);
		zrt_cache_blast(INDEX_WRITEBACK_INV_SD, size, line);
		__asm__ __volatile__("sync" : : : "memory");
	}
	line = 2UL << ((c1 >> MIPS_CONF1_IL_SHF) & 7);
	size = (64UL << ((c1 >> MIPS_CONF1_IS_SHF) & 7)) * line *
	       (((c1 >> MIPS_CONF1_IA_SHF) & 7) + 1);
	zrt_cache_blast(INDEX_INVALIDATE_I, size, line);
	write_c0_config(c0);
	__asm__ __volatile__("ehb");
}
#endif

/* unpack (or copy) a uImage payload to dst; *out: room in, size out */
static int zrt_unpack_kernel_data(struct legacy_img_hdr *hdr, void *dst,
				  size_t len, size_t *out)
{
	int ret;

	if (zrt_kernel_is_jzlzma(hdr)) {
		ret = xburst_lzma_decompress(hdr + 1, len, dst, out);
	} else if (image_get_comp(hdr) == IH_COMP_LZO) {
		ret = lzop_decompress((void *)(hdr + 1), len, dst, out);
	} else if (CONFIG_IS_ENABLED(LZMA) &&
		   image_get_comp(hdr) == IH_COMP_LZMA) {
		SizeT lz_out = *out;

		ret = lzmaBuffToBuffDecompress(dst, &lz_out, (void *)(hdr + 1),
					       len);
		*out = lz_out;
	} else if (CONFIG_IS_ENABLED(GZIP) &&
		   image_get_comp(hdr) == IH_COMP_GZIP) {
		unsigned long gz_len = len;

		ret = gunzip(dst, *out, (void *)(hdr + 1), &gz_len);
		*out = gz_len;
	} else if (image_get_comp(hdr) == IH_COMP_NONE) {
		memmove(dst, hdr + 1, len);
		*out = len;
		ret = 0;
	} else {
		ret = -ENOSYS;
	}
	return ret;
}

static int zrt_unpack_kernel(struct legacy_img_hdr *hdr,
			     struct spl_image_info *spl_image)
{
	ulong load = image_get_load(hdr);
	size_t len = image_get_data_size(hdr);
	void *dst = map_sysmem(load, 0);
	size_t out = CONFIG_XBURST_ZRT_RAMDISK_ADDR - load;
	int ret;

	if (!image_check_os(hdr, IH_OS_LINUX))
		return -EINVAL;
#if IS_ENABLED(CONFIG_XBURST_ZRT_UNPACK_WRITEBACK)
	{
		u32 c0 = zrt_writeback_begin();

		ret = zrt_unpack_kernel_data(hdr, dst, len, &out);
		zrt_writeback_end(c0);
	}
#else
	ret = zrt_unpack_kernel_data(hdr, dst, len, &out);
#endif
	if (ret)
		return -EIO;

	spl_image->name = "Linux";
	spl_image->os = IH_OS_LINUX;
	spl_image->load_addr = load;
	spl_image->entry_point = image_get_ep(hdr);
	spl_image->size = out;

	return 0;
}

/* kernel uImage: read, data CRC, unpack */
static int zrt_load_kernel_checked(const struct zrt_image *kernel,
				   struct legacy_img_hdr **hdrp,
				   struct spl_image_info *spl_image)
{
	struct legacy_img_hdr *hdr;
	int ret;

	ret = zrt_load_kernel(kernel, &hdr);
	ZDBG("kernel read: %d, comp %d, data %u bytes", ret,
	     ret ? -1 : image_get_comp(hdr), ret ? 0 : image_get_data_size(hdr));
	if (ret)
		return ret;
	/* always checked: the fast flash clock falls back on a bad read */
	if (!image_check_dcrc(hdr)) {
		ZDBG("data crc BAD");
		return -EBADMSG;
	}
	ZDBG("data crc ok");
	ret = zrt_unpack_kernel(hdr, spl_image);
	ZDBG("unpacked: %d, %u bytes, entry 0x%lx", ret, (uint)spl_image->size,
	     spl_image->entry_point);
	*hdrp = hdr;
	return ret;
}

static int zrt_boot_slot(struct spl_image_info *spl_image,
			 const struct zrt_tag *tag, int slot)
{
	const struct zrt_image *kernel = slot ? &tag->kernel2 : &tag->kernel;
	const struct zrt_image *rootfs = slot ? &tag->rootfs2 : &tag->rootfs;
	struct legacy_img_hdr *hdr;
	size_t packed, unpacked;
	char *args;
	int ret;

	if (!kernel->size)
		return -ENOENT;

	/*
	 * "rootfs=0@0": the root file system stays on flash (root= in the
	 * command line) and there is no ramdisk to load.
	 */
	if (rootfs->size) {
#if IS_ENABLED(CONFIG_XBURST_ZRT_UNPACK_WRITEBACK)
		u32 c0 = zrt_writeback_begin();

		ret = zrt_load_rootfs(rootfs, &packed, &unpacked);
		zrt_writeback_end(c0);
#else
		ret = zrt_load_rootfs(rootfs, &packed, &unpacked);
#endif
		ZDBG("ramdisk: %d, %u -> %u bytes", ret, (uint)packed, (uint)unpacked);
		if (ret)
			return ret;
	} else if (slot) {
		return -ENOENT;
	} else {
		packed = 0;
		unpacked = 0;
	}
	ZDBG("loading kernel %u bytes from 0x%x", kernel->size, kernel->offset);
#if IS_ENABLED(CONFIG_XBURST_ZRT_UNPACK_WRITEBACK)
	/*
	 * Read, check and unpack in write-back mode as well: with the SPL's
	 * write-through K0 the CPU copy out of the SFC FIFO and the CRC run
	 * at ~7 MB/s whatever the flash delivers (measured on the T30).
	 */
	{
		u32 c0 = zrt_writeback_begin();

		ret = zrt_load_kernel_checked(kernel, &hdr, spl_image);
		zrt_writeback_end(c0);
	}
#else
	ret = zrt_load_kernel_checked(kernel, &hdr, spl_image);
#endif
	if (ret)
		return ret;
#if IS_ENABLED(CONFIG_XBURST_T30_CONSOLE_UART0) && CONFIG_IS_ENABLED(CRC32)
	ZDBG("kernel crc %08x", crc32(0, map_sysmem(spl_image->load_addr, 0),
				     spl_image->size));
#endif

	/* The kernel reads its arguments from here, so they are not freed */
	args = zrt_bootargs(tag, slot, packed, unpacked);
	if (!args)
		return -ENOMEM;

	return zrt_split_args(args);
}

#if IS_ENABLED(CONFIG_SOC_T30)
/* Thingino gpio_default syntax: "72O 73O 89o 10i" */
static void zrt_gpio_default(void)
{
	const char *p = CONFIG_XBURST_ZRT_GPIO_DEFAULT;
	/* T30 GPIO banks are 0x1000 apart (the GPIO_PX* macros of t30.h
	 * assume the 0x100 of the T10/T20 and must not be used here) */
	void __iomem *g;

	while (*p) {
		unsigned int n = 0, port, bit;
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
		g = (void __iomem *)(GPIO_BASE + port * 0x1000);
		writel(bit, g + 0x18);			/* PXINTC */
		writel(bit, g + 0x24);			/* PXMSKS */
		if (mode == 'o' || mode == 'O') {
			writel(bit, g + (mode == 'O' ? 0x44 : 0x48)); /* PAT0S/C */
			writel(bit, g + 0x38);		/* PXPAT1C: output */
		} else {
			writel(bit, g + 0x34);		/* PXPAT1S: input */
		}
	}
}
#else
static inline void zrt_gpio_default(void)
{
}
#endif

/*
 * Drop to the vendor flash clock after a read error at a faster one
 * (XBURST_T30_SSI_RATE): timing margins shrink when the camera is hot.
 * Return: true when the clock was lowered (only once).
 */
static bool zrt_sfc_slow(void)
{
#if IS_ENABLED(CONFIG_SOC_T30)
	static bool done;

	if (done || CONFIG_XBURST_T30_SSI_RATE <= 70000000)
		return false;
	done = true;
	t30_spl_sfc_slow();
	return true;
#else
	return false;
#endif
}

static int spl_zrt_load_image(struct spl_image_info *spl_image,
			      struct spl_boot_device *bootdev)
{
	struct zrt_tag tag;
	int ret;

	if (spl_start_uboot())
		return -ECANCELED;

	zrt_gpio_default();
	ZDBG("gpio done, reading tag");
	ret = zrt_read_tag(&tag);
	ZDBG("tag: %d, %d data lines", ret, zrt_flash_lanes());
	if (ret && (zrt_flash_single_lane() || zrt_sfc_slow())) {
		ret = zrt_read_tag(&tag);
		ZDBG("tag (slow clock): %d", ret);
	}
	if (!ret) {
		zrt_fast_start(&tag);
		ret = zrt_boot_slot(spl_image, &tag, 0);
		/* a read error at the fast flash clock: once more at the slow one */
		if (ret && (zrt_flash_single_lane() || zrt_sfc_slow())) {
			ZDBG("slot 0: %d, retry on one line / at the slow clock", ret);
			ret = zrt_boot_slot(spl_image, &tag, 0);
		}
		if (ret)
			ret = zrt_boot_slot(spl_image, &tag, 1);
	}
	/* Keeps the generic SPI loader off its own falcon path */
	if (ret)
		zrt_want_uboot = true;

	return ret;
}

/* Ahead of the generic loader of whichever flash the board boots from */
SPL_LOAD_IMAGE_METHOD("Zeratul tag", 0, BOOT_DEVICE_SPI, spl_zrt_load_image);
SPL_LOAD_IMAGE_METHOD("Zeratul tag", 0, BOOT_DEVICE_NAND, spl_zrt_load_image);
