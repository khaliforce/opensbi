/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2022 Samuel Holland <samuel@sholland.org>
 */

#include <libfdt.h>
#include <platform_override.h>
#include <thead/c9xx_encoding.h>
#include <thead/c9xx_pmu.h>
#include <sbi/riscv_asm.h>
#include <sbi/riscv_io.h>
#include <sbi/sbi_bitops.h>
#include <sbi/sbi_console.h>
#include <sbi/sbi_ecall_interface.h>
#include <sbi/sbi_error.h>
#include <sbi/sbi_hart.h>
#include <sbi/sbi_hsm.h>
#include <sbi/sbi_init.h>
#include <sbi/sbi_platform.h>
#include <sbi/sbi_pmu.h>
#include <sbi/sbi_scratch.h>
#include <sbi/sbi_string.h>
#include <sbi_utils/fdt/fdt_fixup.h>
#include <sbi_utils/fdt/fdt_helper.h>
#include <sbi_utils/irqchip/plic.h>

#define SUN20I_D1_CCU_BASE		((void *)0x02001000)
#define SUN20I_D1_RISCV_CFG_BASE	((void *)0x06010000)
#define SUN20I_D1_PPU_BASE		((void *)0x07001000)
#define SUN20I_D1_PRCM_BASE		((void *)0x07010000)

/*
 * CCU
 */

#define CCU_BGR_ENABLE			(BIT(16) | BIT(0))

#define RISCV_CFG_BGR_REG		0xd0c
#define PPU_BGR_REG			0x1ac

static unsigned long csr_mxstatus;
static unsigned long csr_mhcr;
static unsigned long csr_mhint;

static void sun20i_d1_csr_save(void)
{
	/* Save custom CSRs. */
	csr_mxstatus	= csr_read(THEAD_C9XX_CSR_MXSTATUS);
	csr_mhcr	= csr_read(THEAD_C9XX_CSR_MHCR);
	csr_mhint	= csr_read(THEAD_C9XX_CSR_MHINT);

	/* Flush and disable caches. */
	csr_write(THEAD_C9XX_CSR_MCOR, 0x22);
	csr_write(THEAD_C9XX_CSR_MHCR, 0x0);
}

static void sun20i_d1_csr_restore(void)
{
	/* Invalidate caches and the branch predictor. */
	csr_write(THEAD_C9XX_CSR_MCOR, 0x70013);

	/* Restore custom CSRs, including the cache state. */
	csr_write(THEAD_C9XX_CSR_MXSTATUS, csr_mxstatus);
	csr_write(THEAD_C9XX_CSR_MHCR, csr_mhcr);
	csr_write(THEAD_C9XX_CSR_MHINT, csr_mhint);
}

/*
 * PPU
 */

#define PPU_PD_ACTIVE_CTRL		0x2c

static void sun20i_d1_ppu_save(void)
{
	/* Enable MMIO access. Do not assume S-mode leaves the clock enabled. */
	writel_relaxed(CCU_BGR_ENABLE, SUN20I_D1_PRCM_BASE + PPU_BGR_REG);

	/* Activate automatic power-down during the next WFI. */
	writel_relaxed(1, SUN20I_D1_PPU_BASE + PPU_PD_ACTIVE_CTRL);
}

static void sun20i_d1_ppu_restore(void)
{
	/* Disable automatic power-down. */
	writel_relaxed(0, SUN20I_D1_PPU_BASE + PPU_PD_ACTIVE_CTRL);
}

/*
 * RISCV_CFG
 */

#define RESET_ENTRY_LO_REG		0x0004
#define RESET_ENTRY_HI_REG		0x0008
#define WAKEUP_EN_REG			0x0020
#define WAKEUP_MASK_REG(i)		(0x0024 + 4 * (i))

static void sun20i_d1_riscv_cfg_save(void)
{
	struct plic_data *plic = plic_get();
	u32 *plic_sie = plic->pm_data;

	/* Enable MMIO access. Do not assume S-mode leaves the clock enabled. */
	writel_relaxed(CCU_BGR_ENABLE, SUN20I_D1_CCU_BASE + RISCV_CFG_BGR_REG);

	/*
	 * Copy the SIE bits to the wakeup registers. D1 has 160 "real"
	 * interrupt sources, numbered 16-175. These are the ones that map to
	 * the wakeup mask registers (the offset is for GIC compatibility). So
	 * copying SIE to the wakeup mask needs some bit manipulation.
	 */
	for (int i = 0; i < PLIC_IE_WORDS(plic) - 1; i++)
		writel_relaxed(plic_sie[i] >> 16 | plic_sie[i + 1] << 16,
			       SUN20I_D1_RISCV_CFG_BASE + WAKEUP_MASK_REG(i));

	/* Enable PPU wakeup for interrupts. */
	writel_relaxed(1, SUN20I_D1_RISCV_CFG_BASE + WAKEUP_EN_REG);
}

static void sun20i_d1_riscv_cfg_restore(void)
{
	/* Disable PPU wakeup for interrupts. */
	writel_relaxed(0, SUN20I_D1_RISCV_CFG_BASE + WAKEUP_EN_REG);
}

static void sun20i_d1_riscv_cfg_init(void)
{
	u64 entry = sbi_scratch_thishart_ptr()->warmboot_addr;

	/* Enable MMIO access. */
	writel_relaxed(CCU_BGR_ENABLE, SUN20I_D1_CCU_BASE + RISCV_CFG_BGR_REG);

	/* Program the reset entry address. */
	writel_relaxed(entry, SUN20I_D1_RISCV_CFG_BASE + RESET_ENTRY_LO_REG);
	writel_relaxed(entry >> 32, SUN20I_D1_RISCV_CFG_BASE + RESET_ENTRY_HI_REG);
}

static int sun20i_d1_hart_suspend(u32 suspend_type, ulong mmode_resume_addr)
{
	/* Use the generic code for retentive suspend. */
	if (!(suspend_type & SBI_HSM_SUSP_NON_RET_BIT))
		return SBI_ENOTSUPP;

	plic_suspend();
	sun20i_d1_ppu_save();
	sun20i_d1_riscv_cfg_save();
	sun20i_d1_csr_save();

	/*
	 * If no interrupt is pending, this will power down the CPU power
	 * domain. Otherwise, this will fall through, and the generic HSM
	 * code will jump to the resume address.
	 */
	wfi();

	return 0;
}

static void sun20i_d1_hart_resume(void)
{
	sun20i_d1_csr_restore();
	sun20i_d1_riscv_cfg_restore();
	sun20i_d1_ppu_restore();
	plic_resume();
}

static const struct sbi_hsm_device sun20i_d1_ppu = {
	.name		= "sun20i-d1-ppu",
	.hart_suspend	= sun20i_d1_hart_suspend,
	.hart_resume	= sun20i_d1_hart_resume,
};

static const struct sbi_cpu_idle_state sun20i_d1_cpu_idle_states[] = {
	{
		.name			= "cpu-nonretentive",
		.suspend_param		= SBI_HSM_SUSPEND_NON_RET_DEFAULT,
		.local_timer_stop	= true,
		.entry_latency_us	= 40,
		.exit_latency_us	= 67,
		.min_residency_us	= 1100,
		.wakeup_latency_us	= 67,
	},
	{ }
};

/* MQ Pro FIT handoff: address, length and producer-ready flag. */
#define MQPRO_LOG_ADDR		0x4c000000UL
#define MQPRO_LOG_SIZE		0x10000
/* Linux fs/pstore/ram_core.c: PERSISTENT_RAM_SIG ("DBGC" in little-endian memory). */
#define MQPRO_LOG_SIG		0x43474244
#define MQPRO_SPL_LOG_MAX	4096
#define MQPRO_LOG_PROP		"widora,mqpro-bootlog"

/* Linux pstore console format, without ECC. */
struct mqpro_log {
	u32 sig;
	u32 start;
	u32 size;
	u8 data[MQPRO_LOG_SIZE - 3 * sizeof(u32)];
};

static struct sbi_console_device mqpro_console;
static const struct sbi_console_device *mqpro_uart;
static u32 mqpro_cursor;
static u32 mqpro_used;

static void mqpro_putc(char ch)
{
	struct mqpro_log *log = (void *)MQPRO_LOG_ADDR;

	mqpro_uart->console_putc(ch);

	/* Never touch supervisor memory after the cold boot handoff. */
	if (sbi_init_count(current_hartindex())) {
		sbi_console_set_device(mqpro_uart);
		return;
	}

	/* Keep the write cursor private to M-mode. */
	log->data[mqpro_cursor++] = ch;
	if (mqpro_cursor == sizeof(log->data))
		mqpro_cursor = 0;
	if (mqpro_used < sizeof(log->data))
		mqpro_used++;
	log->start = mqpro_cursor;
	log->size = mqpro_used;
}

/* Only import a linear prefix published by SPL in this boot's FIT DT. */
static void mqpro_log_init(struct mqpro_log *log, const void *fdt, int chosen)
{
	const fdt32_t *prop;
	u32 used = 0;
	int len;

	prop = fdt_getprop(fdt, chosen, "widora,mqpro-spl-log-size", &len);
	if (prop && len == sizeof(*prop))
		used = fdt32_to_cpu(*prop);

	if (!used || used > MQPRO_SPL_LOG_MAX || log->sig != MQPRO_LOG_SIG ||
	    log->start != used || log->size != used) {
		sbi_memset(log, 0, sizeof(*log));
		log->sig = MQPRO_LOG_SIG;
		used = 0;
	}

	mqpro_used = used;
	mqpro_cursor = used;
}

static int mqpro_early_init(bool cold_boot)
{
	struct sbi_scratch *scratch = sbi_scratch_thishart_ptr();
	struct mqpro_log *log = (void *)MQPRO_LOG_ADDR;
	const struct sbi_console_device *uart;
	void *fdt = fdt_get_address_rw();
	const fdt32_t *prop;
	fdt32_t ready = cpu_to_fdt32(1);
	uint64_t base, size;
	int chosen, memory, len, rc;

	rc = generic_early_init(cold_boot);
	if (rc || !cold_boot)
		return rc;

	uart = sbi_console_get_device();
	if (!uart || !uart->console_putc || uart->console_puts)
		return 0;

	/* Only the MQ Pro firmware layout permits this scratch area. */
	if (scratch->fw_start != 0x40000000 || scratch->fw_size > 0x200000 ||
	    scratch->next_addr != 0x4a000000)
		return 0;

	memory = fdt_node_offset_by_prop_value(fdt, -1, "device_type",
					       "memory", sizeof("memory"));
	if (fdt_get_node_addr_size(fdt, memory, 0, &base, &size) ||
	    base != 0x40000000 || size < MQPRO_LOG_ADDR - base + MQPRO_LOG_SIZE)
		return 0;

	chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen < 0)
		return 0;
	prop = fdt_getprop(fdt, chosen, MQPRO_LOG_PROP, &len);
	if (!prop || len != 3 * sizeof(*prop) ||
	    fdt32_to_cpu(prop[0]) != MQPRO_LOG_ADDR ||
	    fdt32_to_cpu(prop[1]) != MQPRO_LOG_SIZE || prop[2])
		return 0;

	mqpro_log_init(log, fdt, chosen);
	if (fdt_setprop_inplace_namelen_partial(fdt, chosen, MQPRO_LOG_PROP,
			sizeof(MQPRO_LOG_PROP) - 1, 2 * sizeof(*prop),
			&ready, sizeof(ready)))
		return 0;

	mqpro_uart = uart;
	mqpro_console = *uart;
	mqpro_console.console_putc = mqpro_putc;
	sbi_console_set_device(&mqpro_console);
	return 0;
}

static int sun20i_d1_final_init(bool cold_boot)
{
	int rc;

	if (cold_boot) {
		void *fdt = fdt_get_address_rw();

		sun20i_d1_riscv_cfg_init();
		sbi_hsm_set_device(&sun20i_d1_ppu);

		rc = fdt_add_cpu_idle_states(fdt, sun20i_d1_cpu_idle_states);
		if (rc)
			return rc;
	}

	return generic_final_init(cold_boot);
}

static int sun20i_d1_extensions_init(bool cold_boot)
{
	struct sbi_hart_features *hfeatures;
	int rc;

	rc = generic_extensions_init(cold_boot);
	if (rc)
		return rc;

	/* auto-detection doesn't work on t-head c9xx cores */
	/* D1 has 29 mhpmevent csrs, but only 3-9,13-17 have valid value */
	hfeatures = sbi_hart_features_ptr(sbi_scratch_thishart_ptr());
	hfeatures->mhpm_mask = 0x0003e3f8;
	hfeatures->mhpm_bits = 64;

	return 0;
}

static int sun20i_d1_platform_init(const void *fdt, int nodeoff,
				   const struct fdt_match *match)
{
	if (!fdt_node_check_compatible(fdt, nodeoff, "widora,mangopi-mq-pro"))
		generic_platform_ops.early_init = mqpro_early_init;
	generic_platform_ops.final_init = sun20i_d1_final_init;
	generic_platform_ops.extensions_init = sun20i_d1_extensions_init;
	generic_platform_ops.pmu_init = thead_c9xx_pmu_init;

	return 0;
}

static const struct fdt_match sun20i_d1_match[] = {
	{ .compatible = "allwinner,sun20i-d1" },
	{ .compatible = "allwinner,sun20i-d1s" },
	{ },
};

const struct fdt_driver sun20i_d1 = {
	.match_table	= sun20i_d1_match,
	.init		= sun20i_d1_platform_init,
};
