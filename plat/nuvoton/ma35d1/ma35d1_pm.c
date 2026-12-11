/*
 * Copyright (C) 2020 Nuvoton Technology Corp. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <assert.h>
#include <errno.h>

#include <arch_helpers.h>
#include <common/debug.h>
#include <lib/extensions/spe.h>
#include <lib/mmio.h>
#include <lib/psci/psci.h>
#include <plat/arm/common/arm_config.h>
#include <plat/arm/common/plat_arm.h>
#include <plat/common/platform.h>
#include <platform_def.h>
#include <drivers/arm/gicv2.h>
#include <platform_def.h>

#include <common/interrupt_props.h>
#include <drivers/delay_timer.h>
#include <lib/utils.h>
#include "ma35d1_private.h"

#define MA35D1_DPD_LOWEST_POWER		0
#define DO_DDR_POWER_DOWN		1
#define MA35D1_DDR_HW_POWER_DOWN	0

/* Macros to read the rk power domain state */
#define MA35D1_CORE_PWR_STATE(state) \
    ((state)->pwr_domain_state[MPIDR_AFFLVL0])
#define MA35D1_CLUSTER_PWR_STATE(state) \
    ((state)->pwr_domain_state[MPIDR_AFFLVL1])
#define MA35D1_SYSTEM_PWR_STATE(state) \
((state)->pwr_domain_state[PLAT_MAX_PWR_LVL])

static uintptr_t ma35d1_sec_entrypoint;

#define SYS_BASE 0x40460000
#define PMUCR 0x30
#define DDRCQCSR 0x34
#define PMUIEN 0x38
#define PMUSTS 0x3C
#define MISCFCR 0x70
#define CA35WRBADR1 0x40
#define CA35WRBPAR1 0x44
#define CA35WRBADR2 0x48
#define CA35WRBPAR2 0x4C

#define CLK_BASE 0x40460200
#define PWRCTL 0x0
#define STATUS 0x50

#if MA35D1_DPD_LOWEST_POWER
#include "rtp_pd.c"

static uint32_t backup_CLK_SYSCLK0, backup_CLK_SYSCLK1,
		backup_CLK_APBCLK0, backup_CLK_APBCLK1, backup_CLK_APBCLK2,
		backup_CLK_PLL3CTL1, backup_CLK_PLL5CTL1;
static int wdt_reg_save;
#endif

static __inline void ma35d1_UnlockReg(void)
{
	do {
		mmio_write_32(0x404601A0, 0x59UL);
		mmio_write_32(0x404601A0, 0x16UL);
		mmio_write_32(0x404601A0, 0x88UL);
	} while (mmio_read_32(0x404601A0) == 0UL);

}

static __inline void ma35d1_LockReg(void)
{
	mmio_write_32(0x404601A0, 0);
}

#if MA35D1_DDR_HW_POWER_DOWN
// Q ch
void ma35d1_ddr_hw_pd(void)
{
	int DDR_QCH_BPPORT0;
	int DDR_QCH_BPPORT1;
	int DDR_QCH_BPPORT2;
	int DDR_QCH_BPPORT3;
	int DDR_QCH_BPPORT4;
	int DDR_QCH_BPPORT5;
	int DDR_QCH_BPPORT6;

	//enable DDR CG bypass
	mmio_write_32(SYS_BASE + MISCFCR, mmio_read_32(SYS_BASE + MISCFCR) & ~(1 << 23));

	//[11:8]= pg chain time period for voltage stable
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) & 0xfffff0ff);

	//[15:12]= pg chain timeout
	mmio_write_32(SYS_BASE + PMUCR, (mmio_read_32(SYS_BASE + PMUCR) & 0xffff0fff) | (0x2 << 12));

	//[31:24]=DDR time out & delay
	mmio_write_32(SYS_BASE + DDRCQCSR, mmio_read_32(SYS_BASE + DDRCQCSR) & 0x00ff7f7f);

	//[16]=DDRCQBYPAS, disable ddrc qch bypass
	mmio_write_32(SYS_BASE + DDRCQCSR, mmio_read_32(SYS_BASE + DDRCQCSR) & ~(0x1 << 16));

//------------------------------------------------------------------------
	//[7:0]=AXIQBYPAS,
	DDR_QCH_BPPORT0 = 1;
	DDR_QCH_BPPORT1 = 1;
	DDR_QCH_BPPORT2 = 1;
	DDR_QCH_BPPORT3 = 1;
	DDR_QCH_BPPORT4 = 1;
	DDR_QCH_BPPORT5 = 1;
	DDR_QCH_BPPORT6 = 1;

	if ((mmio_read_32((0x404d0000 + 0x490)) & 0x1) & 
		((mmio_read_32((0x40460000 + 0x204)) >> 4) & 0x1))
		DDR_QCH_BPPORT0 = 0;	//A35
	if ((mmio_read_32(0x404d0000 + 0x540) & 0x1) &
		((mmio_read_32((0x40460000 + 0x204)) >> 24) & 0x1))
		DDR_QCH_BPPORT1 = 0;	//GFX
	if ((mmio_read_32((0x404d0000 + 0x5f0)) & 0x1) &
		((mmio_read_32((0x40460000 + 0x204)) >> 26) & 0x1))
		DDR_QCH_BPPORT2 = 0;	//DC
	if ((mmio_read_32((0x404d0000 + 0x6a0)) & 0x1) &
		((mmio_read_32((0x40460000 + 0x204)) >> 25) & 0x1))
		DDR_QCH_BPPORT3 = 0;	//VC8000
	if ((mmio_read_32((0x404d0000 + 0x750)) & 0x1) &
		(((mmio_read_32((0x40460000 + 0x204)) >> 27) |
		(mmio_read_32((0x40460000 + 0x200)) >> 28)) & 0x1))
		DDR_QCH_BPPORT4 = 0;	//GMAC
	if ((mmio_read_32((0x404d0000 + 0x800)) & 0x1) &
		(((mmio_read_32((0x40460000 + 0x204)) >> 29) |
		(mmio_read_32((0x40460000 + 0x200)) >> 30)) & 0x1))
		DDR_QCH_BPPORT5 = 0;	//CCAP
	if ((mmio_read_32((0x404d0000 + 0x8b0)) & 0x1) &
		((mmio_read_32((0x40460000 + 0x204)) >> 5) & 0x1))
		DDR_QCH_BPPORT6 = 0;	//system

	mmio_write_32(SYS_BASE + DDRCQCSR,
			(mmio_read_32(SYS_BASE + DDRCQCSR) & ~0x7F) |
			(DDR_QCH_BPPORT0 << 0) |
			(DDR_QCH_BPPORT1 << 1) |
			(DDR_QCH_BPPORT2 << 2) |
			(DDR_QCH_BPPORT3 << 3) |
			(DDR_QCH_BPPORT4 << 4) |
			(DDR_QCH_BPPORT5 << 5) |
			(DDR_QCH_BPPORT6 << 6));//disable ddr 7 ports qch bypass

	//L2 auto-flush
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) & ~(1 << 4));
}

void ma35d1_deep_power_down(void)
{
	ma35d1_UnlockReg();

	ma35d1_ddr_hw_pd();

	//[0]=pg_eanble, Enable clock gating
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) | (1 << 0));

	//[16]=pd_eanble, Enable PD
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) | (1 << 16));

	//[16]=PMUIEN, Enable PD
	mmio_write_32(SYS_BASE + PMUIEN, mmio_read_32(SYS_BASE + PMUIEN) | (1 << 8));

	ma35d1_LockReg();
}
#else

void ma35d1_ddr_pd(void)
{
	//Set ddrc core clock gating circuit bypass
	mmio_write_32(SYS_BASE + MISCFCR, mmio_read_32(SYS_BASE + MISCFCR) | (1 << 23));

	//disable powerdown_en and selfref_en
	mmio_write_32(UMCTL2_BA + 0x30, mmio_read_32((UMCTL2_BA + 0x30))&~(0x3));

	//enable static registers write enable
	mmio_write_32((UMCTL2_BA + 0x328), 0x00000001);

	//set value of dfi_lp_wakeup_sr
	mmio_write_32((UMCTL2_BA + 0x198), ((mmio_read_32((UMCTL2_BA + 0x198))) & ~(0x0000f000)) | 0x0000f000);

	//disable static registers write enable
	mmio_write_32((UMCTL2_BA + 0x328), 0x00000000);

	//enable static registers write enable
	mmio_write_32((UMCTL2_BA + 0x328), 0x00000001);

	//enable dfi_lp_en_sr
	mmio_write_32((UMCTL2_BA + 0x198), ((mmio_read_32((UMCTL2_BA + 0x198))) & ~(0x00000100)) | 0x00000100);

	//disable static registers write enable
	mmio_write_32((UMCTL2_BA + 0x328), 0x00000000);

	//wait DDR AXI port0 idle
	while((mmio_read_32((UMCTL2_BA + 0x3fc)) & 0x00010001) != 0x00000000);
	//disable DDR AXI port0 ~ DDR AXI port6
	mmio_write_32((UMCTL2_BA + 0x490), 0x00000000);  //AXI port0
	mmio_write_32((UMCTL2_BA + 0x540), 0x00000000);  //AXI port1
	mmio_write_32((UMCTL2_BA + 0x5f0), 0x00000000);  //AXI port2
	mmio_write_32((UMCTL2_BA + 0x6a0), 0x00000000);  //AXI port3
	mmio_write_32((UMCTL2_BA + 0x750), 0x00000000);  //AXI port4
	mmio_write_32((UMCTL2_BA + 0x800), 0x00000000);  //AXI port5
	mmio_write_32((UMCTL2_BA + 0x8b0), 0x00000000);  //AXI port6

	//wait DDR AXI port0 ~ DDR AXI port6 idle
	while((mmio_read_32((UMCTL2_BA + 0x3fc)) & 0x003f003f) != 0x00000000);
	//enter DDR software self-refresh mode
	mmio_write_32((UMCTL2_BA + 0x30), mmio_read_32((UMCTL2_BA + 0x30)) | 0x20);

	//wait DDR enter software self-refresh mode
	while((mmio_read_32((UMCTL2_BA + 0x04)) & 0x30) != 0x20);
	//disable DDR AXI port0 clock ~ DDR AXI port5 clock
	mmio_write_32(0x40460204, (mmio_read_32(0x40460204) & ~(0x7f000030)));

	//disable DDR core clock
	mmio_write_32(0x4046020C, mmio_read_32(0x4046020C) & ~(0x40000000));

	//disable DDR PLL clock
	mmio_write_32(0x40460284, mmio_read_32(0x40460284) | 0x1);
}

void ma35d1_ddr_wk(void)
{
	ma35d1_UnlockReg();

	//enable DDR AXI port0 clock and DDR AXI port5 clock
	mmio_write_32(0x40460204, mmio_read_32(0x40460204) | 0x7f000034);

	//Set ddrc core clock gating circuit bypass
	mmio_write_32(0x40460070, mmio_read_32(0x40460070) | 0x00800000);

	//enable DDR PLL clock
	mmio_write_32(0x40460284, mmio_read_32(0x40460284) & ~(0x1));

	//enable DDR core clock
	mmio_write_32(0x4046020c, mmio_read_32(0x4046020c) | 0x40000000);

	//polling DDR-PLL stable
	while((mmio_read_32(0x40460250) & 0x00000100) != 0x00000100);

	//exit DDR software self-refresh mode
	mmio_write_32((UMCTL2_BA + 0x30), mmio_read_32(UMCTL2_BA + 0x30) & ~(0x00000020));

	//wait DDR exit software self-refresh mode
	while((mmio_read_32((UMCTL2_BA + 0x04)) & 0x30) != 0x00);

	//enable DDR AXI port0, DDR AXI port5, and DDR AXI port6
	mmio_write_32((UMCTL2_BA + 0x490), 0x00000001);  //AXI port0
	mmio_write_32((UMCTL2_BA + 0x540), 0x00000001);  //AXI port1
	mmio_write_32((UMCTL2_BA + 0x5f0), 0x00000001);  //AXI port2
	mmio_write_32((UMCTL2_BA + 0x6a0), 0x00000001);  //AXI port3
	mmio_write_32((UMCTL2_BA + 0x750), 0x00000001);  //AXI port4
	mmio_write_32((UMCTL2_BA + 0x800), 0x00000001);  //AXI port5
	mmio_write_32((UMCTL2_BA + 0x8b0), 0x00000001);  //AXI port6

	//enable static registers write enable
	mmio_write_32((UMCTL2_BA + 0x328), 0x00000001);

	//disable dfi_lp_en_sr
	mmio_write_32((UMCTL2_BA + 0x198), mmio_read_32((UMCTL2_BA + 0x198)) &~(0x00000100));

	//disable static registers write enable
	mmio_write_32((UMCTL2_BA + 0x328), 0x00000000);

	//enable powerdown_en and selfref_en
	mmio_write_32((UMCTL2_BA + 0x30), mmio_read_32((UMCTL2_BA + 0x30)) | 0x3);

	//Set ddrc core clock gating circuit enable
	mmio_write_32((0x40460070), mmio_read_32(0x40460070) & ~(0x00800000));

	ma35d1_LockReg();
}

void ma35d1_deep_power_down_sw(void)
{
	ma35d1_UnlockReg();

#if MA35D1_DPD_LOWEST_POWER  // 2025.10.21; ychuang3 DPD current

	backup_CLK_SYSCLK0 = mmio_read_32(CLK_SYSCLK0);
	backup_CLK_SYSCLK1 = mmio_read_32(CLK_SYSCLK1);

	backup_CLK_APBCLK0 = mmio_read_32(CLK_APBCLK0);
	backup_CLK_APBCLK1 = mmio_read_32(CLK_APBCLK1);
	backup_CLK_APBCLK2 = mmio_read_32(CLK_APBCLK2);

	backup_CLK_PLL3CTL1 = mmio_read_32(CLK_PLL3CTL1);
	backup_CLK_PLL5CTL1 = mmio_read_32(CLK_PLL5CTL1);

	/* disable HUSBH1EN, HUSBH0EN (-9.5) */
	mmio_write_32(CLK_SYSCLK0, mmio_read_32(CLK_SYSCLK0) & ~0x600000);

	/* disable SDH1EN (-1)  */
	mmio_write_32(CLK_SYSCLK0, mmio_read_32(CLK_SYSCLK0) & ~0x20000);

	/*
	 * Keep WHC0/WHC1 clocks for boot after a watchdog reset.
	 * Disable DBGCKEN, TRACKEN, HWSCKEN and PDMACKEN.
	 */
	mmio_write_32(CLK_SYSCLK1, mmio_read_32(CLK_SYSCLK1) & ~0x184f);

	/* disable all GPxCKEN (-6.5) */
	mmio_write_32(CLK_SYSCLK1, mmio_read_32(CLK_SYSCLK1) & ~0x3fef0000);

	/* disable all UARTCKEN (-1) */
	mmio_write_32(CLK_APBCLK0, mmio_read_32(CLK_APBCLK0) & ~0x1fffe000);

	/* disable EPWM1CKEN, WDT2CKEN, WDT0CKEN, QSPI0CKEN, I2C2CKEN, I2C0CKEN (-1.5) */
	mmio_write_32(CLK_APBCLK1, mmio_read_32(CLK_APBCLK1) & ~0x2050045);

	/* disable EADCCKEN, ADCCKEN, I2S0CKEN (-0.5) */
	mmio_write_32(CLK_APBCLK2, mmio_read_32(CLK_APBCLK2) & ~0x3000001);

	mmio_write_32(CLK_PLL3CTL1, mmio_read_32(CLK_PLL3CTL1) | 0x1);

	//mmio_write_32(CLK_PLL4CTL1, mmio_read_32(CLK_PLL4CTL1) | 0x1);

	mmio_write_32(CLK_PLL5CTL1, mmio_read_32(CLK_PLL5CTL1) | 0x1);

	// All above applied: 57 mA ==> 17 mA
#endif

	// INFO("ma35d1_deep_power_down_sw - SYS_RSTDEBCTL = 0x%x\r\n", mmio_read_32(SYS_BASE + 0x18));
	//[11:8]=

	//[31:24]=DDR time out & delay
	mmio_write_32(SYS_BASE + DDRCQCSR, mmio_read_32(SYS_BASE + DDRCQCSR) | 0x1007f);

	//Disable L2 flush by PMU
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) | (1 << 4));

#if DO_DDR_POWER_DOWN
	ma35d1_ddr_pd();
#endif

	//[0]=pg_eanble, Enable clock gating
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) | (1 << 0));

	//[16]=pd_eanble, Enable PD
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) | (1 << 16));

	//[16]=PMUIEN, Enable PD
	mmio_write_32(SYS_BASE + PMUIEN, mmio_read_32(SYS_BASE + PMUIEN) | (1 << 8));

#if DO_DDR_POWER_DOWN
	mmio_write_32(CLK_PWRCTL, mmio_read_32(CLK_PWRCTL) | 0x00E0E800); // Turn on auto off bits...
#else
	mmio_write_32(CLK_PWRCTL, mmio_read_32(CLK_PWRCTL) | 0x00A08800); // Turn on auto off bits...
#endif

#if MA35D1_DPD_LOWEST_POWER
	/* Do RTP power down */
	mmio_write_32(SYS_IPRST0, 0x8);
	mmio_write_32(CLK_SYSCLK0, mmio_read_32(CLK_SYSCLK0) | 0x2); /* Enable RTP clock */
	memcpy((void *)0x24000000, rtp_pd, sizeof(rtp_pd));
	mmio_write_32(SYS_IPRST0, mmio_read_32(SYS_IPRST0) & ~0x8);

	/* Cortex A35 CPU Clock Source select HXT - prevent from halt on reset */
	mmio_write_32(CLK_CLKSEL0, mmio_read_32(CLK_CLKSEL0) & ~0x3);

	// RTPPDEN=1
	mmio_write_32(SYS_BASE + PMUCR, mmio_read_32(SYS_BASE + PMUCR) | (1 << 24));
#endif

	ma35d1_LockReg();
}
#endif

static void ma35d1_cpu_standby(plat_local_state_t cpu_state)
{

	u_register_t scr;

	assert(cpu_state == PLAT_MAX_RET_STATE);

	scr = read_scr_el3();
	/* Enable PhysicalIRQ bit for NS world to wake the CPU */
	write_scr_el3(scr | SCR_IRQ_BIT);
	isb();
	dsb();
	wfi();

	/*
	 * Restore SCR to the original value, synchronisation of scr_el3 is
	 * done by eret while el3_exit to save some execution cycles.
	 */
	write_scr_el3(scr);
}

static int ma35d1_pwr_domain_on(u_register_t mpidr)
{

	if (mpidr == 1)
	{
		mmio_write_32(SYS_BASE + CA35WRBADR2, ma35d1_sec_entrypoint);
		sev();
	}
	else
	{
		mmio_write_32(SYS_BASE + CA35WRBPAR1, 0x7761726D);
		mmio_write_32(SYS_BASE + CA35WRBADR1, ma35d1_sec_entrypoint);
	}

	return PSCI_E_SUCCESS;
}

static void ma35d1_pwr_domain_off(const psci_power_state_t *target_state)
{

}

static void ma35d1_pwr_domain_suspend(const psci_power_state_t *target_state)
{
	unsigned int reg;

	disable_mmu_el3();

	if (mmio_read_32(SYS_BASE+DDRCQCSR)&0x0002FF00) {
		reg =mmio_read_32(SYS_BASE + DDRCQCSR);
		mmio_write_32(SYS_BASE + DDRCQCSR,reg);
	}

	//mmio_write_32(0x2803fd04, 0);
	mmio_write_32(SYS_BASE + CA35WRBADR1, ma35d1_sec_entrypoint);
	mmio_write_32(SYS_BASE + CA35WRBPAR1, 0x7761726D);
#if MA35D1_DDR_HW_POWER_DOWN
	ma35d1_deep_power_down();
#else
	ma35d1_deep_power_down_sw();
#endif

#if MA35D1_DPD_LOWEST_POWER /* recover registers */
	ma35d1_UnlockReg();
	mmio_write_32(0x40440008, 0x00005AA5);
	wdt_reg_save = mmio_read_32(0x40440000);
	mmio_write_32(0x40440000, mmio_read_32(0x40440000) & ~(0x01 << 1));
	ma35d1_LockReg();
#endif
}

static void ma35d1_pwr_domain_on_finish(const psci_power_state_t *target_state)
{
	plat_arm_gic_init();

	/* Enable the gic cpu interface */
	gicv2_cpuif_enable();
	gicv2_pcpu_distif_init();
	mmio_write_32(SYS_BASE + CA35WRBPAR1, 0x0);
}

int ma35d1_validate_ns_entrypoint(uintptr_t ns_entrypoint)
{
	return PSCI_E_SUCCESS;
}

static void ma35d1_pwr_domain_suspend_finish(const psci_power_state_t * target_state)
{
#if MA35D1_DPD_LOWEST_POWER /* recover registers */
	ma35d1_UnlockReg();

	mmio_write_32(0x40440000, wdt_reg_save);
	mmio_write_32(0x40440008, 0x00005AA5);

	mmio_write_32(CLK_PLL5CTL1, backup_CLK_PLL5CTL1);
	mmio_write_32(CLK_PLL3CTL1, backup_CLK_PLL3CTL1);

	mmio_write_32(CLK_APBCLK0, backup_CLK_APBCLK0);
	mmio_write_32(CLK_APBCLK1, backup_CLK_APBCLK1);
	mmio_write_32(CLK_APBCLK2, backup_CLK_APBCLK2);

	mmio_write_32(CLK_SYSCLK0, backup_CLK_SYSCLK0);
	mmio_write_32(CLK_SYSCLK1, backup_CLK_SYSCLK1);

	mmio_write_32(CLK_CLKSEL0, (mmio_read_32(CLK_CLKSEL0) & ~0x3) | 0x1);
#endif

#if !MA35D1_DDR_HW_POWER_DOWN && DO_DDR_POWER_DOWN
	ma35d1_ddr_wk();
#endif
	/* Clear power down flag */
	mmio_write_32(SYS_BASE + PMUSTS, (1 << 8) | 0x1);

	/* Clear Core 1 Warm-boot */
	mmio_write_32(SYS_BASE + CA35WRBPAR1, 0);

	plat_arm_gic_init();

	/* Enable the gic cpu interface */
	gicv2_cpuif_enable();
	gicv2_pcpu_distif_init();

	/* Disable the Non secure interrupt to wake the CPU */
	write_scr_el3(read_scr_el3() & ~(SCR_IRQ_BIT | SCR_FIQ_BIT));

	isb();
	/* dsb is good practice before using wfi to enter low power states */
	dsb();
}

/*******************************************************************************
 * MA35D1 handlers to shutdown/reboot the system
 ******************************************************************************/
static void __dead2 ma35d1_system_off(void)
{
	unsigned int timeout;
	uint32_t reg;

	/* Linux may gate the RTC APB clock while shutting devices down. */
	reg = mmio_read_32(CLK_APBCLK0);
	INFO("PSCI system off: CLK_APBCLK0 before = 0x%08x\n", reg);
	mmio_write_32(CLK_APBCLK0, reg | CLK_APBCLK0_RTCEN);
	dsb();
	// INFO("PSCI system off: CLK_APBCLK0 after = 0x%08x\n", mmio_read_32(CLK_APBCLK0));

	// INFO("PSCI system off: RTC_INIT = 0x%08x, SINFASTS = 0x%08x\n",
	//     mmio_read_32(RTC_INIT), mmio_read_32(RTC_SINFASTS));
	// INFO("PSCI system off: RTC_PWRSTS = 0x%08x, SSPCC_SINFAEN = 0x%08x\n",
	//     mmio_read_32(RTC_PWRSTS), mmio_read_32(SSPCC_BASE + 0x200));

	if ((mmio_read_32(RTC_INIT) & RTC_INIT_ACTIVE) == 0U) {
		// INFO("PSCI system off: initializing inactive RTC\n");
		mmio_write_32(RTC_INIT, RTC_INIT_MAGIC);
		dsb();
		// INFO("PSCI system off: RTC_INIT after = 0x%08x\n", mmio_read_32(RTC_INIT));
	}

	/* RTC writes are ignored until the VBAT-domain isolation is released. */
	for (timeout = 0U; timeout < 100U; timeout++) {
		reg = mmio_read_32(RTC_PWRCTL);
		if ((reg & RTC_PWRCTL_ISORLS) != 0U)
			break;
		udelay(1000U);
	}

	reg = mmio_read_32(RTC_PWRCTL);
	// INFO("PSCI system off: RTC_PWRCTL before = 0x%08x, isolation wait = %u ms\n", reg, timeout);

	if ((reg & RTC_PWRCTL_ISORLS) != 0U) {
		/*
		 * Require RTC_nRWAKE to remain low for one second before power-on.
		 * Use level-trigger mode with an external always-on pull-up so a
		 * deliberate button press can re-enable the power-control state.
		 */
		mmio_write_32(RTC_PWRCTL,
				(reg & ~(RTC_PWRCTL_PWRONTIME_MASK |
					 RTC_PWRCTL_EDGETRIG)) |
				RTC_PWRCTL_PWRONTIME_1S);
		dsb();
		udelay(1000U);
		reg = mmio_read_32(RTC_PWRCTL);
		// INFO("PSCI system off: RTC_PWRCTL 1s level wake = 0x%08x\n", reg);

		/*
		 * Clear PWRST and PWRON together to leave the state machine in a
		 * stable Power_Off state. A subsequent RTC_nRWAKE low transition
		 * sets PWRST automatically. Changing PWRST requires the 0x5aa5 key.
		 */
		mmio_write_32(RTC_PWRCTL,
				(RTC_PWRCTL_PWRSTCLR_KEY | reg) &
				~(RTC_PWRCTL_PWRST | RTC_PWRCTL_PWRON));
		dsb();
		udelay(1000U);
		reg = mmio_read_32(RTC_PWRCTL);
		// INFO("PSCI system off: RTC_PWRCTL PWRON clear = 0x%08x\n", reg);

		/* SWPCLR is effective only while RTC_nRWAKE is held low. */
		if ((reg & RTC_PWRCTL_PWRKEY) == 0U) {
			mmio_write_32(RTC_PWRCTL, reg | RTC_PWRCTL_SWPCLR);
			dsb();
			udelay(1000U);
			INFO("PSCI system off: RTC_PWRCTL SWPCLR = 0x%08x\n",
			     mmio_read_32(RTC_PWRCTL));
		}
	} else {
		ERROR("PSCI system off: RTC VBAT domain remains isolated; writes ignored\n");
	}

	while (1)
		wfi();
}

static void __dead2 ma35d1_system_reset(void)
{
	ma35d1_UnlockReg();
#if MA35_SYSTEM_RESET_WDT1
	/* Reset system with WDT1 */
	mmio_write_32(0x40440000, BIT(1)|BIT(7));
#else
	mmio_write_iprst0(0x1);
	mmio_write_iprst0(0x0);
#endif

	while (1)
		;
}

static int ma35d1_validate_power_state(unsigned int power_state,
					psci_power_state_t * req_state)
{
	int pstate = psci_get_pstate_type(power_state);
	int pwr_lvl = psci_get_pstate_pwrlvl(power_state);
	int i;

	assert(req_state);

	if (pwr_lvl > PLAT_MAX_PWR_LVL)
		return PSCI_E_INVALID_PARAMS;

	/* Sanity check the requested state */
	if (pstate == PSTATE_TYPE_STANDBY) {
		/*
		 * It's probably to enter standby only on power level 0
		 * ignore any other power level.
		 */
		if (pwr_lvl != MPIDR_AFFLVL0)
			return PSCI_E_INVALID_PARAMS;

		req_state->pwr_domain_state[MPIDR_AFFLVL0] = PLAT_MAX_RET_STATE;
	} else {

		for (i = MPIDR_AFFLVL0; i <= pwr_lvl; i++)
			req_state->pwr_domain_state[i] = PLAT_MAX_OFF_STATE;

		for (i = (pwr_lvl); i <= PLAT_MAX_PWR_LVL; i++)
			req_state->pwr_domain_state[i] = PLAT_MAX_RET_STATE;
	}

	/* We expect the 'state id' to be zero */
	if (psci_get_pstate_id(power_state))
		return PSCI_E_INVALID_PARAMS;

	return PSCI_E_SUCCESS;
}


void ma35d1_get_sys_suspend_power_state(psci_power_state_t
        *req_state)
{
	int i;

	for (i = MPIDR_AFFLVL0; i <= PLAT_MAX_PWR_LVL; i++)
		req_state->pwr_domain_state[i] = PLAT_MAX_OFF_STATE;
}


void __dead2 ma35d1_pwr_domain_pwr_down_wfi(const psci_power_state_t * target_state)
{
	u_register_t scr;

	scr = read_scr_el3();

	/* Enable the Non secure interrupt to wake the CPU */
	write_scr_el3(scr | SCR_IRQ_BIT | SCR_FIQ_BIT);
	isb();
	/* dsb is good practice before using wfi to enter low power states */
	dsb();

	while(1)
		wfi();
}

plat_psci_ops_t plat_arm_psci_pm_ops = {
	.cpu_standby = ma35d1_cpu_standby,
	.pwr_domain_on = ma35d1_pwr_domain_on,
	.pwr_domain_off = ma35d1_pwr_domain_off,
	.validate_ns_entrypoint = ma35d1_validate_ns_entrypoint,
	.pwr_domain_suspend = ma35d1_pwr_domain_suspend,
	.pwr_domain_on_finish = ma35d1_pwr_domain_on_finish,
	.pwr_domain_suspend_finish = ma35d1_pwr_domain_suspend_finish,
	.system_off = ma35d1_system_off,
	.system_reset = ma35d1_system_reset,
	.validate_power_state = ma35d1_validate_power_state,
	.pwr_domain_pwr_down_wfi = ma35d1_pwr_domain_pwr_down_wfi,
	.get_sys_suspend_power_state = ma35d1_get_sys_suspend_power_state,
};

/*******************************************************************************
 * Export the platform specific power ops.
 ******************************************************************************/
int plat_setup_psci_ops(uintptr_t sec_entrypoint,
			const plat_psci_ops_t ** psci_ops)
{
	ma35d1_sec_entrypoint = sec_entrypoint;
	*psci_ops = &plat_arm_psci_pm_ops;

	mmio_write_32(CLK_BASE, mmio_read_32(CLK_BASE) | (1 << 9));//ICE DB
	return 0;
}
