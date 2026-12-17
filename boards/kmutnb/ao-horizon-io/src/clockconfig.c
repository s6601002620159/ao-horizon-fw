/****************************************************************************
 *
 *   Copyright (c) 2026 KMUTNB AeroOptix team. All rights reserved.
 *   BSD 3-clause, same terms as PX4 (see the PX4 LICENSE file).
 *
 ****************************************************************************/

/**
 * @file clockconfig.c
 *
 * AO-Horizon px4io (STM32F100C8T6B) clock setup with the HSE in BYPASS mode.
 *
 * The board drives PD0/OSC_IN from U302, a 24 MHz CMOS oscillator (hardware
 * DEC-044/DEC-045); PD1/OSC_OUT is not driven. NuttX's stm32_stdclockconfig()
 * for the F1 always clears HSEBYP, so this board hook replaces it
 * (CONFIG_ARCH_BOARD_STM32_CUSTOM_CLOCKCONFIG=y). It is otherwise the same as
 * the stock px4/io-v2 setup: SYSCLK = HSE = 24 MHz, HCLK = PCLK1 = PCLK2 = 24 MHz.
 *
 * If the HSE does not come up, the F100 runs from HSI/2 x 6 = 24 MHz on the PLL,
 * so the 1.5 Mb/s FMU link and the PWM timing keep their nominal rates (HSI is
 * +-1 % at 25 C, worse over temperature). Stock NuttX would have stayed on the
 * 8 MHz HSI and the FMU link would have failed. Which source is in use can be
 * read over SWD: RCC_CFGR (0x40021004) bits 3:2 SWS = 01 HSE (good), 10 PLL
 * (fallback, investigate U302). See docs/BRINGUP_TH.md.
 */

#include <nuttx/config.h>
#include <stdint.h>
#include <stdbool.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "stm32_rcc.h"

#if defined(CONFIG_ARCH_BOARD_STM32_CUSTOM_CLOCKCONFIG)

#define AOH_HSERDY_TIMEOUT (100 * CONFIG_BOARD_LOOPSPERMSEC)
#define AOH_PLLRDY_TIMEOUT (100 * CONFIG_BOARD_LOOPSPERMSEC)

static void set_bus_dividers(void)
{
	uint32_t regval;

	/* HCLK = SYSCLK, PCLK2 and PCLK1 as configured in board.h (all 24 MHz) */

	regval  = getreg32(STM32_RCC_CFGR);
	regval &= ~(RCC_CFGR_HPRE_MASK | RCC_CFGR_PPRE2_MASK | RCC_CFGR_PPRE1_MASK);
	regval |= (STM32_RCC_CFGR_HPRE | STM32_RCC_CFGR_PPRE2 | STM32_RCC_CFGR_PPRE1);
	putreg32(regval, STM32_RCC_CFGR);
}

static void select_sysclk(uint32_t sw, uint32_t sws)
{
	uint32_t regval;

	regval  = getreg32(STM32_RCC_CFGR);
	regval &= ~RCC_CFGR_SW_MASK;
	regval |= sw;
	putreg32(regval, STM32_RCC_CFGR);

	while ((getreg32(STM32_RCC_CFGR) & RCC_CFGR_SWS_MASK) != sws);
}

void stm32_board_clockconfig(void)
{
	uint32_t regval;
	volatile int32_t timeout;
	bool hse_ok = false;

	/* rcc_reset() has run: SYSCLK = HSI, HSEON = 0, PLLON = 0, HSEBYP = 0.
	 * HSEBYP may only be written while HSEON = 0, so set it first. */

	regval  = getreg32(STM32_RCC_CR);
	regval |= RCC_CR_HSEBYP;
	putreg32(regval, STM32_RCC_CR);

	regval |= RCC_CR_HSEON;
	putreg32(regval, STM32_RCC_CR);

	for (timeout = AOH_HSERDY_TIMEOUT; timeout > 0; timeout--) {
		if ((getreg32(STM32_RCC_CR) & RCC_CR_HSERDY) != 0) {
			hse_ok = true;
			break;
		}
	}

	/* Value-line parts have no flash wait states or prefetch to set */

	set_bus_dividers();

	if (hse_ok) {
		/* Normal case: the 24 MHz oscillator is the system clock */
		select_sysclk(RCC_CFGR_SW_HSE, RCC_CFGR_SWS_HSE);
		return;
	}

	/* Fallback: HSE never became ready. Turn it off again and run the PLL from
	 * HSI/2 (4 MHz) x 6 = 24 MHz. */

	regval  = getreg32(STM32_RCC_CR);
	regval &= ~RCC_CR_HSEON;
	putreg32(regval, STM32_RCC_CR);
	regval &= ~RCC_CR_HSEBYP;
	putreg32(regval, STM32_RCC_CR);

	/* The PX4 IO bootloader leaves the PLL running; rcc_reset() only cleared
	 * PLLON, so wait for PLLRDY to drop before touching the PLL settings. */

	for (timeout = AOH_PLLRDY_TIMEOUT; timeout > 0; timeout--) {
		if ((getreg32(STM32_RCC_CR) & RCC_CR_PLLRDY) == 0) {
			break;
		}
	}

	regval  = getreg32(STM32_RCC_CFGR);
	regval &= ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE | RCC_CFGR_PLLMUL_MASK);
	regval |= RCC_CFGR_PLLMUL_CLKx6;   /* PLLSRC = 0: HSI/2 */
	putreg32(regval, STM32_RCC_CFGR);

	regval  = getreg32(STM32_RCC_CR);
	regval |= RCC_CR_PLLON;
	putreg32(regval, STM32_RCC_CR);

	for (timeout = AOH_PLLRDY_TIMEOUT; timeout > 0; timeout--) {
		if ((getreg32(STM32_RCC_CR) & RCC_CR_PLLRDY) != 0) {
			select_sysclk(RCC_CFGR_SW_PLL, RCC_CFGR_SWS_PLL);
			return;
		}
	}

	/* Neither worked: stay on the 8 MHz HSI (the FMU link will not come up) */
}

#endif /* CONFIG_ARCH_BOARD_STM32_CUSTOM_CLOCKCONFIG */
