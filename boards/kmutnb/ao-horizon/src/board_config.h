/****************************************************************************
 *
 *   Copyright (c) 2016-2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file board_config.h
 *
 * AeroOptix-Horizon Rev A (KMUTNB thesis FC) internal definitions.
 *
 * Derived from px4/fmu-v6c (PX4 v1.16.2). Pins follow the Rev A netlist
 * (AeroOptix-Horizon repo @2c7ed02, hardware/AO-Horizon/AO-Horizon.kicad_pcb)
 * and AO-HORIZON_PIN_ALLOCATION_EN.md rev 0.35.
 *
 * Differences from fmu-v6c that matter:
 *  - 16 MHz CMOS oscillator: HSE bypass (nuttx-config/include/board.h)
 *  - IMUs: 2x ICM-45686 on SPI1 (CS PA4) and SPI4 (CS PE11)
 *  - baro/mag on internal I2C2; no FRAM, no ADC, no HW version resistors
 *  - microSD on SDMMC1; parameters in the last flash sector (FLASH_BASED_PARAMS)
 *  - RGB LED on PE2/PE3/PE4, active low
 *  - FMU outputs: 4 servo PWM on TIM5 PA0-PA3 (AUX1-4, tilt servos);
 *    MAIN1-8 (motors + surfaces) come from the F100 px4io
 */

#pragma once

/****************************************************************************************************
 * Included Files
 ****************************************************************************************************/

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>


#include <stm32_gpio.h>

/****************************************************************************************************
 * Definitions
 ****************************************************************************************************/

#undef TRACE_PINS

/* PX4IO connection configuration
 * USART6 PC6/PC7 <-> F100 USART2 PA3/PA2 (22 R series each way).
 * ttyS index with CONFIG_STM32H7_SERIAL_DISABLE_REORDERING follows the enabled
 * UART order: USART1=S0 USART2=S1 USART3=S2 USART6=S3 UART7=S4 UART8=S5.
 */

#define BOARD_USES_PX4IO_VERSION       2
/* The F100 is always fitted and there are no version-sense resistors, so the manifest is static.
 * Without this PX4_MFT_HW_SUPPORTED(PX4_MFT_PX4IO) is 0 and px4io refuses to start
 * ("PX4IO Not Supported", seen on Rev A 2026-12-22). */
#define BOARD_HAS_STATIC_MANIFEST      1
#define PX4IO_SERIAL_DEVICE            "/dev/ttyS3"
#define PX4IO_SERIAL_TX_GPIO           GPIO_USART6_TX
#define PX4IO_SERIAL_RX_GPIO           GPIO_USART6_RX
#define PX4IO_SERIAL_BASE              STM32_USART6_BASE
#define PX4IO_SERIAL_VECTOR            STM32_IRQ_USART6
#define PX4IO_SERIAL_TX_DMAMAP         DMAMAP_USART6_TX
#define PX4IO_SERIAL_RX_DMAMAP         DMAMAP_USART6_RX
#define PX4IO_SERIAL_RCC_REG           STM32_RCC_APB2ENR
#define PX4IO_SERIAL_RCC_EN            RCC_APB2ENR_USART6EN
#define PX4IO_SERIAL_CLOCK             STM32_PCLK2_FREQUENCY
#define PX4IO_SERIAL_BITRATE           1500000               /* 1.5Mbps -> max rate for IO */

/* PX4FMU GPIOs ***********************************************************************************/

/* LEDs: RGB LED D901, common anode on +3V3, cathodes through 220 R, so active low.
 * Roles from the schematic notes (SW-1): red = error/overload, blue = status,
 * green = armed.
 */

#define GPIO_nLED_RED        /* PE2 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN2)
#define GPIO_nLED_BLUE       /* PE3 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN3)
#define GPIO_nLED_GREEN      /* PE4 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN4)

#define BOARD_HAS_CONTROL_STATUS_LEDS      1
#define BOARD_OVERLOAD_LED     LED_RED
#define BOARD_ARMED_STATE_LED  LED_BLUE
#define BOARD_ARMED_LED        LED_GREEN

/* No ADC on this board: the analog battery inputs (PC0/PC1) were removed in
 * hardware DEC-107 and there are no HW version resistors. The battery comes
 * from the digital power module (INA228) on I2C4. board_adc is not built, so
 * no system_power is published and commander keeps power_input_valid = true.
 */

/* PWM
 * AUX1-4 = TIM5_CH1-4 on PA0-PA3 (tilt servos, hardware DEC-050/DEC-051).
 */
#define DIRECT_PWM_OUTPUT_CHANNELS   4

/* Tone alarm output: PB0 TIM3_CH3 drives Q701, which sinks GPS1 pin 9
 * (buzzer on the GPS module). There is no buzzer on the board itself.
 */

#define TONE_ALARM_TIMER        3  /* Timer 3 */
#define TONE_ALARM_CHANNEL      3  /* PB0 GPIO_TIM3_CH3OUT_1 */

#define GPIO_BUZZER_1           /* PB0 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTB|GPIO_PIN0)

#define GPIO_TONE_ALARM_IDLE    GPIO_BUZZER_1
#define GPIO_TONE_ALARM         GPIO_TIM3_CH3OUT_1

/* USB OTG FS
 *
 * PA9  OTG_FS_VBUS VBUS sensing. VBUS reaches PA9 through a 5k1/10k divider
 * (R603/R604, hardware DEC-080), so the pin is a plain input with no internal
 * pull (note SW-2).
 */
#define GPIO_OTGFS_VBUS         /* PA9 */ (GPIO_INPUT|GPIO_FLOAT|GPIO_SPEED_100MHz|GPIO_PORTA|GPIO_PIN9)

/* High-resolution timer */
#define HRT_TIMER               8  /* use timer8 for the HRT */
#define HRT_TIMER_CHANNEL       3  /* use capture/compare channel 3 */

#define SDIO_SLOTNO                    0  /* SDMMC1 */
#define SDIO_MINOR                     0

/* SD card bringup does not work if performed on the IDLE thread because it
 * will cause waiting.  Use either:
 *
 *  CONFIG_BOARDCTL=y, OR
 *  CONFIG_BOARD_INITIALIZE=y && CONFIG_BOARD_INITTHREAD=y
 */

#if defined(CONFIG_BOARD_INITIALIZE) && !defined(CONFIG_BOARDCTL) && \
   !defined(CONFIG_BOARD_INITTHREAD)
#  warning SDIO initialization cannot be perfomed on the IDLE thread
#endif

/* Parameters live in the last 128K flash sector (sector 15, 0x081E0000), not
 * on the SD card, so a missing or bad card does not lose the parameters.
 * The bootloader never erases it (BOARD_FLASH_SECTORS = 14 and
 * APP_RESERVATION_SIZE = 128K in hw_config.h; the app linker region is 1792K).
 */
#define FLASH_BASED_PARAMS

/* This board provides a DMA pool and APIs */
#define BOARD_DMA_ALLOC_POOL_SIZE 5120

/* This board provides the board_on_reset interface */

#define BOARD_HAS_ON_RESET 1

#define PX4_GPIO_INIT_LIST { \
		GPIO_TONE_ALARM_IDLE,             \
	}

#define BOARD_ENABLE_CONSOLE_BUFFER

#define BOARD_NUM_IO_TIMERS 1

__BEGIN_DECLS

/****************************************************************************************************
 * Public Types
 ****************************************************************************************************/

/****************************************************************************************************
 * Public data
 ****************************************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************************************
 * Public Functions
 ****************************************************************************************************/

/****************************************************************************
 * Name: stm32_sdio_initialize
 *
 * Description:
 *   Initialize SDIO-based MMC/SD card support
 *
 ****************************************************************************/

int stm32_sdio_initialize(void);

/****************************************************************************************************
 * Name: stm32_spiinitialize
 *
 * Description:
 *   Called to configure SPI chip select GPIO pins for the PX4FMU board.
 *
 ****************************************************************************************************/

extern void stm32_spiinitialize(void);

extern void stm32_usbinitialize(void);

extern void board_peripheral_reset(int ms);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
