/*
	Copyright 2026 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#ifndef HW_SPESC_76Ab08b_LSM6DSV32X_H_
#define HW_SPESC_76Ab08b_LSM6DSV32X_H_

#define HW_NAME						"SPESC_76Ab08b_LSM6DSV32X"

/* MCU PCB layout id in https://github.com/spencer1979/VESC_SPEsc.git */
#define PCB_76Ab08b

/* No on-board nRF SWD / VESC-as-probe; ESP32-C3 is the RF bridge. */
#define HAS_BLACKMAGIC				0

/* 12 MHz HSE on this PCB revision (8 MHz planned later). */
//#define HW_USE_12MHZ_EXT_CLOCK
#define HW_USE_INTERNAL_RC

#define IMU_ROT_90

/* Buzzer on servo input PB6 (TIM4 CH1): drive high = on, low = off. */
#define EXT_BUZZER_GPIO			GPIOB
#define EXT_BUZZER_PIN			6
#define HW_BUZZER_BOOT_TEST_MS	1000

/* LSM6DSV32X on hardware SPI1 (AF5), exclusive use of SPID1. */
#define IMU_DEV						IMU_DEV_LSM6DSV32X
#define IMU_COM						IMU_COM_SPI_HW
#define IMU_SPI_DEV					SPID1
#define IMU_SPI_AF					GPIO_AF_SPI1
#define IMU_SPI_NSS_GPIO			GPIOA
#define IMU_SPI_NSS_PIN				15
#define IMU_SPI_SCK_GPIO			GPIOB
#define IMU_SPI_SCK_PIN				3
#define IMU_SPI_MOSI_GPIO			GPIOB
#define IMU_SPI_MOSI_PIN			5
#define IMU_SPI_MISO_GPIO			GPIOB
#define IMU_SPI_MISO_PIN			4
#define IMU_DRDY_GPIO				GPIOB
#define IMU_DRDY_PIN				12

/* Optional board I/O (not in hw_spesc_core.h) */
#define FAN_GPIO					GPIOD
#define FAN_PIN						2
#define HW_FAN_BOOT_TEST_MS			1000
#define EXTERNAL_DCDC_GPIO			GPIOC
#define EXTERNAL_DCDC_PIN			12
/* J15 control 1 — default off at init, no app feature yet */
#define J15_CONTROL1_GPIO			GPIOC
#define J15_CONTROL1_PIN			5

#include "hw_spesc_core.h"

#endif /* HW_SPESC_76Ab08b_LSM6DSV32X_H_ */