/*
	Copyright 2026 Benjamin Vedder	benjamin@vedder.se

	SPEsc MCU PCB revision 1124817f (VESC_SPEsc @ 1124817f).
	STM32/APM32 pinout matches 76ab08b; schematic delta is ESP32-C3 GPS/UART naming only.
 */

#ifndef HW_SPESC_1124817F_LSM6DSV32X_H_
#define HW_SPESC_1124817F_LSM6DSV32X_H_

#define HW_NAME						"SPESC_1124817f_LSM6DSV32X"

#define HAS_BLACKMAGIC				0

#define HW_USE_INTERNAL_RC

#define IMU_ROT_90

#define V_REG						3.33
#define VIN_R1						82100.0
#define CURRENT_SENSE_REF_V			1.642f
#define MCCONF_FOC_OFFSETS_CURRENT_0 (4095.0f - (4095.0f * (CURRENT_SENSE_REF_V / V_REG)))
#define MCCONF_FOC_OFFSETS_CURRENT_1 MCCONF_FOC_OFFSETS_CURRENT_0
#define MCCONF_FOC_OFFSETS_CURRENT_2 MCCONF_FOC_OFFSETS_CURRENT_0

#define EXT_BUZZER_GPIO				GPIOB
#define EXT_BUZZER_PIN				6

#define FAN_GPIO					GPIOD
#define FAN_PIN						2

#define FAN_5V_GPIO					GPIOC
#define FAN_5V_PIN					5

#define EXTERNAL_DCDC_GPIO			GPIOC
#define EXTERNAL_DCDC_PIN			12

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

#include "hw_spesc_core.h"

#endif /* HW_SPESC_1124817F_LSM6DSV32X_H_ */