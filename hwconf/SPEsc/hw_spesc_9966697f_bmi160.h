/*
	Copyright 2026 Benjamin Vedder	benjamin@vedder.se

	SPEsc PCB 9966697F (MK5 class), BMI160 on bit-bang I2C.
	MCU: APM32F407RGT6 (A2), same motor/ADC pinout as STM32F405 MK5 builds.
 */

#ifndef HW_SPESC_9966697F_BMI160_H_
#define HW_SPESC_9966697F_BMI160_H_

#define HW_NAME						"SPESC_9966697F_BMI160"

#define HAS_BLACKMAGIC				0

#ifndef HW_MCU_APM32F407
#define HW_MCU_APM32F407
#endif
#ifndef HW_MCU_APM32F407_A2
#define HW_MCU_APM32F407_A2
#endif

#define HW_USE_INTERNAL_RC

#define IMU_ROT_90

/* MK5-class sense / input scaling (TL431 ~1.642 V at I = 0). */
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

#define EXTERNAL_DCDC_GPIO			GPIOC
#define EXTERNAL_DCDC_PIN				12

/* BMI160 (PB2 / PA15) — picked up by imu_config.h via BMI160_*_GPIO. */
#define BMI160_SDA_GPIO				GPIOB
#define BMI160_SDA_PIN				2
#define BMI160_SCL_GPIO				GPIOA
#define BMI160_SCL_PIN				15

#include "hw_spesc_core.h"

#endif /* HW_SPESC_9966697F_BMI160_H_ */