/*
	SPEsc MK5 BMI160 on GD32F405RGT6 (1024 KB flash).
	Same pinout as the STM32F405RGT6 build. Image map matches the STM32
	firmware (code in the first 512 KB zero-wait area).

	Build: make fw_spesc_mk5_bmi160_gd32_1m
 */

#ifndef HW_SPESC_MK5_BMI160_GD32_1M_H_
#define HW_SPESC_MK5_BMI160_GD32_1M_H_

#if !defined(GD32F405_COMPAT) || defined(GD32F405_FLASH_3M)
#error "Use: make fw_spesc_mk5_bmi160_gd32_1m (GD32F405RGT6, 1 MB)"
#endif

#include "hw_spesc_mk5_bmi160.h"

#undef HW_NAME
#define HW_NAME					"SPESC MK5 BMI160 GD32 1M"

#endif