/*
	Copyright 2026 Benjamin Vedder	benjamin@vedder.se

	SPEsc MK4 BMI160 on GD32F405RKT6 (3 MB flash). Pinout same as STM32 build.

	Build: make fw_spesc_mk4_bmi160_gd32
 */

#ifndef HW_SPESC_MK4_BMI160_GD32_H_
#define HW_SPESC_MK4_BMI160_GD32_H_

#if !defined(GD32F405_COMPAT) || !defined(GD32F405_FLASH_3M)
#error "Use: make fw_spesc_mk4_bmi160_gd32 (GD32F405RKT6, 3 MB)"
#endif

#include "hw_spesc_mk4_bmi160.h"

#undef HW_NAME
#define HW_NAME					"SPESC MK4 BMI160 GD32"

#endif /* HW_SPESC_MK4_BMI160_GD32_H_ */