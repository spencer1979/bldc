/*
	Copyright 2026 Benjamin Vedder	benjamin@vedder.se

	SPEsc MK4 LSM6DS3 on GD32F405RKT6.

	Build: make fw_spesc_mk4_lsm6ds3_gd32
 */

#ifndef HW_SPESC_MK4_LSM6DS3_GD32_H_
#define HW_SPESC_MK4_LSM6DS3_GD32_H_

#if !defined(GD32F405_COMPAT) || !defined(GD32F405_FLASH_3M)
#error "Use: make fw_spesc_mk4_lsm6ds3_gd32 (GD32F405RKT6, 3 MB)"
#endif

#include "hw_spesc_mk4_lsm6ds3.h"

#undef HW_NAME
#define HW_NAME					"SPESC MK4 LSM6DS3 GD32"

#endif /* HW_SPESC_MK4_LSM6DS3_GD32_H_ */