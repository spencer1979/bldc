/*
	SPEsc MK4 LSM6DS3 on GD32F405RGT6 (1024 KB flash).

	Build: make fw_spesc_mk4_lsm6ds3_gd32_1m
 */

#ifndef HW_SPESC_MK4_LSM6DS3_GD32_1M_H_
#define HW_SPESC_MK4_LSM6DS3_GD32_1M_H_

#if !defined(GD32F405_COMPAT) || defined(GD32F405_FLASH_3M)
#error "Use: make fw_spesc_mk4_lsm6ds3_gd32_1m (GD32F405RGT6, 1 MB)"
#endif

#include "hw_spesc_mk4_lsm6ds3.h"

#undef HW_NAME
#define HW_NAME					"SPESC MK4 LSM6DS3 GD32 1M"

#endif