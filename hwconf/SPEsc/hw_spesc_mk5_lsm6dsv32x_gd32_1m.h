/*
	SPEsc MK5 LSM6DSV32X on GD32F405RGT6 (1024 KB flash).

	Build: make fw_spesc_mk5_lsm6dsv32x_gd32_1m
 */

#ifndef HW_SPESC_MK5_LSM6DSV32X_GD32_1M_H_
#define HW_SPESC_MK5_LSM6DSV32X_GD32_1M_H_

#if !defined(GD32F405_COMPAT) || defined(GD32F405_FLASH_3M)
#error "Use: make fw_spesc_mk5_lsm6dsv32x_gd32_1m (GD32F405RGT6, 1 MB)"
#endif

#include "hw_spesc_mk5_lsm6dsv32x.h"

#undef HW_NAME
#define HW_NAME					"SPESC MK5 LSM6DSV32X GD32 1M"

#endif