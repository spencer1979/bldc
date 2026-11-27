/*
	Copyright 2026 Benjamin Vedder	benjamin@vedder.se

	SPEsc MK5 LSM6DSV32X on GD32F405RKT6.

	Build: make fw_spesc_mk5_lsm6dsv32x_gd32
 */

#ifndef HW_SPESC_MK5_LSM6DSV32X_GD32_H_
#define HW_SPESC_MK5_LSM6DSV32X_GD32_H_

#if !defined(GD32F405_COMPAT) || !defined(GD32F405_FLASH_3M)
#error "Use: make fw_spesc_mk5_lsm6dsv32x_gd32 (GD32F405RKT6, 3 MB)"
#endif

#include "hw_spesc_mk5_lsm6dsv32x.h"

#undef HW_NAME
#define HW_NAME					"SPESC MK5 LSM6DSV32X GD32"

#endif /* HW_SPESC_MK5_LSM6DSV32X_GD32_H_ */