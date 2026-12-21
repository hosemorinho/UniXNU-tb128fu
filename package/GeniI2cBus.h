/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared QUPv3 SE1 (0x04a84000) and SE2 (0x04a88000) I2C bus arbitration for TB128FU.
 * Prevents races between NativeBattery (SE1@0x55), Tb128fuBacklight (SE2@0x36),
 * and the four AW88266FCR speaker amplifiers (SE1@0x34/0x35, SE2@0x34/0x35).
 */
#ifndef TB128FU_GENI_I2C_BUS_H
#define TB128FU_GENI_I2C_BUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void tb128fu_i2c_bus_lock(unsigned se);
void tb128fu_i2c_bus_unlock(unsigned se);

/* Optional hook registered by Tb128fuBacklight so external SE2 users wait until any
 * in-flight non-blocking backlight fade I2C byte completes before touching SE2 registers. */
void tb128fu_i2c_se2_register_quiesce(void (*quiesce_fn)(void), void (*resume_fn)(void));

#ifdef __cplusplus
}
#endif

#endif
