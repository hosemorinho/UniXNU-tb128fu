// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared QUPv3 SE1/SE2 I2C bus locks for TB128FU.
#include <IOKit/IOLocks.h>
#include <libkern/OSAtomic.h>
#include "GeniI2cBus.h"

namespace {
IOLock *volatile gLocks[3];  // index 1 = SE1 (0x4a84000), index 2 = SE2 (0x4a88000)
void (*volatile gSe2Quiesce)(void);
void (*volatile gSe2Resume)(void);

IOLock *lockFor(unsigned se) {
    if (se < 1u || se > 2u) return nullptr;
    IOLock *l = gLocks[se];
    if (l) return l;
    IOLock *fresh = IOLockAlloc();
    if (!fresh) return nullptr;
    if (!OSCompareAndSwapPtr(nullptr, fresh, reinterpret_cast<void *volatile *>(&gLocks[se]))) {
        IOLockFree(fresh);
        return gLocks[se];
    }
    return fresh;
}
}  // namespace

extern "C" void tb128fu_i2c_se2_register_quiesce(void (*quiesce_fn)(void), void (*resume_fn)(void)) {
    __atomic_store_n(&gSe2Quiesce, quiesce_fn, __ATOMIC_RELEASE);
    __atomic_store_n(&gSe2Resume, resume_fn, __ATOMIC_RELEASE);
}

extern "C" void tb128fu_i2c_bus_lock(unsigned se) {
    if (IOLock *l = lockFor(se)) IOLockLock(l);
    if (se == 2u) {
        if (void (*fn)(void) = __atomic_load_n(&gSe2Quiesce, __ATOMIC_ACQUIRE)) fn();
    }
}

extern "C" void tb128fu_i2c_bus_unlock(unsigned se) {
    if (se == 2u) {
        if (void (*fn)(void) = __atomic_load_n(&gSe2Resume, __ATOMIC_ACQUIRE)) fn();
    }
    if (IOLock *l = lockFor(se)) IOLockUnlock(l);
}
