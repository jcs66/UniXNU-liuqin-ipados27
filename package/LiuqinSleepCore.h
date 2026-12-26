/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * liuqin (SM8475) platform-sleep board callbacks core logic.
 * Pure C (C99 + C++20 -Werror clean), shared between ButtonProbe.cpp and tests/liuqin_sleep_board_host.c.
 * Runs in single-core IRQ-masked context during prepare/should_wake/restore:
 * no allocations, no logging, no locks, no reserved-pin accesses (28..31, 36..39). */
#ifndef LIUQIN_SLEEP_CORE_H
#define LIUQIN_SLEEP_CORE_H

#include "ShengSleep.h"

typedef struct {
    ss_ctx_t  ss;                 /* static storage, saved[]/masked[] live here */
    int     (*power_check)(void); /* sheng_buttons_sleep_check; NULL => never wake on 513 */
    volatile uint32_t armed;      /* 1 between prepare and restore */
    volatile uint32_t prepares, restores, nested_prepare, stray_restore;
    volatile uint32_t wake_power, wake_wifi, reject_other_intid, reject_spmi_not_power;
    volatile uint32_t last_masked, last_restored, last_intid;
    uint32_t wifi_intid[2];       /* optional PCIe0 MSI INTIDs (172, 173) for WoWLAN wake */
} ls_state_t;

static inline void ls_init(ls_state_t *s, ss_mmio_t io, uint32_t flags, int (*power_check)(void))
{
    /* Hall wake is never armed in M2/M3 (only SPMI 513 power key is in wake_spis). */
    ss_init(&s->ss, ss_platform_liuqin(), io, flags & ~SS_F_HALL_WAKE);
    s->power_check = power_check;
    s->armed = 0u;
    s->prepares = 0u;
    s->restores = 0u;
    s->nested_prepare = 0u;
    s->stray_restore = 0u;
    s->wake_power = 0u;
    s->wake_wifi = 0u;
    s->reject_other_intid = 0u;
    s->reject_spmi_not_power = 0u;
    s->last_masked = 0u;
    s->last_restored = 0u;
    s->last_intid = 0u;
    s->wifi_intid[0] = 0u;
    s->wifi_intid[1] = 0u;
}

static inline void ls_enable_wifi_wake(ls_state_t *s, uint32_t intid0, uint32_t intid1)
{
    s->wifi_intid[0] = intid0;
    s->wifi_intid[1] = intid1;
}

static inline void ls_prepare(ls_state_t *s)
{
    s->prepares = s->prepares + 1u;
    if (s->armed) {
        s->nested_prepare = s->nested_prepare + 1u;
        return; /* idempotent: never overwrite saved[] */
    }
    s->last_masked = ss_sleep_mask(&s->ss);
    s->armed = 1u;
}

static inline int ls_should_wake(ls_state_t *s, uint32_t intid)
{
    s->last_intid = intid;
    if ((s->wifi_intid[0] != 0u && intid == s->wifi_intid[0]) ||
        (s->wifi_intid[1] != 0u && intid == s->wifi_intid[1])) {
        s->wake_wifi = s->wake_wifi + 1u;
        return 1;
    }
    if (intid != s->ss.plat->spmi_intid) {
        s->reject_other_intid = s->reject_other_intid + 1u;
        return 0;
    }
    if (s->power_check != NULL && s->power_check() != 0) {
        s->wake_power = s->wake_power + 1u;
        return 1;
    }
    s->reject_spmi_not_power = s->reject_spmi_not_power + 1u;
    return 0;
}

static inline void ls_restore(ls_state_t *s)
{
    s->restores = s->restores + 1u;
    if (!s->armed) {
        s->stray_restore = s->stray_restore + 1u;
        return; /* idempotent */
    }
    s->last_restored = ss_wake_restore(&s->ss);
    s->armed = 0u;
}

#endif /* LIUQIN_SLEEP_CORE_H */
