// SPDX-License-Identifier: BSD-2-Clause-Patent
// Power and volume buttons of the sheng board (boot argument buttons=1), sent as the Consumer Power, Volume Increment and Volume
// Decrement bits of the HID input device's report 2 (drivers/ShengHidInput).
// The devicetree facts: power is the PMK8550 PON (SPMI SID 0, peripheral 0x13, interrupt 7 "pwrkey"), volume down its RESIN (interrupt 6),
// volume up the PM8550 GPIO 6 (SID 1, peripheral 0x8d, active low with a pull-up, gpio-keys). All three are PMIC peripheral interrupts the
// SPMI arbiter (spmi@c400000, EE 0) gathers into its "periph_irq", PDC pin 1, which the PDC forwards as SPI 481 (qcom,pdc-ranges 0 -> 480).
// Register layout as the mainline spmi-pmic-arb (version 7) and qcom-pdc (version 3.2: the enable bit sits in IRQ_i_CFG) drivers use it:
// per APID in the "chnls" window +0x100 ACC_ENABLE, +0x104 IRQ_STATUS, +0x108 IRQ_CLEAR; the owner's accumulated status words at "intr" +
// 0x1000 * EE + 4 * word; in the peripheral 0x10 RT_STS, 0x11 SET_TYPE, 0x12 POLARITY_HIGH, 0x13 POLARITY_LOW, 0x14 LATCHED_CLR, 0x15 EN_SET.
// The interrupt handler acknowledges and wakes one thread; the thread reads the three levels and reports a change. Nothing polls.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#endif
extern "C" {
#include "BootResetCore.h"
#include "ShengSleep.h"
#include "LiuqinSleepCore.h"
}

struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
static_assert(sizeof(armcpu_sleep_board) == 56u, "armcpu_sleep_board ABI mismatch");

extern "C" int armcpu_sleep_register(const struct armcpu_sleep_board *board) __attribute__((weak_import));
extern "C" int sheng_buttons_sleep_check(void);

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" volatile int32_t native_backlight_stats[8] __attribute__((weak_import));
// [0] stage (1 mapped, 2 configured, 3 armed, -9 masked after an interrupt storm, other negatives: the step that failed), [1] interrupts, [2] reports, [3] pressed mask,
// [4] power APID, [5] GPIO APID, [6] interrupts of other APIDs cleared, [7] PDC version, [8] last error, [9] spurious interrupts
extern "C" {volatile int32_t native_buttons_stats[10];}
// 1 while the magnetic folio cover is closed over the screen (TLMM GPIO 10 active-low on liuqin).
extern "C" {volatile uint32_t native_keyboard_lid_closed;}
// Stage 4 Deep Sleep M1 read-only TLMM/Hall observer rows (boot-arg sleep-obs=1, zero hardware writes).
extern "C" {char native_sleep_obs_row[256]; char native_sleep_obs_pins[256];}
// Stage 4 Deep Sleep M2/M3 board registration & callback counters:
// [0] registered (1=ok, negative=rc), [1] prepares, [2] restores, [3] wake_power,
// [4] rej_other, [5] rej_spmi, [6] last_intid, [7] armed, [8] nested, [9] stray
extern "C" {volatile uint32_t native_sleep_board_stats[10];}

namespace {
constexpr uint64_t kCore = 0xc400000, kObsrvr = 0xc440000, kChnls = 0xc500000, kIntr = 0xc4c0000, kCnfg = 0xc42d000, kPdc = 0xb220000;
constexpr uint64_t kHallLidGpioBase = 0xf100000ULL + 10ULL * 0x1000ULL;   // liuqin TLMM GPIO 10 (Hall Lid, active low)
constexpr uint32_t kPonPpid = 0x013, kGpioPpid = 0x18d;
constexpr uint8_t kPowerBit = 1u << 7, kResinBit = 1u << 6, kGpioBit = 1u << 0;
constexpr uint32_t kAccEnable = 0x100, kIrqStatus = 0x104, kIrqClear = 0x108;
constexpr uint8_t kRtSts = 0x10, kSetType = 0x11, kPolHigh = 0x12, kPolLow = 0x13, kLatchedClr = 0x14, kEnSet = 0x15;
constexpr uint32_t kPdcPin = 1, kSpi = 481, kPdcVersion = 0x1000, kPdcCfg = 0x110, kPdcEnableBank = 0x10;
// Report 2 bits (NativeHidInput): 1 Power, 2 Volume Increment, 3 Volume Decrement.
constexpr uint32_t kReportPower = 1u << 1, kReportVolumeUp = 1u << 2, kReportVolumeDown = 1u << 3;

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gCore, gCnfg, gObs, gChn, gIntr, gPdc, gHallLid;
br_arbiter gArb;
int gPon = -1, gGpio = -1;
uint32_t gApids;
volatile uint32_t gEvents;
void (*volatile gSink)(void *, uint32_t);
// Set by sheng_buttons_sleep_check when the power key woke the system: the thread then reports neither that press nor its release.
int gSwallowPower;
// Set with it: the thread asks the power manager for user activity once, which makes the wake a full one (the press itself is not reported).
int gWakeUserActive;
void *volatile gSinkContext;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
volatile uint32_t *apidReg(int apid, uint32_t reg) {return gChn.va + (BR_CHNL_APID_STRIDE * (uint32_t)apid + reg) / 4;}
void fail(int step, int error) {native_buttons_stats[8] = error; native_buttons_stats[0] = -step;}

// The APID that serves ppid: prefer one with interrupts owned by this EE, falling back to any APID serving ppid
// so the read-only observer channel (br_read8) still works for real-time status polling on SM8475.
int findApid(uint32_t ppid, bool *ownedOut) {
    int owned = -1, any = -1;
    for (uint32_t i = 0; i < gApids; ++i) {
        uint32_t map = gCore.va[(BR_APID_MAP + 4 * i) / 4];
        if (!map || ((map >> 8) & 0xfff) != ppid) continue;
        any = (int)i;
        const bool irqOwner = (map >> 24) & 1;
        if (irqOwner && (gCnfg.va[(BR_CNFG_OWNER + 4 * i) / 4] & 7u) == gArb.ee) owned = (int)i;
    }
    if (ownedOut) *ownedOut = owned >= 0;
    return owned >= 0 ? owned : any;
}
// Both edges of the given interrupt bits, latched state cleared, then enabled in the peripheral. A command that ends with an error is
// retried with the whole sequence: the peripheral answers NACK while its power state settles (kbd2: the PON reads failed this way once
// at boot, kbd1 the same code succeeded). Returns 0, or (step << 2) | rc of the last failure, step 1..8 within the sequence.
int armPeripheral(int apid, uint8_t bits) {
    for (unsigned attempt = 0; ; ++attempt) {
        uint8_t type = 0, high = 0, low = 0;
        int rc = br_read8(gObs.va, &gArb, apid, kSetType, &type);
        unsigned step = 1;
        if (!rc) {step = 2; rc = br_read8(gObs.va, &gArb, apid, kPolHigh, &high);}
        if (!rc) {step = 3; rc = br_read8(gObs.va, &gArb, apid, kPolLow, &low);}
        if (!rc) {step = 4; rc = br_write8(gChn.va, apid, kSetType, type | bits);}
        if (!rc) {step = 5; rc = br_write8(gChn.va, apid, kPolHigh, high | bits);}
        if (!rc) {step = 6; rc = br_write8(gChn.va, apid, kPolLow, low | bits);}
        if (!rc) {step = 7; rc = br_write8(gChn.va, apid, kLatchedClr, bits);}
        if (!rc) {step = 8; rc = br_write8(gChn.va, apid, kEnSet, bits);}
        if (!rc) {*apidReg(apid, kAccEnable) = 1; return 0;}
        if (attempt == 3) return (int)((step << 2) | (unsigned)rc);
        IOSleep(25);
    }
}

// Primary interrupt context: acknowledge in the arbiter and the peripheral, then wake the thread. An APID that is not ours but raised
// the line only gets its arbiter status cleared (mainline cleanup_irq): reading another APID's registers can end in a synchronous
// external abort (int-227 panicked reading ACC_ENABLE of APIDs it did not own).
void buttonsIrq(void *) {
    bool ours = false;
    for (uint32_t word = 0; word * 32 < gApids; ++word) {
        uint32_t pending = gIntr.va[word];
        while (pending) {
            const int apid = (int)(word * 32 + __builtin_ctz(pending));
            pending &= pending - 1;
            if (apid != gPon && apid != gGpio) {
                *apidReg(apid, kIrqClear) = 0xff;
                native_buttons_stats[6] = native_buttons_stats[6] + 1;
                continue;
            }
            const uint32_t status = *apidReg(apid, kIrqStatus);
            *apidReg(apid, kIrqClear) = status;
            if (status) br_write8(gChn.va, apid, kLatchedClr, (uint8_t)status);
            ours = true;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    // A line that keeps firing without one of our peripherals behind it would hold this core in the handler: after 1000 such interrupts
    // in a row the PDC pin is masked, which drops the line, and stage -9 records it.
    static uint32_t idle;
    if (!ours) {
        native_buttons_stats[9] = native_buttons_stats[9] + 1;
        if (++idle >= 1000) {
            gPdc.va[(kPdcCfg + 4 * kPdcPin) / 4] = 4u;
            __asm__ volatile("dsb sy" ::: "memory");
            native_buttons_stats[0] = -9;
        }
        return;
    }
    idle = 0;
    native_buttons_stats[1] = native_buttons_stats[1] + 1;
    __atomic_fetch_add(&gEvents, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gEvents);
}

uint32_t pressed() {
    uint8_t pon = 0, gpio = 0xff;
    uint32_t mask = 0;
    if (gPon >= 0 && !br_read8(gObs.va, &gArb, gPon, kRtSts, &pon)) {
        if (pon & kPowerBit) mask |= kReportPower;
        if (pon & kResinBit) mask |= kReportVolumeDown;
    }
    if (gGpio >= 0 && !br_read8(gObs.va, &gArb, gGpio, kRtSts, &gpio) && !(gpio & kGpioBit)) mask |= kReportVolumeUp;
    return mask;
}

bool setup() {
    gArb.ee = 0;
    if (!mapWindow(gCore, kCore, 0x3000) || !mapWindow(gCnfg, kCnfg, 0x4000) || !mapWindow(gIntr, kIntr, 0x1000) || !mapWindow(gPdc, kPdc, 0x2000)) {
        fail(1, -12); return false;
    }
    gArb.core = gCore.va; gArb.cnfg = gCnfg.va;
    const uint32_t version = gCore.va[0];
    gApids = gCore.va[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    if (version < BR_VERSION_V7_MIN || version >= BR_VERSION_V8_MIN || !gApids || gApids > 1024) {
        fail(2, (int)version);
        IOLog("liuqin buttons: unsupported spmi ver=0x%x apids=%u\n", version, gApids);
        return false;
    }
    if (!mapWindow(gObs, kObsrvr, ((uint64_t)BR_OBS_APID_STRIDE * gApids + 0xfff) & ~0xfffull) ||
        !mapWindow(gChn, kChnls, (uint64_t)BR_CHNL_APID_STRIDE * gApids)) {fail(3, -12); return false;}
    native_buttons_stats[0] = 1;
    bool ponOwned = false, gpioOwned = false;
    gPon = findApid(kPonPpid, &ponOwned);
    gGpio = findApid(kGpioPpid, &gpioOwned);
    native_buttons_stats[4] = gPon; native_buttons_stats[5] = gGpio;
    if (gPon < 0 && gGpio < 0) {
        fail(4, -2);
        IOLog("liuqin buttons: no PON/GPIO APID found (ver=0x%x apids=%u)\n", version, gApids);
        return false;
    }
    int rc = 0;
    if (gPon >= 0 && ponOwned) rc = armPeripheral(gPon, kPowerBit | kResinBit);
    if (!rc && gGpio >= 0 && gpioOwned) rc = armPeripheral(gGpio, kGpioBit);
    if (rc) {
        // Keep running in observer polling mode instead of giving up when write/IRQ arming fails.
        native_buttons_stats[8] = rc;
        IOLog("liuqin buttons: armPeripheral rc=%d (pon=%d/%u gpio=%d/%u), using observer poll\n",
              rc, gPon, ponOwned ? 1u : 0u, gGpio, gpioOwned ? 1u : 0u);
        return true;
    }
    // PDC pin 1: level high, enabled.
    const uint32_t pdcVersion = gPdc.va[kPdcVersion / 4];
    native_buttons_stats[7] = (int32_t)pdcVersion;
    if (pdcVersion >= 0x30200) {
        gPdc.va[(kPdcCfg + 4 * kPdcPin) / 4] = (1u << 3) | 4u;
    } else {
        gPdc.va[(kPdcCfg + 4 * kPdcPin) / 4] = 4u;
        gPdc.va[(kPdcEnableBank + 4 * (kPdcPin / 32)) / 4] |= 1u << (kPdcPin % 32);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    native_buttons_stats[0] = 2;
    if (armcpu_spi_attach && (ponOwned || gpioOwned)) {
        for (unsigned tries = 0;; ++tries) {
            rc = armcpu_spi_attach(32 + kSpi, false, buttonsIrq, nullptr, nullptr, nullptr);
            if (rc != kIOReturnNotReady || tries == 240) break;
            IOSleep(250);
        }
        if (!rc) native_buttons_stats[0] = 3;
        else native_buttons_stats[8] = rc;
    }
    IOLog("liuqin buttons: ready st=%d ver=0x%x apids=%u pon=%d/%u gpio=%d/%u pdc=0x%x err=%d\n",
          native_buttons_stats[0], version, gApids, gPon, ponOwned ? 1u : 0u,
          gGpio, gpioOwned ? 1u : 0u, pdcVersion, native_buttons_stats[8]);
    return true;
}

void buttonsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "buttons");
    if (!setup()) return;
    // liuqin Hall lid sensor (TLMM GPIO 10, active low): input with internal pull-up.
    bool hallOk = mapWindow(gHallLid, kHallLidGpioBase, 0x1000);
    if (hallOk) {
        gHallLid.va[0] = (gHallLid.va[0] & ~(0x3fu | (1u << 9))) | 3u;   // func 0 (GPIO), input, pull-up
        __asm__ volatile("dsb sy" ::: "memory");
    }
    int lidState = hallOk ? ((gHallLid.va[1] & 1u) == 0 ? 1 : 0) : 0;
    int lidCand = lidState;
    unsigned lidStable = 0;
    __atomic_store_n(&native_keyboard_lid_closed, (uint32_t)lidState, __ATOMIC_RELEASE);
    uint64_t pollTicks = 0;
    nanoseconds_to_absolutetime(50000000ull, &pollTicks);   // 50 ms hybrid poll fallback (instant wake on IRQ)
    uint32_t seen = gEvents, last = 0;
    // Stage 4 Deep Sleep M2/M3 (+ optional Wi-Fi WoWLAN PCIe0 wake): register platform-sleep board callbacks once PON/SPMI is ready.
    static ls_state_t gSleepState;
    unsigned psleep = 0;
    if (PE_parse_boot_argn("platform-sleep", &psleep, sizeof psleep) && psleep == 1) {
        unsigned wifiWow = 0, wifiAspm = 0;
        PE_parse_boot_argn("wifi-wow", &wifiWow, sizeof wifiWow);
        PE_parse_boot_argn("wifi-aspm", &wifiAspm, sizeof wifiAspm);
        const bool enableWifiWake = (wifiWow != 0) || ((wifiAspm & 4u) != 0);
        static const uint32_t kWakeSpisPower[1] = { 513u };              // SPMI arbiter (PMIC PON power key)
        static const uint32_t kWakeSpisWifi[3]  = { 513u, 172u, 173u };  // + PCIe0 SPI 140/141 (QCA6490 MSI)
        auto nullRd = [](void *, uint32_t) -> uint32_t { return 0u; };
        auto nullWr = [](void *, uint32_t, uint32_t) -> void {};
        ss_mmio_t io = { nullptr, nullRd, nullWr };
        // M2/M3 keeps SS_F_OBSERVE: GIC already masks TLMM INTID 240, so zero TLMM writes are needed.
        ls_init(&gSleepState, io, SS_F_OBSERVE, sheng_buttons_sleep_check);
        if (enableWifiWake) ls_enable_wifi_wake(&gSleepState, 172u, 173u);
        static struct armcpu_sleep_board kBoard = {
            []() {
                ls_prepare(&gSleepState);
                native_sleep_board_stats[1] = gSleepState.prepares;
                native_sleep_board_stats[7] = gSleepState.armed;
                native_sleep_board_stats[8] = gSleepState.nested_prepare;
                __asm__ volatile("dsb sy" ::: "memory");
            },
            [](uint32_t intid) -> int {
                int w = ls_should_wake(&gSleepState, intid);
                native_sleep_board_stats[3] = gSleepState.wake_power;
                native_sleep_board_stats[4] = gSleepState.reject_other_intid;
                native_sleep_board_stats[5] = gSleepState.reject_spmi_not_power;
                native_sleep_board_stats[6] = gSleepState.last_intid;
                return w;
            },
            []() {
                ls_restore(&gSleepState);
                native_sleep_board_stats[2] = gSleepState.restores;
                native_sleep_board_stats[7] = gSleepState.armed;
                native_sleep_board_stats[9] = gSleepState.stray_restore;
                __asm__ volatile("dsb sy" ::: "memory");
            },
            kWakeSpisPower, 1u, nullptr, 0u
        };
        if (enableWifiWake) {
            kBoard.wake_spis = kWakeSpisWifi;
            kBoard.wake_spi_count = 3u;
        }
        if (&armcpu_sleep_register) {
            int rc = armcpu_sleep_register(&kBoard);
            native_sleep_board_stats[0] = (rc == 0) ? 1u : (uint32_t)(0x80000000u | (uint32_t)rc);
            if (enableWifiWake) {
                IOLog("liuqin-sleep: register wake_spis={513,172,173} wifi_wow=1 obs=1 rc=%d\n", rc);
            } else {
                IOLog("liuqin-sleep: register wake_spis={513} obs=1 rc=%d\n", rc);
            }
        } else {
            native_sleep_board_stats[0] = 0x800000ffu;
        }
    }
    uint32_t lastWifiWake = 0;
    for (;;) {
        const uint32_t curWifiWake = gSleepState.wake_wifi;
        if (curWifiWake != lastWifiWake) {
            lastWifiWake = curWifiWake;
            IOLog("liuqin-sleep: woke by wifi intid=%u total=%u\n", gSleepState.last_intid, curWifiWake);
        }
        uint32_t mask = pressed();
        if (hallOk) {
            const int sample = (gHallLid.va[1] & 1u) == 0 ? 1 : 0;
            if (sample != lidCand) {lidCand = sample; lidStable = 0;}
            else if (sample != lidState && ++lidStable >= 3) {   // 150 ms debounce (matches liuqin DTS)
                lidState = sample;
                __atomic_store_n(&native_keyboard_lid_closed, (uint32_t)lidState, __ATOMIC_RELEASE);
                const bool blReady = (&native_backlight_stats && native_backlight_stats[0] >= 4);
                const bool screenOn = blReady ? (native_backlight_stats[2] > 0) : true;
                if ((lidState == 1 && screenOn) || (lidState == 0 && !screenOn)) {
                    void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
                    if (sink) {
                        sink(gSinkContext, kReportPower);
                        IOSleep(80);
                        sink(gSinkContext, 0);
                        native_buttons_stats[2] = native_buttons_stats[2] + 2;
                    }
                }
            }
        }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (__atomic_exchange_n(&gWakeUserActive, 0, __ATOMIC_ACQ_REL)) {
            if (IOPMrootDomain *root = IOService::getPMRootDomain()) root->requestUserActive(root, "sheng power key");
        }
#endif
        int swallow = __atomic_load_n(&gSwallowPower, __ATOMIC_ACQUIRE);
        if (swallow) {
            if (!sheng_sleep_swallow(&swallow, (mask & kReportPower) != 0)) mask &= ~kReportPower;
            __atomic_store_n(&gSwallowPower, swallow, __ATOMIC_RELEASE);
        }
        if (mask != last) {
            last = mask;
            native_buttons_stats[3] = (int32_t)mask;
            void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
            if (sink) {sink(gSinkContext, mask); native_buttons_stats[2] = native_buttons_stats[2] + 1;}
        }
        if (native_buttons_stats[0] == 3) {
            assert_wait_deadline((event_t)&gEvents, THREAD_UNINT, mach_absolute_time() + pollTicks);
            if (gEvents != seen) clear_wait(current_thread(), THREAD_AWAKENED);
            else thread_block(THREAD_CONTINUE_NULL);
            seen = gEvents;
        } else {
            IOSleep(50);
        }
    }
}
}  // namespace

// Platform sleep (ShengSleep.cpp), on the boot core alone with interrupts masked: whether the power key was pressed, by its arbiter
// status (latched, so a short press already over counts) or its real-time status. That press stays latched for buttonsIrq after the
// wake, and the thread does not report it or its release. Every other status behind the line, the volume keys' included, is cleared
// as buttonsIrq does, so that the line drops while the system sleeps on.
extern "C" int sheng_buttons_sleep_check(void) {
    if (native_buttons_stats[0] != 3 || gPon < 0) return 0;
    int wake = 0;
    for (uint32_t word = 0; word * 32 < gApids; ++word) {
        uint32_t pending = gIntr.va[word];
        while (pending) {
            const int apid = (int)(word * 32 + __builtin_ctz(pending));
            pending &= pending - 1;
            if (apid != gPon && apid != gGpio) {
                *apidReg(apid, kIrqClear) = 0xff;
                native_buttons_stats[6] = native_buttons_stats[6] + 1;
                continue;
            }
            const uint32_t status = *apidReg(apid, kIrqStatus);
            uint8_t rt = 0;
            if (apid == gPon && (br_read8(gObs.va, &gArb, gPon, kRtSts, &rt), sheng_sleep_power_wakes(rt, status))) {wake = 1; continue;}
            *apidReg(apid, kIrqClear) = status;
            if (status) br_write8(gChn.va, apid, kLatchedClr, (uint8_t)status);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (wake) {
        __atomic_store_n(&gSwallowPower, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeUserActive, 1, __ATOMIC_RELEASE);
    }
    return wake;
}

extern "C" void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *context) {
    gSinkContext = context;
    __atomic_store_n(&gSink, sink, __ATOMIC_RELEASE);
}

// A synthetic press for unattended tests: the mask (report 2 bits) is held for `ms` milliseconds, then released. Returns false without a sink.
extern "C" bool sheng_buttons_press(uint32_t mask, uint32_t ms) {
    void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
    if (!sink) return false;
    sink(gSinkContext, mask);
    IOSleep(ms);
    sink(gSinkContext, 0);
    native_buttons_stats[2] = native_buttons_stats[2] + 2;
    return true;
}

struct SleepObsMmio {
    volatile uint32_t *va;
    uint32_t actual_writes;
};

uint32_t sleepObsRd(void *ctx, uint32_t off) {
    SleepObsMmio *m = reinterpret_cast<SleepObsMmio *>(ctx);
    return m->va[off / 4u];
}

void sleepObsWr(void *ctx, uint32_t, uint32_t) {
    // M1 hard safety guarantee: even if SS_F_OBSERVE were ever cleared, this callback never writes hardware.
    SleepObsMmio *m = reinterpret_cast<SleepObsMmio *>(ctx);
    m->actual_writes++;
}

void sleepObsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "sleep-obs");
    IOSleep(15000);  // wait for touch/bt/wifi/audio to finish arming TLMM IRQs
    const ss_platform_t *plat = ss_platform_liuqin();
    Window tlmm = {};
    if (!mapWindow(tlmm, plat->tlmm_base, plat->tlmm_size)) {
        snprintf(native_sleep_obs_row, sizeof native_sleep_obs_row, "obs=mapfail base=0x%llx", (unsigned long long)plat->tlmm_base);
        return;
    }
    SleepObsMmio mm = { tlmm.va, 0 };
    ss_mmio_t io = { &mm, sleepObsRd, sleepObsWr };
    ss_ctx_t ctx;
    ss_init(&ctx, plat, io, SS_F_OBSERVE);
    const unsigned masked = ss_sleep_mask(&ctx);
    const unsigned blockedAfterMask = ctx.writes_blocked;
    // Consistency check: second read of every usable pin must match first pass (read-only side-effect check).
    unsigned diff = 0;
    for (unsigned pin = 0; pin < plat->ngpio && pin < SS_MAX_GPIO; ++pin) {
        if (!ss_pin_usable(plat, pin)) continue;
        uint32_t v2 = 0;
        if (ss_rd(&ctx, pin, SS_REG_INTR_CFG, &v2) && ss_is_masked(&ctx, pin) && v2 != ctx.saved[pin]) diff++;
    }
    uint32_t h10_cfg = 0, h10_io = 0, h23_cfg = 0, h23_io = 0;
    ss_rd(&ctx, 10u, SS_REG_INTR_CFG, &h10_cfg);
    ss_rd(&ctx, 10u, SS_REG_IO, &h10_io);
    ss_rd(&ctx, 23u, SS_REG_INTR_CFG, &h23_cfg);
    ss_rd(&ctx, 23u, SS_REG_IO, &h23_io);
    (void)ss_wake_restore(&ctx);
    // Format list of AP-targeted enabled pins discovered during mask pass.
    size_t pos = 0;
    native_sleep_obs_pins[0] = '\0';
    for (unsigned pin = 0; pin < plat->ngpio && pin < SS_MAX_GPIO; ++pin) {
        if (!ss_pin_usable(plat, pin)) continue;
        uint32_t v = 0;
        if (!ss_rd(&ctx, pin, SS_REG_INTR_CFG, &v)) continue;
        const uint32_t tgt = (v & SS_INTR_TARGET_MASK) >> SS_INTR_TARGET_SHIFT;
        if (tgt == SS_INTR_TARGET_KPSS && (v & SS_INTR_ENABLE)) {
            int n = snprintf(native_sleep_obs_pins + pos, sizeof native_sleep_obs_pins - pos,
                             "%sp%u=0x%x", pos ? " " : "", pin, v);
            if (n > 0 && pos + (size_t)n < sizeof native_sleep_obs_pins) pos += (size_t)n;
        }
    }
    snprintf(native_sleep_obs_row, sizeof native_sleep_obs_row,
             "obs=ok base=0x%llx ngpio=%u mask=%u blk=%u/%u wr=%u diff=%u h10=0x%x/%u h23=0x%x/%u",
             (unsigned long long)plat->tlmm_base, (unsigned)plat->ngpio,
             masked, blockedAfterMask, ctx.writes_blocked, mm.actual_writes, diff,
             h10_cfg, h10_io & 1u, h23_cfg, h23_io & 1u);
    IOLog("liuqin sleep-obs: %s | pins: %s\n", native_sleep_obs_row, native_sleep_obs_pins);
    if (tlmm.map) tlmm.map->release();
}

extern "C" void sheng_buttons_probe(void) {
    unsigned obs = 0;
    if (PE_parse_boot_argn("sleep-obs", &obs, sizeof obs) && obs == 1 && !native_sleep_obs_row[0]) {
        thread_t obsThread = nullptr;
        if (kernel_thread_start(sleepObsThread, nullptr, &obsThread) == KERN_SUCCESS) thread_deallocate(obsThread);
    }
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("buttons", &enabled, sizeof enabled) || enabled != 1 || native_buttons_stats[0]) return;
    native_buttons_stats[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(buttonsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fail(7, -12);
}
