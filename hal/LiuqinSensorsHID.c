// SPDX-License-Identifier: BSD-2-Clause-Patent
// LiuqinSensorsHID.dylib — injected into backboardd on Xiaomi Pad 6 Pro (liuqin, iPadOS 27).
// Reads live SLPI accelerometer & ambient light samples from kern.liuqin_slpi_sample and
// publishes virtual built-in HID services ({0x20, 0x8a} DeviceOrientation with 0xff15/2 clock
// child, {0xff00, 0x04} ALS, {0xff00, 0x03} Accelerometer) into backboardd's IOHIDEventSystem
// so CoreMotion & SpringBoard perform live screen auto-rotation.
#include <Block.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach/mach_time.h>
#include <mach-o/dyld.h>
#include <math.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include "../package/LiuqinSensorsAbi.h"
#include "LiuqinRotateAir.h"

typedef struct __IOHIDEvent *IOHIDEventRef;
typedef struct __IOHIDEventSystemClient *IOHIDEventSystemClientRef;
typedef struct __IOHIDServiceClient *IOHIDServiceClientRef;

struct virtual_service_callbacks {
    uint64_t version; /* 2 */
    void (*notification)(void *target, void *refcon, IOHIDServiceClientRef service, uint32_t type, CFDictionaryRef property);
    Boolean (*setProperty)(void *target, void *refcon, IOHIDServiceClientRef service, CFStringRef key, CFTypeRef value);
    CFTypeRef (*copyProperty)(void *target, void *refcon, IOHIDServiceClientRef service, CFStringRef key);
    IOHIDEventRef (*copyEvent)(void *target, void *refcon, IOHIDServiceClientRef service, uint32_t type, IOHIDEventRef matching, uint32_t options);
    int (*setOutputEvent)(void *target, void *refcon, IOHIDServiceClientRef service, IOHIDEventRef event);
    CFTypeRef (*copyMatchingEvent)(void *target, void *refcon, IOHIDServiceClientRef service, CFDictionaryRef matching);
};

static IOHIDEventSystemClientRef (*pIOHIDEventSystemClientCreateWithType)(CFAllocatorRef, int, CFDictionaryRef);
static void (*pIOHIDEventSystemClientScheduleWithDispatchQueue)(IOHIDEventSystemClientRef, dispatch_queue_t);
static IOHIDServiceClientRef (*pIOHIDVirtualServiceClientCreateWithCallbacks)(
    IOHIDEventSystemClientRef, CFDictionaryRef, const struct virtual_service_callbacks *, void *, void *);
static Boolean (*pIOHIDVirtualServiceClientRemove)(IOHIDServiceClientRef);
static Boolean (*pIOHIDVirtualServiceClientDispatchEvent)(IOHIDServiceClientRef, IOHIDEventRef);
static void (*pIOHIDEventAppendEvent)(IOHIDEventRef, IOHIDEventRef, uint32_t);
static void (*pIOHIDEventSetIntegerValue)(IOHIDEventRef, uint32_t, CFIndex);
static void (*pIOHIDEventSetFloatValue)(IOHIDEventRef, uint32_t, double);
static IOHIDEventRef (*pIOHIDEventCreateAccelerometerEvent)(CFAllocatorRef, uint64_t, double, double, double, uint32_t);
static IOHIDEventRef (*pIOHIDEventCreateAmbientLightSensorEvent)(CFAllocatorRef, uint64_t, uint32_t, uint32_t);
static IOHIDEventRef (*pIOHIDEventCreateDeviceOrientationEventWithUsage)(CFAllocatorRef, uint64_t, uint32_t, uint32_t);
static IOHIDEventRef (*pIOHIDEventCreateVendorDefinedEvent)(
    CFAllocatorRef, uint64_t, uint32_t, uint32_t, uint32_t, uint8_t *, CFIndex, uint32_t);
static IOHIDEventRef (*pIOHIDEventCreateDigitizerEvent)(
    CFAllocatorRef, uint64_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
    double, double, double, double, double, uint32_t, uint32_t, uint32_t);
static IOHIDEventRef (*pIOHIDEventCreateDigitizerStylusEventWithPolarOrientation)(
    CFAllocatorRef, uint64_t, uint32_t, uint32_t, uint32_t, uint32_t,
    double, double, double, double, double, double, double, double,
    uint32_t, uint32_t, uint32_t);
static IOHIDEventRef (*pIOHIDEventCreateGenericGestureEvent)(CFAllocatorRef, uint64_t, uint32_t, uint32_t);
static void (*pIOHIDEventSetPhase)(IOHIDEventRef, uint16_t);

#define HID_CLIENT_SIMPLE            4
#define HID_CLIENT_RATE_CONTROLLED   3
#define HID_PAGE_DIGITIZER           0x0d
#define HID_USAGE_STYLUS             0x20
#define HID_PAGE_SENSOR              0x20
#define HID_USAGE_DEVICE_ORIENTATION 0x8a
#define HID_PAGE_APPLE_VENDOR        0xff00
#define HID_USAGE_ACCELEROMETER      0x03
#define HID_USAGE_AMBIENT_LIGHT      0x04
#define FIELD_IS_BUILT_IN            0x4
#define FIELD_DIGITIZER_Z            0xb0002
#define FIELD_DIGITIZER_TOUCH        0xb0009
#define FIELD_DIGITIZER_PRESSURE     0xb000a
#define FIELD_DIGITIZER_MAJOR_RADIUS 0xb0014
#define FIELD_DIGITIZER_MINOR_RADIUS 0xb0015
#define FIELD_DIGITIZER_DISPLAY_INTEGRATED 0xb0019
#define DIGITIZER_STYLUS             0
#define DIGITIZER_HAND               3
#define DIGITIZER_RANGE              0x1u
#define DIGITIZER_TOUCH              0x2u
#define DIGITIZER_POSITION           0x4u
#define DIGITIZER_IDENTITY           0x20u
#define DIGITIZER_ATTRIBUTE          0x40u
#define DIGITIZER_TRANSDUCER_RANGE_OPT 0x10000u
#define DIGITIZER_TRANSDUCER_TOUCH_OPT 0x20000u
#define DIGITIZER_TRANSDUCER_DISPLAY_INTEGRATED_OPT 0x80000u
#define LIUQIN_STYLUS_PATH_INDEX     11
#define LIUQIN_STYLUS_MAX_FORCE      500.0f
#define LIUQIN_STYLUS_MAX_HOVER_Z    12.0
#define FIELD_GENERIC_GESTURE_TAP_COUNT 0x270001
#define GENERIC_GESTURE_TYPE_TAP        0u
#define GENERIC_GESTURE_TYPE_SQUEEZE    5u
#define HID_EVENT_PHASE_BEGAN           1u
#define HID_EVENT_PHASE_ENDED           4u

struct virt_service {
    const char *label;
    pthread_mutex_t lock;
    CFMutableDictionaryRef properties;
    bool opened;
    bool is_orient;
    bool is_stylus;
    int log_budget;
    int copy_log_budget;
};

static struct liuqin_slpi_hid_diag g_diag;
static int g_current_orient = 0;
static uint64_t g_last_stamp = 0;
static bool g_reemit_orient = false;

/*
 * In-process CoreMotion CMDeviceOrientationManager bridge for backboardd.
 * On liuqin with lite=1, com.apple.locationd is disabled (to avoid XPC deadlocks
 * and background overhead), so backboardd's CMDeviceOrientationManager never
 * receives orientation updates over XPC from locationd. Hooking
 * CMDeviceOrientationManager directly inside backboardd feeds our live SLPI
 * orientation straight to BKOrientationManager while keeping the virtual HID
 * services active for all HID clients.
 */
extern void *objc_autoreleasePoolPush(void);
extern void objc_autoreleasePoolPop(void *pool);

typedef void (^cm_orient_handler_t)(id orient, id error);

static pthread_mutex_t g_cm_lock = PTHREAD_MUTEX_INITIALIZER;
static id g_cm_queue = NULL;
static void *g_cm_handler = NULL;
static bool g_cm_active = false;
static Class g_cls_cm_orient = NULL;
static SEL g_sel_alloc = NULL;
static SEL g_sel_retain = NULL;
static SEL g_sel_release = NULL;
static SEL g_sel_autorelease = NULL;
static SEL g_sel_add_op_block = NULL;
static SEL g_sel_cm_init = NULL;

static double
uptime_seconds(void)
{
    static mach_timebase_info_data_t tb;
    if (tb.denom == 0) {
        mach_timebase_info(&tb);
    }
    uint64_t t = mach_absolute_time();
    return ((double)t * (double)tb.numer / (double)tb.denom) * 1e-9;
}

static id
make_cm_orientation_obj(int orient)
{
    if (!g_cls_cm_orient || !g_sel_cm_init) {
        return NULL;
    }
    id obj = ((id (*)(id, SEL))objc_msgSend)((id)g_cls_cm_orient, g_sel_alloc);
    if (!obj) {
        return NULL;
    }
    return ((id (*)(id, SEL, int, double))objc_msgSend)(obj, g_sel_cm_init, orient, uptime_seconds());
}

static void
deliver_cm_orientation(int orient)
{
    if (orient < 1 || orient > 6) {
        return;
    }
    id local_queue = NULL;
    void *local_handler = NULL;

    pthread_mutex_lock(&g_cm_lock);
    if (g_cm_active && g_cm_handler) {
        local_handler = _Block_copy(g_cm_handler);
        if (g_cm_queue) {
            local_queue = ((id (*)(id, SEL))objc_msgSend)(g_cm_queue, g_sel_retain);
        }
    }
    pthread_mutex_unlock(&g_cm_lock);

    if (!local_handler) {
        if (local_queue) {
            ((void (*)(id, SEL))objc_msgSend)(local_queue, g_sel_release);
        }
        return;
    }

    id obj = make_cm_orientation_obj(orient);
    if (!obj) {
        _Block_release(local_handler);
        if (local_queue) {
            ((void (*)(id, SEL))objc_msgSend)(local_queue, g_sel_release);
        }
        return;
    }

    cm_orient_handler_t h = (cm_orient_handler_t)local_handler;
    void (^work)(void) = ^{
        void *pool = objc_autoreleasePoolPush();
        h(obj, NULL);
        ((void (*)(id, SEL))objc_msgSend)(obj, g_sel_release);
        _Block_release(h);
        objc_autoreleasePoolPop(pool);
    };

    if (local_queue) {
        ((void (*)(id, SEL, void (^)(void)))objc_msgSend)(local_queue, g_sel_add_op_block, work);
        ((void (*)(id, SEL))objc_msgSend)(local_queue, g_sel_release);
    } else {
        dispatch_async(dispatch_get_main_queue(), work);
    }
}

static BOOL
cm_is_available(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return YES;
}

static BOOL
cm_is_active(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    pthread_mutex_lock(&g_cm_lock);
    BOOL active = g_cm_active ? YES : NO;
    pthread_mutex_unlock(&g_cm_lock);
    return active;
}

static void
cm_start_updates(id self, SEL _cmd, id queue, id handler)
{
    (void)self;
    (void)_cmd;
    pthread_mutex_lock(&g_cm_lock);
    if (g_cm_handler) {
        _Block_release(g_cm_handler);
        g_cm_handler = NULL;
    }
    if (g_cm_queue) {
        ((void (*)(id, SEL))objc_msgSend)(g_cm_queue, g_sel_release);
        g_cm_queue = NULL;
    }
    if (handler) {
        g_cm_handler = _Block_copy((const void *)handler);
    }
    if (queue) {
        g_cm_queue = ((id (*)(id, SEL))objc_msgSend)(queue, g_sel_retain);
    }
    g_cm_active = (g_cm_handler != NULL);
    pthread_mutex_unlock(&g_cm_lock);

    int cur = __atomic_load_n(&g_current_orient, __ATOMIC_ACQUIRE);
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: CM startUpdates queue=%p handler=%p cur=%d",
        queue, handler, cur);
    if (cur >= 1 && cur <= 6) {
        deliver_cm_orientation(cur);
    }
}

static void
cm_stop_updates(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    pthread_mutex_lock(&g_cm_lock);
    g_cm_active = false;
    if (g_cm_handler) {
        _Block_release(g_cm_handler);
        g_cm_handler = NULL;
    }
    if (g_cm_queue) {
        ((void (*)(id, SEL))objc_msgSend)(g_cm_queue, g_sel_release);
        g_cm_queue = NULL;
    }
    pthread_mutex_unlock(&g_cm_lock);
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: CM stopUpdates");
}

static id
cm_device_orientation_blocking(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    int cur = __atomic_load_n(&g_current_orient, __ATOMIC_ACQUIRE);
    for (int i = 0; i < 20 && (cur < 1 || cur > 6); ++i) {
        usleep(20000);
        cur = __atomic_load_n(&g_current_orient, __ATOMIC_ACQUIRE);
    }
    if (cur < 1 || cur > 6) {
        cur = 1;
    }
    id obj = make_cm_orientation_obj(cur);
    if (obj) {
        obj = ((id (*)(id, SEL))objc_msgSend)(obj, g_sel_autorelease);
    }
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: CM deviceOrientationBlocking -> %d obj=%p", cur, obj);
    return obj;
}

static void
install_coremotion_hooks(void)
{
    (void)dlopen("/System/Library/Frameworks/CoreMotion.framework/CoreMotion", RTLD_LAZY);
    Class mgr = objc_getClass("CMDeviceOrientationManager");
    g_cls_cm_orient = objc_getClass("CMDeviceOrientation");
    if (!mgr || !g_cls_cm_orient) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: CM classes missing mgr=%p orient=%p", mgr, g_cls_cm_orient);
        return;
    }

    g_sel_alloc = sel_registerName("alloc");
    g_sel_retain = sel_registerName("retain");
    g_sel_release = sel_registerName("release");
    g_sel_autorelease = sel_registerName("autorelease");
    g_sel_add_op_block = sel_registerName("addOperationWithBlock:");

    SEL init_candidates[] = {
        sel_registerName("initWithOrientation:andTimestamp:"),
        sel_registerName("initWithOrientation:timestamp:"),
    };
    for (unsigned i = 0; i < 2; ++i) {
        if (class_getInstanceMethod(g_cls_cm_orient, init_candidates[i])) {
            g_sel_cm_init = init_candidates[i];
            break;
        }
    }

    unsigned hooked = 0;
    Method m = NULL;
    if ((m = class_getClassMethod(mgr, sel_registerName("isAvailable")))) {
        method_setImplementation(m, (IMP)cm_is_available);
        hooked |= 1u << 0;
    }
    if ((m = class_getInstanceMethod(mgr, sel_registerName("isDeviceOrientationAvailable")))) {
        method_setImplementation(m, (IMP)cm_is_available);
        hooked |= 1u << 1;
    }
    if ((m = class_getInstanceMethod(mgr, sel_registerName("isDeviceOrientationActive")))) {
        method_setImplementation(m, (IMP)cm_is_active);
        hooked |= 1u << 2;
    }
    if ((m = class_getInstanceMethod(mgr, sel_registerName("startDeviceOrientationUpdatesPrivateToQueue:withHandler:")))) {
        method_setImplementation(m, (IMP)cm_start_updates);
        hooked |= 1u << 3;
    } else if ((m = class_getInstanceMethod(mgr, sel_registerName("startDeviceOrientationUpdatesToQueue:withHandler:")))) {
        method_setImplementation(m, (IMP)cm_start_updates);
        hooked |= 1u << 4;
    }
    if ((m = class_getInstanceMethod(mgr, sel_registerName("stopDeviceOrientationUpdatesPrivate")))) {
        method_setImplementation(m, (IMP)cm_stop_updates);
        hooked |= 1u << 5;
    } else if ((m = class_getInstanceMethod(mgr, sel_registerName("stopDeviceOrientationUpdates")))) {
        method_setImplementation(m, (IMP)cm_stop_updates);
        hooked |= 1u << 6;
    }
    if ((m = class_getInstanceMethod(mgr, sel_registerName("deviceOrientationBlocking")))) {
        method_setImplementation(m, (IMP)cm_device_orientation_blocking);
        hooked |= 1u << 7;
    }

    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: CM hooks installed mask=0x%x init=%s",
        hooked, g_sel_cm_init ? sel_getName(g_sel_cm_init) : "NONE");
}

/*
 * GPU shadow-rotation bridge for rotated IOSurface render targets (90/180/270 deg).
 *
 * UniXNU's AdrenoMetal bridge explicitly rejects MTLTextureDescriptor.rotation != 0
 * ("texture rotation needs the consumer's coordinate transform"). When CoreAnimation
 * rotates the iPadOS display to landscape (rot = 1 or 3), it creates a [2880 x 1800]
 * render-target texture with rotation != 0 over the portrait [1800 x 2880] IOMFB
 * IOSurface. Here we transparently:
 *   1. Back the rotated texture with a linear unrotated [2880 x 1800] MTLBuffer
 *      (`shadowBuf` + `shadowTex`) and wrap the real [1800 x 2880] IOSurface as
 *      a zero-copy `dstBuf`.
 *   2. Track any NBCommandBuffer that renders into `shadowTex`.
 *   3. Right before `[commandBuffer commit]`, dispatch our precompiled AIR compute
 *      kernel (`rotate_bgra_90`/`180`/`270`) on the same command buffer to rotate
 *      `shadowBuf` -> `dstBuf` directly on the Adreno GPU before IOMFB scanout.
 */
typedef struct {
    unsigned long width;
    unsigned long height;
    unsigned long depth;
} liuqin_mtl_size_t;

typedef struct {
    id tex;          /* unretained key (removed in NBTexture dealloc) */
    id device;       /* unretained singleton MTLDevice */
    id shadow_buf;   /* retained NBBuffer */
    id dst_buf;      /* retained NBBuffer wrapping IOSurface */
    id dst_tex;      /* retained NBTexture (1800x2880 rot=0) on dst_buf for backdrop sampling */
    void *surface;   /* CFRetained IOSurfaceRef */
    uint32_t rot;    /* 1, 2, or 3 */
    uint32_t dw;
    uint32_t dh;
    uint32_t src_stride_px;
    uint32_t dst_stride_px;
} rot_tex_slot_t;

typedef struct {
    id encoder;      /* unretained NBRenderEncoder key (removed in endEncoding/dealloc) */
    id cmd_buf;      /* unretained NBCommandBuffer */
    id tex;          /* unretained key into g_rot_slots */
} rot_enc_slot_t;

#define MAX_ROT_TEX_SLOTS 32
#define MAX_ROT_ENC_SLOTS 64

static pthread_mutex_t g_rot_lock = PTHREAD_MUTEX_INITIALIZER;
static rot_tex_slot_t g_rot_slots[MAX_ROT_TEX_SLOTS];
static rot_enc_slot_t g_enc_slots[MAX_ROT_ENC_SLOTS];
static id g_rot_pipe[4] = {NULL, NULL, NULL, NULL};
static bool g_rot_pipe_attempted = false;
static uint32_t g_nb_hooked_mask = 0;
static int g_rot_create_log_budget = 12;
static int g_rot_dispatch_log_budget = 8;
static int g_rot_swap_log_budget = 12;

static size_t (*pIOSurfaceGetWidth)(void *) = NULL;
static size_t (*pIOSurfaceGetHeight)(void *) = NULL;
static size_t (*pIOSurfaceGetBytesPerRow)(void *) = NULL;
static size_t (*pIOSurfaceGetAllocSize)(void *) = NULL;
static size_t (*pIOSurfaceGetPlaneCount)(void *) = NULL;
static void *(*pIOSurfaceGetBaseAddress)(void *) = NULL;
static id (*pNativeBridgeMetalLibraryWithAir)(const void *, size_t) = NULL;

static id (*g_orig_new_tex_iosurface)(id, SEL, id, void *, unsigned long) = NULL;
static id (*g_orig_cb_render_encoder)(id, SEL, id) = NULL;
static void (*g_orig_cb_dealloc)(id, SEL) = NULL;
static void (*g_orig_re_end_encoding)(id, SEL) = NULL;
static void (*g_orig_enc_texture)(id, SEL, id, unsigned long, uint32_t) = NULL;
static unsigned long (*g_orig_tex_rotation)(id, SEL) = NULL;
static void *(*g_orig_tex_iosurface)(id, SEL) = NULL;
static void (*g_orig_tex_dealloc)(id, SEL) = NULL;

static void
resolve_iosurface_syms(void)
{
    if (pIOSurfaceGetWidth) return;
    pIOSurfaceGetWidth = (size_t (*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetWidth");
    pIOSurfaceGetHeight = (size_t (*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetHeight");
    pIOSurfaceGetBytesPerRow = (size_t (*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetBytesPerRow");
    pIOSurfaceGetAllocSize = (size_t (*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetAllocSize");
    pIOSurfaceGetPlaneCount = (size_t (*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetPlaneCount");
    pIOSurfaceGetBaseAddress = (void *(*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetBaseAddress");
    pNativeBridgeMetalLibraryWithAir =
        (id (*)(const void *, size_t))dlsym(RTLD_DEFAULT, "native_bridge_metal_library_with_air");
}

static void
ensure_rotate_pipelines(id device)
{
    pthread_mutex_lock(&g_rot_lock);
    if (g_rot_pipe_attempted) {
        pthread_mutex_unlock(&g_rot_lock);
        return;
    }
    g_rot_pipe_attempted = true;
    pthread_mutex_unlock(&g_rot_lock);

    resolve_iosurface_syms();
    if (!pNativeBridgeMetalLibraryWithAir || !device) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: missing native_bridge_metal_library_with_air=%p dev=%p",
            pNativeBridgeMetalLibraryWithAir, device);
        return;
    }
    id lib = pNativeBridgeMetalLibraryWithAir(g_liuqin_rotate_air, sizeof(g_liuqin_rotate_air));
    if (!lib) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: failed to load rotate AIR library");
        return;
    }

    SEL sel_fn = sel_registerName("newFunctionWithName:");
    SEL sel_cps = sel_registerName("newComputePipelineStateWithFunction:error:");
    SEL sel_rel = sel_registerName("release");
    /* Apple MTLTextureDescriptor.rotation is clockwise (1=90 CW, 2=180, 3=270 CW):
     *   rot=1 (90 CW):  landscape (0,0) -> portrait top-right (dw-1, 0)  => rotate_bgra_270
     *   rot=3 (270 CW): landscape (0,0) -> portrait bottom-left (0, dh-1) => rotate_bgra_90 */
    CFStringRef names[4] = {NULL, CFSTR("rotate_bgra_270"), CFSTR("rotate_bgra_180"), CFSTR("rotate_bgra_90")};
    id pipes[4] = {NULL, NULL, NULL, NULL};
    for (int r = 1; r <= 3; ++r) {
        id fn = ((id (*)(id, SEL, CFStringRef))objc_msgSend)(lib, sel_fn, names[r]);
        if (!fn) continue;
        id err = NULL;
        pipes[r] = ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_cps, fn, &err);
        if (!pipes[r]) {
            os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: rotate pipeline r=%d failed err=%p", r, err);
        }
        ((void (*)(id, SEL))objc_msgSend)(fn, sel_rel);
    }
    /* NOTE: native_bridge_metal_library_with_air is compiled under ARC and returns
     * an autoreleased (+0) NBLibrary*. Do NOT release lib here (would double-free). */

    pthread_mutex_lock(&g_rot_lock);
    for (int r = 1; r <= 3; ++r) {
        g_rot_pipe[r] = pipes[r];
    }
    pthread_mutex_unlock(&g_rot_lock);

    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: rotate pipelines ready p90=%p p180=%p p270=%p",
        pipes[1], pipes[2], pipes[3]);
}

static id
hook_new_tex_iosurface(id self, SEL _cmd, id desc, void *surface, unsigned long plane)
{
    SEL sel_rot = sel_registerName("rotation");
    unsigned long rot = 0;
    if (desc && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(desc, sel_registerName("respondsToSelector:"), sel_rot)) {
        rot = ((unsigned long (*)(id, SEL))objc_msgSend)(desc, sel_rot);
    }
    if (rot < 1 || rot > 3 || !surface || plane != 0) {
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    resolve_iosurface_syms();
    if (!pIOSurfaceGetWidth || !pIOSurfaceGetHeight || !pIOSurfaceGetBytesPerRow ||
        !pIOSurfaceGetAllocSize || !pIOSurfaceGetBaseAddress || !pIOSurfaceGetPlaneCount) {
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }
    if (pIOSurfaceGetPlaneCount(surface) > 1) {
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    unsigned long pf = ((unsigned long (*)(id, SEL))objc_msgSend)(desc, sel_registerName("pixelFormat"));
    if (pf != 80 && pf != 81 && pf != 70 && pf != 71) {
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    unsigned long sw = ((unsigned long (*)(id, SEL))objc_msgSend)(desc, sel_registerName("width"));
    unsigned long sh = ((unsigned long (*)(id, SEL))objc_msgSend)(desc, sel_registerName("height"));
    size_t dw = pIOSurfaceGetWidth(surface);
    size_t dh = pIOSurfaceGetHeight(surface);
    size_t dst_row = pIOSurfaceGetBytesPerRow(surface);
    size_t dst_alloc = pIOSurfaceGetAllocSize(surface);
    void *dst_base = pIOSurfaceGetBaseAddress(surface);

    bool geom_ok = (rot == 2) ? (sw == dw && sh == dh) : (sw == dh && sh == dw);
    if (!geom_ok || !dst_base || dst_row < dw * 4 || (dst_row & 3) != 0 || dst_alloc < dst_row * dh) {
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    size_t page = (size_t)getpagesize();
    size_t dst_aligned = (dst_alloc + page - 1) & ~(page - 1);
    size_t src_row = (sw * 4 + 63) & ~(size_t)63;
    size_t src_bytes = src_row * sh;

    id shadow_buf = ((id (*)(id, SEL, unsigned long, unsigned long))objc_msgSend)(
        self, sel_registerName("newBufferWithLength:options:"), (unsigned long)src_bytes, 0UL);
    void *pinned_surface = (void *)CFRetain(surface);
    void (^surf_dealloc)(void *, unsigned long) = ^(void *ptr, unsigned long len) {
        (void)ptr;
        (void)len;
        CFRelease(pinned_surface);
    };
    id dst_buf = ((id (*)(id, SEL, void *, unsigned long, unsigned long, void (^)(void *, unsigned long)))objc_msgSend)(
        self, sel_registerName("newBufferWithBytesNoCopy:length:options:deallocator:"),
        dst_base, (unsigned long)dst_aligned, 0UL, surf_dealloc);
    if (!dst_buf) {
        CFRelease(pinned_surface);
    }
    id d_copy = ((id (*)(id, SEL))objc_msgSend)(desc, sel_registerName("copy"));
    if (!shadow_buf || !dst_buf || !d_copy) {
        SEL sel_rel = sel_registerName("release");
        if (shadow_buf) ((void (*)(id, SEL))objc_msgSend)(shadow_buf, sel_rel);
        if (dst_buf) ((void (*)(id, SEL))objc_msgSend)(dst_buf, sel_rel);
        if (d_copy) ((void (*)(id, SEL))objc_msgSend)(d_copy, sel_rel);
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    ((void (*)(id, SEL, unsigned long))objc_msgSend)(d_copy, sel_registerName("setRotation:"), 0UL);
    ((void (*)(id, SEL, unsigned long))objc_msgSend)(d_copy, sel_registerName("setStorageMode:"), 0UL);
    unsigned long usage = ((unsigned long (*)(id, SEL))objc_msgSend)(d_copy, sel_registerName("usage"));
    ((void (*)(id, SEL, unsigned long))objc_msgSend)(d_copy, sel_registerName("setUsage:"), usage | 0x5UL);

    id shadow_tex = ((id (*)(id, SEL, id, unsigned long, unsigned long))objc_msgSend)(
        shadow_buf, sel_registerName("newTextureWithDescriptor:offset:bytesPerRow:"),
        d_copy, 0UL, (unsigned long)src_row);
    ((void (*)(id, SEL, unsigned long))objc_msgSend)(d_copy, sel_registerName("setWidth:"), (unsigned long)dw);
    ((void (*)(id, SEL, unsigned long))objc_msgSend)(d_copy, sel_registerName("setHeight:"), (unsigned long)dh);
    id dst_tex = ((id (*)(id, SEL, id, unsigned long, unsigned long))objc_msgSend)(
        dst_buf, sel_registerName("newTextureWithDescriptor:offset:bytesPerRow:"),
        d_copy, 0UL, (unsigned long)dst_row);
    ((void (*)(id, SEL))objc_msgSend)(d_copy, sel_registerName("release"));

    if (!shadow_tex) {
        SEL sel_rel = sel_registerName("release");
        if (dst_tex) ((void (*)(id, SEL))objc_msgSend)(dst_tex, sel_rel);
        ((void (*)(id, SEL))objc_msgSend)(shadow_buf, sel_rel);
        ((void (*)(id, SEL))objc_msgSend)(dst_buf, sel_rel);
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    bool stored = false;
    pthread_mutex_lock(&g_rot_lock);
    for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
        if (g_rot_slots[i].tex == NULL) {
            g_rot_slots[i].tex = shadow_tex;
            g_rot_slots[i].device = self;
            g_rot_slots[i].shadow_buf = shadow_buf;
            g_rot_slots[i].dst_buf = dst_buf;
            g_rot_slots[i].dst_tex = dst_tex;
            g_rot_slots[i].surface = (void *)CFRetain(surface);
            g_rot_slots[i].rot = (uint32_t)rot;
            g_rot_slots[i].dw = (uint32_t)dw;
            g_rot_slots[i].dh = (uint32_t)dh;
            g_rot_slots[i].src_stride_px = (uint32_t)(src_row / 4);
            g_rot_slots[i].dst_stride_px = (uint32_t)(dst_row / 4);
            stored = true;
            break;
        }
    }
    pthread_mutex_unlock(&g_rot_lock);

    if (!stored) {
        SEL sel_rel = sel_registerName("release");
        ((void (*)(id, SEL))objc_msgSend)(shadow_tex, sel_rel);
        if (dst_tex) ((void (*)(id, SEL))objc_msgSend)(dst_tex, sel_rel);
        ((void (*)(id, SEL))objc_msgSend)(shadow_buf, sel_rel);
        ((void (*)(id, SEL))objc_msgSend)(dst_buf, sel_rel);
        return g_orig_new_tex_iosurface(self, _cmd, desc, surface, plane);
    }

    if (__atomic_fetch_sub(&g_rot_create_log_budget, 1, __ATOMIC_RELAXED) > 0) {
        os_log_error(OS_LOG_DEFAULT,
            "LiuqinSensorsHID: shadow rotated tex=%p dst_tex=%p rot=%lu %lux%lu -> surf %zux%zu",
            shadow_tex, dst_tex, rot, sw, sh, dw, dh);
    }
    return shadow_tex;
}

static id
hook_cb_render_encoder(id self, SEL _cmd, id rp_desc)
{
    id match_tex = NULL;
    if (rp_desc) {
        id ca = ((id (*)(id, SEL))objc_msgSend)(rp_desc, sel_registerName("colorAttachments"));
        id att0 = ca ? ((id (*)(id, SEL, unsigned long))objc_msgSend)(ca, sel_registerName("objectAtIndexedSubscript:"), 0UL) : NULL;
        id tex = att0 ? ((id (*)(id, SEL))objc_msgSend)(att0, sel_registerName("texture")) : NULL;
        if (tex) {
            id parent = NULL;
            SEL sel_parent = sel_registerName("parentTexture");
            if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(tex, sel_registerName("respondsToSelector:"), sel_parent)) {
                parent = ((id (*)(id, SEL))objc_msgSend)(tex, sel_parent);
            }
            pthread_mutex_lock(&g_rot_lock);
            for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
                if (g_rot_slots[i].tex == tex || (parent && g_rot_slots[i].tex == parent)) {
                    match_tex = g_rot_slots[i].tex;
                    break;
                }
            }
            pthread_mutex_unlock(&g_rot_lock);
        }
    }
    id enc = g_orig_cb_render_encoder(self, _cmd, rp_desc);
    if (enc && match_tex) {
        pthread_mutex_lock(&g_rot_lock);
        int empty = -1;
        bool exists = false;
        for (int i = 0; i < MAX_ROT_ENC_SLOTS; ++i) {
            if (g_enc_slots[i].encoder == enc) {
                g_enc_slots[i].cmd_buf = self;
                g_enc_slots[i].tex = match_tex;
                exists = true;
                break;
            }
            if (empty < 0 && g_enc_slots[i].encoder == NULL) {
                empty = i;
            }
        }
        if (!exists && empty >= 0) {
            g_enc_slots[empty].encoder = enc;
            g_enc_slots[empty].cmd_buf = self;
            g_enc_slots[empty].tex = match_tex;
        }
        pthread_mutex_unlock(&g_rot_lock);
    }
    return enc;
}

static void
hook_re_end_encoding(id self, SEL _cmd)
{
    g_orig_re_end_encoding(self, _cmd);

    rot_tex_slot_t snap;
    memset(&snap, 0, sizeof(snap));
    id cmd_buf = NULL;
    bool found = false;
    SEL sel_ret = sel_registerName("retain");
    SEL sel_rel = sel_registerName("release");

    pthread_mutex_lock(&g_rot_lock);
    id target_tex = NULL;
    for (int i = 0; i < MAX_ROT_ENC_SLOTS; ++i) {
        if (g_enc_slots[i].encoder == self) {
            cmd_buf = g_enc_slots[i].cmd_buf;
            target_tex = g_enc_slots[i].tex;
            g_enc_slots[i].encoder = NULL;
            g_enc_slots[i].cmd_buf = NULL;
            g_enc_slots[i].tex = NULL;
            break;
        }
    }
    if (cmd_buf && target_tex) {
        for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
            if (g_rot_slots[i].tex == target_tex) {
                snap = g_rot_slots[i];
                if (snap.shadow_buf) ((id (*)(id, SEL))objc_msgSend)(snap.shadow_buf, sel_ret);
                if (snap.dst_buf) ((id (*)(id, SEL))objc_msgSend)(snap.dst_buf, sel_ret);
                found = true;
                break;
            }
        }
    }
    pthread_mutex_unlock(&g_rot_lock);

    if (found && cmd_buf && snap.rot >= 1 && snap.rot <= 3) {
        ensure_rotate_pipelines(snap.device);
        id pipe = g_rot_pipe[snap.rot];
        if (pipe && snap.shadow_buf && snap.dst_buf) {
            id cenc = ((id (*)(id, SEL))objc_msgSend)(cmd_buf, sel_registerName("computeCommandEncoder"));
            if (cenc) {
                uint32_t params[4] = {snap.dw, snap.dh, snap.src_stride_px, snap.dst_stride_px};
                ((void (*)(id, SEL, id))objc_msgSend)(cenc, sel_registerName("setComputePipelineState:"), pipe);
                ((void (*)(id, SEL, id, unsigned long, unsigned long))objc_msgSend)(
                    cenc, sel_registerName("setBuffer:offset:atIndex:"), snap.shadow_buf, 0UL, 0UL);
                ((void (*)(id, SEL, id, unsigned long, unsigned long))objc_msgSend)(
                    cenc, sel_registerName("setBuffer:offset:atIndex:"), snap.dst_buf, 0UL, 1UL);
                ((void (*)(id, SEL, const void *, unsigned long, unsigned long))objc_msgSend)(
                    cenc, sel_registerName("setBytes:length:atIndex:"), params, (unsigned long)sizeof(params), 3UL);
                liuqin_mtl_size_t grid = {(snap.dw + 15u) / 16u, (snap.dh + 7u) / 8u, 1UL};
                liuqin_mtl_size_t tg = {16UL, 8UL, 1UL};
                ((void (*)(id, SEL, liuqin_mtl_size_t, liuqin_mtl_size_t))objc_msgSend)(
                    cenc, sel_registerName("dispatchThreadgroups:threadsPerThreadgroup:"), grid, tg);
                ((void (*)(id, SEL))objc_msgSend)(cenc, sel_registerName("endEncoding"));
                if (__atomic_fetch_sub(&g_rot_dispatch_log_budget, 1, __ATOMIC_RELAXED) > 0) {
                    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: dispatched rotate_bgra rot=%u %ux%u",
                        snap.rot, snap.dw, snap.dh);
                }
            }
        }
        if (snap.shadow_buf) ((void (*)(id, SEL))objc_msgSend)(snap.shadow_buf, sel_rel);
        if (snap.dst_buf) ((void (*)(id, SEL))objc_msgSend)(snap.dst_buf, sel_rel);
    }
}

static void
hook_enc_texture(id self, SEL _cmd, id texture, unsigned long index, uint32_t stage)
{
    if (texture) {
        id parent = NULL;
        SEL sel_parent = sel_registerName("parentTexture");
        if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(texture, sel_registerName("respondsToSelector:"), sel_parent)) {
            parent = ((id (*)(id, SEL))objc_msgSend)(texture, sel_parent);
        }
        id replacement = NULL;
        uint32_t r = 0;
        pthread_mutex_lock(&g_rot_lock);
        for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
            if ((g_rot_slots[i].tex == texture || (parent && g_rot_slots[i].tex == parent)) &&
                g_rot_slots[i].dst_tex != NULL) {
                replacement = g_rot_slots[i].dst_tex;
                r = g_rot_slots[i].rot;
                break;
            }
        }
        pthread_mutex_unlock(&g_rot_lock);
        if (replacement) {
            if (__atomic_fetch_sub(&g_rot_swap_log_budget, 1, __ATOMIC_RELAXED) > 0) {
                os_log_error(OS_LOG_DEFAULT,
                    "LiuqinSensorsHID: swapped shadow_tex=%p -> dst_tex=%p stage=%u idx=%lu rot=%u",
                    texture, replacement, stage, index, r);
            }
            texture = replacement;
        }
    }
    g_orig_enc_texture(self, _cmd, texture, index, stage);
}

static void
hook_cb_dealloc(id self, SEL _cmd)
{
    pthread_mutex_lock(&g_rot_lock);
    for (int i = 0; i < MAX_ROT_ENC_SLOTS; ++i) {
        if (g_enc_slots[i].cmd_buf == self) {
            g_enc_slots[i].encoder = NULL;
            g_enc_slots[i].cmd_buf = NULL;
            g_enc_slots[i].tex = NULL;
        }
    }
    pthread_mutex_unlock(&g_rot_lock);
    g_orig_cb_dealloc(self, _cmd);
}

static unsigned long
hook_tex_rotation(id self, SEL _cmd)
{
    pthread_mutex_lock(&g_rot_lock);
    for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
        if (g_rot_slots[i].tex == self) {
            unsigned long r = g_rot_slots[i].rot;
            pthread_mutex_unlock(&g_rot_lock);
            return r;
        }
    }
    pthread_mutex_unlock(&g_rot_lock);
    return g_orig_tex_rotation ? g_orig_tex_rotation(self, _cmd) : 0UL;
}

static void *
hook_tex_iosurface(id self, SEL _cmd)
{
    pthread_mutex_lock(&g_rot_lock);
    for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
        if (g_rot_slots[i].tex == self) {
            void *s = g_rot_slots[i].surface;
            pthread_mutex_unlock(&g_rot_lock);
            return s;
        }
    }
    pthread_mutex_unlock(&g_rot_lock);
    return g_orig_tex_iosurface ? g_orig_tex_iosurface(self, _cmd) : NULL;
}

static void
hook_tex_dealloc(id self, SEL _cmd)
{
    id sb = NULL, db = NULL, dt = NULL;
    void *surf = NULL;
    pthread_mutex_lock(&g_rot_lock);
    for (int i = 0; i < MAX_ROT_ENC_SLOTS; ++i) {
        if (g_enc_slots[i].tex == self) {
            g_enc_slots[i].encoder = NULL;
            g_enc_slots[i].cmd_buf = NULL;
            g_enc_slots[i].tex = NULL;
        }
    }
    for (int i = 0; i < MAX_ROT_TEX_SLOTS; ++i) {
        if (g_rot_slots[i].tex == self) {
            sb = g_rot_slots[i].shadow_buf;
            db = g_rot_slots[i].dst_buf;
            dt = g_rot_slots[i].dst_tex;
            surf = g_rot_slots[i].surface;
            memset(&g_rot_slots[i], 0, sizeof(g_rot_slots[i]));
            break;
        }
    }
    pthread_mutex_unlock(&g_rot_lock);

    SEL sel_rel = sel_registerName("release");
    if (dt) ((void (*)(id, SEL))objc_msgSend)(dt, sel_rel);
    if (sb) ((void (*)(id, SEL))objc_msgSend)(sb, sel_rel);
    if (db) ((void (*)(id, SEL))objc_msgSend)(db, sel_rel);
    if (surf) CFRelease(surf);
    g_orig_tex_dealloc(self, _cmd);
}

static void
try_hook_native_metal_classes(void)
{
    pthread_mutex_lock(&g_rot_lock);
    uint32_t before = g_nb_hooked_mask;

    if (!(g_nb_hooked_mask & (1u << 0))) {
        Class c = objc_getClass("NBDeviceMethods");
        if (c) {
            Method m = class_getInstanceMethod(c, sel_registerName("newTextureWithDescriptor:iosurface:plane:"));
            if (m) {
                IMP prev = method_setImplementation(m, (IMP)hook_new_tex_iosurface);
                if (prev && prev != (IMP)hook_new_tex_iosurface) {
                    g_orig_new_tex_iosurface = (id (*)(id, SEL, id, void *, unsigned long))prev;
                }
                g_nb_hooked_mask |= (1u << 0);
            }
        }
    }
    if (!(g_nb_hooked_mask & (1u << 1))) {
        Class c = objc_getClass("NativeBridgeMetalDevice");
        if (c) {
            Method m = class_getInstanceMethod(c, sel_registerName("newTextureWithDescriptor:iosurface:plane:"));
            if (m) {
                IMP prev = method_setImplementation(m, (IMP)hook_new_tex_iosurface);
                if (!g_orig_new_tex_iosurface && prev && prev != (IMP)hook_new_tex_iosurface) {
                    g_orig_new_tex_iosurface = (id (*)(id, SEL, id, void *, unsigned long))prev;
                }
                g_nb_hooked_mask |= (1u << 1);
            }
        }
    }
    if (!(g_nb_hooked_mask & (1u << 2))) {
        Class c = objc_getClass("NBCommandBuffer");
        if (c) {
            Method m1 = class_getInstanceMethod(c, sel_registerName("renderCommandEncoderWithDescriptor:"));
            Method m3 = class_getInstanceMethod(c, sel_registerName("dealloc"));
            if (m1 && m3) {
                g_orig_cb_render_encoder = (id (*)(id, SEL, id))method_setImplementation(m1, (IMP)hook_cb_render_encoder);
                g_orig_cb_dealloc = (void (*)(id, SEL))method_setImplementation(m3, (IMP)hook_cb_dealloc);
                g_nb_hooked_mask |= (1u << 2);
            }
        }
    }
    if (!(g_nb_hooked_mask & (1u << 3))) {
        Class c = objc_getClass("NBTexture");
        if (c) {
            Method m1 = class_getInstanceMethod(c, sel_registerName("rotation"));
            Method m2 = class_getInstanceMethod(c, sel_registerName("iosurface"));
            Method m3 = class_getInstanceMethod(c, sel_registerName("dealloc"));
            if (m1 && m2 && m3) {
                g_orig_tex_rotation = (unsigned long (*)(id, SEL))method_setImplementation(m1, (IMP)hook_tex_rotation);
                g_orig_tex_iosurface = (void *(*)(id, SEL))method_setImplementation(m2, (IMP)hook_tex_iosurface);
                g_orig_tex_dealloc = (void (*)(id, SEL))method_setImplementation(m3, (IMP)hook_tex_dealloc);
                g_nb_hooked_mask |= (1u << 3);
            }
        }
    }
    if (!(g_nb_hooked_mask & (1u << 4))) {
        Class c = objc_getClass("NBRenderEncoder");
        if (c) {
            Method m = class_getInstanceMethod(c, sel_registerName("endEncoding"));
            if (m) {
                g_orig_re_end_encoding = (void (*)(id, SEL))method_setImplementation(m, (IMP)hook_re_end_encoding);
                g_nb_hooked_mask |= (1u << 4);
            }
        }
    }
    if (!(g_nb_hooked_mask & (1u << 5))) {
        Class c = objc_getClass("NBEncoder");
        if (c) {
            Method m = class_getInstanceMethod(c, sel_registerName("texture:index:stage:"));
            if (m) {
                g_orig_enc_texture = (void (*)(id, SEL, id, unsigned long, uint32_t))method_setImplementation(m, (IMP)hook_enc_texture);
                g_nb_hooked_mask |= (1u << 5);
            }
        }
    }

    uint32_t after = g_nb_hooked_mask;
    pthread_mutex_unlock(&g_rot_lock);
    if (after != before) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: AdrenoMetal shadow-rotation hooks mask=0x%x", after);
    }
}

static void
on_dyld_image_added(const struct mach_header *mh, intptr_t slide)
{
    (void)mh;
    (void)slide;
    if ((__atomic_load_n(&g_nb_hooked_mask, __ATOMIC_RELAXED) & 0x3du) != 0x3du) {
        try_hook_native_metal_classes();
    }
}

static void
install_metal_rotation_hook(void)
{
    _dyld_register_func_for_add_image(on_dyld_image_added);
    try_hook_native_metal_classes();
}

static IOHIDEventRef
make_orient_event(int orient, uint64_t ts)
{
    if (!pIOHIDEventCreateDeviceOrientationEventWithUsage || orient < 1 || orient > 6) {
        return NULL;
    }
    IOHIDEventRef turned = pIOHIDEventCreateDeviceOrientationEventWithUsage(
        NULL, ts, 100u + (uint32_t)orient, 0);
    if (!turned) {
        return NULL;
    }
    if (pIOHIDEventCreateVendorDefinedEvent) {
        uint64_t prev = __atomic_load_n(&g_last_stamp, __ATOMIC_RELAXED);
        uint64_t stamp = (ts > prev) ? ts : (prev + 1);
        __atomic_store_n(&g_last_stamp, stamp, __ATOMIC_RELAXED);
        IOHIDEventRef clock = pIOHIDEventCreateVendorDefinedEvent(
            NULL, ts, 0xff15, 2, 0, (uint8_t *)&stamp, sizeof(stamp), 0);
        if (clock) {
            pIOHIDEventAppendEvent(turned, clock, 0);
            CFRelease(clock);
        }
    }
    pIOHIDEventSetIntegerValue(turned, FIELD_IS_BUILT_IN, 1);
    return turned;
}

static void
push_diag(void)
{
    (void)sysctlbyname(LIUQIN_SLPI_DIAG_SYSCTL, NULL, NULL, &g_diag, sizeof(g_diag));
}

static CFNumberRef
cf_int(int value)
{
    return CFNumberCreate(NULL, kCFNumberIntType, &value);
}

static CFNumberRef
cf_double(double value)
{
    return CFNumberCreate(NULL, kCFNumberFloat64Type, &value);
}

/*
 * BackBoardServices BKSHIDEventDigitizerAttributes hook for the virtual stylus (pathIndex == 11).
 * UIKit computes UITouch.force = clamp(pressure / 120.0, 0, maximumForce / 120.0); when maximumForce
 * is 0 (the default for a virtual service without hardware calibration), UIKit clamps every force
 * sample to 0.0. Similarly, UIHoverEvent requires a non-zero maximumPositionZ to normalize zOffset.
 * Scoping strictly to pathIndex == 11 leaves finger touch (paths 1..10) completely untouched.
 */
static SEL g_sel_path_attrs = NULL;
static SEL g_sel_path_index = NULL;
static SEL g_sel_max_force = NULL;
static SEL g_sel_set_max_force = NULL;
static SEL g_sel_max_pos_z = NULL;
static SEL g_sel_set_max_pos_z = NULL;
static SEL g_sel_count = NULL;
static SEL g_sel_obj_at = NULL;
static void (*g_orig_bks_set_path_attrs)(id, SEL, id) = NULL;
static void (*g_orig_bks_set_max_force)(id, SEL, float) = NULL;
static void (*g_orig_bks_set_max_pos_z)(id, SEL, double) = NULL;
static int g_bks_attr_log_budget = 6;

static bool
is_stylus_attr(id self)
{
    if (!self || !g_sel_path_attrs || !g_sel_path_index || !g_sel_count || !g_sel_obj_at) {
        return false;
    }
    id paths = ((id (*)(id, SEL))objc_msgSend)(self, g_sel_path_attrs);
    if (!paths) {
        return false;
    }
    unsigned long n = ((unsigned long (*)(id, SEL))objc_msgSend)(paths, g_sel_count);
    for (unsigned long i = 0; i < n; ++i) {
        id item = ((id (*)(id, SEL, unsigned long))objc_msgSend)(paths, g_sel_obj_at, i);
        if (item && ((long (*)(id, SEL))objc_msgSend)(item, g_sel_path_index) == LIUQIN_STYLUS_PATH_INDEX) {
            return true;
        }
    }
    return false;
}

static void
hook_bks_set_path_attrs(id self, SEL _cmd, id attrs)
{
    if (g_orig_bks_set_path_attrs) {
        g_orig_bks_set_path_attrs(self, _cmd, attrs);
    }
    if (is_stylus_attr(self)) {
        float mf = ((float (*)(id, SEL))objc_msgSend)(self, g_sel_max_force);
        double mz = ((double (*)(id, SEL))objc_msgSend)(self, g_sel_max_pos_z);
        if (__atomic_fetch_sub(&g_bks_attr_log_budget, 1, __ATOMIC_RELAXED) > 0) {
            os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen-attr] path=11 orig maxF=%.2f maxZ=%.2f", mf, mz);
        }
        if ((mf < 50.0f || mf > 1000.0f) && g_orig_bks_set_max_force) {
            g_orig_bks_set_max_force(self, g_sel_set_max_force, LIUQIN_STYLUS_MAX_FORCE);
        }
        if ((mz < 1.0 || mz > 50.0) && g_orig_bks_set_max_pos_z) {
            g_orig_bks_set_max_pos_z(self, g_sel_set_max_pos_z, LIUQIN_STYLUS_MAX_HOVER_Z);
        }
    }
}

static void
hook_bks_set_max_force(id self, SEL _cmd, float f)
{
    if ((f < 50.0f || f > 1000.0f) && is_stylus_attr(self)) {
        f = LIUQIN_STYLUS_MAX_FORCE;
    }
    if (g_orig_bks_set_max_force) {
        g_orig_bks_set_max_force(self, _cmd, f);
    }
}

static void
hook_bks_set_max_pos_z(id self, SEL _cmd, double z)
{
    if ((z < 1.0 || z > 50.0) && is_stylus_attr(self)) {
        z = LIUQIN_STYLUS_MAX_HOVER_Z;
    }
    if (g_orig_bks_set_max_pos_z) {
        g_orig_bks_set_max_pos_z(self, _cmd, z);
    }
}

static void
install_stylus_attr_hooks(void)
{
    Class attr_cls = objc_getClass("BKSHIDEventDigitizerAttributes");
    if (!attr_cls) {
        (void)dlopen("/System/Library/PrivateFrameworks/BackBoardServices.framework/BackBoardServices", RTLD_LAZY);
        attr_cls = objc_getClass("BKSHIDEventDigitizerAttributes");
    }
    if (!attr_cls) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen-attr] BKSHIDEventDigitizerAttributes missing");
        return;
    }
    g_sel_path_attrs = sel_registerName("pathAttributes");
    g_sel_path_index = sel_registerName("pathIndex");
    g_sel_max_force = sel_registerName("maximumForce");
    g_sel_set_max_force = sel_registerName("setMaximumForce:");
    g_sel_max_pos_z = sel_registerName("maximumPositionZ");
    g_sel_set_max_pos_z = sel_registerName("setMaximumPositionZ:");
    g_sel_count = sel_registerName("count");
    g_sel_obj_at = sel_registerName("objectAtIndex:");

    unsigned mask = 0;
    Method m = NULL;
    if ((m = class_getInstanceMethod(attr_cls, sel_registerName("setPathAttributes:")))) {
        g_orig_bks_set_path_attrs = (void (*)(id, SEL, id))method_setImplementation(m, (IMP)hook_bks_set_path_attrs);
        mask |= 1u << 0;
    }
    if ((m = class_getInstanceMethod(attr_cls, g_sel_set_max_force))) {
        g_orig_bks_set_max_force = (void (*)(id, SEL, float))method_setImplementation(m, (IMP)hook_bks_set_max_force);
        mask |= 1u << 1;
    }
    if ((m = class_getInstanceMethod(attr_cls, g_sel_set_max_pos_z))) {
        g_orig_bks_set_max_pos_z = (void (*)(id, SEL, double))method_setImplementation(m, (IMP)hook_bks_set_max_pos_z);
        mask |= 1u << 2;
    }
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen-attr] BKSHIDEventDigitizerAttributes hooks mask=0x%x", mask);
}

static CFTypeRef
service_copy_property(void *target, void *refcon, IOHIDServiceClientRef service, CFStringRef key)
{
    (void)target;
    (void)service;
    struct virt_service *s = (struct virt_service *)refcon;
    if (!s || !key) return NULL;
    pthread_mutex_lock(&s->lock);
    CFTypeRef val = s->properties ? CFDictionaryGetValue(s->properties, key) : NULL;
    if (val) CFRetain(val);
    pthread_mutex_unlock(&s->lock);
    if (s->is_stylus && s->copy_log_budget > 0) {
        s->copy_log_budget--;
        char kbuf[96] = {0};
        CFStringGetCString(key, kbuf, sizeof(kbuf), kCFStringEncodingUTF8);
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [stylus] copyProperty %s -> %s", kbuf, val ? "hit" : "miss");
    }
    return val;
}

static Boolean
service_set_property(void *target, void *refcon, IOHIDServiceClientRef service, CFStringRef key, CFTypeRef value)
{
    (void)target;
    (void)service;
    struct virt_service *s = (struct virt_service *)refcon;
    if (!s || !key) return true;
    if (s->log_budget > 0) {
        s->log_budget--;
        char kbuf[96] = {0};
        CFStringGetCString(key, kbuf, sizeof(kbuf), kCFStringEncodingUTF8);
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [%s] setProperty %s", s->label ? s->label : "?", kbuf);
    }
    pthread_mutex_lock(&s->lock);
    if (s->properties) {
        if (value) {
            CFDictionarySetValue(s->properties, key, value);
        } else {
            CFDictionaryRemoveValue(s->properties, key);
        }
    }
    pthread_mutex_unlock(&s->lock);
    if (value && CFEqual(key, CFSTR("DeviceOpenedByEventSystem")) &&
        CFGetTypeID(value) == CFBooleanGetTypeID()) {
        __atomic_store_n(&s->opened, CFBooleanGetValue((CFBooleanRef)value), __ATOMIC_RELEASE);
    }
    if (s->is_orient && (CFEqual(key, CFSTR("ReportInterval")) || CFEqual(key, CFSTR("BatchInterval")))) {
        __atomic_store_n(&g_reemit_orient, true, __ATOMIC_RELEASE);
    }
    return true;
}

static IOHIDEventRef
service_copy_event(void *target, void *refcon, IOHIDServiceClientRef service, uint32_t type, IOHIDEventRef matching, uint32_t options)
{
    (void)target;
    (void)service;
    (void)matching;
    (void)options;
    struct virt_service *s = (struct virt_service *)refcon;
    if (!s || !s->is_orient) return NULL;
    int cur = __atomic_load_n(&g_current_orient, __ATOMIC_ACQUIRE);
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [orient] copyEvent type=%u cur=%d", type, cur);
    if (cur < 1 || cur > 6) cur = 1;
    return make_orient_event(cur, mach_absolute_time());
}

static void
service_notification(void *target, void *refcon, IOHIDServiceClientRef service, uint32_t type, CFDictionaryRef property)
{
    (void)target;
    (void)refcon;
    (void)service;
    (void)type;
    (void)property;
}

static const struct virtual_service_callbacks g_callbacks = {
    .version = 2,
    .notification = service_notification,
    .setProperty = service_set_property,
    .copyProperty = service_copy_property,
    .copyEvent = service_copy_event,
};

static IOHIDServiceClientRef
make_service(IOHIDEventSystemClientRef client, const char *product, int page, int usage)
{
    struct virt_service *made = calloc(1, sizeof(*made));
    CFMutableDictionaryRef properties = CFDictionaryCreateMutable(
        NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFMutableDictionaryRef pair = CFDictionaryCreateMutable(
        NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFStringRef name = CFStringCreateWithCString(NULL, product, kCFStringEncodingUTF8);
    CFNumberRef page_num = cf_int(page);
    CFNumberRef usage_num = cf_int(usage);
    CFNumberRef zero = cf_int(0);
    CFArrayRef pairs = NULL;

    if (!made || !properties || !pair || !name || !page_num || !usage_num || !zero) {
        free(made);
        if (properties) CFRelease(properties);
        if (pair) CFRelease(pair);
        if (name) CFRelease(name);
        if (page_num) CFRelease(page_num);
        if (usage_num) CFRelease(usage_num);
        if (zero) CFRelease(zero);
        return NULL;
    }

    CFDictionarySetValue(pair, CFSTR("DeviceUsagePage"), page_num);
    CFDictionarySetValue(pair, CFSTR("DeviceUsage"), usage_num);
    pairs = CFArrayCreate(NULL, (const void **)&pair, 1, &kCFTypeArrayCallBacks);
    if (!pairs) {
        free(made);
        CFRelease(properties);
        CFRelease(pair);
        CFRelease(name);
        CFRelease(page_num);
        CFRelease(usage_num);
        CFRelease(zero);
        return NULL;
    }

    CFDictionarySetValue(properties, CFSTR("PrimaryUsagePage"), page_num);
    CFDictionarySetValue(properties, CFSTR("PrimaryUsage"), usage_num);
    CFDictionarySetValue(properties, CFSTR("DeviceUsagePage"), page_num);
    CFDictionarySetValue(properties, CFSTR("DeviceUsage"), usage_num);
    CFDictionarySetValue(properties, CFSTR("DeviceUsagePairs"), pairs);
    CFDictionarySetValue(properties, CFSTR("Built-In"), kCFBooleanTrue);
    CFDictionarySetValue(properties, CFSTR("Transport"), CFSTR("Virtual"));
    CFDictionarySetValue(properties, CFSTR("Manufacturer"), CFSTR("Liuqin"));
    CFDictionarySetValue(properties, CFSTR("Product"), name);
    CFDictionarySetValue(properties, CFSTR("VendorID"), zero);
    CFDictionarySetValue(properties, CFSTR("ProductID"), zero);

    made->label = product;
    pthread_mutex_init(&made->lock, NULL);
    made->is_orient = (page == HID_PAGE_SENSOR && usage == HID_USAGE_DEVICE_ORIENTATION);
    made->log_budget = 25;
    made->properties = properties;
    CFRelease(pair);
    CFRelease(pairs);
    CFRelease(name);
    CFRelease(page_num);
    CFRelease(usage_num);
    CFRelease(zero);

    IOHIDServiceClientRef service = NULL;
    for (int attempt = 1; attempt <= 20; ++attempt) {
        __atomic_store_n(&made->opened, false, __ATOMIC_RELEASE);
        service = pIOHIDVirtualServiceClientCreateWithCallbacks(client, properties, &g_callbacks, NULL, made);
        if (!service) {
            sleep(1);
            continue;
        }
        for (int tenths = 0; tenths < 30 && !__atomic_load_n(&made->opened, __ATOMIC_ACQUIRE); ++tenths) {
            usleep(100000);
        }
        if (__atomic_load_n(&made->opened, __ATOMIC_ACQUIRE)) {
            return service;
        }
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: server did not open \"%s\" (attempt %d)", product, attempt);
        pIOHIDVirtualServiceClientRemove(service);
        CFRelease(service);
        service = NULL;
    }
    return NULL;
}

/*
 * Convert iOS-convention acceleration (g, where flat face-up has z = -1g,
 * upright portrait has y = -1g, landscape-left has x = -1g) into UIDeviceOrientation:
 *   1 = Portrait, 2 = PortraitUpsideDown, 3 = LandscapeLeft, 4 = LandscapeRight,
 *   5 = FaceUp, 6 = FaceDown.
 * At 10 Hz SLPI accel: 4 consecutive samples = 0.4 s debounce (2 samples = 0.2 s for initial lock).
 */
static int
held_orientation(double x, double y, double z)
{
    static int current = 0, candidate = 0, stable = 0;
    const double ax = fabs(x), ay = fabs(y), az = fabs(z);
    const double norm2 = x * x + y * y + z * z;
    if (norm2 < 0.49 || norm2 > 2.25) {
        return current; /* shaken or falling */
    }
    int now = 0;
    if (az > 0.85) {
        now = (z < 0.0) ? 5 : 6;
    } else if (ay > 0.60 && ay > ax + 0.25) {
        now = (y < 0.0) ? 1 : 2;
    } else if (ax > 0.60 && ax > ay + 0.25) {
        now = (x < 0.0) ? 3 : 4;
    }
    if (!now || now == current) {
        candidate = 0;
        stable = 0;
        return current;
    }
    if (now != candidate) {
        candidate = now;
        stable = 0;
    }
    const int need = (current == 0) ? 2 : 4;
    if (++stable >= need) {
        current = now;
        candidate = 0;
        stable = 0;
    }
    return current;
}

static bool
resolve_symbols(void)
{
#define RESOLVE_REQ(sym) do { \
    p##sym = (__typeof__(p##sym))dlsym(RTLD_DEFAULT, #sym); \
    if (!p##sym) { \
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: missing required symbol %s", #sym); \
        return false; \
    } \
} while (0)

    RESOLVE_REQ(IOHIDEventSystemClientCreateWithType);
    RESOLVE_REQ(IOHIDEventSystemClientScheduleWithDispatchQueue);
    RESOLVE_REQ(IOHIDVirtualServiceClientCreateWithCallbacks);
    RESOLVE_REQ(IOHIDVirtualServiceClientRemove);
    RESOLVE_REQ(IOHIDVirtualServiceClientDispatchEvent);
    RESOLVE_REQ(IOHIDEventAppendEvent);
    RESOLVE_REQ(IOHIDEventSetIntegerValue);
    RESOLVE_REQ(IOHIDEventCreateAccelerometerEvent);
#undef RESOLVE_REQ

    pIOHIDEventCreateAmbientLightSensorEvent =
        (__typeof__(pIOHIDEventCreateAmbientLightSensorEvent))dlsym(RTLD_DEFAULT, "IOHIDEventCreateAmbientLightSensorEvent");
    pIOHIDEventCreateDeviceOrientationEventWithUsage =
        (__typeof__(pIOHIDEventCreateDeviceOrientationEventWithUsage))dlsym(RTLD_DEFAULT, "IOHIDEventCreateDeviceOrientationEventWithUsage");
    pIOHIDEventCreateVendorDefinedEvent =
        (__typeof__(pIOHIDEventCreateVendorDefinedEvent))dlsym(RTLD_DEFAULT, "IOHIDEventCreateVendorDefinedEvent");
    pIOHIDEventCreateDigitizerEvent =
        (__typeof__(pIOHIDEventCreateDigitizerEvent))dlsym(RTLD_DEFAULT, "IOHIDEventCreateDigitizerEvent");
    pIOHIDEventSetFloatValue =
        (__typeof__(pIOHIDEventSetFloatValue))dlsym(RTLD_DEFAULT, "IOHIDEventSetFloatValue");
    pIOHIDEventCreateDigitizerStylusEventWithPolarOrientation =
        (__typeof__(pIOHIDEventCreateDigitizerStylusEventWithPolarOrientation))dlsym(
            RTLD_DEFAULT, "IOHIDEventCreateDigitizerStylusEventWithPolarOrientation");
    pIOHIDEventCreateGenericGestureEvent =
        (__typeof__(pIOHIDEventCreateGenericGestureEvent))dlsym(
            RTLD_DEFAULT, "IOHIDEventCreateGenericGestureEvent");
    pIOHIDEventSetPhase =
        (__typeof__(pIOHIDEventSetPhase))dlsym(
            RTLD_DEFAULT, "IOHIDEventSetPhase");
    return true;
}

static struct liuqin_pen_hid_diag g_pen_diag;

static void
push_pen_diag(void)
{
    (void)sysctlbyname(LIUQIN_SLPI_PEN_DIAG_SYSCTL, NULL, NULL, &g_pen_diag, sizeof(g_pen_diag));
}

static IOHIDServiceClientRef
make_stylus_service(IOHIDEventSystemClientRef client)
{
    struct virt_service *made = calloc(1, sizeof(*made));
    CFMutableDictionaryRef properties = CFDictionaryCreateMutable(
        NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFMutableDictionaryRef pair = CFDictionaryCreateMutable(
        NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFStringRef name = CFStringCreateWithCString(NULL, "Liuqin Stylus", kCFStringEncodingUTF8);
    CFNumberRef page_num = cf_int(HID_PAGE_DIGITIZER);
    CFNumberRef usage_num = cf_int(HID_USAGE_STYLUS);
    CFNumberRef zero = cf_int(0);
    CFArrayRef pairs = NULL;

    if (!made || !properties || !pair || !name || !page_num || !usage_num || !zero) {
        free(made);
        if (properties) CFRelease(properties);
        if (pair) CFRelease(pair);
        if (name) CFRelease(name);
        if (page_num) CFRelease(page_num);
        if (usage_num) CFRelease(usage_num);
        if (zero) CFRelease(zero);
        return NULL;
    }

    CFDictionarySetValue(pair, CFSTR("DeviceUsagePage"), page_num);
    CFDictionarySetValue(pair, CFSTR("DeviceUsage"), usage_num);
    pairs = CFArrayCreate(NULL, (const void **)&pair, 1, &kCFTypeArrayCallBacks);
    if (!pairs) {
        free(made);
        CFRelease(properties);
        CFRelease(pair);
        CFRelease(name);
        CFRelease(page_num);
        CFRelease(usage_num);
        CFRelease(zero);
        return NULL;
    }

    CFNumberRef max_pressure_num = cf_double((double)LIUQIN_STYLUS_MAX_FORCE);
    CFNumberRef max_hover_num = cf_double(LIUQIN_STYLUS_MAX_HOVER_Z);
    CFNumberRef surf_w = cf_int(148 * 65536);
    CFNumberRef surf_h = cf_int(237 * 65536);
    CFMutableDictionaryRef surf_dims = CFDictionaryCreateMutable(
        NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (surf_dims && surf_w && surf_h) {
        CFDictionarySetValue(surf_dims, CFSTR("Width"), surf_w);
        CFDictionarySetValue(surf_dims, CFSTR("Height"), surf_h);
    }

    CFDictionarySetValue(properties, CFSTR("PrimaryUsagePage"), page_num);
    CFDictionarySetValue(properties, CFSTR("PrimaryUsage"), usage_num);
    CFDictionarySetValue(properties, CFSTR("DeviceUsagePage"), page_num);
    CFDictionarySetValue(properties, CFSTR("DeviceUsage"), usage_num);
    CFDictionarySetValue(properties, CFSTR("DeviceUsagePairs"), pairs);
    CFDictionarySetValue(properties, CFSTR("Built-In"), kCFBooleanTrue);
    CFDictionarySetValue(properties, CFSTR("DisplayIntegrated"), kCFBooleanTrue);
    CFDictionarySetValue(properties, CFSTR("DigitizerCollectionDispatch"), kCFBooleanTrue);
    if (max_pressure_num) CFDictionarySetValue(properties, CFSTR("AccurateMaxDigitizerPressureValue"), max_pressure_num);
    if (max_hover_num) CFDictionarySetValue(properties, CFSTR("MaxHoverHeight"), max_hover_num);
    if (surf_dims && surf_w && surf_h) CFDictionarySetValue(properties, CFSTR("SurfaceDimensions"), surf_dims);
    CFDictionarySetValue(properties, CFSTR("Transport"), CFSTR("SPI"));
    CFDictionarySetValue(properties, CFSTR("Manufacturer"), CFSTR("Liuqin"));
    CFDictionarySetValue(properties, CFSTR("Product"), name);
    CFDictionarySetValue(properties, CFSTR("VendorID"), zero);
    CFDictionarySetValue(properties, CFSTR("ProductID"), zero);

    made->label = "Liuqin Stylus";
    pthread_mutex_init(&made->lock, NULL);
    made->is_orient = false;
    made->is_stylus = true;
    made->log_budget = 25;
    made->copy_log_budget = 40;
    made->properties = properties;
    if (max_pressure_num) CFRelease(max_pressure_num);
    if (max_hover_num) CFRelease(max_hover_num);
    if (surf_w) CFRelease(surf_w);
    if (surf_h) CFRelease(surf_h);
    if (surf_dims) CFRelease(surf_dims);
    CFRelease(pair);
    CFRelease(pairs);
    CFRelease(name);
    CFRelease(page_num);
    CFRelease(usage_num);
    CFRelease(zero);

    IOHIDServiceClientRef service = NULL;
    for (int attempt = 1; attempt <= 20; ++attempt) {
        __atomic_store_n(&made->opened, false, __ATOMIC_RELEASE);
        service = pIOHIDVirtualServiceClientCreateWithCallbacks(client, properties, &g_callbacks, NULL, made);
        if (!service) {
            sleep(1);
            continue;
        }
        for (int tenths = 0; tenths < 30 && !__atomic_load_n(&made->opened, __ATOMIC_ACQUIRE); ++tenths) {
            usleep(100000);
        }
        if (__atomic_load_n(&made->opened, __ATOMIC_ACQUIRE)) {
            return service;
        }
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen] server did not open Stylus (attempt %d)", attempt);
        pIOHIDVirtualServiceClientRemove(service);
        CFRelease(service);
        service = NULL;
    }
    return NULL;
}

static bool
pen_polar(int8_t tilt_x, int8_t tilt_y, double *altitude, double *azimuth)
{
    if (tilt_x < -90 || tilt_x > 90 || tilt_y < -90 || tilt_y > 90) {
        return false;
    }
    const double tx = (double)tilt_x * M_PI / 180.0;
    const double ty = (double)tilt_y * M_PI / 180.0;
    const double sx = sin(tx) * cos(ty);
    const double sy = sin(ty) * cos(tx);
    const double sz = cos(tx) * cos(ty);
    *altitude = atan2(sz, hypot(sx, sy));
    *azimuth = atan2(-sy, sx);
    if (*azimuth < 0.0) {
        *azimuth += 2.0 * M_PI;
    }
    return isfinite(*altitude) && isfinite(*azimuth);
}

static bool
send_pen_event(IOHIDServiceClientRef stylus, const struct liuqin_pen_sample *cur, const struct liuqin_pen_sample *prev)
{
    if (!stylus || !pIOHIDEventCreateDigitizerEvent) {
        return false;
    }
    uint32_t mask = 0;
    if (!prev || cur->range != prev->range) mask |= DIGITIZER_RANGE;
    if (!prev || cur->touch != prev->touch) mask |= DIGITIZER_TOUCH;
    if (!prev || cur->x != prev->x || cur->y != prev->y) mask |= DIGITIZER_POSITION;
    if (!prev || cur->pressure != prev->pressure || cur->tilt_x != prev->tilt_x || cur->tilt_y != prev->tilt_y) {
        mask |= DIGITIZER_ATTRIBUTE;
    }
    if (cur->range && (!prev || !prev->range)) mask |= DIGITIZER_IDENTITY;
    if (mask == 0) {
        return true;
    }

    double nx = (double)cur->x / 17999.0;
    double ny = (double)cur->y / 28799.0;
    if (nx < 0.0) nx = 0.0; else if (nx > 1.0) nx = 1.0;
    if (ny < 0.0) ny = 0.0; else if (ny > 1.0) ny = 1.0;
    double pnorm = cur->touch ? ((double)cur->pressure / 2600.0) : 0.0;
    if (pnorm > 1.0) pnorm = 1.0;
    const double pressure = pnorm * (double)LIUQIN_STYLUS_MAX_FORCE;
    const double nz = (cur->range && !cur->touch) ? 4.0 : 0.0;
    const uint32_t btn_mask = cur->touch ? 1u : 0u;
    const uint32_t opts = DIGITIZER_TRANSDUCER_DISPLAY_INTEGRATED_OPT |
        (cur->range ? DIGITIZER_TRANSDUCER_RANGE_OPT : 0u) |
        (cur->touch ? DIGITIZER_TRANSDUCER_TOUCH_OPT : 0u);
    const uint64_t ts = cur->time ? cur->time : mach_absolute_time();

    double altitude = 0.0, azimuth = 0.0;
    IOHIDEventRef event = NULL;
    if (pIOHIDEventCreateDigitizerStylusEventWithPolarOrientation &&
        (cur->flags & LIUQIN_PEN_FLAG_TILT_VALID) &&
        pen_polar(cur->tilt_x, cur->tilt_y, &altitude, &azimuth)) {
        event = pIOHIDEventCreateDigitizerStylusEventWithPolarOrientation(
            NULL, ts, LIUQIN_STYLUS_PATH_INDEX, 1u, mask, btn_mask,
            nx, ny, nz, pressure, 0.0, 0.0, altitude, azimuth,
            cur->range ? 1u : 0u, 0u, opts);
    } else {
        event = pIOHIDEventCreateDigitizerEvent(
            NULL, ts, DIGITIZER_STYLUS, LIUQIN_STYLUS_PATH_INDEX, 1u, mask, btn_mask,
            nx, ny, nz, pressure, 0.0,
            cur->range ? 1u : 0u, cur->touch ? 1u : 0u, opts);
    }
    if (!event) {
        return false;
    }
    IOHIDEventRef collection = pIOHIDEventCreateDigitizerEvent(
        NULL, ts, DIGITIZER_HAND, 0u, 0u, mask, btn_mask,
        nx, ny, nz, 0.0, 0.0,
        cur->range ? 1u : 0u, cur->touch ? 1u : 0u, 0u);
    if (!collection) {
        CFRelease(event);
        return false;
    }
    if (pIOHIDEventSetFloatValue) {
        const double radius = cur->touch ? 1.0 : 0.0;
        pIOHIDEventSetFloatValue(event, FIELD_DIGITIZER_Z, nz);
        pIOHIDEventSetFloatValue(event, FIELD_DIGITIZER_PRESSURE, pressure);
        pIOHIDEventSetFloatValue(event, FIELD_DIGITIZER_MAJOR_RADIUS, radius);
        pIOHIDEventSetFloatValue(event, FIELD_DIGITIZER_MINOR_RADIUS, radius);
        pIOHIDEventSetFloatValue(collection, FIELD_DIGITIZER_Z, nz);
    }
    pIOHIDEventSetIntegerValue(event, FIELD_DIGITIZER_TOUCH, cur->touch ? 1 : 0);
    pIOHIDEventSetIntegerValue(event, FIELD_DIGITIZER_DISPLAY_INTEGRATED, 1);
    pIOHIDEventSetIntegerValue(event, FIELD_IS_BUILT_IN, 1);
    pIOHIDEventSetIntegerValue(collection, FIELD_DIGITIZER_DISPLAY_INTEGRATED, 1);
    pIOHIDEventSetIntegerValue(collection, FIELD_IS_BUILT_IN, 1);
    pIOHIDEventAppendEvent(collection, event, 0);
    Boolean sent = pIOHIDVirtualServiceClientDispatchEvent(stylus, collection);
    CFRelease(event);
    CFRelease(collection);
    return sent;
}

static bool
send_pen_double_tap(IOHIDServiceClientRef stylus, uint64_t ts)
{
    if (!stylus || !pIOHIDEventCreateGenericGestureEvent) {
        return false;
    }
    IOHIDEventRef ev = pIOHIDEventCreateGenericGestureEvent(
        NULL, ts ? ts : mach_absolute_time(), GENERIC_GESTURE_TYPE_TAP, 0u);
    if (!ev) {
        return false;
    }
    pIOHIDEventSetIntegerValue(ev, FIELD_GENERIC_GESTURE_TAP_COUNT, 2);
    if (pIOHIDEventSetPhase) {
        pIOHIDEventSetPhase(ev, HID_EVENT_PHASE_ENDED);
    }
    pIOHIDEventSetIntegerValue(ev, FIELD_IS_BUILT_IN, 1);
    Boolean sent = pIOHIDVirtualServiceClientDispatchEvent(stylus, ev);
    CFRelease(ev);
    return sent;
}

static bool
send_pen_squeeze(IOHIDServiceClientRef stylus, uint64_t ts, uint16_t phase)
{
    if (!stylus || !pIOHIDEventCreateGenericGestureEvent) {
        return false;
    }
    IOHIDEventRef ev = pIOHIDEventCreateGenericGestureEvent(
        NULL, ts ? ts : mach_absolute_time(), GENERIC_GESTURE_TYPE_SQUEEZE, 0u);
    if (!ev) {
        return false;
    }
    if (pIOHIDEventSetPhase) {
        pIOHIDEventSetPhase(ev, phase);
    }
    pIOHIDEventSetIntegerValue(ev, FIELD_IS_BUILT_IN, 1);
    Boolean sent = pIOHIDVirtualServiceClientDispatchEvent(stylus, ev);
    CFRelease(ev);
    return sent;
}

static bool
read_pen_seq(const int *mib, size_t mib_len, bool has_mib, uint32_t *wseq_out)
{
    size_t len = sizeof(*wseq_out);
    if (has_mib) {
        return sysctl((int *)mib, (u_int)mib_len, wseq_out, &len, NULL, 0) == 0 && len == sizeof(*wseq_out);
    }
    return sysctlbyname(LIUQIN_SLPI_PEN_SYSCTL, wseq_out, &len, NULL, 0) == 0 && len == sizeof(*wseq_out);
}

static bool
read_pen_batch(const int *mib, size_t mib_len, bool has_mib, struct liuqin_pen_batch *batch_out)
{
    size_t len = sizeof(*batch_out);
    if (has_mib) {
        return sysctl((int *)mib, (u_int)mib_len, batch_out, &len, NULL, 0) == 0 && len == sizeof(*batch_out);
    }
    return sysctlbyname(LIUQIN_SLPI_PEN_SYSCTL, batch_out, &len, NULL, 0) == 0 && len == sizeof(*batch_out);
}

static void *
pen_thread(void *ctx)
{
    IOHIDEventSystemClientRef client = (IOHIDEventSystemClientRef)ctx;
    pthread_setname_np("LiuqinStylusHID");
    g_pen_diag.stage = 1u;
    g_pen_diag.polar_api = (pIOHIDEventCreateDigitizerStylusEventWithPolarOrientation != NULL) ? 1u : 0u;
    push_pen_diag();

    if (!client || !pIOHIDEventCreateDigitizerEvent) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen] missing digitizer API client=%p fn=%p",
            client, pIOHIDEventCreateDigitizerEvent);
        if (client) CFRelease(client);
        return NULL;
    }

    IOHIDServiceClientRef stylus = make_stylus_service(client);
    if (!stylus) {
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen] failed to open virtual Stylus service");
        CFRelease(client);
        return NULL;
    }
    g_pen_diag.stage = 2u;
    push_pen_diag();
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: [pen] opened Liuqin Stylus (0x0d/0x20) polar=%u float=%u gg=%u",
        g_pen_diag.polar_api, pIOHIDEventSetFloatValue != NULL ? 1u : 0u,
        pIOHIDEventCreateGenericGestureEvent != NULL ? 1u : 0u);

    int pen_mib[4] = {0, 0, 0, 0};
    size_t pen_mib_len = 4;
    bool has_pen_mib = (sysctlnametomib(LIUQIN_SLPI_PEN_SYSCTL, pen_mib, &pen_mib_len) == 0);

    mach_timebase_info_data_t tb = {0, 0};
    mach_timebase_info(&tb);
    const double tick_to_ms = (tb.denom ? ((double)tb.numer / (double)tb.denom) : 1.0) * 1e-6;

    bool primed = false;
    bool have_prev = false;
    bool in_range = false;
    bool in_touch = false;
    uint32_t last_seq = 0;
    uint32_t log_budget = 20;
    uint32_t tap_log_budget = 20;
    double last_move_ms = 0.0;
    double last_tap_ms = -1000.0;
    double last_squeeze_ms = -1000.0;
    bool squeeze_active = false;
    struct liuqin_pen_sample prev;
    memset(&prev, 0, sizeof(prev));

    for (;;) {
        uint32_t wseq = 0;
        if (!read_pen_seq(pen_mib, pen_mib_len, has_pen_mib, &wseq)) {
            if (!has_pen_mib) {
                pen_mib_len = 4;
                has_pen_mib = (sysctlnametomib(LIUQIN_SLPI_PEN_SYSCTL, pen_mib, &pen_mib_len) == 0);
            }
            usleep(20000);
            continue;
        }
        if (!primed) {
            last_seq = wseq;
            primed = true;
            usleep(20000);
            continue;
        }
        if (wseq == last_seq) {
            usleep(in_touch ? 4000 : (in_range ? 8000 : 20000));
            continue;
        }

        struct liuqin_pen_batch batch;
        if (!read_pen_batch(pen_mib, pen_mib_len, has_pen_mib, &batch)) {
            usleep(in_touch ? 4000 : (in_range ? 8000 : 20000));
            continue;
        }

        const double now_ms = (double)mach_absolute_time() * tick_to_ms;
        uint32_t cnt = batch.count;
        if (cnt > LIUQIN_PEN_RING_CAP) cnt = LIUQIN_PEN_RING_CAP;

        bool has_pending = false;
        struct liuqin_pen_sample pending;
        memset(&pending, 0, sizeof(pending));

        for (uint32_t i = 0; i < cnt; ++i) {
            const struct liuqin_pen_sample *cur = &batch.entries[i];
            if (cur->seq <= last_seq) {
                continue;
            }
            last_seq = cur->seq;
            const bool transition = !have_prev ||
                cur->range != prev.range ||
                cur->touch != prev.touch ||
                cur->buttons != prev.buttons;
            if (transition) {
                if (send_pen_event(stylus, cur, have_prev ? &prev : NULL)) {
                    g_pen_diag.dispatched++;
                    if (g_pen_diag.stage < 3u) {
                        g_pen_diag.stage = 3u;
                        push_pen_diag();
                    }
                } else {
                    g_pen_diag.refused++;
                }
                if (log_budget > 0) {
                    --log_budget;
                    os_log_error(OS_LOG_DEFAULT,
                        "LiuqinSensorsHID: [pen] rng=%u tch=%u xy=%d,%d p=%u tilt=%d,%d btn=%u disp=%u ref=%u",
                        cur->range, cur->touch, cur->x, cur->y, cur->pressure,
                        cur->tilt_x, cur->tilt_y, cur->buttons, g_pen_diag.dispatched, g_pen_diag.refused);
                }
                const uint8_t prev_btn = have_prev ? prev.buttons : 0u;
                const uint8_t pressed = (uint8_t)(cur->buttons & (uint8_t)~prev_btn);
                const uint8_t released = (uint8_t)(prev_btn & (uint8_t)~cur->buttons);
                if ((pressed & 0x01u) && (now_ms - last_tap_ms >= 250.0)) {
                    bool tap_sent = send_pen_double_tap(stylus, cur->time);
                    last_tap_ms = now_ms;
                    if (tap_sent) {
                        g_pen_diag.dispatched++;
                    } else {
                        g_pen_diag.refused++;
                    }
                    if (tap_log_budget > 0) {
                        --tap_log_budget;
                        os_log_error(OS_LOG_DEFAULT,
                            "LiuqinSensorsHID: [pen] btn1(0x01) -> double-tap(250) sent=%d",
                            (int)tap_sent);
                    }
                }
                if ((pressed & 0x02u) && !squeeze_active && (now_ms - last_squeeze_ms >= 200.0)) {
                    bool sq_sent = send_pen_squeeze(stylus, cur->time, HID_EVENT_PHASE_BEGAN);
                    squeeze_active = true;
                    last_squeeze_ms = now_ms;
                    if (sq_sent) {
                        g_pen_diag.dispatched++;
                    } else {
                        g_pen_diag.refused++;
                    }
                    if (tap_log_budget > 0) {
                        --tap_log_budget;
                        os_log_error(OS_LOG_DEFAULT,
                            "LiuqinSensorsHID: [pen] btn2(0x02) -> squeeze(251) began sent=%d",
                            (int)sq_sent);
                    }
                }
                if ((released & 0x02u) && squeeze_active) {
                    bool sq_sent = send_pen_squeeze(stylus, cur->time, HID_EVENT_PHASE_ENDED);
                    squeeze_active = false;
                    if (sq_sent) {
                        g_pen_diag.dispatched++;
                    } else {
                        g_pen_diag.refused++;
                    }
                    if (tap_log_budget > 0) {
                        --tap_log_budget;
                        os_log_error(OS_LOG_DEFAULT,
                            "LiuqinSensorsHID: [pen] btn2(0x02) -> squeeze(251) ended sent=%d",
                            (int)sq_sent);
                    }
                }
                prev = *cur;
                have_prev = true;
                in_range = (cur->range != 0);
                in_touch = (cur->touch != 0);
                last_move_ms = now_ms;
                has_pending = false;
            } else {
                pending = *cur;
                has_pending = true;
            }
        }

        if (has_pending) {
            bool emit = false;
            if (pending.touch) {
                emit = (now_ms - last_move_ms >= 8.0);
            } else {
                const int dx = abs(pending.x - prev.x);
                const int dy = abs(pending.y - prev.y);
                const int dtx = abs((int)pending.tilt_x - (int)prev.tilt_x);
                const int dty = abs((int)pending.tilt_y - (int)prev.tilt_y);
                const bool moved = (dx >= 6 || dy >= 6 || dtx >= 2 || dty >= 2);
                emit = moved && (now_ms - last_move_ms >= 16.0);
            }
            if (emit) {
                if (send_pen_event(stylus, &pending, have_prev ? &prev : NULL)) {
                    g_pen_diag.dispatched++;
                } else {
                    g_pen_diag.refused++;
                }
                prev = pending;
                have_prev = true;
                in_range = (pending.range != 0);
                in_touch = (pending.touch != 0);
                last_move_ms = now_ms;
            }
        }

        usleep(in_touch ? 4000 : (in_range ? 8000 : 20000));
    }
    return NULL;
}

static void *
sensors_thread(void *unused)
{
    (void)unused;
    pthread_setname_np("LiuqinSensorsHID");
    g_diag.stage = 2;
    push_diag();

    /* Give backboardd a brief moment to initialize its HID server before resolving/opening. */
    usleep(500000);

    if (!resolve_symbols()) {
        g_diag.last_err = ENOENT;
        push_diag();
        return NULL;
    }
    g_diag.stage = 3;
    push_diag();

    IOHIDEventSystemClientRef client = NULL;
    IOHIDServiceClientRef held = NULL, als = NULL, accel = NULL;
    const int types[] = {HID_CLIENT_SIMPLE, HID_CLIENT_RATE_CONTROLLED};

    for (unsigned i = 0; i < 2 && !accel; ++i) {
        client = pIOHIDEventSystemClientCreateWithType(NULL, types[i], NULL);
        if (!client) continue;
        g_diag.stage = 4;
        push_diag();

        dispatch_queue_t q = dispatch_queue_create("org.liuqin.sensors.hid", NULL);
        if (!q) {
            CFRelease(client);
            client = NULL;
            continue;
        }
        pIOHIDEventSystemClientScheduleWithDispatchQueue(client, q);
        dispatch_release(q);

        /* IMPORTANT: create DeviceOrientation {0x20, 0x8a} FIRST so CoreMotion's
         * CLOrientationNotifier never sees Accelerometer without Orientation. */
        if (pIOHIDEventCreateDeviceOrientationEventWithUsage && pIOHIDEventCreateVendorDefinedEvent && !held) {
            held = make_service(client, "Liuqin device orientation", HID_PAGE_SENSOR, HID_USAGE_DEVICE_ORIENTATION);
        }
        if (pIOHIDEventCreateAmbientLightSensorEvent && !als) {
            als = make_service(client, "Liuqin ambient light", HID_PAGE_APPLE_VENDOR, HID_USAGE_AMBIENT_LIGHT);
        }
        accel = make_service(client, "Liuqin accelerometer", HID_PAGE_APPLE_VENDOR, HID_USAGE_ACCELEROMETER);
        if (!accel) {
            if (als) { pIOHIDVirtualServiceClientRemove(als); CFRelease(als); als = NULL; }
            if (held) { pIOHIDVirtualServiceClientRemove(held); CFRelease(held); held = NULL; }
            CFRelease(client);
            client = NULL;
        }
    }

    g_diag.opened_mask = (held ? 1 : 0) | (accel ? 2 : 0) | (als ? 4 : 0);
    if (!accel) {
        g_diag.last_err = ETIMEDOUT;
        push_diag();
        os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: failed to open virtual HID services");
        return NULL;
    }
    g_diag.stage = 5;
    push_diag();
    os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: opened services mask=0x%x", g_diag.opened_mask);

    if (client && pIOHIDEventCreateDigitizerEvent) {
        CFRetain(client);
        pthread_t pen_th;
        if (pthread_create(&pen_th, NULL, pen_thread, (void *)client) == 0) {
            pthread_detach(pen_th);
        } else {
            CFRelease(client);
        }
    }

    uint32_t last_accel_seq = 0;
    uint32_t last_als_seq = 0;
    int last_held = -1;
    bool running_marked = false;

    int slpi_mib[4] = {0, 0, 0, 0};
    size_t slpi_mib_len = 4;
    bool has_slpi_mib = (sysctlnametomib(LIUQIN_SLPI_SAMPLE_SYSCTL, slpi_mib, &slpi_mib_len) == 0);

    for (;;) {
        struct liuqin_slpi_sample s;
        size_t len = sizeof(s);
        int sr = has_slpi_mib
            ? sysctl(slpi_mib, (u_int)slpi_mib_len, &s, &len, NULL, 0)
            : sysctlbyname(LIUQIN_SLPI_SAMPLE_SYSCTL, &s, &len, NULL, 0);
        if (sr != 0 || len != sizeof(s)) {
            if (!has_slpi_mib) {
                slpi_mib_len = 4;
                has_slpi_mib = (sysctlnametomib(LIUQIN_SLPI_SAMPLE_SYSCTL, slpi_mib, &slpi_mib_len) == 0);
            }
            g_diag.last_err = errno ? errno : EIO;
            usleep(100000);
            continue;
        }

        if (!running_marked && s.stage >= 33) {
            running_marked = true;
            g_diag.stage = 6;
            push_diag();
        }

        /* Ambient Light Sensor */
        if (als && pIOHIDEventCreateAmbientLightSensorEvent && s.als_seq != last_als_seq && s.als_seq != 0) {
            last_als_seq = s.als_seq;
            uint64_t ts = s.als_time ? s.als_time : mach_absolute_time();
            uint32_t lux = (s.als_mlux > 0) ? (((uint32_t)s.als_mlux + 500u) / 1000u) : 0u;
            IOHIDEventRef lev = pIOHIDEventCreateAmbientLightSensorEvent(NULL, ts, lux, 0);
            if (lev) {
                pIOHIDEventSetIntegerValue(lev, FIELD_IS_BUILT_IN, 1);
                if (pIOHIDVirtualServiceClientDispatchEvent(als, lev)) {
                    g_diag.als_sent++;
                } else {
                    g_diag.refused++;
                }
                CFRelease(lev);
            }
        }

        /* Accelerometer + DeviceOrientation */
        if (s.accel_seq != last_accel_seq && s.accel_seq != 0) {
            last_accel_seq = s.accel_seq;
            uint64_t ts = s.accel_time ? s.accel_time : mach_absolute_time();
            const double inv_g = 1.0 / 9806.65;
            /* Android (+X right, +Y up, +Z out) -> iOS (-X, -Y, -Z in g) */
            const double x = -(double)s.ax * inv_g;
            const double y = -(double)s.ay * inv_g;
            const double z = -(double)s.az * inv_g;

            IOHIDEventRef aev = pIOHIDEventCreateAccelerometerEvent(NULL, ts, x, y, z, 0);
            if (aev) {
                pIOHIDEventSetIntegerValue(aev, FIELD_IS_BUILT_IN, 1);
                if (pIOHIDVirtualServiceClientDispatchEvent(accel, aev)) {
                    g_diag.accel_sent++;
                } else {
                    g_diag.refused++;
                }
                CFRelease(aev);
            }

            const int now_held = held_orientation(x, y, z);
            const bool force_emit = __atomic_exchange_n(&g_reemit_orient, false, __ATOMIC_ACQ_REL);
            if (now_held != 0 && (now_held != last_held || force_emit)) {
                __atomic_store_n(&g_current_orient, now_held, __ATOMIC_RELEASE);
                Boolean sent = false;
                if (held) {
                    IOHIDEventRef turned = make_orient_event(now_held, ts);
                    if (turned) {
                        sent = pIOHIDVirtualServiceClientDispatchEvent(held, turned);
                        CFRelease(turned);
                        if (sent) {
                            g_diag.orient_sent++;
                        } else {
                            g_diag.refused++;
                        }
                    }
                }
                if (now_held != last_held) {
                    deliver_cm_orientation(now_held);
                }
                os_log_error(OS_LOG_DEFAULT, "LiuqinSensorsHID: orientation %d -> %d sent=%d force=%d cm=%d",
                    last_held, now_held, (int)sent, (int)force_emit, (int)g_cm_active);
                last_held = now_held;
                g_diag.last_orient = now_held;
                push_diag();
            }
        }

        usleep(50000); /* 20 Hz poll for 10 Hz SLPI stream */
    }
    return NULL;
}

__attribute__((constructor))
static void
liuqin_sensors_hid_ctor(void)
{
    const char *prog = getprogname();
    if (!prog || strcmp(prog, "backboardd") != 0) {
        return;
    }
    g_diag.stage = 1;
    push_diag();
    install_coremotion_hooks();
    install_metal_rotation_hook();
    install_stylus_attr_hooks();
    pthread_t th;
    if (pthread_create(&th, NULL, sensors_thread, NULL) == 0) {
        pthread_detach(th);
    } else {
        g_diag.last_err = errno ? errno : EAGAIN;
        push_diag();
    }
}
