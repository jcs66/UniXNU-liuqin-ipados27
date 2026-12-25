// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared ABI between kernel SlpiProbe/SlpiSysctl and userspace LiuqinSensorsHID.dylib.
#ifndef LIUQIN_SENSORS_ABI_H
#define LIUQIN_SENSORS_ABI_H

#include <stdint.h>

#define LIUQIN_SLPI_SAMPLE_SYSCTL "kern.liuqin_slpi_sample"
#define LIUQIN_SLPI_DIAG_SYSCTL   "kern.liuqin_slpi_hid_diag"

struct liuqin_slpi_sample {
    uint64_t accel_time;  /* mach_absolute_time() when accel updated */
    uint64_t als_time;    /* mach_absolute_time() when ALS updated */
    uint32_t accel_seq;   /* increments on every SLPI accel sample */
    uint32_t als_seq;     /* increments on every SLPI ALS sample */
    int32_t  ax;          /* milli-m/s^2 (Android +X right) */
    int32_t  ay;          /* milli-m/s^2 (Android +Y up) */
    int32_t  az;          /* milli-m/s^2 (Android +Z out of screen) */
    int32_t  als_mlux;    /* milli-lux */
    int32_t  stage;       /* SLPI stage (33 = live streaming) */
    int32_t  err;         /* SLPI error code */
};

struct liuqin_slpi_hid_diag {
    int32_t  stage;       /* 1=ctor, 2=thread, 3=symbols, 4=client, 5=opened, 6=running */
    int32_t  opened_mask; /* bit0=orient, bit1=accel, bit2=als */
    int32_t  last_orient; /* 0..6: 1=portrait, 2=upside-down, 3=landL, 4=landR, 5=faceUp, 6=faceDown */
    int32_t  orient_sent; /* orientation events dispatched */
    int32_t  accel_sent;  /* accelerometer events dispatched */
    int32_t  als_sent;    /* ambient light events dispatched */
    int32_t  refused;     /* dispatch failures */
    int32_t  last_err;    /* last errno or failure code */
};

#define LIUQIN_SLPI_PEN_SYSCTL      "kern.liuqin_slpi_pen"
#define LIUQIN_SLPI_PEN_DIAG_SYSCTL "kern.liuqin_slpi_pen_diag"
#define LIUQIN_PEN_RING_CAP         32
#define LIUQIN_PEN_FLAG_TILT_VALID  (1u << 0)

struct liuqin_pen_sample {
    uint64_t time;      /* mach_absolute_time() */
    uint32_t seq;       /* monotonic counter (starts at 1) */
    int32_t  x;         /* 0..17999 (portrait panel coordinates) */
    int32_t  y;         /* 0..28799 (portrait panel coordinates) */
    uint16_t pressure;  /* 0..4095 */
    int8_t   tilt_x;    /* -90..90 deg */
    int8_t   tilt_y;    /* -90..90 deg */
    uint8_t  range;     /* 0 or 1 */
    uint8_t  touch;     /* 0 or 1 */
    uint8_t  buttons;   /* bit0=btn1, bit1=btn2 */
    uint8_t  flags;     /* LIUQIN_PEN_FLAG_TILT_VALID */
};

struct liuqin_pen_batch {
    uint32_t write_seq;
    uint32_t count;
    struct liuqin_pen_sample entries[LIUQIN_PEN_RING_CAP];
};

struct liuqin_pen_hid_diag {
    uint32_t stage;      /* 1=thread, 2=opened, 3=streaming */
    uint32_t dispatched; /* total stylus HID events dispatched */
    uint32_t refused;    /* dispatch failures */
    uint32_t polar_api;  /* 1 if PolarOrientation API resolved */
};

#endif /* LIUQIN_SENSORS_ABI_H */
