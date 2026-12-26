/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Internal definitions for Xiaomi 15 (dada) 4-camera AVStream minidriver.
 */
#pragma once

#include <ntifs.h>
#include <windef.h>
#include <ks.h>
#include <ksmedia.h>
#include <acpitabl.h>
#include "../abi.h"

/* Lens identifiers matching DADA_ISP_SENSOR_* in ../abi.h */
#define DADA_CAM_LENS_WIDE      DADA_ISP_SENSOR_WIDE_OVX9100   /* 0: OVX9100, Back, 90 deg */
#define DADA_CAM_LENS_TELE3X    DADA_ISP_SENSOR_TELE_S5KJN5    /* 1: S5KJN5,  Back, 90 deg */
#define DADA_CAM_LENS_ULTRA     DADA_ISP_SENSOR_ULTRA_S5KJN1   /* 2: S5KJN1,  Back, 90 deg */
#define DADA_CAM_LENS_FRONT     DADA_ISP_SENSOR_FRONT_OV32B40  /* 3: OV32B40, Front, 270 deg */
#define DADA_CAM_LENS_COUNT     DADA_ISP_SENSOR_MAX_COUNT      /* 4 */

/* Pin indices in per-lens KSPIN_DESCRIPTOR_EX arrays */
#define DADA_CAM_PIN_CAPTURE    0u
#define DADA_CAM_PIN_STILL      1u
#define DADA_CAM_PIN_COUNT      2u

/* Unique filter ReferenceGuids matching dada_cam_avstream.inf */
/* Wide:   {8A4F1C01-7D2B-4E9A-B101-444144414301} */
#define STATIC_DADA_CAM_REF_WIDE \
    0x8a4f1c01, 0x7d2b, 0x4e9a, 0xb1, 0x01, 0x44, 0x41, 0x44, 0x41, 0x43, 0x01
/* Tele3x: {8A4F1C02-7D2B-4E9A-B101-444144414302} */
#define STATIC_DADA_CAM_REF_TELE3X \
    0x8a4f1c02, 0x7d2b, 0x4e9a, 0xb1, 0x01, 0x44, 0x41, 0x44, 0x41, 0x43, 0x02
/* Ultra:  {8A4F1C03-7D2B-4E9A-B101-444144414303} */
#define STATIC_DADA_CAM_REF_ULTRA \
    0x8a4f1c03, 0x7d2b, 0x4e9a, 0xb1, 0x01, 0x44, 0x41, 0x44, 0x41, 0x43, 0x03
/* Front:  {8A4F1C04-7D2B-4E9A-B101-444144414304} */
#define STATIC_DADA_CAM_REF_FRONT \
    0x8a4f1c04, 0x7d2b, 0x4e9a, 0xb1, 0x01, 0x44, 0x41, 0x44, 0x41, 0x43, 0x04

/* NV12 & L8 FourCC/formats and frame timing (100-ns units) */
#define DADA_NV12_FOURCC        0x3231564Eu /* 'NV12' */
#define STATIC_DADA_NV12_SUBTYPE \
    0x3231564e, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71

#define DADA_L8_FOURCC          0x00000032u /* D3DFMT_L8 (50) */
#define STATIC_DADA_L8_SUBTYPE \
    0x00000032, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71
#define DADA_L8_SIZE(w, h)      ((ULONG)((ULONGLONG)(w) * (ULONGLONG)(h)))

#define DADA_CAM_FPS_DEFAULT    30u
#define DADA_CAM_INTERVAL_60FPS 166666LL    /* ~60.0002 fps in 100ns units */
#define DADA_CAM_INTERVAL_30FPS 333333LL    /* ~30.00003 fps in 100ns units */
#define DADA_CAM_INTERVAL_15FPS 666666LL    /* ~15.00002 fps in 100ns units */
#define DADA_CAM_INTERVAL_12FPS 833333LL    /* ~12.00000 fps in 100ns units */
#define DADA_CAM_INTERVAL_10FPS 1000000LL   /* 10.0 fps in 100ns units */
#define DADA_CAM_INTERVAL_MIN   166666LL    /* 60 fps max rate */
#define DADA_CAM_INTERVAL_MAX   1000000LL   /* 10 fps min rate */

#define DADA_NV12_SIZE(w, h)    ((ULONG)(((ULONGLONG)(w) * (ULONGLONG)(h) * 3ULL) / 2ULL))
#define DADA_CAM_MIN_FRAME_BYTES DADA_NV12_SIZE(640u, 480u)
#define DADA_CAM_MAX_FRAME_BYTES DADA_NV12_SIZE(8192u, 6144u) /* 75,497,472 B (50MP NV12); covers 8K (49,766,400 B) */

/* Pool tags & struct magic guards (ks.sys initializes pin->Context = filter->Context
 * before calling AVStrMiniPinSetDataFormat / AVStrMiniPinCreate) */
#define DADA_TAG_DEV            'vDaD'
#define DADA_TAG_FLT            'fDaD'
#define DADA_TAG_PIN            'pDaD'
#define DADA_TAG_BUF            'bDaD'
#define DADA_AVSTREAM_FLT_MAGIC 0x46414444u /* 'DDAF' */
#define DADA_AVSTREAM_PIN_MAGIC 0x50414444u /* 'DDAP' */

/* Backend open & busy handoff retry parameters */
#define DADA_BACKEND_OPEN_RETRIES   5u
#define DADA_BACKEND_RETRY_DELAY_MS 100LL
#define DADA_STREAM_BUSY_RETRIES    6u
#define DADA_STREAM_BUSY_DELAY_MS   35LL

/* Exposure / WB / VCM mapping constants */
#define DADA_EXP_EV_MIN         (-11)
#define DADA_EXP_EV_MAX         (1)
#define DADA_EXP_EV_DEFAULT     (-5)

#define DADA_WB_KELVIN_MIN      2800L
#define DADA_WB_KELVIN_MAX      6500L
#define DADA_WB_KELVIN_DEFAULT  4800L
#define DADA_WB_KELVIN_STEP     100L

typedef struct _DADA_CAM_LENS_META {
    ULONG       LensId;
    const GUID *RefGuid;
    PCWSTR      RefGuidString;
    PCWSTR      FriendlyName;
    BOOLEAN     IsFront;
    BOOLEAN     HasAf;
    BOOLEAN     HasFlash;
    ULONG       VcmMaxDac;
    ULONG       VcmDefaultDac;
} DADA_CAM_LENS_META;

typedef struct _DADA_AVSTREAM_DEVICE {
    PKSDEVICE        KsDevice;
    volatile LONG    Online;
    volatile LONG    FlashActive;
    volatile LONG    StillBusy;
    volatile LONG    HighResTimerRefs;
    BOOLEAN          DiagnosticSensorCameraEnabled;
    PKSFILTERFACTORY FrontFilterFactory;
    UNICODE_STRING   SensorCamSymLink;
    KMUTEX           StreamTransitionMutex;
    KMUTEX           PinListMutex;
    LIST_ENTRY       ActivePins;
    KMUTEX           CtrlMutex;
    HANDLE           CtrlHandle;
    PVOID            TargetNotifyEntry;
} DADA_AVSTREAM_DEVICE;

typedef struct _DADA_AVSTREAM_FILTER {
    ULONG                 Magic;
    ULONG                 LensId;
    PKSDEVICE             KsDevice;
    DADA_AVSTREAM_DEVICE *DevCtx;
    LONG                  LastExpEv;
    ULONG                 LastExpAuto;
    ULONG                 LastFocusDac;
    ULONG                 LastFocusAuto;
    LONG                  LastWbKelvin;
    ULONG                 LastWbAuto;
    ULONG                 LastFlashMode;
    ULONG                 LastTorchMode;
    LONG                  VideoControlMode[DADA_CAM_PIN_COUNT];
    ULONGLONG             PhotoModeFlags;
    ULONG                 PhotoHistoryFrames;
    ULONGLONG             FaceAuthMode;
} DADA_AVSTREAM_FILTER;

typedef struct _DADA_AVSTREAM_PIN {
    ULONG                 Magic;
    LIST_ENTRY            ListEntry;
    BOOLEAN               InDeviceList;
    BOOLEAN               IsStill;
    BOOLEAN               IsL8;
    BOOLEAN               HighResTimerHeld;
    KMUTEX                StreamMutex;
    ULONG                 LensId;
    PKSDEVICE             KsDevice;
    DADA_AVSTREAM_DEVICE *DevCtx;
    DADA_AVSTREAM_FILTER *FilterCtx;
    ULONG                 Width;
    ULONG                 Height;
    ULONG                 FrameBytes;
    LONGLONG              FrameInterval;
    ULONG                 Fps;
    HANDLE                StreamFile;
    ULONG                 StreamHandle;
    ULONG                 BackendWidth;
    ULONG                 BackendHeight;
    ULONG                 BackendStride;
    ULONG                 BackendFrameBytes;
    PUCHAR                IoBuf;
    ULONG                 IoBufBytes;
    ULONGLONG             StartedTime;
    ULONGLONG             DueTime;
    LONG                  FramesDelivered;
    ULONG                 ConsecutiveErrors;
    KSSTATE               PinState;
    volatile LONG         Preempted;
    volatile LONG         Closing;
} DADA_AVSTREAM_PIN;
