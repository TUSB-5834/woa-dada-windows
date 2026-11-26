/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SENSORS_PROTO_H
#define DADA_SENSORS_PROTO_H

#include "abi.h"

typedef struct {
    const ds_u8 *At;
    const ds_u8 *End;
} DADA_SEE_PB;

typedef struct {
    ds_u32 Bits[6];
    ds_u32 Count;
    ds_u32 Status;
} DADA_SEE_MEASUREMENT;

typedef struct {
    ds_u32 LuxBits;
    ds_u32 ChBits[4];
    ds_u32 HasChannels;
    ds_u32 Status;
} DADA_SEE_LIGHT_EVENT;

enum {
    DADA_SEE_FORMAT_FLOATS = 0,      /* Packed float vector + status varint */
    DADA_SEE_FORMAT_LIGHT = 1,       /* Xiaomi 15 ambient_light (1..16 floats; [0]=lux, 16-float [2]=current_bk) */
    DADA_SEE_FORMAT_GRAVITY = 2      /* sns_gravity_event: tag 1 gravity[3] + tag 2 lin_accel[3] + tag 3 status */
};

/* Xiaomi 15 (dada) sns_tcs3720_fb OEM configuration protocol (adsp.b33 sns_oem_config_fields @ 0xb21053a0). */
#define DADA_SEE_MSGID_OEM_CONFIG     2048u
#define DADA_SEE_OEM_CONFIG_BACKLIGHT 5u

/* Xiaomi 15 sns_tcs3720_fb SUIDs from adsp.b33 .rodata @ 0xb219d800..0xb219d81f. */
#define DADA_TCS3720_ALS_ONCHANGE_SUID_LO  0x0f4f43fa1c39c89fULL
#define DADA_TCS3720_ALS_ONCHANGE_SUID_HI  0xc2d1027d4ce4a28dULL
#define DADA_TCS3720_ALS_STREAM_SUID_LO    0xef49dfb91c177728ULL
#define DADA_TCS3720_ALS_STREAM_SUID_HI    0x57069a9c48dd76bdULL

int DadaSeeVar(DADA_SEE_PB *p, ds_u64 *v);
int DadaSeeField(DADA_SEE_PB *p, ds_u32 *tag, DADA_SEE_PB *data, ds_u64 *value);
int DadaSeeMeasurement(DADA_SEE_PB payload, ds_u32 format, ds_u32 count, int required, DADA_SEE_MEASUREMENT *m);
int DadaSeeDecodeLightEvent(DADA_SEE_PB payload, int is_streaming_513, DADA_SEE_LIGHT_EVENT *out);
ds_u32 DadaSeeEncodeOemBacklight(ds_u32 backlight, ds_u8 *out, ds_u32 cap);
ds_i32 DadaSeeScaled(ds_u32 bits, ds_u32 scale, ds_u32 limit);
int DadaSeeQuaternion(const ds_u32 *bits, ds_i32 *q);
ds_i32 DadaSeeSimpleOrientationFromAccel(const ds_u32 *bits);
void DadaSeeApplyAxisSign(ds_i32 *xyz, ds_u32 sign_mask);
ds_u64 DadaFastrpcEncodePageAddr(ds_u64 phys_addr, ds_u32 page_offset);

#endif
