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

enum {
    DADA_SEE_FORMAT_FLOATS = 0,      /* Packed float vector + status varint */
    DADA_SEE_FORMAT_LIGHT = 1,       /* Standard sns_std_sensor_event for ambient_light (1..3 floats; [0]=lux) */
    DADA_SEE_FORMAT_GRAVITY = 2      /* sns_gravity_event: tag 1 gravity[3] + tag 2 lin_accel[3] + tag 3 status */
};

int DadaSeeVar(DADA_SEE_PB *p, ds_u64 *v);
int DadaSeeField(DADA_SEE_PB *p, ds_u32 *tag, DADA_SEE_PB *data, ds_u64 *value);
int DadaSeeMeasurement(DADA_SEE_PB payload, ds_u32 format, ds_u32 count, int required, DADA_SEE_MEASUREMENT *m);
ds_i32 DadaSeeScaled(ds_u32 bits, ds_u32 scale, ds_u32 limit);
int DadaSeeQuaternion(const ds_u32 *bits, ds_i32 *q);
ds_i32 DadaSeeSimpleOrientationFromAccel(const ds_u32 *bits);
void DadaSeeApplyAxisSign(ds_i32 *xyz, ds_u32 sign_mask);
ds_u64 DadaFastrpcEncodePageAddr(ds_u64 phys_addr, ds_u32 page_offset);

#endif
