/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "proto.h"

#ifdef _KERNEL_MODE
#define ds_memcpy RtlCopyMemory
#define ds_memset RtlZeroMemory
#else
#include <string.h>
#define ds_memcpy memcpy
#define ds_memset(p, n) memset((p), 0, (n))
#endif

int DadaSeeVar(DADA_SEE_PB *p, ds_u64 *v) {
    *v = 0;
    for (ds_u32 s = 0; s < 64; s += 7) {
        if (p->At == p->End) return 0;
        ds_u8 b = *p->At++;
        if (s == 63 && b > 1) return 0;
        *v |= (ds_u64)(b & 127u) << s;
        if (!(b & 128u)) return 1;
    }
    return 0;
}

int DadaSeeField(DADA_SEE_PB *p, ds_u32 *tag, DADA_SEE_PB *data, ds_u64 *value) {
    ds_u64 key = 0, n = 0;
    if (!DadaSeeVar(p, &key) || !(key >> 3) || key > 0xffffffffULL) return 0;
    *tag = (ds_u32)(key >> 3);
    data->At = data->End = 0;
    *value = 0;
    switch (key & 7u) {
    case 0:
        return DadaSeeVar(p, value);
    case 1:
        n = 8;
        break;
    case 2:
        if (!DadaSeeVar(p, &n)) return 0;
        break;
    case 5:
        n = 4;
        break;
    default:
        return 0;
    }
    if (n > (ds_u64)(p->End - p->At)) return 0;
    data->At = p->At;
    data->End = p->At + (size_t)n;
    p->At = data->End;
    if ((key & 7u) != 2) ds_memcpy(value, data->At, (size_t)n);
    return 1;
}

int DadaSeeMeasurement(DADA_SEE_PB payload, ds_u32 format, ds_u32 count, int required, DADA_SEE_MEASUREMENT *m) {
    ds_memset(m, sizeof(*m));
    ds_u32 tag = 0;
    ds_u64 value = 0;
    DADA_SEE_PB data;
    while (payload.At < payload.End) {
        if (!DadaSeeField(&payload, &tag, &data, &value)) return 0;
        if (tag == 1 && data.At) {
            size_t bytes = (size_t)(data.End - data.At);
            if (format == DADA_SEE_FORMAT_LIGHT) {
                /* Xiaomi 15 sns_tcs3720_fb (tcs3720_generate_als_response) emits 16-float (64-byte)
                 * msg_id=1025 events with [0]=lux, [1]=lux/scale, [2]=current_bk, [3]=boled_lux,
                 * [4..7]=scale_ch0..3, [8..10]=raw C/R/G. Also accept standard 1..4 float ALS events.
                 * Ignore only pre-BACKLIGHT=0 BOLED-gated zero placeholders (64B with current_bk!=0 and lux==0). */
                if (bytes >= 4 && bytes <= 64 && !(bytes & 3u)) {
                    if (bytes == 64) {
                        ds_u32 lux_bits = 0, bk_bits = 0, boled_bits = 0;
                        ds_memcpy(&lux_bits, data.At, 4);
                        ds_memcpy(&bk_bits, data.At + 8, 4);
                        ds_memcpy(&boled_bits, data.At + 12, 4);
                        if ((bk_bits & 0x7fffffffu) != 0 &&
                            (lux_bits & 0x7fffffffu) == 0 &&
                            (boled_bits & 0x7fffffffu) == 0) {
                            return 0;
                        }
                    }
                    ds_memcpy(m->Bits, data.At, 4);
                    m->Count = 1;
                } else {
                    return 0;
                }
            } else if (bytes && !(bytes & 3u) && bytes / 4 <= 6 - m->Count) {
                ds_memcpy(m->Bits + m->Count, data.At, bytes);
                m->Count += (ds_u32)(bytes / 4);
            }
        }
        if (format == DADA_SEE_FORMAT_GRAVITY && tag == 2 && data.At && (data.End - data.At) == 12) {
            ds_memcpy(m->Bits + 3, data.At, 12);
            m->Count = 6;
        } else if ((tag == 2 || (format == DADA_SEE_FORMAT_GRAVITY && tag == 3)) && !data.At) {
            m->Status = (ds_u32)value;
        }
    }
    if (m->Status > 3 || m->Count != count || (required && !m->Status)) return 0;
    for (ds_u32 i = 0; i < count; i++) {
        if ((m->Bits[i] & 0x7f800000u) == 0x7f800000u) return 0; /* Reject NaN/Inf */
    }
    return 1;
}

int DadaSeeDecodeLightEvent(DADA_SEE_PB payload, int is_streaming_513, DADA_SEE_LIGHT_EVENT *out) {
    if (!out) return 0;
    ds_memset(out, sizeof(*out));
    ds_u32 tag = 0, got_vec = 0;
    ds_u64 value = 0;
    DADA_SEE_PB data;
    while (payload.At < payload.End) {
        if (!DadaSeeField(&payload, &tag, &data, &value)) return 0;
        if (tag == 1 && data.At) {
            size_t bytes = (size_t)(data.End - data.At);
            if (bytes < 4 || bytes > 64 || (bytes & 3u)) return 0;
            if (is_streaming_513 && bytes == 64) {
                /* Xiaomi 15 sns_tcs3720_fb ALS STREAMING (sensor_type=2, req_id=513) packs live
                 * normalized [C_norm, R_norm, G_norm, B_norm] into float[4..7] (offsets 16..31). */
                ds_memcpy(&out->LuxBits, data.At, 4);
                ds_memcpy(out->ChBits, data.At + 16, 16);
                out->HasChannels = 1u;
            } else {
                if (bytes == 64) {
                    ds_u32 lux_bits = 0, bk_bits = 0, boled_bits = 0;
                    ds_memcpy(&lux_bits, data.At, 4);
                    ds_memcpy(&bk_bits, data.At + 8, 4);
                    ds_memcpy(&boled_bits, data.At + 12, 4);
                    if ((bk_bits & 0x7fffffffu) != 0 &&
                        (lux_bits & 0x7fffffffu) == 0 &&
                        (boled_bits & 0x7fffffffu) == 0) {
                        return 0;
                    }
                }
                ds_memcpy(&out->LuxBits, data.At, 4);
            }
            got_vec = 1u;
        } else if (tag == 2 && !data.At) {
            out->Status = (ds_u32)value;
        }
    }
    if (!got_vec || out->Status == 0 || out->Status > 3u) return 0;
    if (out->HasChannels) {
        for (ds_u32 i = 0; i < 4u; i++) {
            if ((out->ChBits[i] & 0x7f800000u) == 0x7f800000u || (out->ChBits[i] & 0x80000000u)) return 0;
        }
    } else {
        if ((out->LuxBits & 0x7f800000u) == 0x7f800000u || (out->LuxBits & 0x80000000u)) return 0;
    }
    return 1;
}

ds_i32 DadaSeeScaled(ds_u32 bits, ds_u32 scale, ds_u32 limit) {
    ds_u32 exp = (bits >> 23) & 255u;
    if (exp == 0) return 0;
    ds_i32 shift = 166 - (ds_i32)exp;
    ds_u64 n = (ds_u64)((bits & 0x7fffffu) | 0x800000u) * scale;
    n = shift >= 64 ? 0 : shift > 0 ? (n >> shift) : (ds_u64)limit;
    if (n > limit) n = limit;
    ds_i32 value = (ds_i32)n;
    return (bits >> 31) ? -value : value;
}

int DadaSeeQuaternion(const ds_u32 *bits, ds_i32 *q) {
    ds_i64 norm = 0;
    for (ds_u32 i = 0; i < 4; i++) {
        ds_u32 b = bits[(i + 3) % 4];
        ds_u32 mag = b & 0x7fffffffu;
        if (mag > 0x3f810000u) return 0;
        ds_u32 exp = (b >> 23) & 255u;
        ds_i32 value = 0;
        if (exp != 0) {
            ds_i32 shift = 150 - (ds_i32)exp;
            ds_u64 n = (ds_u64)((b & 0x7fffffu) | 0x800000u) * 1000000ULL;
            n = shift >= 64 ? 0 : shift > 0 ? (n >> shift) : 1000000ULL;
            if (n > 1000000ULL) n = 1000000ULL;
            value = (b >> 31) ? -(ds_i32)n : (ds_i32)n;
        }
        q[i] = value;
        norm += (ds_i64)value * value;
    }
    return norm >= 500000000000LL && norm <= 1500000000000LL;
}

ds_i32 DadaSeeSimpleOrientationFromAccel(const ds_u32 *bits) {
    ds_u32 axis = 0;
    for (ds_u32 j = 1; j < 3; j++) {
        if ((bits[j] & 0x7fffffffu) > (bits[axis] & 0x7fffffffu)) axis = j;
    }
    /* Require dominant axis >= 7.5 m/s^2 (0x40f00000 = 7.5f) to avoid jitter near 45 deg. */
    if ((bits[axis] & 0x7fffffffu) < 0x40f00000u) return -1;
    ds_u32 negative = bits[axis] >> 31;
    if (axis == 1) return (ds_i32)(negative * 2u);       /* +Y -> 0 (NotRotated), -Y -> 2 (Rotated180) */
    if (axis == 0) return (ds_i32)(1u + negative * 2u);  /* +X -> 1 (90 CCW),     -X -> 3 (270 CCW)    */
    return (ds_i32)(4u + negative);                      /* +Z -> 4 (Faceup),     -Z -> 5 (Facedown)   */
}

void DadaSeeApplyAxisSign(ds_i32 *xyz, ds_u32 sign_mask) {
    if (sign_mask & 1u) xyz[0] = -xyz[0];
    if (sign_mask & 2u) xyz[1] = -xyz[1];
    if (sign_mask & 4u) xyz[2] = -xyz[2];
}

ds_u32 DadaSeeEncodeOemBacklight(ds_u32 backlight, ds_u8 *out, ds_u32 cap) {
    /* Xiaomi 15 sns_oem_config: tag 1 (0x08) = config_type (5 = BACKLIGHT), tag 9 (0x48) = backlight varint. */
    ds_u8 tmp[8];
    ds_u32 n = 0;
    tmp[n++] = 0x08u;
    tmp[n++] = (ds_u8)DADA_SEE_OEM_CONFIG_BACKLIGHT;
    tmp[n++] = 0x48u;
    do {
        ds_u8 b = (ds_u8)(backlight & 0x7fu);
        backlight >>= 7;
        if (backlight) b |= 0x80u;
        tmp[n++] = b;
    } while (backlight);
    if (!out || cap < n) return 0;
    ds_memcpy(out, tmp, n);
    return n;
}

ds_u64 DadaFastrpcEncodePageAddr(ds_u64 phys_addr, ds_u32 page_offset) {
    return ((phys_addr + (page_offset & ~0xfffu)) & 0xffffffffULL) | DADA_FASTRPC_SID_OFFSET;
}
