/* SPDX-License-Identifier: GPL-2.0-only */
/* Freestanding SHA-512, HMAC-SHA512, fscrypt v2 HKDF, and AES-256-CTS-CBC. */

#include "fscrypt_lite.h"

/* Freestanding memory helpers (avoid pulling CRT headers). */
static void FlZero(void *Ptr, size_t Len)
{
    volatile uint8_t *p = (volatile uint8_t *)Ptr;
    while (Len--) {
        *p++ = 0;
    }
}

static void FlCopy(void *Dst, const void *Src, size_t Len)
{
    uint8_t *d = (uint8_t *)Dst;
    const uint8_t *s = (const uint8_t *)Src;
    while (Len--) {
        *d++ = *s++;
    }
}

/* ============================ SHA-512 ============================ */

static const uint64_t Sha512K[80] = {
    0x428a2f98d728ae22ULL, 0x7137449123ef65cdULL, 0xb5c0fbcfec4d3b2fULL, 0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL, 0x59f111f1b605d019ULL, 0x923f82a4af194f9bULL, 0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL, 0x12835b0145706fbeULL, 0x243185be4ee4b28cULL, 0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL, 0x80deb1fe3b1696b1ULL, 0x9bdc06a725c71235ULL, 0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL, 0xefbe4786384f25e3ULL, 0x0fc19dc68b8cd5b5ULL, 0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL, 0x4a7484aa6ea6e483ULL, 0x5cb0a9dcbd41fbd4ULL, 0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL, 0xa831c66d2db43210ULL, 0xb00327c898fb213fULL, 0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL, 0xd5a79147930aa725ULL, 0x06ca6351e003826fULL, 0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL, 0x2e1b21385c26c926ULL, 0x4d2c6dfc5ac42aedULL, 0x53380d139d95b3dfULL,
    0x650a73548baf63deULL, 0x766a0abb3c77b2a8ULL, 0x81c2c92e47edaee6ULL, 0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL, 0xa81a664bbc423001ULL, 0xc24b8b70d0f89791ULL, 0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL, 0xd69906245565a910ULL, 0xf40e35855771202aULL, 0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL, 0x1e376c085141ab53ULL, 0x2748774cdf8eeb99ULL, 0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL, 0x4ed8aa4ae3418acbULL, 0x5b9cca4f7763e373ULL, 0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL, 0x78a5636f43172f60ULL, 0x84c87814a1f0ab72ULL, 0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL, 0xa4506cebde82bde9ULL, 0xbef9a3f7b2c67915ULL, 0xc67178f2e372532bULL,
    0xca273eceea26619cULL, 0xd186b8c721c0c207ULL, 0xeada7dd6cde0eb1eULL, 0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL, 0x0a637dc5a2c898a6ULL, 0x113f9804bef90daeULL, 0x1b710b35131c471bULL,
    0x28db77f523047d84ULL, 0x32caab7b40c72493ULL, 0x3c9ebe0a15c9bebcULL, 0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL, 0x597f299cfc657e2aULL, 0x5fcb6fab3ad6faecULL, 0x6c44198c4a475817ULL
};

static inline uint64_t Ror64(uint64_t x, unsigned n)
{
    return (x >> n) | (x << (64U - n));
}

typedef struct _SHA512_CTX {
    uint64_t State[8];
    uint64_t TotalLo;
    uint8_t  Buf[128];
    size_t   BufLen;
} SHA512_CTX;

static void Sha512Init(SHA512_CTX *Ctx)
{
    Ctx->State[0] = 0x6a09e667f3bcc908ULL;
    Ctx->State[1] = 0xbb67ae8584caa73bULL;
    Ctx->State[2] = 0x3c6ef372fe94f82bULL;
    Ctx->State[3] = 0xa54ff53a5f1d36f1ULL;
    Ctx->State[4] = 0x510e527fade682d1ULL;
    Ctx->State[5] = 0x9b05688c2b3e6c1fULL;
    Ctx->State[6] = 0x1f83d9abfb41bd6bULL;
    Ctx->State[7] = 0x5be0cd19137e2179ULL;
    Ctx->TotalLo = 0;
    Ctx->BufLen = 0;
}

static void Sha512Compress(SHA512_CTX *Ctx, const uint8_t Block[128])
{
    uint64_t w[80];
    uint64_t a, b, c, d, e, f, g, h;
    unsigned i;

    for (i = 0; i < 16U; i++) {
        const uint8_t *p = Block + (i * 8U);
        w[i] = ((uint64_t)p[0] << 56) | ((uint64_t)p[1] << 48) |
               ((uint64_t)p[2] << 40) | ((uint64_t)p[3] << 32) |
               ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) |
               ((uint64_t)p[6] << 8)  | (uint64_t)p[7];
    }
    for (i = 16U; i < 80U; i++) {
        uint64_t s0 = Ror64(w[i - 15], 1) ^ Ror64(w[i - 15], 8) ^ (w[i - 15] >> 7);
        uint64_t s1 = Ror64(w[i - 2], 19) ^ Ror64(w[i - 2], 61) ^ (w[i - 2] >> 6);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    a = Ctx->State[0]; b = Ctx->State[1]; c = Ctx->State[2]; d = Ctx->State[3];
    e = Ctx->State[4]; f = Ctx->State[5]; g = Ctx->State[6]; h = Ctx->State[7];

    for (i = 0; i < 80U; i++) {
        uint64_t S1 = Ror64(e, 14) ^ Ror64(e, 18) ^ Ror64(e, 41);
        uint64_t ch = (e & f) ^ ((~e) & g);
        uint64_t t1 = h + S1 + ch + Sha512K[i] + w[i];
        uint64_t S0 = Ror64(a, 28) ^ Ror64(a, 34) ^ Ror64(a, 39);
        uint64_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint64_t t2 = S0 + maj;

        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }

    Ctx->State[0] += a; Ctx->State[1] += b; Ctx->State[2] += c; Ctx->State[3] += d;
    Ctx->State[4] += e; Ctx->State[5] += f; Ctx->State[6] += g; Ctx->State[7] += h;
}

static void Sha512Update(SHA512_CTX *Ctx, const void *Data, size_t Len)
{
    const uint8_t *p = (const uint8_t *)Data;
    Ctx->TotalLo += (uint64_t)Len;
    if (Ctx->BufLen > 0) {
        size_t take = 128U - Ctx->BufLen;
        if (take > Len) take = Len;
        FlCopy(Ctx->Buf + Ctx->BufLen, p, take);
        Ctx->BufLen += take;
        p += take;
        Len -= take;
        if (Ctx->BufLen == 128U) {
            Sha512Compress(Ctx, Ctx->Buf);
            Ctx->BufLen = 0;
        }
    }
    while (Len >= 128U) {
        Sha512Compress(Ctx, p);
        p += 128U;
        Len -= 128U;
    }
    if (Len > 0) {
        FlCopy(Ctx->Buf, p, Len);
        Ctx->BufLen = Len;
    }
}

static void Sha512Final(SHA512_CTX *Ctx, uint8_t Out[64])
{
    uint64_t bits = Ctx->TotalLo * 8ULL;
    uint8_t pad = 0x80;
    uint8_t zero = 0x00;
    uint8_t lenBe[16];
    unsigned i;

    Sha512Update(Ctx, &pad, 1);
    while (Ctx->BufLen != 112U) {
        Sha512Update(Ctx, &zero, 1);
    }
    FlZero(lenBe, sizeof(lenBe));
    for (i = 0; i < 8U; i++) {
        lenBe[8U + i] = (uint8_t)(bits >> (56U - i * 8U));
    }
    Sha512Update(Ctx, lenBe, 16);

    for (i = 0; i < 8U; i++) {
        uint64_t s = Ctx->State[i];
        Out[i * 8U + 0] = (uint8_t)(s >> 56);
        Out[i * 8U + 1] = (uint8_t)(s >> 48);
        Out[i * 8U + 2] = (uint8_t)(s >> 40);
        Out[i * 8U + 3] = (uint8_t)(s >> 32);
        Out[i * 8U + 4] = (uint8_t)(s >> 24);
        Out[i * 8U + 5] = (uint8_t)(s >> 16);
        Out[i * 8U + 6] = (uint8_t)(s >> 8);
        Out[i * 8U + 7] = (uint8_t)(s);
    }
}

static void HmacSha512(const uint8_t *Key, size_t KeyLen, const uint8_t *Msg, size_t MsgLen, uint8_t Out[64])
{
    uint8_t kPad[128];
    uint8_t iPad[128];
    uint8_t oPad[128];
    uint8_t inner[64];
    SHA512_CTX ctx;
    unsigned i;

    FlZero(kPad, sizeof(kPad));
    if (KeyLen > 128U) {
        Sha512Init(&ctx);
        Sha512Update(&ctx, Key, KeyLen);
        Sha512Final(&ctx, kPad);
    } else if (KeyLen > 0) {
        FlCopy(kPad, Key, KeyLen);
    }
    for (i = 0; i < 128U; i++) {
        iPad[i] = kPad[i] ^ 0x36U;
        oPad[i] = kPad[i] ^ 0x5CU;
    }

    Sha512Init(&ctx);
    Sha512Update(&ctx, iPad, 128U);
    if (MsgLen > 0) {
        Sha512Update(&ctx, Msg, MsgLen);
    }
    Sha512Final(&ctx, inner);

    Sha512Init(&ctx);
    Sha512Update(&ctx, oPad, 128U);
    Sha512Update(&ctx, inner, 64U);
    Sha512Final(&ctx, Out);

    FlZero(kPad, sizeof(kPad));
    FlZero(iPad, sizeof(iPad));
    FlZero(oPad, sizeof(oPad));
    FlZero(inner, sizeof(inner));
}

static void FscryptHkdfExtract(const uint8_t SwSecret[32], uint8_t Prk[64])
{
    static const uint8_t salt[64] = { 0 };
    HmacSha512(salt, sizeof(salt), SwSecret, 32U, Prk);
}

static void FscryptHkdfExpand(const uint8_t Prk[64], uint8_t Context,
                              const uint8_t *Info, size_t InfoLen,
                              uint8_t *Out, size_t OutLen)
{
    uint8_t msg[32];
    uint8_t digest[64];

    FlZero(msg, sizeof(msg));
    msg[0] = 'f'; msg[1] = 's'; msg[2] = 'c'; msg[3] = 'r';
    msg[4] = 'y'; msg[5] = 'p'; msg[6] = 't'; msg[7] = 0;
    msg[8] = Context;
    if (InfoLen > 0) {
        FlCopy(msg + 9U, Info, InfoLen);
    }
    msg[9U + InfoLen] = 1U;
    HmacSha512(Prk, 64U, msg, 10U + InfoLen, digest);
    FlCopy(Out, digest, OutLen);
    FlZero(digest, sizeof(digest));
}

/* ============================ AES-256 ============================ */

static const uint8_t AesSbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static const uint8_t AesInvSbox[256] = {
    0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
    0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
    0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
    0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
    0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
    0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
    0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
    0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
    0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
    0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
    0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
    0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
    0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
    0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
    0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
    0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d
};

static inline uint8_t GfMul(uint8_t a, uint8_t b)
{
    uint8_t p = 0;
    for (unsigned i = 0; i < 8U; i++) {
        if (b & 1U) p ^= a;
        uint8_t hi = a & 0x80U;
        a <<= 1;
        if (hi) a ^= 0x1BU;
        b >>= 1;
    }
    return p;
}

static void Aes256ExpandKey(const uint8_t Key[32], uint8_t RoundKeys[240])
{
    static const uint8_t rcon[8] = { 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80 };
    uint8_t temp[4];
    unsigned i = 32U;
    unsigned r = 0;

    FlCopy(RoundKeys, Key, 32U);
    while (i < 240U) {
        FlCopy(temp, RoundKeys + i - 4U, 4U);
        if ((i % 32U) == 0U) {
            uint8_t t = temp[0];
            temp[0] = AesSbox[temp[1]] ^ rcon[r++];
            temp[1] = AesSbox[temp[2]];
            temp[2] = AesSbox[temp[3]];
            temp[3] = AesSbox[t];
        } else if ((i % 32U) == 16U) {
            temp[0] = AesSbox[temp[0]];
            temp[1] = AesSbox[temp[1]];
            temp[2] = AesSbox[temp[2]];
            temp[3] = AesSbox[temp[3]];
        }
        for (unsigned j = 0; j < 4U; j++) {
            RoundKeys[i] = RoundKeys[i - 32U] ^ temp[j];
            i++;
        }
    }
}

static void Aes256DecryptBlock(const uint8_t RoundKeys[240], uint8_t State[16])
{
    uint8_t tmp[16];
    unsigned round;

    for (unsigned i = 0; i < 16U; i++) State[i] ^= RoundKeys[14U * 16U + i];

    for (round = 13U; round >= 1U; round--) {
        /* InvShiftRows */
        tmp[0]  = State[0];  tmp[4]  = State[4];  tmp[8]  = State[8];  tmp[12] = State[12];
        tmp[1]  = State[13]; tmp[5]  = State[1];  tmp[9]  = State[5];  tmp[13] = State[9];
        tmp[2]  = State[10]; tmp[6]  = State[14]; tmp[10] = State[2];  tmp[14] = State[6];
        tmp[3]  = State[7];  tmp[7]  = State[11]; tmp[11] = State[15]; tmp[15] = State[3];
        /* InvSubBytes + AddRoundKey */
        for (unsigned i = 0; i < 16U; i++) {
            tmp[i] = AesInvSbox[tmp[i]] ^ RoundKeys[round * 16U + i];
        }
        /* InvMixColumns */
        for (unsigned c = 0; c < 4U; c++) {
            uint8_t *s = tmp + c * 4U;
            uint8_t *d = State + c * 4U;
            d[0] = GfMul(s[0], 0x0e) ^ GfMul(s[1], 0x0b) ^ GfMul(s[2], 0x0d) ^ GfMul(s[3], 0x09);
            d[1] = GfMul(s[0], 0x09) ^ GfMul(s[1], 0x0e) ^ GfMul(s[2], 0x0b) ^ GfMul(s[3], 0x0d);
            d[2] = GfMul(s[0], 0x0d) ^ GfMul(s[1], 0x09) ^ GfMul(s[2], 0x0e) ^ GfMul(s[3], 0x0b);
            d[3] = GfMul(s[0], 0x0b) ^ GfMul(s[1], 0x0d) ^ GfMul(s[2], 0x09) ^ GfMul(s[3], 0x0e);
        }
    }

    /* Final round (no InvMixColumns) */
    tmp[0]  = State[0];  tmp[4]  = State[4];  tmp[8]  = State[8];  tmp[12] = State[12];
    tmp[1]  = State[13]; tmp[5]  = State[1];  tmp[9]  = State[5];  tmp[13] = State[9];
    tmp[2]  = State[10]; tmp[6]  = State[14]; tmp[10] = State[2];  tmp[14] = State[6];
    tmp[3]  = State[7];  tmp[7]  = State[11]; tmp[11] = State[15]; tmp[15] = State[3];
    for (unsigned i = 0; i < 16U; i++) {
        State[i] = AesInvSbox[tmp[i]] ^ RoundKeys[i];
    }
}

static void Aes256CbcDecrypt(const uint8_t RoundKeys[240], uint8_t *Data, size_t Len, const uint8_t Iv[16])
{
    uint8_t prev[16];
    uint8_t saved[16];
    FlCopy(prev, Iv, 16U);
    for (size_t off = 0; off < Len; off += 16U) {
        FlCopy(saved, Data + off, 16U);
        Aes256DecryptBlock(RoundKeys, Data + off);
        for (unsigned i = 0; i < 16U; i++) {
            Data[off + i] ^= prev[i];
        }
        FlCopy(prev, saved, 16U);
    }
}

/* Linux fscrypt CBC-CS3 decryption (matches AuxiliaryOS kernel/fs/crypto/fname.c). */
static void Aes256CtsDecrypt(const uint8_t Key[32], uint8_t *Data, size_t Size, const uint8_t Iv[16])
{
    uint8_t rk[240];
    uint8_t chain[16];
    uint8_t block[16];
    size_t offset = (Size - 1U) & ~(size_t)15U;
    size_t tail = Size - offset;

    Aes256ExpandKey(Key, rk);

    if (Size == 16U) {
        Aes256CbcDecrypt(rk, Data, 16U, Iv);
        FlZero(rk, sizeof(rk));
        return;
    }

    uint8_t *last = Data + offset - 16U;
    FlCopy(chain, (last == Data) ? Iv : (last - 16U), 16U);
    if (last != Data) {
        Aes256CbcDecrypt(rk, Data, (size_t)(last - Data), Iv);
    }
    FlCopy(block, last, 16U);
    Aes256DecryptBlock(rk, block);
    for (size_t i = 0; i < tail; i++) {
        uint8_t stolen = Data[offset + i];
        Data[offset + i] = block[i] ^ stolen;
        block[i] = stolen;
    }
    Aes256DecryptBlock(rk, block);
    for (unsigned i = 0; i < 16U; i++) {
        last[i] = block[i] ^ chain[i];
    }

    FlZero(rk, sizeof(rk));
    FlZero(chain, sizeof(chain));
    FlZero(block, sizeof(block));
}

/* ============================ Public API ============================ */

bool FscryptDecodeContextV2(const uint8_t *Buf, size_t Len, FSCRYPT_CONTEXT_V2 *Out)
{
    if (!Buf || !Out || Len < 40U || Buf[0] != 2U) {
        return false;
    }
    FlZero(Out, sizeof(*Out));
    Out->Version = Buf[0];
    Out->ContentsMode = Buf[1];
    Out->FilenamesMode = Buf[2];
    Out->Flags = Buf[3];
    Out->Log2DataUnitSize = Buf[4];
    FlCopy(Out->MasterKeyId, Buf + 8U, FSCRYPT_KEY_ID_SIZE);
    FlCopy(Out->Nonce, Buf + 24U, FSCRYPT_NONCE_SIZE);
    return true;
}

void FscryptDeriveKeyId(const uint8_t SwSecret[FSCRYPT_SW_SECRET_SIZE], uint8_t OutKeyId[FSCRYPT_KEY_ID_SIZE])
{
    uint8_t prk[64];
    FscryptHkdfExtract(SwSecret, prk);
    FscryptHkdfExpand(prk, 1U /* KEY_IDENTIFIER */, NULL, 0U, OutKeyId, FSCRYPT_KEY_ID_SIZE);
    FlZero(prk, sizeof(prk));
}

bool FscryptDecryptFilename(
    const uint8_t SwSecret[FSCRYPT_SW_SECRET_SIZE],
    const uint8_t FsUuid[16],
    uint32_t DirIno,
    const FSCRYPT_CONTEXT_V2 *Ctx,
    const uint8_t *Cipher,
    size_t CipherLen,
    char *PlainOut,
    size_t PlainCap,
    size_t *PlainLenOut)
{
    uint8_t prk[64];
    uint8_t dirKey[32];
    uint8_t iv[16];
    uint8_t tmp[256];
    size_t plainLen;

    if (!SwSecret || !FsUuid || !Ctx || !Cipher || !PlainOut || !PlainLenOut ||
        CipherLen < 16U || CipherLen > sizeof(tmp) || CipherLen >= PlainCap ||
        Ctx->FilenamesMode != FSCRYPT_MODE_AES_256_CTS) {
        return false;
    }

    FscryptHkdfExtract(SwSecret, prk);
    FlZero(iv, sizeof(iv));

    if (Ctx->Flags & FSCRYPT_POLICY_FLAG_IV_INO_LBLK_64) {
        uint8_t info[17];
        info[0] = Ctx->FilenamesMode;
        FlCopy(info + 1U, FsUuid, 16U);
        FscryptHkdfExpand(prk, 4U /* IV_INO_LBLK_64_KEY */, info, sizeof(info), dirKey, 32U);
        /* IV = { dun_lo = 0, dun_hi = DirIno } (little-endian) */
        iv[4] = (uint8_t)(DirIno);
        iv[5] = (uint8_t)(DirIno >> 8);
        iv[6] = (uint8_t)(DirIno >> 16);
        iv[7] = (uint8_t)(DirIno >> 24);
    } else if (!(Ctx->Flags & (FSCRYPT_POLICY_FLAG_DIRECT_KEY | FSCRYPT_POLICY_FLAG_IV_INO_LBLK_32))) {
        FscryptHkdfExpand(prk, 2U /* PER_FILE_KEY */, Ctx->Nonce, FSCRYPT_NONCE_SIZE, dirKey, 32U);
    } else {
        FlZero(prk, sizeof(prk));
        return false;
    }

    FlCopy(tmp, Cipher, CipherLen);
    Aes256CtsDecrypt(dirKey, tmp, CipherLen, iv);

    plainLen = 0;
    while (plainLen < CipherLen && tmp[plainLen] != 0) {
        plainLen++;
    }
    if (plainLen == 0) {
        FlZero(prk, sizeof(prk));
        FlZero(dirKey, sizeof(dirKey));
        return false;
    }
    for (size_t i = plainLen; i < CipherLen; i++) {
        if (tmp[i] != 0) {
            FlZero(prk, sizeof(prk));
            FlZero(dirKey, sizeof(dirKey));
            return false;
        }
    }

    FlCopy(PlainOut, tmp, plainLen);
    PlainOut[plainLen] = '\0';
    *PlainLenOut = plainLen;

    FlZero(prk, sizeof(prk));
    FlZero(dirKey, sizeof(dirKey));
    FlZero(tmp, sizeof(tmp));
    return true;
}
