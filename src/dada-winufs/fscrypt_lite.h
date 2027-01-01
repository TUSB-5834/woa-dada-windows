/* SPDX-License-Identifier: GPL-2.0-only */
/* Freestanding fscrypt v2 HKDF-SHA512 + AES-256-CTS-CBC filename decryption. */

#ifndef DADA_WINUFS_FSCRYPT_LITE_H
#define DADA_WINUFS_FSCRYPT_LITE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define FSCRYPT_KEY_ID_SIZE             16U
#define FSCRYPT_NONCE_SIZE              16U
#define FSCRYPT_SW_SECRET_SIZE          32U

#define FSCRYPT_MODE_AES_256_XTS        1U
#define FSCRYPT_MODE_AES_256_CTS        4U

#define FSCRYPT_POLICY_FLAG_DIRECT_KEY      0x04U
#define FSCRYPT_POLICY_FLAG_IV_INO_LBLK_64  0x08U
#define FSCRYPT_POLICY_FLAG_IV_INO_LBLK_32  0x10U

typedef struct _FSCRYPT_CONTEXT_V2 {
    uint8_t Version;
    uint8_t ContentsMode;
    uint8_t FilenamesMode;
    uint8_t Flags;
    uint8_t Log2DataUnitSize;
    uint8_t MasterKeyId[FSCRYPT_KEY_ID_SIZE];
    uint8_t Nonce[FSCRYPT_NONCE_SIZE];
} FSCRYPT_CONTEXT_V2;

bool FscryptDecodeContextV2(const uint8_t *Buf, size_t Len, FSCRYPT_CONTEXT_V2 *Out);

void FscryptDeriveKeyId(const uint8_t SwSecret[FSCRYPT_SW_SECRET_SIZE], uint8_t OutKeyId[FSCRYPT_KEY_ID_SIZE]);

/*
 * Decrypt an fscrypt v2 filename (AES-256-CTS-CBC / CBC-CS3) for directory DirIno.
 * Returns true on success with NUL-terminated plaintext in PlainOut.
 */
bool FscryptDecryptFilename(
    const uint8_t SwSecret[FSCRYPT_SW_SECRET_SIZE],
    const uint8_t FsUuid[16],
    uint32_t DirIno,
    const FSCRYPT_CONTEXT_V2 *Ctx,
    const uint8_t *Cipher,
    size_t CipherLen,
    char *PlainOut,
    size_t PlainCap,
    size_t *PlainLenOut);

#endif /* DADA_WINUFS_FSCRYPT_LITE_H */
