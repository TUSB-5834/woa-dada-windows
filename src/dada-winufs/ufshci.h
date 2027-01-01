/* SPDX-License-Identifier: GPL-2.0-only */
/* UFSHCI 4.0 and Qualcomm SM8750 UFS register and UPIU definitions. */

#ifndef DADA_WINUFS_UFSHCI_H
#define DADA_WINUFS_UFSHCI_H

#include <stdint.h>

/* Standard UFSHCI MMIO registers */
#define UFS_REG_CAPABILITIES             0x0000U
#define UFS_REG_MCQ_CAPABILITIES         0x0004U
#define UFS_REG_VERSION                  0x0008U
#define UFS_REG_INTERRUPT_STATUS         0x0020U
#define UFS_REG_INTERRUPT_ENABLE         0x0024U
#define UFS_REG_CONTROLLER_STATUS        0x0030U
#define UFS_REG_CONTROLLER_ENABLE        0x0034U
#define UFS_REG_UIC_ERROR_PHY            0x0038U
#define UFS_REG_UTRL_IA                  0x004CU
#define UFS_REG_UTRL_BASE_L              0x0050U
#define UFS_REG_UTRL_BASE_H              0x0054U
#define UFS_REG_UTRL_DOORBELL            0x0058U
#define UFS_REG_UTRL_CLEAR               0x005CU
#define UFS_REG_UTRL_RUN_STOP            0x0060U
#define UFS_REG_UTMRL_BASE_L             0x0070U
#define UFS_REG_UTMRL_BASE_H             0x0074U
#define UFS_REG_UTMRL_DOORBELL           0x0078U
#define UFS_REG_UTMRL_CLEAR              0x007CU
#define UFS_REG_UTMRL_RUN_STOP           0x0080U
#define UFS_REG_UIC_COMMAND              0x0090U
#define UFS_REG_UIC_ARG1                 0x0094U
#define UFS_REG_UIC_ARG2                 0x0098U
#define UFS_REG_UIC_ARG3                 0x009CU
#define UFS_REG_CRYPTO_CAPABILITIES      0x0100U
#define UFS_REG_CRYPTO_CAPABILITY        0x0104U
#define UFS_REG_MEM_CFG                  0x0300U

/* Qualcomm vendor & ICE registers (SM8750: UFS HCI @ 0x01D84000, ICE @ 0x01D88000) */
#define QCOM_UFS_HW_VERSION              0x00E4U
#define QCOM_UFS_ICE_OFFSET              0x4000U
#define QCOM_ICE_REG_VERSION             (QCOM_UFS_ICE_OFFSET + 0x0008U)
#define QCOM_ICE_REG_CRYPTOCFG_BASE      (QCOM_UFS_ICE_OFFSET + 0x4040U)
#define QCOM_ICE_REG_CRYPTOCFG_SIZE      0x0080U
#define QCOM_ICE_REG_CRYPTOCFG(slot)     (QCOM_ICE_REG_CRYPTOCFG_BASE + ((uint32_t)(slot) * QCOM_ICE_REG_CRYPTOCFG_SIZE))
#define QCOM_ICE_HWKM_CFG_ENABLE         (1U << 31)
#define QCOM_ICE_HWKM_CFG_AES_256_XTS    (3U << 8)
#define QCOM_ICE_HWKM_CFG_DU_4096        (4096U / 512U)

/* Capability bits */
#define UFS_CAP_NUTRS_MASK               0x0000001FU
#define UFS_CAP_NUTMRS_SHIFT             16U
#define UFS_CAP_NUTMRS_MASK              0x00000007U
#define UFS_CAP_64_ADDRESSING            (1U << 24)
#define UFS_CAP_CRYPTO                   (1U << 28)
#define UFS_CAP_LEGACY_REMOVED           (1U << 29)
#define UFS_CAP_MCQ                      (1U << 30)

/* Controller status (HCS) bits */
#define UFS_HCS_DEVICE_PRESENT           (1U << 0)
#define UFS_HCS_UTRL_READY               (1U << 1)
#define UFS_HCS_UTMRL_READY              (1U << 2)
#define UFS_HCS_UIC_READY                (1U << 3)

/* Controller enable (HCE) bits */
#define UFS_HCE_ENABLE                   (1U << 0)
#define UFS_HCE_CRYPTO_GENERAL_ENABLE    (1U << 1)

/* MEM_CFG bits */
#define UFS_MEM_CFG_MCQ_ENABLE           (1U << 0)

/* Interrupt status / enable bits */
#define UFS_INT_UTP_TRANSFER_COMPLETE    (1U << 0)
#define UFS_INT_UIC_ERROR                (1U << 2)
#define UFS_INT_UIC_LINK_LOST            (1U << 7)
#define UFS_INT_UIC_LINK_STARTUP         (1U << 8)
#define UFS_INT_UTP_TASK_COMPLETE        (1U << 9)
#define UFS_INT_UIC_COMMAND_COMPLETE     (1U << 10)
#define UFS_INT_DEVICE_FATAL             (1U << 11)
#define UFS_INT_UTP_ERROR                (1U << 12)
#define UFS_INT_CONTROLLER_FATAL         (1U << 16)
#define UFS_INT_SYSTEM_BUS_FATAL         (1U << 17)
#define UFS_INT_CRYPTO_FATAL             (1U << 18)

#define UFS_INT_FATAL_MASK               (UFS_INT_DEVICE_FATAL | UFS_INT_UTP_ERROR | \
                                          UFS_INT_CONTROLLER_FATAL | UFS_INT_SYSTEM_BUS_FATAL | \
                                          UFS_INT_CRYPTO_FATAL)

#define UFS_INT_RUNTIME_MASK             (UFS_INT_UTP_TRANSFER_COMPLETE | \
                                          UFS_INT_UTP_TASK_COMPLETE | \
                                          UFS_INT_FATAL_MASK)

/* UIC commands */
#define UFS_UIC_DME_LINK_STARTUP         0x16U
#define UFS_UIC_RESULT_MASK              0xFFU

/* HCI versions */
#define UFS_HCI_VERSION_10               0x00010000U
#define UFS_HCI_VERSION_11               0x00010100U

/* UTRD command type & direction */
#define UFS_UTP_CMD_SCSI                 0U
#define UFS_UTP_CMD_NATIVE               1U
#define UFS_UTP_CMD_DEVICE_MANAGEMENT    2U

#define UFS_UTP_DIR_NONE                 0U
#define UFS_UTP_DIR_HOST_TO_DEVICE       1U
#define UFS_UTP_DIR_DEVICE_TO_HOST       2U

/* UTRD crypto & OCS */
#define UFS_UTRD_CRYPTO_ENABLE           (1U << 7)
#define UFS_OCS_SUCCESS                  0x00U
#define UFS_OCS_INVALID_CMD_TABLE        0x01U
#define UFS_OCS_INVALID_PRDT             0x02U
#define UFS_OCS_MISMATCH_DATA_BUF_SIZE   0x03U
#define UFS_OCS_MISMATCH_RESP_UPIU_SIZE  0x04U
#define UFS_OCS_PEER_COMM_FAILURE        0x05U
#define UFS_OCS_ABORTED                  0x06U
#define UFS_OCS_FATAL_ERROR              0x07U
#define UFS_OCS_DEVICE_FATAL_ERROR       0x08U
#define UFS_OCS_INVALID_CRYPTO_CONFIG    0x09U
#define UFS_OCS_GENERAL_CRYPTO_ERROR     0x0AU
#define UFS_OCS_INVALID                  0x0FU

/* UPIU transaction codes and flags */
#define UFS_UPIU_NOP_OUT                 0x00U
#define UFS_UPIU_COMMAND                 0x01U
#define UFS_UPIU_QUERY_REQ               0x16U
#define UFS_UPIU_NOP_IN                  0x20U
#define UFS_UPIU_RESPONSE                0x21U
#define UFS_UPIU_QUERY_RSP               0x36U
#define UFS_UPIU_TRANSACTION_MASK        0x3FU

#define UFS_UPIU_FLAG_WRITE              0x20U
#define UFS_UPIU_FLAG_READ               0x40U
#define UFS_UPIU_FLAG_UNDERFLOW          0x20U
#define UFS_UPIU_FLAG_OVERFLOW           0x40U

#define UFS_UPIU_REPORT_LUNS_WLUN        0x81U

#define UFS_PRD_MAX_BYTES                262144U /* 256 KiB per PRDT entry */

#pragma pack(push, 1)

typedef struct _UFS_UTRD {
    uint8_t  Header[16];
    uint64_t CommandDescBase;
    uint16_t ResponseUpiuLength;
    uint16_t ResponseUpiuOffset;
    uint16_t PrdtLength;
    uint16_t PrdtOffset;
} UFS_UTRD;

typedef struct _UFS_UTMRD {
    uint8_t  Header[16];
    uint32_t TaskReqUpiu[8];
    uint32_t TaskRspUpiu[8];
} UFS_UTMRD;

typedef struct _UFS_PRD {
    uint64_t Address;
    uint32_t Reserved;
    uint32_t Size;
} UFS_PRD;

#pragma pack(pop)

_Static_assert(sizeof(UFS_UTRD) == 32, "UFS_UTRD must be 32 bytes");
_Static_assert(sizeof(UFS_UTMRD) == 80, "UFS_UTMRD must be 80 bytes");
_Static_assert(sizeof(UFS_PRD) == 16, "UFS_PRD must be 16 bytes");

static inline uint16_t UfsBe16(uint16_t v)
{
    return (uint16_t)((v >> 8) | (v << 8));
}

static inline uint32_t UfsBe32(uint32_t v)
{
    return ((v & 0x000000FFU) << 24) |
           ((v & 0x0000FF00U) << 8) |
           ((v & 0x00FF0000U) >> 8) |
           ((v & 0xFF000000U) >> 24);
}

static inline uint16_t UfsReadBe16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t UfsReadBe32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) |
           (uint32_t)p[3];
}

static inline void UfsWriteBe32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

#endif /* DADA_WINUFS_UFSHCI_H */
