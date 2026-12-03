/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_PMIC_CLIENT_H
#define DADA_POWER_PMIC_CLIENT_H

#include <ntddk.h>
#include <wdf.h>
#include "abi.h"
#include "../dada-sensors/abi.h"
#include "../dada-battery/gauge.h"
#include "../dada-usb-power/mca_wire.h"

/* PMIC GLINK Owners */
#define DP_OWNER_MCA                0x800au  /* 32778 */
#define DP_OWNER_USBC               0x800bu  /* 32779: UCSI */
#define DP_OWNER_USBC_PAN           0x800cu  /* 32780: Altmode / Orientation PAN */

/* UCSI GLINK opcodes (owner = 0x800b) */
#define DP_UCSI_READ_BUF_REQ        0x11u
#define DP_UCSI_WRITE_BUF_REQ       0x12u
#define DP_UCSI_NOTIFY_IND          0x13u

/* USBC_PAN GLINK opcodes & commands (owner = 0x800c) */
#define DP_USBC_CMD_WRITE_REQ       0x15u
#define DP_USBC_NOTIFY_IND          0x16u
#define DP_ALTMODE_PAN_EN           0x10u
#define DP_ALTMODE_PAN_ACK          0x11u

/* MCA ADSP SubPMIC property IDs (owner = 0x800a) */
#define DP_PROP_WLS_ICL             0x1003u
#define DP_PROP_WLS_SUSPEND         0x1004u
#define DP_PROP_WLS_CURR            0x1007u
#define DP_PROP_WLS_VDD_FLAG        0x100cu

#define DP_PROP_CHG_STATUS          0x2001u
#define DP_PROP_CHG_TYPE            0x2002u
#define DP_PROP_ENABLE_CHARGING     0x2003u
#define DP_PROP_CHARGE_CURRENT      0x2005u
#define DP_PROP_TERM_CURRENT        0x2006u
#define DP_PROP_TERM_VOLT           0x2007u
#define DP_PROP_INPUT_CURR_LIMIT    0x2008u
#define DP_PROP_INPUT_VOLT_LIMIT    0x2009u
#define DP_PROP_VSYS_VOLT           0x200cu
#define DP_PROP_OTG_BOOST_EN_STAT   0x200du
#define DP_PROP_OTG_GATE_EN_STAT    0x200eu
#define DP_PROP_BOOST_ENABLE        0x200fu
#define DP_PROP_BOOST_VOLTAGE       0x2010u
#define DP_PROP_QC_VOLT             0x2011u
#define DP_PROP_USB_AICL_CONT_THD   0x2015u
#define DP_PROP_INPUT_SUSPEND       0x2019u
#define DP_PROP_OTG_CFG             0x201au
#define DP_PROP_CID_CFG             0x201bu
#define DP_PROP_CP_STATE            0x201cu
#define DP_PROP_PACK_VBAT           0x2026u
#define DP_PROP_PACK_IBAT           0x2027u
#define DP_PROP_EU_MODEL            0x2028u
#define DP_PROP_PACK_TBAT           0x202au

#define DP_PROP_USB_ONLINE          0x20001u
#define DP_PROP_BUS_VOLT            0x20002u
#define DP_PROP_USB_SNS_VOLT        0x20003u
#define DP_PROP_BUS_CURR            0x20004u
#define DP_PROP_USB_REAL_TYPE       0x2000cu

/* MCA ADSP PD & Type-C property IDs (owner = 0x800a):
 * Xiaomi 15 (dada) HyperOS ADSP exists in two layouts:
 *   - Unshifted (stock Linux mca_adsp_glink enum): 0x2100c..0x21023 (PDOS=0x21011)
 *   - Shifted (+1 on 0x2100c..0x21010, +3 on 0x21011..0x21028): PDOS=0x21014 */
#define DP_PROP_PD_DATA_ROLE        0x2100du
#define DP_PROP_PD_CURRENT_STATE    0x2100eu
#define DP_PROP_PD_PDOS             0x21014u
#define DP_PROP_PD_PPS_MAX_CUR      0x21016u
#define DP_PROP_PD_TYPEC_MODE       0x21018u
#define DP_PROP_PD_TYPEC_CC_ORIENT  0x21019u
#define DP_PROP_PD_SELECT_PPS_PDO   0x2101au
#define DP_PROP_PD_FIXED_PD_VOLT    0x2101bu
#define DP_PROP_PD_PPS_STATUS       0x2101cu
#define DP_PROP_PD_PPS_MAX_POWER    0x2101eu
#define DP_PROP_PD_OTG_PLUGIN       0x21023u
#define DP_PROP_PD_SNK_SRC_MODE     0x21025u
#define DP_PROP_PD_CC_STATUS        0x21026u

#define DP_PROP_PD_DATA_ROLE_U      0x2100cu
#define DP_PROP_PD_CURRENT_STATE_U  0x2100du
#define DP_PROP_PD_PDOS_U           0x21011u
#define DP_PROP_PD_PPS_MAX_CUR_U    0x21013u
#define DP_PROP_PD_TYPEC_MODE_U     0x21015u
#define DP_PROP_PD_TYPEC_CC_ORIENT_U 0x21016u
#define DP_PROP_PD_SELECT_PPS_PDO_U 0x21017u
#define DP_PROP_PD_FIXED_PD_VOLT_U  0x21018u
#define DP_PROP_PD_PPS_STATUS_U     0x21019u
#define DP_PROP_PD_PPS_MAX_POWER_U  0x2101bu
#define DP_PROP_PD_OTG_PLUGIN_U     0x21020u
#define DP_PROP_PD_SNK_SRC_MODE_U   0x21022u
#define DP_PROP_PD_CC_STATUS_U      0x21023u

typedef struct {
    dp_u32 DataRole;
    dp_u32 CurrentState;
    dp_u32 Pdos;
    dp_u32 PpsMaxCur;
    dp_u32 TypecMode;
    dp_u32 TypecCcOrient;
    dp_u32 SelectPpsPdo;
    dp_u32 FixedPdVolt;
    dp_u32 PpsStatus;
    dp_u32 PpsMaxPower;
    dp_u32 OtgPlugin;
    dp_u32 SnkSrcMode;
    dp_u32 CcStatus;
} DP_PD_PROP_MAP;

/* Async MCA notifications (owner = 0x800a, type = 2) */
#define DP_NOTIFY_USB_TYPE          0u
#define DP_NOTIFY_CHARGE_TYPE       2u
#define DP_NOTIFY_ENABLE_BOOST      3u
#define DP_NOTIFY_OTG_CP_CONFIG     10u

typedef VOID (*DP_PMIC_NOTIFY_CB)(void *ctx, dp_u32 owner, dp_u32 notify_type, const dp_u8 *data, dp_u32 len);

typedef struct {
    WDFWAITLOCK TargetLock;
    WDFIOTARGET SensorsTarget;
    WDFIOTARGET BatteryTarget;
    volatile LONG SensorsOpen;
    volatile LONG BatteryOpen;
    volatile LONG *Stopping;
    PKEVENT StopEvent;
    dp_u32 Seq;
    DADA_AUDIO_GPR_RX_REP RxBuf;
} DP_PMIC_CLIENT;

typedef struct {
    dp_u16 Version;
    dp_u32 Cci;
    dp_u16 ConnStatusFlags;
    dp_u8  Connected;
    dp_u8  PowerDir;        /* 0=Consumer(Sink), 1=Provider(Source/OTG) */
    dp_u8  PartnerFlags;
    dp_u8  PartnerType;     /* 1=DFP, 2=UFP, 3=PoweredCableNoUFP, 4=PoweredCableUFP, 5=Debug, 6=Audio */
    dp_u32 Rdo;
} DP_UCSI_CONN_STATUS;

NTSTATUS DpPmicCreate(DP_PMIC_CLIENT *pc, WDFDEVICE device, volatile LONG *stopping, PKEVENT stop_event);
VOID DpPmicReset(DP_PMIC_CLIENT *pc);
VOID DpPmicCancelAll(DP_PMIC_CLIENT *pc);
VOID DpPmicClose(DP_PMIC_CLIENT *pc);
BOOLEAN DpPmicIsSensorsOpen(const DP_PMIC_CLIENT *pc);
BOOLEAN DpPmicQueryReady(DP_PMIC_CLIENT *pc, DADA_AUDIO_GPR_STATUS_REP *st_out);
VOID DpPmicDrainAsync(DP_PMIC_CLIENT *pc, ULONG first_timeout_ms, DP_PMIC_NOTIFY_CB cb, void *ctx);

BOOLEAN DpPmicMcaReadBuf(
    DP_PMIC_CLIENT *pc,
    dp_u32 prop_id,
    void *out_buf,
    dp_u32 out_len,
    dp_u32 *remote_rc_out,
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
);
BOOLEAN DpPmicMcaWriteBuf(
    DP_PMIC_CLIENT *pc,
    dp_u32 prop_id,
    const void *in_buf,
    dp_u32 in_len,
    dp_u32 *remote_rc_out,
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
);

BOOLEAN DpPmicMcaReadI32(DP_PMIC_CLIENT *pc, dp_u32 prop_id, dp_i32 *val_out, DP_PMIC_NOTIFY_CB cb, void *ctx);
BOOLEAN DpPmicMcaWriteI32(DP_PMIC_CLIENT *pc, dp_u32 prop_id, dp_i32 val, DP_PMIC_NOTIFY_CB cb, void *ctx);
BOOLEAN DpPmicMcaWriteU8(DP_PMIC_CLIENT *pc, dp_u32 prop_id, dp_u8 val, DP_PMIC_NOTIFY_CB cb, void *ctx);

/* USBC_PAN (0x800c) & UCSI (0x800b) */
BOOLEAN DpPmicPanSendCmd(DP_PMIC_CLIENT *pc, dp_u32 cmd, dp_u32 arg);
BOOLEAN DpPmicUcsiInit(DP_PMIC_CLIENT *pc, DP_PMIC_NOTIFY_CB cb, void *ctx);
BOOLEAN DpPmicUcsiReadBuf48(DP_PMIC_CLIENT *pc, dp_u8 out48[48], DP_PMIC_NOTIFY_CB cb, void *ctx);
BOOLEAN DpPmicUcsiGetConnectorStatus(DP_PMIC_CLIENT *pc, dp_u8 conn_num, DP_UCSI_CONN_STATUS *out_st, DP_PMIC_NOTIFY_CB cb, void *ctx);
BOOLEAN DpPmicUcsiGetSourcePdos(DP_PMIC_CLIENT *pc, dp_u8 conn_num, DADA_PD_PDO out_pdos[DADA_PD_MAX_PDOS], DP_PMIC_NOTIFY_CB cb, void *ctx);

BOOLEAN DpReadBatterySnapshot(DP_PMIC_CLIENT *pc, DB_SAMPLE *sample_out);

#endif
