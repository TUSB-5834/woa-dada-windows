/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

typedef int BOOLEAN;
typedef int32_t LONG;
typedef int64_t LONGLONG;
typedef unsigned char *PUCHAR;
typedef void VOID;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
#define TRUE 1
#define FALSE 0
#define KernelMode 0
#define RtlZeroMemory(p,n) memset((p),0,(n))
static int KeDelayExecutionThread(int mode,BOOLEAN alert,LARGE_INTEGER *delay) {
    (void)mode;(void)alert;assert(delay->QuadPart<0);return 0;
}

#include "../sc8585.c"
#include "../fastchg.h"
#include "../buck_policy.h"

static unsigned lock_depth,require_lock;
static void WdfWaitLockAcquire(void *lock,void *timeout) {
    (void)lock;(void)timeout;assert(!lock_depth);lock_depth++;
}
static void WdfWaitLockRelease(void *lock) {(void)lock;assert(lock_depth==1);lock_depth--;}
static void sleep_ms(unsigned milliseconds) {assert(milliseconds==10u);}
typedef struct {
    void *Lock;
    DP_I2C_BUS I2c5;
    BOOLEAN Sc8585Present,SyncDone,CpPrepared,CpNeedsStop,CpStopPending;
    DP_SC8585_TELEM CpTelem;
    DP_FASTCHG_CTX FastChg;
} DP_CONTEXT;

#include "cp_stop_helpers.inc"

static dp_u8 regs[256];
static unsigned writes[256],reads[256],total_writes;
static unsigned fail_read_reg,fail_write_reg,fail_read_number,ignore_ctrl_write;

dp_u32 DpI2cReadReg8(DP_I2C_BUS *bus,dp_u8 addr,dp_u8 reg,dp_u8 *out,dp_u32 length) {
    (void)bus;assert(addr==SC8585_I2C_ADDR && length==1);
    assert(!require_lock || lock_depth);reads[reg]++;
    if(reg==fail_read_reg && (!fail_read_number || reads[reg]==fail_read_number))return DP_I2C_NACK;
    *out=regs[reg];return DP_I2C_OK;
}
dp_u32 DpI2cWriteReg8(DP_I2C_BUS *bus,dp_u8 addr,dp_u8 reg,const dp_u8 *data,dp_u32 length) {
    (void)bus;assert(addr==SC8585_I2C_ADDR && length==1);
    assert(!require_lock || lock_depth);writes[reg]++;total_writes++;
    if(reg==fail_write_reg)return DP_I2C_NACK;
    if(reg!=REG_0B_CTRL1 || !ignore_ctrl_write)regs[reg]=*data;
    return DP_I2C_OK;
}

static DP_CONTEXT context;
static void reset(unsigned state) {
    assert(!lock_depth);require_lock=0;
    memset(regs,0,sizeof(regs));memset(writes,0,sizeof(writes));memset(reads,0,sizeof(reads));
    total_writes=0;fail_read_reg=fail_write_reg=256;fail_read_number=ignore_ctrl_write=0;
    regs[REG_0B_CTRL1]=BIT_CHG_EN|BIT_QB_EN|BIT_OVPGATE_EN;
    regs[REG_0D_CTRL3]=4;regs[REG_15_ADC_CTRL]=0x80;
    memset(&context,0,sizeof(context));
    context.I2c5.SdaBase=context.I2c5.SclBase=regs;
    context.Sc8585Present=context.SyncDone=context.CpPrepared=context.CpNeedsStop=TRUE;
    context.CpTelem.Switching=1;context.FastChg.State=state;context.FastChg.ActiveRatio=2;
}
static void assert_off(void) {
    assert(!(regs[REG_0B_CTRL1]&(BIT_CHG_EN|BIT_QB_EN)));
    assert(!(regs[REG_0D_CTRL3]&7));assert(!(regs[REG_15_ADC_CTRL]&0x80));
    assert(!context.CpStopPending && !context.CpNeedsStop && !context.CpPrepared);
    assert(!context.CpTelem.Switching && !lock_depth);
}
static DP_FASTCHG_ACTION tick(BOOLEAN ready) {
    DP_CONTEXT *c=&context;
    DADA_POWER_STATUS_REP s={.FastChgEnabled=1};
    DP_FASTCHG_INPUT fcin={.UsbOnline=ready,.GaugeValid=1,.VbatMv=4000,.TbatDeciC=250,
        .Sc8585Present=1,.PdoValid=1,.UsbRealType=DP_CHG_PPS,.Soc=50};
    fcin.Pdos[0]=(DADA_PD_PDO){3300,11000,4000};
    DP_FASTCHG_ACTION fcact;
    require_lock=1;
#include "cp_stop_ready.inc"
#include "cp_policy_enabled.inc"
    DpFastChgStep(&c->FastChg,&fcin,&fcact);
#include "cp_stop_action.inc"
    require_lock=0;return fcact;
}
static void link_loss(void) {
    reset(DP_FC_PPS_CP_ACTIVE);DP_FASTCHG_ACTION act=tick(FALSE);
    assert(context.FastChg.State==DP_FC_IDLE && !act.EnableCp);assert_off();
    reset(DP_FC_PPS_PREPARE);act=tick(FALSE);
    assert(context.FastChg.State==DP_FC_IDLE && !act.EnableCp);assert_off();
    reset(DP_FC_PPS_CP_ACTIVE);context.SyncDone=FALSE;act=tick(TRUE);
    assert(context.FastChg.State==DP_FC_IDLE && !act.EnableCp);assert_off();
}
static void retry_and_recovery(void) {
    reset(DP_FC_PPS_CP_ACTIVE);fail_write_reg=REG_0B_CTRL1;
    DP_FASTCHG_ACTION act=tick(FALSE);
    assert(context.FastChg.State==DP_FC_IDLE && context.CpStopPending && context.CpNeedsStop);
    assert(!context.CpPrepared && !act.EnableCp && act.BuckFastChgActive);
    assert(!writes[REG_0D_CTRL3] && !writes[REG_15_ADC_CTRL]);
    unsigned attempts=writes[REG_0B_CTRL1];
    act=tick(TRUE); /* Ready returns immediately; software IDLE must not lose the stop. */
    assert(writes[REG_0B_CTRL1]>attempts && context.CpStopPending);
    assert(!act.EnableCp && !act.PrepareCpRatio && act.BuckFastChgActive);
    assert(!writes[REG_0D_CTRL3] && !writes[REG_15_ADC_CTRL]);
    fail_write_reg=256;act=tick(TRUE);assert_off();
    assert(!act.EnableCp); /* Any new prepare happens only after successful local off. */
    reset(DP_FC_PPS_CP_ACTIVE);fail_write_reg=REG_0D_CTRL3;
    tick(FALSE);assert(context.CpStopPending && !writes[REG_15_ADC_CTRL]);
    fail_write_reg=256;tick(FALSE);assert_off();
}
static void shutdown_paths(void) {
    reset(DP_FC_IDLE);context.CpStopPending=TRUE;require_lock=1;
    sc8585_shutdown_cp(&context);require_lock=0;assert_off();
    reset(DP_FC_IDLE);context.CpStopPending=TRUE;fail_write_reg=REG_0B_CTRL1;
    sc8585_shutdown_cp(&context);
    assert(context.CpStopPending && context.CpNeedsStop && writes[REG_0B_CTRL1]==12);
    assert(!writes[REG_0D_CTRL3] && !writes[REG_15_ADC_CTRL]);
    /* Pending state survives a D0 cycle: no I2C while unmapped, retry once remapped. */
    context.I2c5.SdaBase=NULL;unsigned before=total_writes;
    assert(!sc8585_stop_cp(&context) && total_writes==before && context.CpStopPending);
    context.I2c5.SdaBase=regs;fail_write_reg=256;assert(sc8585_stop_cp(&context));assert_off();
    reset(DP_FC_IDLE);context.CpPrepared=context.CpNeedsStop=FALSE;
    sc8585_shutdown_cp(&context);assert_off(); /* Detectable hardware is checked even in IDLE. */
}
static void suppress_prepare_action(void) {
    reset(DP_FC_IDLE);
    DP_CONTEXT *c=&context;
    c->CpStopPending=TRUE;fail_write_reg=REG_0B_CTRL1;
    DP_FASTCHG_ACTION fcact={.PrepareCpRatio=2,.PrepareCp2to1=1};
#include "cp_stop_action.inc"
    assert(c->CpStopPending && fcact.BuckFastChgActive);
    assert(!fcact.PrepareCpRatio && !fcact.PrepareCp2to1);
}
static void hardware_failures(void) {
    reset(DP_FC_PPS_CP_ACTIVE);fail_write_reg=REG_0B_CTRL1;
    assert(!DpSc8585EnableCharge(&context.I2c5,FALSE));
    assert(!writes[REG_0D_CTRL3] && !writes[REG_15_ADC_CTRL]);
    reset(DP_FC_PPS_CP_ACTIVE);fail_read_reg=REG_0B_CTRL1;fail_read_number=2;
    assert(!DpSc8585EnableCharge(&context.I2c5,FALSE));
    assert(!writes[REG_0D_CTRL3] && !writes[REG_15_ADC_CTRL]);
    reset(DP_FC_PPS_CP_ACTIVE);ignore_ctrl_write=1;
    assert(!DpSc8585EnableCharge(&context.I2c5,FALSE));
    assert(!writes[REG_0D_CTRL3] && !writes[REG_15_ADC_CTRL]);
    reset(DP_FC_IDLE);regs[REG_0B_CTRL1]=0;fail_write_reg=REG_0D_CTRL3;
    assert(!DpSc8585EnableCharge(&context.I2c5,TRUE));
    assert(!writes[REG_0B_CTRL1]); /* An unarmed watchdog must never permit CP enable. */
}
int main(void) {
    link_loss();retry_and_recovery();shutdown_paths();hardware_failures();suppress_prepare_action();
    puts("SC8585 local shutdown regression tests: PASS");return 0;
}
