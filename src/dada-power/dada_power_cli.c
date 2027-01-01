/* SPDX-License-Identifier: GPL-3.0-or-later */
/* User-mode CLI for Xiaomi 15 DadaPower (Phases 1B..5: Buck, Type-C, FastChg, Wireless). */
#include <windows.h>
#include <stdint.h>
#include <string.h>
#include "abi.h"
#include "../dada-sensors/abi.h"

static HANDLE gOut;

static void ps(const char *s) {
    DWORD w = 0;
    WriteFile(gOut, s, (DWORD)strlen(s), &w, NULL);
}
static void pu32(uint32_t v) {
    char b[16], r[16]; int n = 0, k = 0;
    if (!v) b[n++] = '0';
    else { while (v) { r[k++] = (char)('0' + v % 10u); v /= 10u; } while (k) b[n++] = r[--k]; }
    b[n] = 0; ps(b);
}
static void pi32(int32_t v) {
    if (v < 0) { ps("-"); pu32((uint32_t)(-(int64_t)v)); } else pu32((uint32_t)v);
}
static void px32(uint32_t v) {
    static const char h[] = "0123456789abcdef";
    char b[11]; b[0] = '0'; b[1] = 'x';
    for (int i = 0; i < 8; i++) b[2 + i] = h[(v >> (28 - i * 4)) & 0xfu];
    b[10] = 0; ps(b);
}
static void px8(uint8_t v) {
    static const char h[] = "0123456789abcdef";
    char b[3]; b[0] = h[v >> 4]; b[1] = h[v & 0xfu]; b[2] = 0; ps(b);
}
static void pbytes(const uint8_t *p, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) { px8(p[i]); if (i + 1u < n) ps(" "); }
}

static int cmd_contains(const char *needle) {
    const WCHAR *cmd = GetCommandLineW();
    if (!cmd) return 0;
    size_t nlen = strlen(needle);
    for (; *cmd; cmd++) {
        size_t i = 0;
        for (; i < nlen; i++) {
            WCHAR c = cmd[i];
            if (!c) break;
            if (c >= L'A' && c <= L'Z') c = (WCHAR)(c + 32);
            if ((WCHAR)needle[i] != c) break;
        }
        if (i == nlen) return 1;
    }
    return 0;
}

static const char *chg_type_name(int32_t t) {
    switch (t) {
    case 0: return "UNKNOWN"; case 1: return "SDP"; case 2: return "CDP";
    case 3: return "DCP"; case 4: return "FLOAT"; case 5: return "HVDCP2";
    case 6: return "HVDCP3"; case 7: return "HVDCP3_B"; case 8: return "HVDCP3P5";
    case 9: return "TYPEC"; case 10: return "PD"; case 11: return "PD_VERIFY";
    case 12: return "PPS"; case 14: return "ACA"; case 15: return "OCP";
    default: return "OTHER";
    }
}

static const char *jeita_name(uint32_t z) {
    switch (z) {
    case DADA_JEITA_COLD_STOP: return "COLD_STOP(<0C)";
    case DADA_JEITA_COOL_LOW:  return "COOL_LOW(0-5C)";
    case DADA_JEITA_COOL_MID:  return "COOL_MID(5-10C)";
    case DADA_JEITA_COOL_HIGH: return "COOL_HIGH(10-15C)";
    case DADA_JEITA_NORMAL:    return "NORMAL(15-45C)";
    case DADA_JEITA_WARM_LOW:  return "WARM_LOW(45-48C)";
    case DADA_JEITA_WARM_HIGH: return "WARM_HIGH(48-55C)";
    case DADA_JEITA_HOT_STOP:  return "HOT_STOP(>=55C)";
    default: return "UNKNOWN";
    }
}

static const char *fc_state_name(uint32_t st) {
    switch (st) {
    case 0: return "IDLE";
    case 1: return "PD9V_BUCK";
    case 2: return "PPS_PREPARE";
    case 3: return "PPS_CP_ACTIVE";
    case 4: return "FAULT_LOCKOUT";
    default: return "OTHER";
    }
}

static void print_status(HANDLE hp) {
    DADA_POWER_STATUS_REP s;
    DWORD got = 0;
    memset(&s, 0, sizeof(s));
    if (!DeviceIoControl(hp, DADA_POWER_STATUS_IOCTL, NULL, 0, &s, sizeof(s), &got, NULL)) {
        ps("ERROR: DADA_POWER_STATUS_IOCTL failed, err="); pu32(GetLastError()); ps("\n");
        return;
    }

    ps("=== DADA POWER STATUS v4 (tick="); pu32(s.TickCount); ps(") ===\n");
    ps("  GLINK: open="); pu32(s.PmicOpen); ps(" ack="); pu32(s.PmicAcked);
    ps(" rcid="); pu32(s.PmicRcid); ps(" sync="); pu32(s.SyncDone);
    ps(" err="); pu32(s.SyncErrors); ps(" SC8585="); pu32(s.Sc8585Present);
    ps(" ovpGate="); pu32(s.Sc8585OvpGateEn); ps("\n");

    ps("  GAUGE(src="); pu32(s.GaugeSource); ps("): vbat="); pu32(s.VbatMv);
    ps(" mV  ibat="); pi32(s.IbatMa); ps(" mA  soc="); pu32(s.Soc);
    ps("%  tbat="); pi32(s.TbatDeciC / 10); ps(".");
    pu32((uint32_t)((s.TbatDeciC < 0 ? -s.TbatDeciC : s.TbatDeciC) % 10)); ps(" C\n");

    ps("\n=== PHASE 2: WIRED BUCK ===\n");
    ps("  usb="); pi32(s.UsbOnline); ps(" type="); pi32(s.UsbRealType);
    ps("("); ps(chg_type_name(s.UsbRealType)); ps(")");
    ps(" vbus="); pi32(s.BusVoltMv); ps(" mV  ibus="); pi32(s.BusCurrMa);
    ps(" mA  vsys="); pi32(s.VsysVoltMv); ps(" mV\n");
    ps("  adsp_icl="); pi32(s.AdspIclMa); ps(" mA  chg_st="); pi32(s.ChgStatus);
    ps(" zone="); ps(jeita_name(s.JeitaZone)); ps(" en="); pu32(s.PolicyEnableChg);
    ps(" tgt_icl="); pi32(s.PolicyIclMa); ps(" tgt_ichg="); pi32(s.PolicyIchgMa);
    ps(" wrErr="); pu32(s.BuckWriteErrors); ps("\n");

    ps("\n=== PHASE 3: TYPE-C / UCSI / PHY / SMMU ===\n");
    ps("  USBC_PAN: en="); pu32(s.PanEnSent); ps(" cnt="); pu32(s.PanNotifyCount);
    ps(" orient="); pu32(s.PanOrient); ps(" mux="); pu32(s.PanMuxCtrl);
    ps(" svid=0x"); px8((uint8_t)((s.PanSvid >> 8) & 0xFFu)); px8((uint8_t)(s.PanSvid & 0xFFu));
    ps(" pin="); pu32((s.PanSvid >> 16) & 0x3Fu);
    ps(" hpd="); pu32((s.PanSvid >> 24) & 1u);
    ps(" irq="); pu32((s.PanSvid >> 25) & 1u);
    ps(" known="); pu32((s.PanSvid >> 26) & 1u); ps("\n");
    ps("  UCSI: init="); pu32(s.UcsiInitDone); ps(" valid="); pu32(s.UcsiValid);
    ps(" cci="); px32(s.UcsiCci); ps(" flags="); px32(s.UcsiConnStatus);
    ps(" conn="); pu32(s.UcsiConnected);
    ps(" pwrDir="); pu32(s.UcsiPowerDir); ps(" partner="); pu32(s.UcsiPartnerType);
    ps(" rdo="); px32(s.UcsiRdo); ps("\n");
    ps("  PD_MCA: state="); pi32(s.PdCurrentState); ps(" role="); pi32(s.PdDataRole);
    ps(" tcMode="); pi32(s.TypecMode); ps(" ccOrient="); pi32(s.TypecCcOrient);
    ps(" ppsMaxW="); pi32(s.PpsMaxPowerW); ps(" pdoValid="); pu32(s.PdoValid); ps("\n");
    ps("  SMMU(0x40): slot="); pu32(s.UsbSmmuSlot); ps(" s2cr="); px32(s.UsbSmmuS2cr);
    ps(" eUSB2_host="); pu32(s.Eusb2HostApplied);
    ps(" e8=0x"); px8((uint8_t)s.Eusb2ForceEnE8); ps(" ed=0x"); px8((uint8_t)s.Eusb2ForceValED); ps("\n");
    ps("  QMP: ok="); pu32(s.QmpAccessible); ps(" mode00="); px32(s.QmpModeCtrl00);
    ps(" rst1C="); px32(s.QmpResetOvrd10); ps(" typec10="); px32(s.QmpTypecCtrl1C);
    ps(" pcs="); px32(s.QmpPcsStatus); ps(" actOrient="); pu32(s.ActiveOrient); ps("\n");
    ps("  PORTSC1="); px32(s.XhciPortSc1); ps(" PORTSC2="); px32(s.XhciPortSc2); ps("\n");

    ps("\n=== PHASE 4: WIRED FAST CHARGING (en="); pu32(s.FastChgEnabled); ps(") ===\n");
    ps("  state="); ps(fc_state_name(s.FastChgState));
    ps(" ratio="); pu32(s.FastChgRatio); ps(":1");
    ps(" fault="); px32(s.FastChgFaultReason);
    ps(" reqPPS="); pu32(s.FastChgReqPpsMv); ps("mV/"); pu32(s.FastChgReqPpsMa); ps("mA\n");
    ps("  SC8585 CP: sw="); pu32(s.CpSwitching); ps(" vbus="); pu32(s.CpVbusMv);
    ps("mV ibus="); pu32(s.CpIbusMa); ps("mA vbat="); pu32(s.CpVbatMv);
    ps("mV tdie="); pi32(s.CpTdieC); ps("C flt13="); px32(s.CpFaultReg13); ps("\n");
    if (s.PdoValid) {
        for (unsigned i = 0; i < DADA_PD_MAX_PDOS; i++) {
            if (s.Pdos[i].MaxVoltMv == 0 && s.Pdos[i].MaxCurrMa == 0) continue;
            ps("    PDO["); pu32(i + 1u); ps("] ");
            pi32(s.Pdos[i].MinVoltMv); ps(".."); pi32(s.Pdos[i].MaxVoltMv);
            ps(" mV @ "); pi32(s.Pdos[i].MaxCurrMa); ps(" mA\n");
        }
    }

    ps("\n=== PHASE 5: WIRELESS CHARGING NU1652 (en="); pu32(s.WlsEnabled); ps(") ===\n");
    ps("  pwrGood="); pu32(s.WlsPowerGood); ps(" comm="); pu32(s.WlsCommOk);
    ps(" fod="); pu32(s.WlsFodApplied); ps(" wpcGate="); pu32(s.WlsWpcGateEn);
    ps(" icl="); pi32(s.WlsAppliedIclMa); ps(" mA\n");
    ps("  vout="); pu32(s.WlsVoutMv); ps(" mV  vrect="); pu32(s.WlsVrectMv);
    ps(" mV  iout="); pu32(s.WlsIoutMa); ps(" mA  temp="); pu32(s.WlsTempC);
    ps(" C  mode="); pu32(s.WlsPowerMode); ps(" txMax="); pu32(s.WlsTxMaxPowerW); ps(" W\n");
}

static void print_probe(HANDLE hp, uint32_t flags) {
    DADA_POWER_PROBE_REQ req = { DADA_POWER_ABI_VERSION, flags };
    DADA_POWER_PROBE_REP rep;
    DWORD got = 0;
    memset(&rep, 0, sizeof(rep));
    if (!DeviceIoControl(hp, DADA_POWER_PROBE_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL)) {
        ps("ERROR: DADA_POWER_PROBE_IOCTL failed, err="); pu32(GetLastError()); ps("\n");
        return;
    }
    ps("\n=== PROBE ===\n");
    ps("  SC8585@6e: ok="); pu32(rep.Sc8585Ok); ps(" dev_id=0x"); px8(rep.Sc8585DeviceId);
    ps(" regs[00..17]: "); pbytes(rep.Sc8585Regs00_17, 24u); ps("\n");
    ps("  NU1652@41: ok="); pu32(rep.Nu1652Ok); ps(" regs[20..2F]: "); pbytes(rep.Nu1652Regs20_2F, 16u); ps("\n");
    ps("  eUSB2@7fd: ok="); pu32(rep.Eusb2Ok); ps(" en46=0x"); px8(rep.Eusb2EnCtl46);
    ps(" tune: "); pbytes(rep.Eusb2Tune50_5B, 12u); ps("\n");
}

static void print_usbdiag(HANDLE hp) {
    DADA_POWER_USB_DIAG_REP r;
    DWORD got = 0;
    memset(&r, 0, sizeof(r));
    if (!DeviceIoControl(hp, DADA_POWER_USB_DIAG_IOCTL, NULL, 0, &r, sizeof(r), &got, NULL)) {
        ps("ERROR: DADA_POWER_USB_DIAG_IOCTL failed, err="); pu32(GetLastError()); ps("\n");
        return;
    }
    ps("\n=== USB DIAG (u30="); pu32(r.Usb30PwrOn); ps(" phy="); pu32(r.Usb3PhyPwrOn); ps(") ===\n");
    ps("  GCC: u30Gdsc="); px32(r.GccUsb30Gdscr); ps(" phyGdsc="); px32(r.GccUsb3PhyGdscr);
    ps(" master="); px32(r.GccMasterCbcr); ps(" sleep="); px32(r.GccSleepCbcr);
    ps(" mock="); px32(r.GccMockUtmiCbcr); ps("\n");
    ps("  GCC_PHY: aux="); px32(r.GccPhyAuxCbcr); ps(" comAux="); px32(r.GccPhyComAuxCbcr);
    ps(" pipe="); px32(r.GccPhyPipeCbcr); ps(" pipeSrc="); px32(r.GccPhyPipeSrc);
    ps(" cfgNoc="); px32(r.GccCfgNocCbcr); ps(" aggre="); px32(r.GccAggreCbcr); ps("\n");
    ps("  GCC_BCR: qusb2="); px32(r.GccQusb2Bcr); ps(" u30="); px32(r.GccUsb30Bcr);
    ps(" u3dpPhy="); px32(r.GccUsb3DpPhyBcr); ps(" u3Phy="); px32(r.GccUsb3PhyBcr); ps("\n");
    ps("  QSCRATCH: genCfg="); px32(r.QscratchGeneralCfg);
    ps(" hsPhy="); px32(r.QscratchHsPhyCtrl); ps(" ssPhy="); px32(r.QscratchSsPhyCtrl); ps("\n");
    ps("  DWC3: cap="); px32(r.Dwc3CapLen); ps(" hcs1="); px32(r.Dwc3HcsParams1);
    ps(" off20="); px32(r.Dwc3Off20); ps(" off24="); px32(r.Dwc3Off24);
    ps(" off30="); px32(r.Dwc3Off30); ps(" off34="); px32(r.Dwc3Off34); ps("\n");
    ps("  DWC3_P: p420="); px32(r.Dwc3Port420); ps(" p430="); px32(r.Dwc3Port430);
    ps(" p440="); px32(r.Dwc3Port440); ps(" gctl="); px32(r.Dwc3Gctl);
    ps(" u2cfg="); px32(r.Dwc3Gusb2PhyCfg); ps(" u3pipe="); px32(r.Dwc3Gusb3PipeCtl); ps("\n");
    ps("  M31(ok="); pu32(r.M31Valid); ps("): ctrl0="); px32(r.M31UtmiCtrl0);
    ps(" ctrl5="); px32(r.M31UtmiCtrl5); ps(" com0="); px32(r.M31HsPhyCtrlCommon0);
    ps(" ctrl2="); px32(r.M31HsPhyCtrl2); ps(" cfg0="); px32(r.M31Cfg0);
    ps(" fsel="); px32(r.M31FselSel); ps(" cfg1="); px32(r.M31Cfg1);
    ps(" eud="); px32(r.EudEnable); ps("\n");
    ps("  QMP: mode="); px32(r.QmpComMode); ps(" pd="); px32(r.QmpComPd);
    ps(" typec="); px32(r.QmpComTypec); ps(" rst="); px32(r.QmpComRstOvrd);
    ps(" swRst="); px32(r.QmpPcsSwReset); ps(" st1="); px32(r.QmpPcsStatus1);
    ps(" pcsPd="); px32(r.QmpPcsPdCtrl); ps(" start="); px32(r.QmpPcsStartCtrl);
    ps(" aon="); px32(r.QmpPcsAon); ps("\n");
}

static void mca_read_print(HANDLE hp, uint32_t prop) {
    DADA_POWER_MCA_REQ req;
    DADA_POWER_MCA_REP rep;
    DWORD got = 0;
    memset(&req, 0, sizeof(req));
    memset(&rep, 0, sizeof(rep));
    req.Version = DADA_POWER_ABI_VERSION;
    req.IsWrite = 0u;
    req.PropId = prop;
    req.DataLen = 84u;
    if (!DeviceIoControl(hp, DADA_POWER_MCA_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL)) {
        ps("  "); px32(prop); ps(": ioctl_err="); pu32(GetLastError()); ps("\n");
        return;
    }
    uint32_t w0 = (uint32_t)rep.Data[0] | ((uint32_t)rep.Data[1] << 8) | ((uint32_t)rep.Data[2] << 16) | ((uint32_t)rep.Data[3] << 24);
    uint32_t w1 = (uint32_t)rep.Data[4] | ((uint32_t)rep.Data[5] << 8) | ((uint32_t)rep.Data[6] << 16) | ((uint32_t)rep.Data[7] << 24);
    uint32_t w2 = (uint32_t)rep.Data[8] | ((uint32_t)rep.Data[9] << 8) | ((uint32_t)rep.Data[10] << 16) | ((uint32_t)rep.Data[11] << 24);
    ps("  "); px32(prop); ps(": ok="); pu32(rep.Ok); ps(" rc="); px32(rep.RemoteRc);
    ps(" w0="); pi32((int32_t)w0); ps("("); px32(w0); ps(")");
    if (w1 || w2) { ps(" w1="); pi32((int32_t)w1); ps(" w2="); pi32((int32_t)w2); }
    ps("\n");
}

static void run_scanpd(HANDLE hp) {
    ps("=== MCA PD PROP SCAN (0x21000..0x2102C) ===\n");
    for (uint32_t p = 0x21000u; p <= 0x2102cu; p++) {
        mca_read_print(hp, p);
    }
    ps("=== MCA USB PROP SCAN (0x20001..0x20010) ===\n");
    for (uint32_t p = 0x20001u; p <= 0x20010u; p++) {
        mca_read_print(hp, p);
    }
    ps("=== MCA BUCK PROP SCAN (0x2001..0x202A) ===\n");
    for (uint32_t p = 0x2001u; p <= 0x202au; p++) {
        mca_read_print(hp, p);
    }
}

static void run_dp_op(HANDLE hp, uint32_t op, uint32_t rev_cc2, uint32_t lanes) {
    DADA_POWER_DP_REQ req = { DADA_POWER_ABI_VERSION, op, rev_cc2, lanes };
    DADA_POWER_DP_REP rep;
    DWORD got = 0;
    memset(&rep, 0, sizeof(rep));
    if (!DeviceIoControl(hp, DADA_POWER_DP_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL)) {
        ps("ERROR: DADA_POWER_DP_IOCTL failed, err="); pu32(GetLastError()); ps("\n");
        return;
    }
    ps("\n=== DISPLAYPORT STAGE 1 (op="); pu32(rep.Op); ps(" ok="); pu32(rep.Ok); ps(") ===\n");
    ps("  WCD939x@0e(I2C3): present="); pu32(rep.WcdPresent);
    ps(" rstGpio152="); pu32(rep.WcdResetGpioHigh);
    ps(" swEn403=0x"); px8(rep.WcdSwEnable403);
    ps(" swSel404=0x"); px8(rep.WcdSwSelect404);
    ps(" cntl419=0x"); px8(rep.WcdUsbSsCntl419);
    ps(" auxCtl081=0x"); px8(rep.WcdDispAuxpCtl081); ps("\n");
    if (rep.Op == DADA_DP_OP_SELFTEST_SBU) {
        ps("  SBU_SELFTEST: cc1(403:404)="); px32(rep.SbuTestCc1);
        ps(" cc2(403:404)="); px32(rep.SbuTestCc2); ps("\n");
    }
    ps("  DOMAINS: disp="); pu32(rep.DispDomainOn); ps(" usbPhy="); pu32(rep.UsbPhyDomainOn);
    ps(" gccU30="); px32(rep.GccUsb30Gdscr); ps(" gccPhy="); px32(rep.GccUsb3PhyGdscr);
    ps(" mdssGdsc="); px32(rep.DispccMdssGdscr); ps("\n");
    ps("  DISPCC: ahb="); px32(rep.DispccAhbCbcr); ps(" aux="); px32(rep.DispccAuxCbcr);
    ps(" link="); px32(rep.DispccLinkCbcr); ps(" pix0="); px32(rep.DispccPixelCbcr); ps("\n");
    ps("  MDSS_DP: hwVer="); px32(rep.DpHwVersion);
    ps(" auxSt="); px32(rep.DpAuxStatus); ps(" hpdSt="); px32(rep.DpHpdIntStatus); ps("\n");
    ps("  QMP_DP: comMode="); px32(rep.QmpComMode00);
    ps(" phyRev="); px32(rep.QmpDpPhyRev); ps(" phySt="); px32(rep.QmpDpPhyStatus); ps("\n");
    if (rep.Op == DADA_DP_OP_SELFTEST_PLL || rep.Op == DADA_DP_OP_ENABLE_TPG) {
        ps("  PLL_LOCK: mask="); px32(rep.PllLockMask);
        ps(" RBR(cr="); px32(rep.PllCReady[0]); ps(",cmn="); px32(rep.PllCmnStatus[0]); ps(",phy="); px32(rep.PllPhyStatus[0]); ps(")");
        if (rep.Op == DADA_DP_OP_SELFTEST_PLL) {
            ps("\n            HBR(cr="); px32(rep.PllCReady[1]); ps(",cmn="); px32(rep.PllCmnStatus[1]); ps(",phy="); px32(rep.PllPhyStatus[1]); ps(")");
            ps("\n            HBR2(cr="); px32(rep.PllCReady[2]); ps(",cmn="); px32(rep.PllCmnStatus[2]); ps(",phy="); px32(rep.PllPhyStatus[2]); ps(")");
        }
        ps("\n");
    }
    if (rep.Op == DADA_DP_OP_DUMP_DPCD) {
        uint8_t dpcd[16], sink[8], dfp[4], br[12];
        memcpy(dpcd + 0,  &rep.PllCReady[0], 4);
        memcpy(dpcd + 4,  &rep.PllCReady[1], 4);
        memcpy(dpcd + 8,  &rep.PllCReady[2], 4);
        memcpy(dpcd + 12, &rep.DpAuxStatus, 4);
        memcpy(sink + 0,  &rep.PllCmnStatus[0], 4);
        memcpy(sink + 4,  &rep.PllCmnStatus[1], 4);
        memcpy(dfp + 0,   &rep.PllCmnStatus[2], 4);
        memcpy(br + 0,    &rep.PllPhyStatus[0], 4);
        memcpy(br + 4,    &rep.PllPhyStatus[1], 4);
        memcpy(br + 8,    &rep.PllPhyStatus[2], 4);
        ps("  DPCD[000..00F]: "); pbytes(dpcd, 16u); ps("\n");
        ps("  DPCD[080..083] (DFP0): "); pbytes(dfp, 4u); ps("\n");
        ps("  DPCD[200..207] (SINK): "); pbytes(sink, 8u);
        ps("  -> sink_cnt="); pu32((uint32_t)(sink[0] & 0x3Fu));
        ps(" cp_rdy="); pu32((uint32_t)((sink[0] >> 6) & 1u));
        ps(" irq201=0x"); px8(sink[1]); ps("\n");
        ps("  DPCD[500..50B] (BRANCH): "); pbytes(br, 12u); ps("  str=\"");
        for (unsigned i = 3u; i < 9u; i++) {
            char ch[2] = { (br[i] >= 0x20u && br[i] < 0x7Fu) ? (char)br[i] : '.', 0 };
            ps(ch);
        }
        ps("\"\n");
    }
    if (rep.Op == DADA_DP_OP_ENABLE_TPG) {
        ps("  SINK: dpcd="); pu32(rep.DpcdValid); ps(" maxRate="); pu32(rep.DpcdMaxRateMbps);
        ps(" maxLanes="); pu32(rep.DpcdMaxLanes);
        ps(" edid="); pu32(rep.EdidValid); ps(" "); pu32(rep.EdidWidth); ps("x"); pu32(rep.EdidHeight);
        ps(" pclk="); pu32(rep.EdidPclkKhz); ps("kHz LT(cr="); pu32(rep.LtCrDone); ps(",eq="); pu32(rep.LtEqDone); ps(")\n");
        ps("  DIAG: edidW="); px32(rep.PllCReady[1]); ps(" edidR="); px32(rep.PllCmnStatus[1]);
        ps(" mlRdy="); px32(rep.PllPhyStatus[1]); ps(" clkCtl="); px32(rep.PllCReady[2]);
        ps(" clkAct="); px32(rep.PllCmnStatus[2]); ps(" dpcd0="); px32(rep.PllPhyStatus[2]); ps("\n");
    }
}

static void run_dp_video_op(HANDLE hp, uint32_t op, uint32_t rev_mode, uint32_t force_1080p) {
    DADA_POWER_DP_VIDEO_REQ req;
    DADA_POWER_DP_VIDEO_REP rep;
    ZeroMemory(&req, sizeof(req));
    ZeroMemory(&rep, sizeof(rep));
    req.Version    = DADA_POWER_ABI_VERSION;
    req.Op         = op;
    req.ReverseCc2 = rev_mode;
    if (force_1080p) {
        req.Width         = 1920u;
        req.Height        = 1080u;
        req.RefreshHz     = 60u;
        req.PixelClockKhz = 148500u;
        req.HBlank        = 280u;
        req.HSyncOffset   = 88u;
        req.HSyncWidth    = 44u;
        req.VBlank        = 45u;
        req.VSyncOffset   = 4u;
        req.VSyncWidth    = 5u;
        req.HSyncPositive = 1u;
        req.VSyncPositive = 1u;
    }
    DWORD got = 0;
    if (!DeviceIoControl(hp, DADA_POWER_DP_VIDEO_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL)) {
        ps("DP_VIDEO IOCTL failed, err="); pu32(GetLastError()); ps("\n");
        return;
    }
    ps("=== DISPLAYPORT STAGE 2 VIDEO (op="); pu32(rep.Op); ps(" ok="); pu32(rep.Ok); ps(") ===\n");
    ps("  conn="); pu32(rep.Connected); ps(" active="); pu32(rep.VideoActive);
    ps(" cc="); pu32(rep.CcOrient); ps(" rate="); pu32(rep.LinkRateMbps);
    ps("Mbps lanes="); pu32(rep.ActiveLanes);
    ps(" LT(cr="); pu32(rep.LtCrDone); ps(",eq="); pu32(rep.LtEqDone); ps(")\n");
    ps("  mode="); pu32(rep.HActive); ps("x"); pu32(rep.VActive); ps("@"); pu32(rep.RefreshHz);
    ps("Hz pclk="); pu32(rep.PixelClockKhz); ps("kHz H(bl="); pu32(rep.HBlank);
    ps(",fp="); pu32(rep.HSyncOffset); ps(",sw="); pu32(rep.HSyncWidth);
    ps(") V(bl="); pu32(rep.VBlank); ps(",fp="); pu32(rep.VSyncOffset);
    ps(",sw="); pu32(rep.VSyncWidth); ps(") edidLen="); pu32(rep.EdidLen); ps("\n");
    ps("  mlRdy="); px32(rep.MainlinkReady); ps(" intr2="); px32(rep.IntrStatus2); ps("\n");
    if (op == DADA_DP_VID_OP_DIAG_DUMP && rep.EdidLen >= 256u) {
        const uint32_t *w = (const uint32_t *)rep.Edid;
        ps("  PAGE="); pu32(rev_mode); ps("\n");
        for (unsigned i = 0; i < 64u; i++) {
            if (w[i] != 0u) {
                ps("    +"); px32((rev_mode == 1u || rev_mode == 3u || rev_mode == 6u || rev_mode == 9u || rev_mode == 11u ? 0x100u : 0u) + i * 4u);
                ps(": "); px32(w[i]); ps("\n");
            }
        }
    }
    if (op == DADA_DP_VID_OP_PROBE_EDID && rep.EdidValid && rep.EdidLen >= 128u) {
        const uint8_t *e = rep.Edid;
        uint16_t mfg = (uint16_t)(((uint16_t)e[8] << 8) | e[9]);
        uint16_t prod = (uint16_t)((uint16_t)e[10] | ((uint16_t)e[11] << 8));
        char mfg_str[4] = {
            (char)('@' + ((mfg >> 10) & 0x1Fu)),
            (char)('@' + ((mfg >> 5) & 0x1Fu)),
            (char)('@' + (mfg & 0x1Fu)),
            '\0'
        };
        char name_str[16];
        name_str[0] = '\0';
        for (unsigned d = 0u; d < 4u; d++) {
            const uint8_t *p = e + 54u + d * 18u;
            if (p[0] == 0u && p[1] == 0u && p[2] == 0u && p[3] == 0xFCu) {
                unsigned n = 0u;
                for (; n < 13u; n++) {
                    if (p[5u + n] == 0x0Au || p[5u + n] == 0x00u) break;
                    name_str[n] = (p[5u + n] >= 0x20u && p[5u + n] < 0x7Fu) ? (char)p[5u + n] : ' ';
                }
                name_str[n] = '\0';
            }
        }
        ps("  EDID_ID: mfg="); ps(mfg_str); ps(" prod=0x"); px8((uint8_t)(prod >> 8)); px8((uint8_t)(prod & 0xFFu));
        ps(" name=\""); ps(name_str); ps("\" ext="); pu32(e[126]); ps("\n");
        uint32_t dump_len = (rep.EdidLen <= 256u) ? rep.EdidLen : 256u;
        for (uint32_t off = 0u; off < dump_len; off += 16u) {
            ps("  EDID["); px8((uint8_t)off); ps("]: ");
            pbytes(e + off, (dump_len - off >= 16u) ? 16u : (dump_len - off));
            ps("\n");
        }
    }
}

static void send_ctrl(HANDLE hp, uint32_t cmd, uint32_t val, const char *msg) {
    DADA_POWER_CTRL_REQ req = { DADA_POWER_ABI_VERSION, cmd, val, 0u };
    DWORD got = 0;
    DeviceIoControl(hp, DADA_POWER_CTRL_IOCTL, &req, sizeof(req), NULL, 0, &got, NULL);
    ps(msg); ps("\n");
    Sleep(1200);
}

void mainCRTStartup(void) {
    gOut = GetStdHandle(STD_OUTPUT_HANDLE);

    HANDLE hp = CreateFileW(L"\\\\.\\DadaPower", GENERIC_READ | GENERIC_WRITE,
                            FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (hp == INVALID_HANDLE_VALUE) {
        ps("ERROR: open \\\\.\\DadaPower failed, err="); pu32(GetLastError()); ps("\n");
        ExitProcess(1);
    }

    if (!cmd_contains("dptpg") && !cmd_contains("dpvid") && !cmd_contains("dpedid")) {
        if (cmd_contains("suspend")) send_ctrl(hp, DADA_CTRL_CMD_SET_SUSPEND, 1u, "Sent SUSPEND=1");
        else if (cmd_contains("resume")) send_ctrl(hp, DADA_CTRL_CMD_SET_SUSPEND, 0u, "Sent SUSPEND=0");
        else if (cmd_contains("resync")) send_ctrl(hp, DADA_CTRL_CMD_FORCE_RESYNC, 1u, "Sent FORCE_RESYNC");
        else if (cmd_contains("cc1")) send_ctrl(hp, DADA_CTRL_CMD_FORCE_ORIENT, 1u, "Sent FORCE_ORIENT=CC1");
        else if (cmd_contains("cc2")) send_ctrl(hp, DADA_CTRL_CMD_FORCE_ORIENT, 2u, "Sent FORCE_ORIENT=CC2");
        else if (cmd_contains("ccauto")) send_ctrl(hp, DADA_CTRL_CMD_FORCE_ORIENT, 0u, "Sent FORCE_ORIENT=AUTO");
        else if (cmd_contains("otg_on")) send_ctrl(hp, DADA_CTRL_CMD_SET_OTG_BOOST, 1u, "Sent OTG_BOOST=1");
        else if (cmd_contains("otg_off")) send_ctrl(hp, DADA_CTRL_CMD_SET_OTG_BOOST, 0u, "Sent OTG_BOOST=0");
        else if (cmd_contains("fast_on")) send_ctrl(hp, DADA_CTRL_CMD_SET_FAST_CHG, 1u, "Sent FAST_CHG=1");
        else if (cmd_contains("fast_off")) send_ctrl(hp, DADA_CTRL_CMD_SET_FAST_CHG, 0u, "Sent FAST_CHG=0");
        else if (cmd_contains("wls_on")) send_ctrl(hp, DADA_CTRL_CMD_SET_WLS_CHG, 1u, "Sent WLS_CHG=1");
        else if (cmd_contains("wls_off")) send_ctrl(hp, DADA_CTRL_CMD_SET_WLS_CHG, 0u, "Sent WLS_CHG=0");
    }

    print_status(hp);

    if (cmd_contains("dpprobe")) {
        run_dp_op(hp, DADA_DP_OP_PROBE, 0u, 2u);
    } else if (cmd_contains("dppll")) {
        run_dp_op(hp, DADA_DP_OP_SELFTEST_PLL, 0u, 2u);
    } else if (cmd_contains("dpsbu")) {
        run_dp_op(hp, DADA_DP_OP_SELFTEST_SBU, 0u, 2u);
    } else if (cmd_contains("dptpg")) {
        uint32_t lmode = cmd_contains("rbr") ? 1u : (cmd_contains("hbr") ? 3u : (cmd_contains("4lane") ? 4u : 2u));
        run_dp_op(hp, DADA_DP_OP_ENABLE_TPG, cmd_contains("cc2") ? 1u : 0u, lmode);
    } else if (cmd_contains("dpdump")) {
        for (uint32_t pg = 0u; pg < 12u; pg++) {
            run_dp_video_op(hp, DADA_DP_VID_OP_DIAG_DUMP, pg, 0u);
        }
    } else if (cmd_contains("dpedid")) {
        run_dp_video_op(hp, DADA_DP_VID_OP_PROBE_EDID, cmd_contains("cc2") ? 2u : (cmd_contains("cc1") ? 1u : 0u), 0u);
    } else if (cmd_contains("dpvid")) {
        run_dp_video_op(hp, DADA_DP_VID_OP_ENABLE_VIDEO,
                        cmd_contains("cc2") ? 2u : (cmd_contains("cc1") ? 1u : 0u),
                        cmd_contains("1080p") ? 1u : 0u);
    } else if (cmd_contains("dpstat")) {
        run_dp_video_op(hp, DADA_DP_VID_OP_STATUS, 0u, 0u);
    } else if (cmd_contains("dpcd")) {
        run_dp_op(hp, DADA_DP_OP_DUMP_DPCD, cmd_contains("cc2") ? 2u : (cmd_contains("cc1") ? 1u : 0u), 2u);
    } else if (cmd_contains("dpoff")) {
        run_dp_op(hp, DADA_DP_OP_DISABLE, 0u, 2u);
    } else if (cmd_contains("usbdiag")) {
        print_usbdiag(hp);
    } else if (cmd_contains("probe")) {
        print_probe(hp, cmd_contains("wake") ? DADA_PROBE_FLAG_WAKE_SC8585 : 0u);
    }
    if (cmd_contains("scanpd")) {
        run_scanpd(hp);
    }

    CloseHandle(hp);
    ExitProcess(0);
}
