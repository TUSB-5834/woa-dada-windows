/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#pragma once
#define WCN_TEMPORAL_KEY_BYTES 16u
#define WCN_TKIP_MIC_BYTES 8u
#define WCN_TKIP_KEY_BYTES (WCN_TEMPORAL_KEY_BYTES+2u*WCN_TKIP_MIC_BYTES)

/* Microsoft supplies STA RX MIC then TX MIC. WMI expects TX then RX. */
static __inline BOOLEAN WcnPackTkipGroupKey(UCHAR *out,const UCHAR *key,ULONG key_bytes,
                                            const UCHAR *mic,ULONG mic_bytes)
{
    if(!out||!key||!mic||key_bytes!=WCN_TEMPORAL_KEY_BYTES||mic_bytes!=2*WCN_TKIP_MIC_BYTES)
        return FALSE;
    RtlCopyMemory(out,key,WCN_TEMPORAL_KEY_BYTES);
    RtlCopyMemory(out+WCN_TEMPORAL_KEY_BYTES,mic+WCN_TKIP_MIC_BYTES,WCN_TKIP_MIC_BYTES);
    RtlCopyMemory(out+WCN_TEMPORAL_KEY_BYTES+WCN_TKIP_MIC_BYTES,mic,WCN_TKIP_MIC_BYTES);
    return TRUE;
}
