/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t BOOLEAN, UCHAR;
typedef uint16_t USHORT;
typedef uint32_t ULONG;
#define TRUE 1
#define FALSE 0
#define RtlCopyMemory memcpy
#define RtlMoveMemory memmove
#define RtlZeroMemory(p,n) memset(p,0,n)
static size_t RtlCompareMemory(const void *a,const void *b,size_t n)
{
    size_t i=0;
    while(i<n && ((const UCHAR*)a)[i]==((const UCHAR*)b)[i])i++;
    return i;
}
#include "../../qcom-wlan/security-policy.h"
#include "../../qcom-wlan/station-key.h"

static void negotiation(void)
{
    UCHAR ie[80],pmkid[16]={0x42};
    for (unsigned tkip=0;tkip<2;tkip++) {
        for (unsigned mfp=0;mfp<2;mfp++) {
            for (unsigned cached=0;cached<2;cached++) {
                ULONG n=WcnRsnBuildCached(ie,WCN_AUTH_PSK,mfp,FALSE,cached?pmkid:NULL,tkip);
                assert(n==ie[1]+2u && ie[7]==(tkip?2:4) && ie[13]==4 && ie[19]==2);
                if(cached)assert(ie[22]==1 && !memcmp(ie+24,pmkid,16));
                BOOLEAN negotiated=TRUE;
                WCN_CANDIDATE_FACTS facts={0};
                unsigned mask=tkip?WCN_GROUP_ALLOW_TKIP:WCN_GROUP_ALLOW_CCMP;
                assert(WcnCheckRsnAkm(ie+2,n-2,WCN_AUTH_PSK,2,&negotiated,&facts,mask)==WcnReasonAccepted);
                assert(negotiated==mfp && facts.rsn_group_suite==(0x000fac00u|ie[7]));
                negotiated=TRUE;
                assert(WcnCheckRsnAkm(ie+2,n-2,WCN_AUTH_PSK,2,&negotiated,NULL,
                    tkip?WCN_GROUP_ALLOW_CCMP:WCN_GROUP_ALLOW_TKIP)!=WcnReasonAccepted);
            }
        }
    }
    ULONG n=WcnRsnBuildCached(ie,WCN_AUTH_PSK,FALSE,FALSE,NULL,TRUE);
    BOOLEAN pmf=TRUE;
    assert(!WcnRsnAccept(ie+2,n-2,WCN_AUTH_PSK,&pmf)); /* existing AP policy */
    assert(WcnCheckRsnAkm(ie+2,n-2,WCN_AUTH_SAE,8,&pmf,NULL,3)==WcnReasonRsnGroupCipher);
    ie[13]=2;
    assert(WcnCheckRsnAkm(ie+2,n-2,WCN_AUTH_PSK,2,&pmf,NULL,3)==WcnReasonRsnPairwiseCipher);
    ie[13]=4;ie[20]=64;
    assert(WcnCheckRsnAkm(ie+2,n-2,WCN_AUTH_PSK,2,&pmf,NULL,3)==WcnReasonRsnPmf);
}

static void mic_layout(void)
{
    UCHAR tk[16],mic[16],wire[32],previous[32];
    for(unsigned i=0;i<16;i++){tk[i]=(UCHAR)i;mic[i]=(UCHAR)(16+i);}
    assert(WcnPackTkipGroupKey(wire,tk,sizeof(tk),mic,sizeof(mic)));
    assert(!memcmp(wire,tk,16) && !memcmp(wire+16,mic+8,8) && !memcmp(wire+24,mic,8));
    memcpy(previous,wire,sizeof(wire));
    assert(!WcnPackTkipGroupKey(wire,tk,15,mic,16));
    assert(!WcnPackTkipGroupKey(wire,tk,16,mic,8));
    assert(!memcmp(previous,wire,sizeof(wire)));
}
int main(void)
{
    negotiation();
    mic_layout();
    puts("RSN group negotiation, PMKID, PMF and WDI-to-WMI MIC layout passed");
    return 0;
}
