/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#pragma once
#include <stdint.h>

/* One result per preferred BSS. Keep the order stable for the snapshot ABI. */
#define WCN_CONNECT_REASONS(X) \
    X(Accepted) \
    X(TlvParse) \
    X(StationBusy) \
    X(ScanBusy) \
    X(ScanNotPassed) \
    X(SsidCount) \
    X(SsidLength) \
    X(AuthCount) \
    X(AuthUnsupported) \
    X(PmfUnavailable) \
    X(PmfRequired) \
    X(UnicastCipher) \
    X(MulticastCipher) \
    X(RoamParameters) \
    X(OweGroup) \
    X(P2pAuth) \
    X(NoPreferredBss) \
    X(CandidatesFiltered) \
    X(P2pRoam) \
    X(P2pConnectIes) \
    X(FtPrepare) \
    X(RoamCurrentBss) \
    X(PmkidLength) \
    X(FrameBand) \
    X(FrameBody) \
    X(CacheMiss) \
    X(Rssi) \
    X(SecondaryChannel) \
    X(VendorIes) \
    X(WpsIe) \
    X(WpsPolicy) \
    X(FtParameters) \
    X(BandDisabled) \
    X(FrameHeader) \
    X(Frequency) \
    X(FrequencyBand) \
    X(ChannelMissing) \
    X(ChannelFlags) \
    X(IeLength) \
    X(SsidIe) \
    X(DuplicateRsn) \
    X(RateIe) \
    X(MandatoryRate) \
    X(RateCapacity) \
    X(SsidMismatch) \
    X(RatesMissing) \
    X(OpenPrivacy) \
    X(RsnMissing) \
    X(RsnAuth) \
    X(RsnVersion) \
    X(RsnGroupCipher) \
    X(RsnPairwiseList) \
    X(RsnAkmList) \
    X(RsnCapsLength) \
    X(RsnPmf) \
    X(RsnPmkids) \
    X(RsnTrailing) \
    X(RsnMgmtCipher) \
    X(RsnPairwiseCipher) \
    X(RsnAkm) \
    X(EssCapability) \
    X(BeaconInterval) \
    X(GroupBssid) \
    X(PhyCapabilities) \
    X(RequiredHt) \
    X(RequiredVht) \
    X(RequiredHe) \
    X(RequiredEht) \
    X(P2pCapabilities) \
    X(WpsAdvertisement) \
    X(SecondaryCombination)

typedef enum {
#define WCN_REASON_ID(name) WcnReason##name,
    WCN_CONNECT_REASONS(WCN_REASON_ID)
#undef WCN_REASON_ID
    WcnReasonCount
} WCN_CONNECT_REASON;

typedef struct {
    uint32_t channel, frequency, channel_flags, mandatory_rate;
    uint32_t rsn_group_suite, rsn_caps, wanted_akm, ft_flags;
} WCN_CANDIDATE_FACTS;

typedef struct {
    uint32_t sequence, transaction, status, reason;
    uint32_t ssid_count, ssid_length, preferred_count, scan_passed;
    uint32_t auth_count, auth[16];
    uint32_t unicast_count, unicast[8], multicast_count, multicast[8];
    uint32_t pmf_requested, pmf_available, hidden, cipher;
    uint32_t considered, matched, first_reject, first_index;
    WCN_CANDIDATE_FACTS first_facts;
    uint32_t wps_retries, wps_first_reject;
    uint32_t rejections[WcnReasonCount];
} WCN_CONNECT_EVALUATION;
