#ifndef DADA_DISPLAY_TARGET_MODE_H
#define DADA_DISPLAY_TARGET_MODE_H

// QueryVidPnInterface uses V1. Only fill its fields; the OS factory owns Id
// and the newer tail. In particular, V1 AddMode requires MinimumVSyncFreq
// to retain the factory's UNINITIALIZED sentinel. NOTSPECIFIED is different.
static inline void DadaInitializeTargetModeV1(D3DKMDT_VIDPN_TARGET_MODE *mode,
                                             D3DKMDT_VIDEO_SIGNAL_INFO signal,
                                             D3DKMDT_MODE_PREFERENCE preference) {
    mode->VideoSignalInfo=signal;
    mode->WireFormatAndPreference.Value=0;
    mode->Preference=preference;
}

#endif
