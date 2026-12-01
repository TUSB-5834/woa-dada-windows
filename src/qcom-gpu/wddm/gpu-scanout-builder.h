#pragma once
static inline unsigned A830CopyPacket(unsigned op,unsigned count) {
    unsigned a=op,b=count;a^=a>>4;a^=a>>2;a^=a>>1;
    b^=b>>8;b^=b>>4;b^=b>>2;b^=b>>1;
    return 0x70000000u|(op<<16)|count|((~a&1)<<23)|((~b&1)<<15);
}
static inline unsigned A830RegPacket(unsigned reg,unsigned count) {
    unsigned a=reg,b=count;a^=a>>16;a^=a>>8;a^=a>>4;a^=a>>2;a^=a>>1;
    b^=b>>4;b^=b>>2;b^=b>>1;
    return 0x40000000u|(reg<<8)|count|((~a&1)<<27)|((~b&1)<<7);
}
static inline unsigned A830BuildGpuCopy(unsigned *commands,unsigned capacity,
    unsigned long long source,unsigned long long sourceBytes,unsigned sourcePitch,
    unsigned long long destination,unsigned long long destinationBytes,unsigned destinationPitch,
    unsigned width,unsigned height) {
    if(!commands || !width || !height || width>0x3fffffffu ||
       ((source|destination|sourcePitch|destinationPitch)&3u) ||
       sourcePitch<width*4u || destinationPitch<width*4u || height>(0xffffffffu-8u)/6u)return 0;
    unsigned long long srcNeed=(unsigned long long)(height-1)*sourcePitch+width*4u;
    unsigned long long dstNeed=(unsigned long long)(height-1)*destinationPitch+width*4u;
    if(srcNeed>sourceBytes || dstNeed>destinationBytes ||
       source+srcNeed<source || destination+dstNeed<destination ||
       (source<destination+dstNeed && destination<source+srcNeed))return 0;
    /* Adreno 830 (A8XX) hardware 2D blit engine (CP_BLIT): ~10x faster than
       scalar SQE CP_MEMCPY and emits 50 dwords instead of 6*height dwords. */
    if(width<=16384u && height<=16384u &&
       ((source|destination|sourcePitch|destinationPitch)&0x3fu)==0 &&
       sourcePitch<=0x1fffffu && destinationPitch<=0x3fffc0u && capacity>=52u) {
        unsigned at=0;
        commands[at++]=A830CopyPacket(0x17,1);commands[at++]=1u;       /* CP_THREAD_CONTROL: BR */
        commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */
        commands[at++]=A830CopyPacket(0x46,1);commands[at++]=33u;      /* CCU_CLEAN_COLOR */
        commands[at++]=A830CopyPacket(0x46,1);commands[at++]=25u;      /* CCU_INVALIDATE_COLOR */
        commands[at++]=A830CopyPacket(0x46,1);commands[at++]=51u;      /* CACHE_INVALIDATE7 */
        commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */

        commands[at++]=A830RegPacket(0x88e5u,1);
        commands[at++]=0x087009f0u;                                    /* A830 sysmem RB_CCU_CACHE_CNTL */

        commands[at++]=A830RegPacket(0x8c00u,2);
        commands[at++]=0x00f03000u;                                    /* RB_A2D_BLT_CNTL: FMT6_8_8_8_8_UNORM, mask 0xf */
        commands[at++]=0x00000000u;                                    /* RB_A2D_PIXEL_CNTL: disabled */

        commands[at++]=A830RegPacket(0x8500u,7);
        commands[at++]=0x00f03000u;                                    /* GRAS_A2D_BLT_CNTL */
        commands[at++]=0u;                                             /* GRAS_A2D_SRC_XMIN */
        commands[at++]=(width-1u)<<8;                                  /* GRAS_A2D_SRC_XMAX */
        commands[at++]=0u;                                             /* GRAS_A2D_SRC_YMIN */
        commands[at++]=(height-1u)<<8;                                 /* GRAS_A2D_SRC_YMAX */
        commands[at++]=0u;                                             /* GRAS_A2D_DEST_TL */
        commands[at++]=(width-1u)|((height-1u)<<16);                   /* GRAS_A2D_DEST_BR */

        commands[at++]=A830RegPacket(0xb2d2u,1);
        commands[at++]=0x20000000u;                                    /* TPL1_A2D_BLT_CNTL: A6XX_TEX_2D */

        commands[at++]=A830RegPacket(0xa9bfu,1);
        commands[at++]=0x0000f180u;                                    /* SP_A2D_OUTPUT_INFO */

        commands[at++]=A830RegPacket(0xb2c0u,5);
        commands[at++]=0x00500030u;                                    /* TPL1_A2D_SRC_TEXTURE_INFO */
        commands[at++]=width|(height<<15);                             /* TPL1_A2D_SRC_TEXTURE_SIZE */
        commands[at++]=(unsigned)source;
        commands[at++]=(unsigned)(source>>32);
        commands[at++]=sourcePitch<<3;                                 /* TPL1_A2D_SRC_TEXTURE_PITCH */

        commands[at++]=A830RegPacket(0x8c17u,4);
        commands[at++]=0x00000030u;                                    /* RB_A2D_DEST_BUFFER_INFO */
        commands[at++]=(unsigned)destination;
        commands[at++]=(unsigned)(destination>>32);
        commands[at++]=destinationPitch>>6;                            /* RB_A2D_DEST_BUFFER_PITCH */

        commands[at++]=A830CopyPacket(0x2c,1);commands[at++]=3u;       /* CP_BLIT: BLIT_OP_SCALE */

        commands[at++]=A830CopyPacket(0x46,1);commands[at++]=33u;      /* CCU_CLEAN_COLOR */
        commands[at++]=A830CopyPacket(0x46,1);commands[at++]=25u;      /* CCU_INVALIDATE_COLOR */
        commands[at++]=A830CopyPacket(0x46,1);commands[at++]=49u;      /* CACHE_CLEAN */
        commands[at++]=A830CopyPacket(0x12,0);                         /* CP_WAIT_MEM_WRITES */
        commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */
        commands[at++]=A830CopyPacket(0x17,1);commands[at++]=3u;       /* CP_THREAD_CONTROL: BOTH */
        if(at&1u)commands[at++]=A830CopyPacket(0x10,0);
        return at;
    }
    unsigned words=height*6u+8u;if(capacity<words)return 0;
    unsigned at=0;
    commands[at++]=A830CopyPacket(0x17,1);commands[at++]=1; /* BR only */
    commands[at++]=A830CopyPacket(0x26,0); /* GPU-side WFI, no host wait */
    for(unsigned y=0;y<height;y++) {
        unsigned long long src=source+(unsigned long long)y*sourcePitch;
        unsigned long long dst=destination+(unsigned long long)y*destinationPitch;
        commands[at++]=A830CopyPacket(0x75,5);commands[at++]=width;
        commands[at++]=(unsigned)src;commands[at++]=(unsigned)(src>>32);
        commands[at++]=(unsigned)dst;commands[at++]=(unsigned)(dst>>32);
    }
    commands[at++]=A830CopyPacket(0x12,0); /* CP_WAIT_MEM_WRITES */
    commands[at++]=A830CopyPacket(0x17,1);commands[at++]=3;
    /* Two CP_NOP payload dwords keep an even, stable packet tail. */
    commands[at++]=A830CopyPacket(0x10,1);commands[at++]=0;
    return at;
}

#ifdef DADA_UNIFIED_GPU
#include "gpu-color-shader-bin.h"

typedef struct {
    unsigned long long ShaderAddress;
    unsigned long long SrcAddress;
    unsigned long long DstAddress;
    unsigned long long LutAddress;
    unsigned long long IgcAddress;
    unsigned Width;
    unsigned Height;
    unsigned SrcPitchBytes;
    unsigned DstPitchBytes;
    unsigned Format;      /* 0=BGRA8, 1=FP16 scRGB, 2=A2B10G10R10, 3=A2R10G10B10, 4=RGBA8 */
    unsigned Flags;       /* bit0=LUT3D, bit1=IGC, bit2=MATRIX, bit3=DITHER */
    unsigned InvPeakBits; /* IEEE-754 float bits of 80.0 / effectivePeakNits */
    unsigned KneeBits;    /* IEEE-754 float bits of soft-shoulder knee */
    unsigned Matrix[12];  /* 3x vec4 float bits (Matrix[3] = rolloff for HDR) */
} A830_COLOR_PASS;

static inline unsigned A830BuildGpuColorPass(unsigned *commands,unsigned capacity,const A830_COLOR_PASS *p) {
    if(!commands || !p || capacity<128u || !p->Width || !p->Height || p->Width>16384u || p->Height>16384u)return 0;
    if(!p->ShaderAddress || !p->SrcAddress || !p->DstAddress)return 0;
    if((p->ShaderAddress&0x3fu) || ((p->SrcAddress|p->DstAddress|p->SrcPitchBytes|p->DstPitchBytes)&3u))return 0;
    unsigned ngroupsX=(p->Width+A830_CS_LOCAL_X-1u)/A830_CS_LOCAL_X;
    unsigned ngroupsY=(p->Height+A830_CS_LOCAL_Y-1u)/A830_CS_LOCAL_Y;
    unsigned at=0;

    /* Sync prior rendering before compute dispatch. */
    commands[at++]=A830CopyPacket(0x17,1);commands[at++]=1u;       /* CP_THREAD_CONTROL: BR */
    commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */
    commands[at++]=A830CopyPacket(0x46,1);commands[at++]=33u;      /* CCU_CLEAN_COLOR */
    commands[at++]=A830CopyPacket(0x46,1);commands[at++]=25u;      /* CCU_INVALIDATE_COLOR */
    commands[at++]=A830CopyPacket(0x46,1);commands[at++]=51u;      /* CACHE_INVALIDATE7 */
    commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */

    /* Adreno 830 (A8XX) SP Compute Pipeline State */
    commands[at++]=A830RegPacket(0xab00u,1);
    commands[at++]=0x00000005u;                                    /* SP_MODE_CNTL: CONSTANT_DEMOTION | ISAMMODE_GL */
    commands[at++]=A830RegPacket(0xab1fu,1);
    commands[at++]=0x00000020u;                                    /* SP_UPDATE_CNTL (A8XX): CS_STATE */

    commands[at++]=A830RegPacket(0xa9cdu,1);
    commands[at++]=((A830_CS_CONSTLEN>>2)&0xffu)|(1u<<8);          /* SP_CS_CONST_CONFIG: constlen/4 | ENABLED */

    unsigned spCsCntl0=
        (((A830_CS_MAX_HALF_REG+1u)&0x3fu)<<1)|
        (((A830_CS_MAX_REG+1u)&0x3fu)<<7)|
        ((A830_CS_BRANCHSTACK_HW&0x7fu)<<13)|
        ((A830_CS_DOUBLE_THREADSIZE&1u)<<20)|
        ((A830_CS_ROUND_ROBIN&1u)<<22)|
        ((A830_CS_EARLY_PREAMBLE&1u)<<23)|
        ((A830_CS_MERGEDREGS&1u)<<31);
    commands[at++]=A830RegPacket(0xa9b0u,2);
    commands[at++]=spCsCntl0;                                      /* SP_CS_CNTL_0 */
    commands[at++]=0x00000001u;                                    /* SP_CS_CNTL_1: SHARED_SIZE=1, CONSTLEN_128 */

    commands[at++]=A830RegPacket(0xa9b3u,12);
    commands[at++]=0u;                                             /* 0xa9b3 SP_CS_PROGRAM_COUNTER_OFFSET */
    commands[at++]=(unsigned)p->ShaderAddress;                     /* 0xa9b4 SP_CS_BASE_LO */
    commands[at++]=(unsigned)(p->ShaderAddress>>32);               /* 0xa9b5 SP_CS_BASE_HI */
    commands[at++]=0u;                                             /* 0xa9b6 SP_CS_PVT_MEM_PARAM */
    commands[at++]=0u;                                             /* 0xa9b7 SP_CS_PVT_MEM_BASE_LO */
    commands[at++]=0u;                                             /* 0xa9b8 SP_CS_PVT_MEM_BASE_HI */
    commands[at++]=0u;                                             /* 0xa9b9 SP_CS_PVT_MEM_SIZE */
    commands[at++]=0u;                                             /* 0xa9ba SP_CS_TSIZE */
    commands[at++]=0x00000100u;                                    /* 0xa9bb SP_CS_CONFIG: ENABLED */
    commands[at++]=A830_CS_INSSLEN;                                /* 0xa9bc SP_CS_INSTR_SIZE */
    commands[at++]=0u;                                             /* 0xa9bd SP_CS_PVT_MEM_STACK_OFFSET */
    commands[at++]=0u;                                             /* 0xa9be SP_CS_HYSTERESIS */

    commands[at++]=A830RegPacket(0xa9c2u,2);
    commands[at++]=(A830_CS_WGID_REGID&0xffu)|(0xfcu<<8)|(0xfcu<<16)|((A830_CS_LOCALID_REGID&0xffu)<<24); /* SP_CS_WIE_CNTL_0 */
    commands[at++]=0xfcu|((A830_CS_DOUBLE_THREADSIZE&1u)<<8)|(1u<<15); /* SP_CS_WIE_CNTL_1: TILED */

    commands[at++]=A830RegPacket(0xa9c5u,2);
    commands[at++]=0u;                                             /* 0xa9c5 SP_CS_VGS_CNTL */
    commands[at++]=0u;                                             /* 0xa9c6 SP_PS_WAVE_CNTL */

    unsigned localPack=((A830_CS_LOCAL_X-1u)<<2)|((A830_CS_LOCAL_Y-1u)<<12)|((A830_CS_LOCAL_Z-1u)<<22);
    commands[at++]=A830RegPacket(0xa9d4u,8);
    commands[at++]=3u|localPack;                                   /* 0xa9d4 SP_CS_NDRANGE_0: kerneldim=3 */
    commands[at++]=ngroupsX*A830_CS_LOCAL_X;                       /* 0xa9d5 SP_CS_NDRANGE_1: globalsize_x */
    commands[at++]=0u;                                             /* 0xa9d6 SP_CS_NDRANGE_2: globaloff_x */
    commands[at++]=ngroupsY*A830_CS_LOCAL_Y;                       /* 0xa9d7 SP_CS_NDRANGE_3: globalsize_y */
    commands[at++]=0u;                                             /* 0xa9d8 SP_CS_NDRANGE_4: globaloff_y */
    commands[at++]=1u;                                             /* 0xa9d9 SP_CS_NDRANGE_5: globalsize_z */
    commands[at++]=0u;                                             /* 0xa9da SP_CS_NDRANGE_6: globaloff_z */
    commands[at++]=0xfcu|((A830_CS_DOUBLE_THREADSIZE&1u)<<9)|(1u<<11)|(4u<<20)|(3u<<26); /* 0xa9db SP_CS_WGE_CNTL */

    commands[at++]=A830RegPacket(0xa9dfu,1);
    commands[at++]=localPack;                                      /* 0xa9df SP_CS_NDRANGE_7: last wg local size */

    /* CP_LOAD_STATE6_FRAG: direct load 8 vec4s (32 dwords) into CS c0.x..c7.w */
    commands[at++]=A830CopyPacket(0x34,35u);
    commands[at++]=(0u)|(1u<<14)|(0u<<16)|(0xdu<<18)|(8u<<22);     /* DST_OFF=0, ST6_CONSTANTS, SS6_DIRECT, SB6_CS_SHADER, NUM_UNIT=8 */
    commands[at++]=0u;
    commands[at++]=0u;
    /* c0: src (u64), dst (u64) */
    commands[at++]=(unsigned)p->SrcAddress;
    commands[at++]=(unsigned)(p->SrcAddress>>32);
    commands[at++]=(unsigned)p->DstAddress;
    commands[at++]=(unsigned)(p->DstAddress>>32);
    /* c1: lut (u64), igc (u64) */
    commands[at++]=(unsigned)p->LutAddress;
    commands[at++]=(unsigned)(p->LutAddress>>32);
    commands[at++]=(unsigned)p->IgcAddress;
    commands[at++]=(unsigned)(p->IgcAddress>>32);
    /* c2: width, height, srcPitchWords, dstPitchWords */
    commands[at++]=p->Width;
    commands[at++]=p->Height;
    commands[at++]=p->SrcPitchBytes>>2;
    commands[at++]=p->DstPitchBytes>>2;
    /* c3: format, flags, invPeakNits80, knee */
    commands[at++]=p->Format;
    commands[at++]=p->Flags&0xfu;
    commands[at++]=p->InvPeakBits;
    commands[at++]=p->KneeBits;
    /* c4..c6: 3x4 color matrix (c4.w = rolloff) */
    for(unsigned i=0;i<12u;i++)commands[at++]=p->Matrix[i];
    /* c7: zero pad to const_upload_unit (4 vec4s) */
    commands[at++]=0u;commands[at++]=0u;commands[at++]=0u;commands[at++]=0u;

    /* CP_EXEC_CS: dispatch compute workgroups */
    commands[at++]=A830CopyPacket(0x33,4u);
    commands[at++]=0u;
    commands[at++]=ngroupsX;
    commands[at++]=ngroupsY;
    commands[at++]=1u;

    /* Flush UCHE writes out to system/display memory */
    commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */
    commands[at++]=A830CopyPacket(0x46,1);commands[at++]=49u;      /* CACHE_CLEAN */
    commands[at++]=A830CopyPacket(0x46,1);commands[at++]=51u;      /* CACHE_INVALIDATE7 */
    commands[at++]=A830CopyPacket(0x12,0);                         /* CP_WAIT_MEM_WRITES */
    commands[at++]=A830CopyPacket(0x26,0);                         /* CP_WAIT_FOR_IDLE */
    commands[at++]=A830CopyPacket(0x17,1);commands[at++]=3u;       /* CP_THREAD_CONTROL: BOTH */
    if(at&1u)commands[at++]=A830CopyPacket(0x10,0);
    return at;
}
#endif
