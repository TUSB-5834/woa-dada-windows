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
