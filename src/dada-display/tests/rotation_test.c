#include <assert.h>
#include "../dod/rotation.h"
int main(void) {
    uint32_t source[]={1,2,3,4,5,6}, frame[6];
    const uint32_t expected[][6]={{1,2,3,4,5,6},{4,1,5,2,6,3},{6,5,4,3,2,1},{3,6,2,5,1,4}};
    for(uint32_t q=0;q<4;q++) {
        uint32_t sw=q&1?3:2,sh=q&1?2:3;
        memset(frame,0,sizeof(frame));DADA_RECT full={0,0,(int32_t)sw,(int32_t)sh};
        DadaRotatedDirty((uint8_t*)frame,8,2,3,(uint8_t*)source,sw*4,q,&full);
        assert(!memcmp(frame,expected[q],sizeof(frame)));
        DADA_RECT dest={0,1,(int32_t)sw,(int32_t)sh};
        uint32_t moved[6];memcpy(moved,frame,sizeof(frame));
        DadaRotatedMove((uint8_t*)moved,8,2,3,q,&dest,0,0);
        uint32_t srcMoved[6];memcpy(srcMoved,source,sizeof(source));
        for(uint32_t y=1;y<sh;y++)for(uint32_t x=0;x<sw;x++)srcMoved[y*sw+x]=source[(y-1)*sw+x];
        memset(frame,0,sizeof(frame));
        DadaRotatedDirty((uint8_t*)frame,8,2,3,(uint8_t*)srcMoved,sw*4,q,&full);
        assert(!memcmp(frame,moved,sizeof(frame)));
    }
    return 0;
}
