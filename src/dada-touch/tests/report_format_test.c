/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../drv/report_format.h"
static void put(uint8_t *data, size_t *bit, unsigned width, uint32_t value)
{
    assert(width <= 32);
    for (unsigned i = 0; i < width; i++) {
        if ((value >> i) & 1u) data[(*bit+i)/8] |= (uint8_t)(1u << ((*bit+i)%8));
    }
    *bit += width;
}
int main(void)
{
    /* Native packed coordinates plus optional pressure and trailing frame rate. */
    const uint8_t native[] = {5,32,0x18,8,1,6,4,7,4,8,12,9,12,0x0a,8,3,0x11,8,0};
    DTR_LAYOUT l; DTR_FRAME out; uint8_t data[128] = {0}; size_t bit = 0;
    assert(!DtrCompile(native,sizeof(native),&l));
    put(data,&bit,32,0x12345678); put(data,&bit,8,2);
    put(data,&bit,4,2); put(data,&bit,4,1); put(data,&bit,12,120); put(data,&bit,12,267); put(data,&bit,8,80);
    put(data,&bit,4,9); put(data,&bit,4,2); put(data,&bit,12,1200); put(data,&bit,12,2670); put(data,&bit,8,255);
    put(data,&bit,8,60);
    assert(!DtrDecode(native,&l,data,bit/8,10,1200,2670,&out));
    assert(out.active==((1u<<2)|(1u<<9)) && out.x[2]==120 && out.y[9]==2670);
    DTR_FRAME before = out;
    assert(DtrDecode(native,&l,data,bit/8-1,10,1200,2670,&out)); assert(!memcmp(&before,&out,sizeof(out)));
    data[4]=11; assert(DtrDecode(native,&l,data,bit/8,10,1200,2670,&out)); data[4]=2;
    data[10]=(uint8_t)((data[10]&0xf0)|2); assert(DtrDecode(native,&l,data,bit/8,10,1200,2670,&out));
    memset(data,0,sizeof(data)); bit=0;put(data,&bit,32,0);put(data,&bit,8,0);put(data,&bit,8,60);
    assert(!DtrDecode(native,&l,data,bit/8,10,1200,2670,&out) && !out.active);

    const uint8_t inferred[] = {5,32,1,6,4,7,4,8,12,9,12,3,0};
    assert(!DtrCompile(inferred,sizeof(inferred),&l)); memset(data,0,sizeof(data));bit=0;
    put(data,&bit,32,0);put(data,&bit,4,7);put(data,&bit,4,1);put(data,&bit,12,100);put(data,&bit,12,200);
    assert(!DtrDecode(inferred,&l,data,bit/8,10,1200,2670,&out) && out.active==(1u<<7));
    assert(!DtrDecode(inferred,&l,data,4,10,1200,2670,&out) && !out.active);
    const uint8_t empty[] = {1,6,4,7,4,8,12,9,12,3,0};
    assert(!DtrCompile(empty,sizeof(empty),&l)); assert(!DtrDecode(empty,&l,data,0,10,1200,2670,&out) && !out.active);

    /* All-object loops infer stable IDs and honor per-object byte alignment. */
    const uint8_t all[] = {2,7,4,8,12,9,12,4,3,0};
    assert(!DtrCompile(all,sizeof(all),&l));memset(data,0,sizeof(data));bit=0;
    for (unsigned i=0;i<10;i++) {
        put(data,&bit,4,i==9?1:0);put(data,&bit,12,i==9?1200:0);put(data,&bit,12,i==9?2670:0);
        bit=(bit+7)&~(size_t)7;
    }
    assert(!DtrDecode(all,&l,data,bit/8,10,1200,2670,&out) && out.active==(1u<<9));
    assert(DtrDecode(all,&l,data,bit/8-1,10,1200,2670,&out));

    /* Reject malformed programs before any frame can become HID input. */
    for (size_t bytes=0;bytes<sizeof(native);bytes++) assert(DtrCompile(native,bytes,&l));
    const uint8_t missing[] = {1,6,8,7,8,8,16,3,0}; assert(DtrCompile(missing,sizeof(missing),&l));
    const uint8_t nested[] = {1,2,6,8,7,8,8,16,9,16,3,0}; assert(DtrCompile(nested,sizeof(nested),&l));
    const uint8_t wide[] = {1,6,32,7,8,8,16,9,16,3,0}; assert(DtrCompile(wide,sizeof(wide),&l));
    const uint8_t zero[] = {1,6,8,7,8,8,0,9,16,3,0}; assert(DtrCompile(zero,sizeof(zero),&l));
    const uint8_t optional[] = {0xf0,0,0x18,8,1,6,8,7,8,8,16,9,16,3,0};
    assert(!DtrCompile(optional,sizeof(optional),&l));memset(data,0,sizeof(data));data[0]=0;
    assert(!DtrDecode(optional,&l,data,1,10,1200,2670,&out));
    puts("Report format tests passed: packed fields, optional data, active/all loops, count inference, empty/lift frames, alignment, malformed programs and payload bounds");
}
