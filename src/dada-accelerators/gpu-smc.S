/* LLVM COFF counterpart of the Ace SMCCC wrapper in qcom-gpu/smc.asm. */
    .text
    .p2align 2
    .globl GpuSmc
    .seh_proc GpuSmc
GpuSmc:
    sub sp, sp, #16
    .seh_stackalloc 16
    stp x19, x30, [sp]
    .seh_save_lrpair x19, 0
    .seh_endprologue
    mov x19, x0
    ldp x0, x1, [x19]
    ldp x2, x3, [x19, #16]
    ldp x4, x5, [x19, #32]
    ldp x6, x7, [x19, #48]
    smc #0
    stp x0, x1, [x19]
    stp x2, x3, [x19, #16]
    stp x4, x5, [x19, #32]
    stp x6, x7, [x19, #48]
    .seh_startepilogue
    ldp x19, x30, [sp]
    .seh_save_lrpair x19, 0
    add sp, sp, #16
    .seh_stackalloc 16
    .seh_endepilogue
    ret
    .seh_endproc
