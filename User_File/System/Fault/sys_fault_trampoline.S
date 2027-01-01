/**
 * @file    sys_fault_trampoline.S
 * @author  zzm
 * @brief   保留 EXC_RETURN 和异常栈帧，切到独立故障栈
 */

.syntax unified
.thumb

.section .ram_d1_data.sys_fault_stack,"aw",%nobits
.balign 8
.space 4096
.Lfault_stack_top:

.section .text.Sys_Fault_Trampoline,"ax",%progbits
.global Sys_Fault_Trampoline
.type Sys_Fault_Trampoline, %function
.thumb_func
Sys_Fault_Trampoline:
    cpsid i
    mov r0, lr
    tst lr, #4
    ite eq
    mrseq r1, msp
    mrsne r1, psp
    /* IPSR 3..6 对应 Fault_Type 1..4。 */
    mrs r2, ipsr
    subs r2, #2
    ldr r3, =.Lfault_stack_top
    msr msp, r3
    b Sys_Fault_Handle_Exception
.size Sys_Fault_Trampoline, .-Sys_Fault_Trampoline
