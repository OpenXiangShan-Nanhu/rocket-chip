// See LICENSE.SiFive for license details.

#include "riscv-pk/encoding.h"

#ifndef CSR_DSCRATCH1
#define CSR_DSCRATCH1 (CSR_DSCRATCH0 + 1)
#endif

// These are implementation-specific addresses in the Debug Module, relative to entry
#define HALTED    -0x700  // 0x100
#define GOING     -0x6FC  // 0x104
#define RESUMING  -0x6F8  // 0x108
#define EXCEPTION -0x6F4  // 0x10C

// Region of memory where each hart has 1 byte to read.
#define FLAGS     -0x400  // 0x400
#define FLAG_GO     0
#define FLAG_RESUME 1

#define MPRVEN    16
#define ROMBASE   0x800

        .option norvc
        .option norelax
        .global entry
        .global exception

        // Return the bit to restore in s0. With MPRV clear, leave dcsr alone.
        .macro enter_mmio
        csrr  s0, CSR_MSTATUS
        srli  s0, s0, 17
        andi  s0, s0, 1
        beqz  s0, 1f
        csrrci s0, CSR_DCSR, MPRVEN
        andi  s0, s0, MPRVEN
1:
        la    s1, entry
        .endm

// 0x800
entry:
        csrw  CSR_DSCRATCH1, s1
        j     _entry

// 0x808
exception:
        // ABSTRACT clears dscratch0 before entering the Program Buffer.
        // During the ISA check and DATA transfer, its low bits identify
        // the GPR exchanged with dscratch1 (1 for s0, 2 for s1).
        csrrw s0, CSR_DSCRATCH0, s0
        beqz  s0, report_exception
        addi  s0, s0, -MPRVEN
        bltz  s0, recover_base
        csrsi CSR_DCSR, MPRVEN
recover_base:
        andi  s0, s0, 1
        bnez  s0, recover_s0
        csrr  s1, CSR_DSCRATCH1
        j     report_exception
recover_s0:
        csrr  s0, CSR_DSCRATCH1
        csrw  CSR_DSCRATCH0, s0
report_exception:
        csrw  CSR_DSCRATCH1, s1
        enter_mmio
        sw    zero, EXCEPTION(s1)
        j     park

_entry:
        csrw  CSR_DSCRATCH0, s0
        enter_mmio
park:
        // Order prior DATA, Program Buffer or EXCEPTION writes before HALTED.
        fence
        bnez  s0, loop_mprven

        // Both scratch CSRs hold user GPRs while parked. Remember the
        // restore mask in control flow, including across repeated polls.
        .macro wait_for_command mask
1:
        csrr  s0, CSR_MHARTID
        sw    s0, HALTED(s1)
        add   s0, s0, s1
        lbu   s0, FLAGS(s0)
        andi  s0, s0, (1 << FLAG_GO) | (1 << FLAG_RESUME)
        beqz  s0, 1b
        andi  s0, s0, (1 << FLAG_GO)
        beqz  s0, 2f
        li    s0, \mask
        j     go
2:
        csrr  s0, CSR_MHARTID
        sw    s0, RESUMING(s1)
        .if \mask
        csrsi CSR_DCSR, MPRVEN
        .endif
        csrr  s0, CSR_DSCRATCH0
        csrr  s1, CSR_DSCRATCH1
        dret
        .endm

        wait_for_command 0
loop_mprven:
        wait_for_command MPRVEN

go:
        // Pass the mask to ABSTRACT and keep MPRVEN suppressed through DATA.
        csrrw s0, CSR_DSCRATCH0, s0
        // Rocket invalidates the I-cache on a Debug Mode jalr.
        jalr  zero, %lo(icache - ROMBASE)(s1)
icache:
        sw    zero, GOING(s1)
        csrrw s1, CSR_DSCRATCH1, s1
        j     whereto

        // END OF ACTUAL "ROM" CONTENTS. BELOW IS JUST FOR LINKER SCRIPT.

.section .whereto
whereto:
        nop
        // Variable "ROM" This is : jal x0 abstract, jal x0 program_buffer,
        //                or jal x0 resume, as desired.
        //                Debug Module state machine tracks what is 'desired'.
        //                We don't need/want to use jalr here because all of the
        //                Variable ROM contents are set by
        //                Debug Module before setting the OK_GO byte.
