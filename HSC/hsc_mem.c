/* hsc_mem.c: HSC memory

   Copyright (c) 2023, Matt Burke

   Permission is hereby granted, free of charge, to any person obtaining a
   copy of this software and associated documentation files (the "Software"),
   to deal in the Software without restriction, including without limitation
   the rights to use, copy, modify, merge, publish, distribute, sublicense,
   and/or sell copies of the Software, and to permit persons to whom the
   Software is furnished to do so, subject to the following conditions:

   The above copyright notice and this permission notice shall be included in
   all copies or substantial portions of the Software.

   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
   THE AUTHOR BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
   IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
   CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   Except as contained in this notice, the name of the author shall not be
   used in advertising or otherwise to promote the sale, use or other dealings
   in this Software without prior written authorization from the author.
*/

#include "pdp11_defs.h"
#include "hsc_kg.h"

/* A251: the PSW mirror needs the pio's debug flag */
#define DBG_CWIN        0x0002                          /* window-translation trace (mirrored from hsc70_pio.c) */
extern DEVICE pio_dev;

const char *cycles[] = {
    "STD",
    "INT",
    "LCK",
    "NMA"
};

extern int32 PCSR;
extern int32 trap_req, ipl;
extern int32 CPUERR;
extern jmp_buf save_env;
extern FILE *sim_log;
extern int16 inst_pc;

extern int32 calc_ints (int32 nipl, int32 trq);

uint16 *CM = NULL;                                      /* control memory */
uint16 *DM = NULL;                                      /* data memory */
int32 CADR = 0;                                         /* control memory address */
int32 CDATA = 0;                                        /* control memory data */
int32 CCYCLE = 0;                                       /* control memory cycle */
int32 DADR = 0;                                         /* data memory address */
int32 EADR = 0;                                         /* error address */
uint32 pe_addr = 0;                                     /* parity error address */

int32 hsc_RdMemW (int32 pa)
{
int32 data;

if (pe_addr && (pe_addr == pa)) {                       /* parity error? */
    EADR = pa;
    ABORT (TRAP_PAR);
    }
if (ADDR_IS_DMEM (pa)) {
    pa = pa & DMEMMASK;
    DADR = pa;
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    data = RdxMemW (DM, pa);
    if (sim_log)
        fprintf (sim_log, "DMEM rd: %07o = %06o at %o\n", pa, data, (uint16)inst_pc);
    return data;
    }
if (ADDR_IS_CMEM (pa)) {
    pa = pa & CMEMMASK;
    CADR = (pa >> 1);                                   /* save address */
    if (PCSR & PCSR_CBK)                                /* bank swap? */
        pa = pa + (CMEMSIZE >> 1);                      /* select upper half of memory */
    if (PCSR & PCSR_NMA) {                              /* non-memory access cycle */
        CCYCLE = 07;
        data = CDATA;
        }
    else {
        data = RdxMemW (CM, pa);
        if (PCSR & PCSR_CIE) {                          /* interrupt cycle */
            CCYCLE = 02;
            if (data & 010)
                SET_INT (CB7);
            if (data & 04)
                SET_INT (CB6);
            if (data & 02)
                SET_INT (CB5);
            if (data & 01)
                SET_INT (CB4);
            trap_req = calc_ints (ipl, trap_req);       /* recalc int req */
            }
        else if (PCSR & PCSR_LCK) {                     /* lock cycle */
            CCYCLE = 04;
            WrxMemW (CM, pa, 0100000);                  /* indicate locked */
            kg_poll (pa, 300);
            }
        else CCYCLE = 01;                               /* read/write cycle */
        CDATA = data;                                   /* data history */
        }
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    if (sim_log)
        fprintf (sim_log, "CMEM rd (%s): %07o = %06o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
    return data;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        return RdxMemW (M, pa ^ 02000000);              /* yes, invert A19 */
    else
        return RdxMemW (M, pa);
    }
EADR = pa;
setCPUERR (CPUE_NXM);
ABORT (TRAP_NXM);
}

int32 hsc_RdMemB (int32 pa)
{
int32 data;

if (ADDR_IS_DMEM (pa)) {
    pa = pa & DMEMMASK;
    DADR = pa;
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    data = RdxMemB (DM, pa);
    if (sim_log)
        fprintf (sim_log, "DMEM rd: %07o = %03o at %o\n", pa, data, (uint16)inst_pc);
    return data;
    }
if (ADDR_IS_CMEM (pa)) {
    pa = pa & CMEMMASK;
    CADR = (pa >> 1);                                   /* save address */
    if (PCSR & PCSR_CBK)                                /* bank swap? */
        pa = pa + (CMEMSIZE >> 1);                      /* select upper half of memory */
    if (PCSR & PCSR_NMA) {                              /* non-memory access cycle */
        CCYCLE = 07;
        data = CDATA;
        }
    else {
        data = RdxMemB (CM, pa);
        if (PCSR & PCSR_CIE) {                          /* interrupt cycle */
            CCYCLE = 02;
            if (data & 010)
                SET_INT (CB7);
            if (data & 04)
                SET_INT (CB6);
            if (data & 02)
                SET_INT (CB5);
            if (data & 01)
                SET_INT (CB4);
            trap_req = calc_ints (ipl, trap_req);       /* recalc int req */
            }
        else if (PCSR & PCSR_LCK) {                     /* lock cycle */
            CCYCLE = 04;
            WrxMemW (CM, pa, 0100000);                  /* indicate locked */
            }
        else CCYCLE = 01;                               /* read/write cycle */
        CDATA = data;                                   /* data history */
        }
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    if (sim_log)
        fprintf (sim_log, "CMEM rd (%s): %07o = %03o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
    return data;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        return RdxMemB (M, pa ^ 02000000);              /* yes, invert A19 */
    else
        return RdxMemB (M, pa);
    }
EADR = pa;
setCPUERR (CPUE_NXM);
ABORT (TRAP_NXM);
}

void hsc_WrMemW (int32 pa, int32 data)
{
if ((pa & 0177777) == 0177776) {                    /* A251: THE PSW MIRROR - the
                                                           FW's priority writes must reach
                                                           the REAL PSW.  The FW manages
                                                           its own priority via MOVB
                                                           #xx,@#177776 (the PSW alias at
                                                           the top of its 16-bit space):
                                                           raise-to-work (146314 = 0xCCCC
                                                           = priority 6), lower-to-idle
                                                           (031463 = 0x3333 = priority 1),
                                                           the fork protocol's MOVB #300 =
                                                           priority 6.  Its PAR setup moves
                                                           the VA between boots (the entropy!)
                                                           - gen 115 = the CM path, gen 116 =
                                                           the DM path - and BOTH swallowed
                                                           the writes into the array cells:
                                                           the FW's priority = STUCK AT 7,
                                                           every EMT from the park-wake path
                                                           (the IOT at 15442 -> the CIMGR's
                                                           alloc at 36224) fired AT IPL 7 =
                                                           the fork-discipline = 007005 EVERY
                                                           TIME (gen 116's pre-verdict breath:
                                                           the tick's 146314/031463 writes at
                                                           pcs 34152/34270, swallowed!).  THE
                                                           FIX: mirror the priority bits
                                                           <7:5> into the CPU's ipl on every
                                                           write to the 177776 cell, any
                                                           path, any bank; the cell keeps the
                                                           FW's PSW image for its own
                                                           read-backs (the reads stay as-is).
                                                           The A233's window intercept = the
                                                           same mirror for the window path. */
    extern int32 ipl;                                   /* pdp11_cpu.c's priority */
    int32 npri = (data >> 5) & 7;
    sim_debug (DBG_CWIN, &pio_dev,
        "A251: PSW mirror (pa %07o, data %06o -> priority %d)\n", pa, data, npri);
    ipl = npri;
    }
if (PCSR & (PCSR_HIP | PCSR_LOP)) {                     /* setting wrong parity? */
    pe_addr = pa;
    PCSR = PCSR & ~(PCSR_HIP | PCSR_LOP);               /* reset test bits */
    }
else if (pe_addr && (pe_addr == pa))                    /* clearing wrong parity? */
    pe_addr = 0;
if (ADDR_IS_DMEM (pa)) {
    pa = pa & DMEMMASK;
    DADR = pa;
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    if (sim_log)
        fprintf (sim_log, "DMEM wr: %07o = %06o at %o\n", pa, data, (uint16)inst_pc);
    WrxMemW (DM, pa, data);
    return;
    }
if (ADDR_IS_CMEM (pa)) {
    pa = pa & CMEMMASK;
    CADR = (pa >> 1);                                   /* save address */
    CDATA = data;                                       /* data history */
    if (PCSR & PCSR_CBK)                                /* bank swap? */
        pa = pa + (CMEMSIZE >> 1);                      /* select upper half of memory */
    if (PCSR & PCSR_NMA)                                /* non-memory access cycle */
        CCYCLE = 07;
    else if (PCSR & PCSR_CIE) {                         /* interrupt cycle */
        CCYCLE = 02;
        if (data & 010)
            SET_INT (CB7);
        if (data & 04)
            SET_INT (CB6);
        if (data & 02)
            SET_INT (CB5);
        if (data & 01)
            SET_INT (CB4);
        trap_req = calc_ints (ipl, trap_req);           /* recalc int req */
        }
    else if (PCSR & PCSR_LCK) {                         /* lock cycle */
        CCYCLE = 04;
        WrxMemW (CM, pa, 0100000);                      /* indicate locked */
        }
    else {
        CCYCLE = 01;                                    /* read/write cycle */
        WrxMemW (CM, pa, data);
        }
    if (sim_log)
        fprintf (sim_log, "CMEM wr (%s): %07o = %06o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    kg_poll (pa, 300);                                 /* A208i v3: notify K devices of
                                                           EVERY control-memory WRITE,
                                                           not just the LCK read cycles.
                                                           The FW's work-queue inserts (the
                                                           CMDQ posts, pcs 12246/12254: the
                                                           TAS-locked window writes) complete
                                                           with the HEAD cell write - without
                                                           the write-side poll the port never
                                                           sees the fresh command (gen 72:
                                                           the insert ran, our A208i dump never
                                                           fired, the request hung -> the
                                                           12-second watchdog -> bugcheck 40).
                                                           The read path has polled since
                                                           Burke (hsc_mem.c:98); give the
                                                           writes the same voice. */
    return;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        WrxMemW (M, pa ^ 02000000, data);               /* yes, invert A19 */
    else
        WrxMemW (M, pa, data);
    return;
    }
EADR = pa;
setCPUERR (CPUE_NXM);
ABORT (TRAP_NXM);
}

void hsc_WrMemB (int32 pa, int32 data)
{
if ((pa & 0177777) == 0177776) {                    /* A251: THE PSW MIRROR - the
                                                           FW's priority writes must reach
                                                           the REAL PSW.  The FW manages
                                                           its own priority via MOVB
                                                           #xx,@#177776 (the PSW alias at
                                                           the top of its 16-bit space):
                                                           raise-to-work (146314 = 0xCCCC
                                                           = priority 6), lower-to-idle
                                                           (031463 = 0x3333 = priority 1),
                                                           the fork protocol's MOVB #300 =
                                                           priority 6.  Its PAR setup moves
                                                           the VA between boots (the entropy!)
                                                           - gen 115 = the CM path, gen 116 =
                                                           the DM path - and BOTH swallowed
                                                           the writes into the array cells:
                                                           the FW's priority = STUCK AT 7,
                                                           every EMT from the park-wake path
                                                           (the IOT at 15442 -> the CIMGR's
                                                           alloc at 36224) fired AT IPL 7 =
                                                           the fork-discipline = 007005 EVERY
                                                           TIME (gen 116's pre-verdict breath:
                                                           the tick's 146314/031463 writes at
                                                           pcs 34152/34270, swallowed!).  THE
                                                           FIX: mirror the priority bits
                                                           <7:5> into the CPU's ipl on every
                                                           write to the 177776 cell, any
                                                           path, any bank; the cell keeps the
                                                           FW's PSW image for its own
                                                           read-backs (the reads stay as-is).
                                                           The A233's window intercept = the
                                                           same mirror for the window path. */
    extern int32 ipl;                                   /* pdp11_cpu.c's priority */
    int32 npri = (data >> 5) & 7;
    sim_debug (DBG_CWIN, &pio_dev,
        "A251: PSW mirror (pa %07o, data %06o -> priority %d)\n", pa, data, npri);
    ipl = npri;
    }
if (ADDR_IS_DMEM (pa)) {
    pa = pa & DMEMMASK;
    DADR = pa;
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    if (sim_log)
        fprintf (sim_log, "DMEM wr: %07o = %03o at %o\n", pa, data, (uint16)inst_pc);
    WrxMemB (DM, pa, data);
    return;
    }
if (ADDR_IS_CMEM (pa)) {
    pa = pa & CMEMMASK;
    CADR = (pa >> 1);                                   /* save address */
    CDATA = data;                                       /* data history */
    if (PCSR & PCSR_CBK)                                /* bank swap? */
        pa = pa + (CMEMSIZE >> 1);                      /* select upper half of memory */
    if (PCSR & PCSR_NMA)                                /* non-memory access cycle */
        CCYCLE = 07;
    else if (PCSR & PCSR_CIE) {                         /* interrupt cycle */
        CCYCLE = 02;
        if (data & 010)
            SET_INT (CB7);
        if (data & 04)
            SET_INT (CB6);
        if (data & 02)
            SET_INT (CB5);
        if (data & 01)
            SET_INT (CB4);
        trap_req = calc_ints (ipl, trap_req);           /* recalc int req */
        }
    else if (PCSR & PCSR_LCK) {                         /* lock cycle */
        CCYCLE = 04;
        WrxMemW (CM, pa, 0100000);                      /* indicate locked */
        }
    else {
        CCYCLE = 01;                                    /* read/write cycle */
        WrxMemB (CM, pa, data);
        }
    if (sim_log)
        fprintf (sim_log, "CMEM wr (%s): %07o = %03o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    return;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        WrxMemB (M, pa ^ 02000000, data);               /* yes, invert A19 */
    else
        WrxMemB (M, pa, data);
    return;
    }             
EADR = pa;
setCPUERR (CPUE_NXM);
ABORT (TRAP_NXM);
}
