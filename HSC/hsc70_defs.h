/* hsc70_defs.h HSC70 simulator definitions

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

#ifndef _HSC_DEFS_H
#define _HSC_DEFS_H   0

#ifndef VM_HSC
#define VM_HSC          0
#endif

#define INIMODEL        MOD_HSC70
#define INIOPTNS        SOP_1173
#define INIMEMSIZE      004000000                       /* 2**20 */
#define ADDR_IS_MEM(x)  (((t_addr) (x)) < IOPAGEBASE)   /* All of memory space handled by hsc70_mem.c */

/* A342: THE FILM DIET (Dana's call, post-INICAC-victory 2026-11-08: "quell
   the debug prints past milestones").  The gen-264b census: the film
   (cmemwr, the sim_log stream) carried 41.9M lines - A330 iopg alone
   30.65M (73%: every I/O-page ref, pumped by the blink spin ~18.3M and
   the K-walk KSTR spins), A333b 7.5M, DMEM 1.3M, the cache-era cameras
   (A313/A313F/A320/A335/CMEM rd+wr) ~2.2M, the MMU cameras in
   pdp11_cpu.c (A316/A325/A327PQR/A328b/A329) ~0.8M.  All of it evidence
   for arcs already WON and committed (9a6ef3cb).  The diet: every
   per-access camera becomes sim_debug under its own pio/cpu flag -
   which buys the debug stream's run-length compaction ("same as above
   (N times)") for the spins, and per-generation choice in the ini.
   ALWAYS-ON stays the rare/standing-oracle family (A283 odd-abort,
   A305 kg writes, A307 CCR/MSER/CHMR observer, A332 parity, A333 diag
   era marks, A340 trap census, A341 loader-window fetch, A289 blink
   witness): cheap, and each is a standing regression oracle.  Zero
   behavior change - prints only; the laws live in the A-numbered
   comments regardless. */
#define DBG_MEMTRC      0x0010                          /* A342: PM/DM/CM word+byte traffic */
#define DBG_DMDIR       0x0020                          /* gen-483: the A490 DMEM direct-store ledger, per word - opt-in */

/* S39bl (2026-12-04): THE CONSOLE-LOG LANES GO THROUGH ONE DOOR.  A "lane" is an instrumentation
   row written to the CONSOLE LOG (sim_log - the stream the kits' cmemwr_<kit>.log files hold)
   whether or not any debug flag is set: A305 and the A33x memory lanes (hsc_mem.c), the kernel
   cameras A340-A399 and A491-A507 (pdp11_cpu.c, HSC-only), A499/A501v2/A505r (hsc_kg.c), A357
   (hsc_kh.c), A500 (hsc_io.c).
   THE CRASH: most of them called fprintf (sim_log, ...) with no test that a log was open, and
   sim_log is NULL until SET CONSOLE LOG= - so the simulator built from 05795d68 died of SIGSEGV
   one second into BOOT ROM when its ini carried no console log (kit 496n, 2026-12-04 15:14:39).
   Every kit of the arc opens a log, which is why it was never met; the collaborator's request
   did ("We should make it so we can have the debug and cmemwr logs off" - Dana, 2026-12-04).
   HSC_LANE prints only when a log is open - and only while the CPU is not QUIET (SET CPU
   QUIET / NOQUIET, hsc_quiet, pdp11_cpumod.c): the lanes are the arc's standing oracles and
   stay on by default, but they are not a console's own text, and a user who merely wants a
   console log should not get the flood with it (2,045,412 camera rows to 181 lines of
   console, seven minutes into a boot).  Prints only - no lane changes state. */
extern int32 hsc_quiet;                                /* SET CPU QUIET: 1 = the lanes are silent */
#define HSC_LANE(...) \
    do {               \
        if (!hsc_quiet && sim_log) \
            fprintf (sim_log, __VA_ARGS__); \
        } while (0)

/* Other memory spaces */

#define CMEMWIDTH       18                              /* Control memory addr width */
#define CMEMSIZE        (1u << CMEMWIDTH)               /* Control memory size */
#define CMEMMASK        (CMEMSIZE - 1)                  /* Control memory addr mask */
#define CMEMBASE        016000000                       /* Control memory base addr */
#define ADDR_IS_CMEM(x) ((((t_addr) (x)) >= CMEMBASE) && \
                        (((t_addr) (x)) < (CMEMBASE + CMEMSIZE)))

#define DMEMWIDTH       19                              /* Data memory addr width */
#define DMEMSIZE        (1u << DMEMWIDTH)               /* Data memory size */
#define DMEMMASK        (DMEMSIZE - 1)                  /* Data memory addr mask */
#define DMEMBASE        014000000                       /* Data memory base addr */
#define ADDR_IS_DMEM(x) ((((t_addr) (x)) >= DMEMBASE) && \
                        (((t_addr) (x)) < (DMEMBASE + DMEMSIZE)))

#define ADDR_IS_PMEM(x) (((t_addr) (x)) < INIMEMSIZE)

/* I/O page layout */

#define IOBA_CWIN       IOPAGEBASE                      /* control memory window */
#define IOLN_CWIN       010000
#define IOBA_PIO        (IOPAGEBASE + 010000)           /* P.ioj registers */
#define IOLN_PIO        060
#define IOBA_ROM        (IOPAGEBASE + 013000)           /* boot ROM */
#define IOLN_ROM        04000
#define IOBA_FL         (IOPAGEBASE + 017400)           /* floppy controller */
#define IOLN_FL         010
#define IOBA_DL         (IOPAGEBASE + 017520)           /* serial ports */
#define VEC_DL          0300

#define DEV_V_HSC       (DEV_V_FFUF + 0)
#define DEV_V_CI        (DEV_V_FFUF + 1)
#define DEV_HSC         (1u << DEV_V_HSC)
#define DEV_CI          (1u << DEV_V_CI)

/* HSC Device information block */

struct hsc_dib {
    DIB                 dib;                            /* PDP-11 device information block */
    DEVICE              *dptr;                          /* device back pointer */
    uint16              sts;                            /* status code */
    uint32              cma;                            /* control memory address */
    t_stat              (*init)(uint16 req, uint16 act);
    t_stat              (*poll)(DEVICE *dptr, uint32 addr, int32 interval);
    };

typedef struct hsc_dib HDIB;

#define RdMemW(pa)      hsc_cch_RdW (pa)                /* A308: through the cache */
#define RdMemB(pa)      hsc_cch_RdB (pa)
#define WrMemW(pa,d)    hsc_cch_WrW (pa, d)
#define WrMemB(pa, d)   hsc_cch_WrB (pa, d)

int32 hsc_RdMemW (int32 pa);
int32 hsc_RdMemB (int32 pa);
void hsc_WrMemW (int32 pa, int32 d);
void hsc_WrMemB (int32 pa, int32 d);
int32 hsc_rawwin_rd (int32 pa);                         /* A383 v2: the raw CM
                                                           read twin - translation
                                                           + array only, NO bus
                                                           side effects (no lock
                                                           cycle, no kg_poll, no
                                                           CMEM bookkeeping) */

/* A308 -> A320: the J-11 cache layer (hsc_mem.c).  The first-principles
   rewrite: TM 9.4 text only - see /tmp/opencode/hsc70/REWRITE-SPEC.md. */
int32 hsc_cch_RdW (int32 pa);
int32 hsc_cch_RdB (int32 pa);
void hsc_cch_WrW (int32 pa, int32 d);
void hsc_cch_WrB (int32 pa, int32 d);
void hsc_cache_flush (void);
void hsc_cch_inval (uint32 pa);
extern int32 hsc_chmr;
extern int32 hsc_cch_fetch;     /* the I-stream consume RING TAG (pdp11_cpu.c's fetch sites) */
extern int32 hsc_cch_probe;     /* the phantom/instrument pass-through (console, probes) */
extern int32 hsc_cch_byp;       /* 3.3.5.2: the PDR<15> latch, set by relocR/relocW */
extern int32 hsc_cch_pend;      /* A321b: the mode-27 immediate one-shot (Getea case-2 reg 7
                                   arms it; the next wrapper call consumes it; the IR site
                                   clears it per instruction) - the 5.4 pipe runs at word
                                   grain: op, imm and spec consumes are ALL stream slots */
void hsc_cch_pipe_kill (void);   /* A321: the 5.4 PB fault - a CCR write drops the pipe's
                                   speculative word (pdp11_cpumod.c's CCR write case) */
void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte);   /* A330: 3.3.6's "all external I/O
                                   microinstructions" - an explicit I/O-page reference shifts
                                   its MISS verdict into the CHMR (the I/O page never caches) */

#define RdxMemW(x,pa)   (x[(pa) >> 1])
#define RdxMemB(x,pa)   ((((pa) & 1)? x[(pa) >> 1] >> 8: x[(pa) >> 1]) & 0377)
#define WrxMemW(x,pa,d) x[(pa) >> 1] = (d)
#define WrxMemB(x,pa,d) x[(pa) >> 1] = ((pa) & 1)? \
                            ((x[(pa) >> 1] & 0377) | (((d) & 0377) << 8)): \
                            ((x[(pa) >> 1] & ~0377) | ((d) & 0377))

extern uint16 *CM;                                      /* Control memory */
extern uint16 *DM;                                      /* Data memory */

/* P.ioj control/status register — names cross-checked against the ROM's
   own symbol table (EP-HS574-TM-001 ch. 4, "HSC70 ROM Bootstrap X83-01
   MACRO V05.03b": the author's OP1OCS bit definitions, Nov-85):
     004000 SWGC   when Swap control memory banks   (= our CBK-family reads)
     002000 SWPB   when Swap Private memory banks
     000400 SELP1  P.ioj interrupt code bit 1
     000200 SELP0  P.ioj interrupt code bit 0
     000200 ENCARB 1 when enable bus arbitration
     000100 CLRBIT 1 when clear I/O page device registers
     000040 HIPTST high byte parity test enable
     000020 LOPTST low byte parity test enable
     000010 LEDBIT light STATE LED
     000002 CMTIE  control memory interrupts enabled
     000001 LCKBIT control memory lock cycle
   NOTE the two faces of bit 004000: the ROM WRITES it as the SWGC swap
   command; the pio READS the type identity back (040000-family = the
   HSC40/60/90 controller type codes).  Both languages are real. */

#define PCSR_ENA        0100000                         /* OCP secure/enable */
#define PCSR_HSC40      0040000                         /* HSC40 controller type (read identity; the ROM's SWGC write command) */
#define PCSR_HSC90      0010000                         /* HSC90 controller type */
#define PCSR_HSC60      0050000                         /* HSC60 controller type */
#define PCSR_CBK        0004000                         /* control mem bank swap (the ROM's SELP1 interrupt-code bit) */
#define PCSR_PBK        0002000                         /* program mem bank swap (the ROM's SWPB - swap private memory banks) */
#define PCSR_PG2        0000400                         /* boot ROM page select */
#define PCSR_CBE        0000200                         /* control bus enable */
#define PCSR_HIP        0000040                         /* high byte parity (the ROM's HIPTST) */
#define PCSR_LOP        0000020                         /* low byte parity (the ROM's LOPTST) */
#define PCSR_LED        0000010                         /* P.ioj module LED (the ROM's LEDBIT) */
#define PCSR_NMA        0000004                         /* non-memory access */
#define PCSR_CIE        0000002                         /* control mem interrupt enable (the ROM's CMTIE - the A243 gate, author-confirmed) */
#define PCSR_LCK        0000001                         /* control mem lock enable (the ROM's LCKBIT - our Q_LOCKED bit) */

#endif
