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
extern int32 R[];                                       /* A283: the odd-abort witness's register snapshot */
extern int32 SP;

extern int32 calc_ints (int32 nipl, int32 trq);

uint16 *CM = NULL;                                      /* control memory */
uint16 *DM = NULL;                                      /* data memory */

/* A303: THE SWEEP SHADOW.  Channel archaeology (gen 180): the boot mem-
   test's CM writes DO reach CM, but NOT via the window - they are direct
   CPU physical writes (the exec's MMU keeps a flat CM view), so my cwin
   taps never saw them.  Question that decides the theory: does POST read
   its garbage back (writes load-bearing, pollutes everything it scans
   later) or is the residue inert?  EXPERIMENT: divert the sweep-era CM
   accesses (pcs 034140-034276, the whole 146314/031463 family) into a
   private shadow: writes land ONLY in the shadow, reads echo the shadow
   for cells it wrote.  The exec's real CM (pool arena 155000 etc.) stays
   pristine - if POST still passes and the boot then sails past the
   SRV$EVTGO vec-4, the residue was THE wall and the true fix is upstream
   of (or replacing) this experiment.  If POST fails on a readback the
   shadow should have served - the mask/PC set is off, not the theory. */
#define A303_NWORDS     (CMEMSIZE >> 1)                 /* shadow the whole CM */
static uint16 a303_shadow[CMEMSIZE >> 1];
static uint8  a303_valid[CMEMSIZE >> 1];
static int32  a303_noted = 0;
#define A303_SWEEP(pc)  ((uint16) (pc) >= 034000 && (uint16) (pc) <= 034276)
                                        /* GEN182 hole: the mem-test's FIRST
                                           destructive pass writes CM at pcs
                                           034104-034116 - BELOW my first
                                           floor (034140).  The shadow caught
                                           the later family only, so the
                                           arena still filled with 146314
                                           (and the gen-181 'refutation' of
                                           the residue theory was just a
                                           coverage hole).  034000-034276
                                           covers every tracked fill/flip pc
                                           (34054/34064/34104-34116/34144-
                                           34152/34264/34270/34272). */
static void a303_note (uint32 off, int w)
{
if (!a303_noted)
    sim_debug (DBG_CWIN, &pio_dev,
        "A303: sweep CM shadow active (first divert at CM %o %s)\n",
        off, w ? "wr" : "rd");
a303_noted = 1;
}

/* A305: THE KSA DANCE CENSUS.  Gen 183's cell-level forensics named the
   collision: the FW's per-port KSA staging (MSCP.SYM task, runtime base
   040000, pcs ~52420-53116) writes DHD/DTL = a PUTP-encoded anchor per
   port (011344/011400/011424/011450 -> CM 045620/046000/046120/046220,
   the port's own structure blocks, chained via their +000 LNK cells)
   plus IND = 0, each stage preceded by a LOCKED read of IND.  Our
   ks_poll fires on EVERY CM write (A208i), so the staging write arms
   the unit, and kg_receive then dequeues the ANCHOR as a 'DCB' - the
   GET COMMON our KS answered at t=26.86M was the FW's port block, and
   the A281 DU$-route response sprayed 0o50 bytes into the FW's live
   drive-unit structure at 043014+.  This census watches the whole
   dance - KG header + DRAT queues, the KSA array, the port blocks and
   the DU$ - on BOTH sides (FW CMEM cycles here, C-side KGWW/KGWB via
   the kg_receive/kg_send taps in hsc_kg.c), with sim_gtime stamps so
   the ReproKH (sim_debug, DBG(t)) and cmemwr (fprintf) channels
   correlate line-for-line for the first time.  Observer only: no
   state change, the A303 sweep pcs excluded (residue era, thousands
   of lines of noise). */
#define A305_MAX        20000
static int32 a305_count = 0;
static void a305_note (uint32 pa, uint32 data, int iswr, const char *cyc, int w)
{
uint32 pc = (uint16) inst_pc;
if (A303_SWEEP (pc))                                    /* sweep residue: not the dance */
    return;
if (a305_count >= A305_MAX)
    return;
if ((pa >= 0155040 && pa <= 0155177) ||                 /* KG header + DRAT queues */
    (pa >= 0155200 && pa <= 0155377) ||                 /* the KSA array */
    (pa >= 0045620 && pa <= 0046377) ||                 /* the port blocks */
    (pa >= 0043000 && pa <= 0043100)) {                 /* the DU$ */
    a305_count++;
    if (sim_log)
        fprintf (sim_log, "A305: %s %s %07o = %0*o at %o t=%.0f\n",
            iswr ? "wr" : "rd", cyc, pa, w == 1 ? 3 : 6, data,
            pc, sim_gtime ());
    }
}
int32 CADR = 0;                                         /* control memory address */
int32 CDATA = 0;                                        /* control memory data */
int32 CCYCLE = 0;                                       /* control memory cycle */
int32 DADR = 0;                                         /* data memory address */
int32 EADR = 0;                                         /* error address */
uint32 pe_addr = 0;                                     /* parity error address */

/* A261: THE NXM WITNESS.  The SDI-era crash (Session 20/21) is a vec-4
   BUS ERROR whose faulting operand we could never name: EADR was only
   ever populated by the I/O-page dispatch (iopageR/W) and the DMEM/CMEM
   accessors, NEVER by the CPU's physical NXM path (pdp11_cpu.c ReadW/
   ReadB: pa neither < MAXMEMSIZE nor in the I/O page).  So the FW's
   PIO "low/high error" registers reported a stale 17777774 instead of
   the dead operand, and every hunt stalled "one register away".  These
   globals + hsc_nxm_note record the faulting VA AND PA at the true NXM
   site; the PIO error-address read (hsc70_pio.c case 012/013) prefers
   the recorded PA.  Kyle: the window walk's dead operand, finally. */
uint32 hsc_nxm_va = 0;                                  /* A261: faulting virtual address */
uint32 hsc_nxm_pa = 0;                                  /* A261: faulting physical address */
uint32 hsc_nxm_cnt = 0;                                 /* A261: how many NXMs seen this run */

void hsc_nxm_note (uint32 va, uint32 pa)
{
hsc_nxm_va = va;
hsc_nxm_pa = pa;
hsc_nxm_cnt++;
EADR = (int32) pa;                                      /* A261: let the PIO error regs name it */
sim_debug (DBG_CWIN, &pio_dev,
    "A261: NXM #%u va=%o pa=%o (pc was about %o)\n",
    hsc_nxm_cnt, va, pa, (unsigned) inst_pc);
}

/* A272/A273: THE PMEM TRACES.  Two pins on the FW's kernel machinery:
   (A272) the arbiter's record cells - the 142726/142730 pair lives in
   kernel D-space at PA 206726/206730 (KDPA6=002040 math confirmed);
   cont76 live-stepped a MATCH there yet the frozen dump shows both
   cells ZERO at the 025510 freeze.  Log every access into
   0206700-0206740 so the chronology (seed, clear, compare) lands in
   the log with PCs.  (A273) the DISPATCHER PC ranges: the A271 ledger
   named the dispatchers at kernel PCs 11516 (the recurring task
   family), 12042 (the SDI walk's dispatch), 13510 (the churning
   resumes).  Their frame pushes and PCB stashes are PMEM writes -
   unlogged until now.  Write-only, any PA: ~10 words per dispatch.
   Both post-PBK-xor; both carry inst_pc. */
static void hsc_pmem_trace (int32 pa, int32 data, int w, int iswr)
{
/* A274: THE SPAWN-BLOCK WINDOW.  The dispatcher's stash @12402/12404
   writes 000001->161516 and 160200->161514; the A271 RTI gifts the task
   r4=2/r5=160200.  [161514] = R5 exact; [161516]=000001 != r4=2 - the
   R4=2 source cell is unknown.  Trace the block's full life (rd+wr,
   any PC) to name the gift's origin. */
if ((((uint32) (pa & ~1)) >= 0161500) && (((uint32) (pa & ~1)) <= 0161540)) {
    if (sim_log)
        fprintf (sim_log, "PMEM %s (SPAWN): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
if ((((uint32) (pa & ~1)) >= 0206700) && (((uint32) (pa & ~1)) <= 0206740)) {
    if (sim_log)
        fprintf (sim_log, "PMEM %s (ARB): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
/* A286: THE DU$-MIRROR WINDOW.  Gen 161's A285 verdict: the maintenance
   "task" = the IDENTITY-MAPPED ROM/loader diagnostic (the live user
   PARs = ALL ZERO - VA = PA!); its "DU$ VA 043000" = the CM pointer
   used as a VA = the RAW PMEM 0o43000 = a DU$ MIRROR region that
   nobody filled (the frozen crash-era: all zeros).  The exec parsed
   the CM DU$ (R3 = the real key!) but the PMEM mirror = never staged
   - or staged and read elsewhere.  Trace the mirror region's full
   life (rd+wr, any PC): who stages it, who reads it. */
if ((((uint32) (pa & ~1)) >= 042000) && (((uint32) (pa & ~1)) <= 046000)) {
    if (sim_log)
        fprintf (sim_log, "PMEM %s (MIR): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
/* A278: THE TRUE RECORD CELLS.  Gen 149's DSPC write trace proved the
   arbiter's record path writes (177774, 000077) to PA 026726/026730
   (pcs 16610/16614), and gen 151's fixed reads showed the LOW cell
   holds 177777 at the walk's fault - the re-armed state.  The A272
   window (0206700-0206740) was the WRONG PA (the dump's KDPA rows are
   the FW's saved copies, not the live map).  Watch the real pair's
   full life - rd+wr, any PC: the boot probe's seed, any SANCTION-ARM
   (a write of an expected-address pair BEFORE the walk = the FW
   tolerating its own deliberate probe), and the fatal CMP's reads. */
if ((((uint32) (pa & ~1)) >= 026720) && (((uint32) (pa & ~1)) <= 026740)) {
    if (sim_log)
        fprintf (sim_log, "PMEM %s (REC): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
if (iswr) {
    uint32 pc = (uint16) inst_pc;
    if (((pc >= 011400) && (pc <= 014000)) ||
        ((pc >= 016400) && (pc <= 017000))) {
        if (sim_log)
            fprintf (sim_log, "PMEM wr (DSPC): %07o = %0*o at %o\n",
                pa, w, data, (uint16)inst_pc);
        }
    }
else {
    /* A273b: the ARBITER's reads too - the CMP @#142726's read names the
       record cells' TRUE address (the assumed D-PAR6 PA was never read
       by the arbiter; the active D-map differs from the dump's rows). */
    uint32 pc = (uint16) inst_pc;
    if ((pc >= 016400) && (pc <= 017000)) {
        if (sim_log)
            fprintf (sim_log, "PMEM rd (ARBPC): %07o = %0*o at %o\n",
                pa, w, data, (uint16)inst_pc);
        }
    }
}

/* A283: THE ODD-ABORT WITNESS.  Gen 158's new wall = the odd-address
   abort (trapnum=1, vector 4 - the SAME vector as NXM; the FW's dump
   labels it "NXM" but our A208d ledger names the class): the kernel's
   EMT service at VA 11772 computed a garbage pointer (R0 = 052525 =
   the pattern fill!) and word-accessed an odd address.  This witness
   prints the odd VA + the live registers at every TRAP_ODD raise -
   observer-only, no state change (the 11/70's odd abort sets CPUERR;
   we leave EADR and friends exactly as the hardware path leaves
   them).  Called from pdp11_cpu.c's four odd-check sites. */
void hsc_odd_note (uint32 va)
{
sim_debug (DBG_CWIN, &pio_dev,
    "A283: ODD-ABORT va=%o pc=%o r0=%o r1=%o r2=%o r3=%o r4=%o r5=%o sp=%o\n",
    va, (unsigned) inst_pc,
    R[0], R[1], R[2], R[3], R[4], R[5], SP);
{                                                       /* A294: DUMP THE TASK LOOP
                                                           CODE AT VA 0400 THROUGH ITS
                                                           REAL MAP.  A292 read PM bank0
                                                           directly and got zeros - the
                                                           walk code is MAPPED (not PM 0).
                                                           Translate VA 0400 via both the
                                                           USER and KERNEL PAR sets
                                                           (relocC) and dump the 16 words
                                                           from whichever maps to real
                                                           memory.  The 0400 loop sweeps
                                                           the window offset 0..776 and
                                                           dies at 776=031463; its STOP
                                                           condition (what value ends the
                                                           walk instead of dereferencing
                                                           it) is the last unknown. */
    extern int32 relocC (int32 va, int32 sw);
    uint32 paku, pak, pauser;
    int i;
    pauser = relocC (0400, 'U');                        /* user I-space */
    pak    = relocC (0400, 'K');                        /* kernel I-space */
    sim_debug (DBG_CWIN, &pio_dev,
        "A294: VA0400 -> userPA=%o kernelPA=%o (MAXMEMSIZE=%o=unmapped)\n",
        pauser, pak, (unsigned) 017777777);
    paku = (pauser < 017777777) ? pauser : pak;         /* prefer user, else kernel */
    if (paku < 017777777) {
        sim_debug (DBG_CWIN, &pio_dev, "A294: loop code @PA %o:", paku);
        for (i = 0; i < 020; i++)
            sim_debug (DBG_CWIN, &pio_dev, " %06o", RdxMemW (M, (paku + i) & 07777777));
        sim_debug (DBG_CWIN, &pio_dev, "\n");
        }
    else sim_debug (DBG_CWIN, &pio_dev, "A294: VA0400 unmapped in both spaces\n");
    }
{                                                       /* A296: MAP THE CRASH TASK'S
                                                           EVENT TABLE + WALK WINDOW.  A294
                                                           proved VA0400 -> PA644400 via
                                                           relocC; this generalises it:
                                                           dump the live executor state
                                                           (MMR0/MMR3/PSW), translate the
                                                           SRV$EVTSCAN table base VA07174
                                                           in USER/KERNEL x I/D space,
                                                           dump the bytes AT each mapped PA,
                                                           and show the PAR/PDR rows behind
                                                           page 03 (VA 06000-07776) and the
                                                           walk's window page (VA 160000,
                                                           page 060).  If 07174 lands in CM
                                                           window memory or high RAM rather
                                                           than DMEM 007174, the "never-
                                                           populated table" story is a
                                                           MAPPING bug, not missing staging.
                                                           inst_pc here is the SITE pc
                                                           (11770), so R7 is printed from
                                                           the A283 line, not re-read. */
    extern int32 MMR0, MMR3, PSW, APRFILE[64];
    int32 ui, ud, ki, kd;
    uint32 tgt;
    int k;
    extern int32 relocC (int32 va, int32 sw);
    sim_debug (DBG_CWIN, &pio_dev,
        "A296: MMR0=%o MMR3=%o PSW=%o CM=%o PM=%o\n",
        MMR0, MMR3, PSW, (PSW >> PSW_V_CM) & 03, (PSW >> PSW_V_PM) & 03);
    ui = relocC (07174, SWMASK ('U'));
    ud = relocC (07174, SWMASK ('U') | SWMASK ('T'));
    ki = relocC (07174, SWMASK ('K'));
    kd = relocC (07174, SWMASK ('K') | SWMASK ('T'));
    sim_debug (DBG_CWIN, &pio_dev,
        "A296: table 07174 -> UI=%o UD=%o KI=%o KD=%o (o17777777=unmapped)\n",
        ui, ud, ki, kd);
    tgt = (ud < 017777777) ? (uint32) ud
        : (ui < 017777777) ? (uint32) ui
        : (kd < 017777777) ? (uint32) kd
        : (ki < 017777777) ? (uint32) ki : 017777777;
    if (tgt < 017777777) {
        sim_debug (DBG_CWIN, &pio_dev, "A296: 07174 cell @PA %o:", tgt);
        for (k = 0; k < 010; k++)
            sim_debug (DBG_CWIN, &pio_dev, " %06o",
                RdxMemW (M, (tgt + k + k) & 017777777));
        sim_debug (DBG_CWIN, &pio_dev, "\n");
        }
    else sim_debug (DBG_CWIN, &pio_dev, "A296: 07174 unmapped in all spaces\n");
    {   /* the PAR/PDR rows for the pages in play: page 03 (VA07174) and
           page 060 (VA161032, the walk window), in each of the four spaces */
        static const int pg[2] = {03, 060};
        const char *pn[4] = {"KI", "KD", "UI", "UD"};
        int m, p, base;
        for (p = 0; p < 2; p++) {
            for (m = 0; m < 4; m++) {
                base = (m < 2) ? ((m == 0)? 000: 010)   /* KI 0-7, KD 8-15 */
                               : ((m == 2)? 060: 070);  /* UI 48-55, UD 56-63 */
                sim_debug (DBG_CWIN, &pio_dev,
                    "A296: page=%o %s APR[%o]=%o\n",
                    pg[p], pn[m], base + pg[p], APRFILE[base + pg[p]]);
                }
            }
        }
    ui = relocC (0161032, SWMASK ('U'));                 /* the walk's window VA */
    ki = relocC (0161032, SWMASK ('K'));
    sim_debug (DBG_CWIN, &pio_dev, "A296: walk va=161032 -> UI=%o KI=%o\n", ui, ki);
    {   /* A299: THE RESUME WITNESS - dump the instruction-history ring at
           the abort.  Gen174 proved the doomed EVTGO backward pass begins
           at pc=0376 with NO preceding 0370/0372/0374: the CPU was RESTORED
           into that PC by a context switch (kernel pri-6 frame, PM=user),
           carrying R1/R3/R4/R5 = 160200/43066/161034/160200 - a frame that
           mixes EVTSCAN's tail PC with pump-side pointer registers.  The
           last ~48 executed VAs show the resuming instruction (RTI/JMP/
           RTS from the exec dispatcher) and who loaded the registers.
           Requires 'set cpu history=512' in the ini (mine does). */
        extern int32 hst_lnt, hst_p;
        typedef struct { uint16 pc, psw, src, dst, sp, pad, inst[4]; } A299H;
        extern void *hst;
        int n, st;
        if (hst_lnt > 0 && hst) {
            sim_debug (DBG_CWIN, &pio_dev, "A299: last PCs (vPC pc psw sp inst0):\n");
            st = hst_p - 48; if (st < 0) st += hst_lnt;
            for (n = 0; n < 48; n++) {
                A299H *h = &((A299H *) hst)[(st + n) % hst_lnt];
                if (h->pc & 1)
                    sim_debug (DBG_CWIN, &pio_dev,
                        "A299: %06o ir=%06o psw=%06o sp=%06o\n",
                        h->pc & 0177776, h->inst[0], h->psw, h->sp);
                }
            }
        else sim_debug (DBG_CWIN, &pio_dev, "A299: cpu history not enabled\n");
        }
    {   /* dump the four space copies side by side: which mapping holds the
           REAL (populated) event table, which are stale/empty - from the
           crash context's PARs */
        int32 pa4[4] = { relocC (07174, SWMASK ('U')),
                         relocC (07174, SWMASK ('U') | SWMASK ('T')),
                         relocC (07174, SWMASK ('K')),
                         relocC (07174, SWMASK ('K') | SWMASK ('T')) };
        const char *sp[4] = { "UI", "UD", "KI", "KD" };
        int s;
        for (s = 0; s < 4; s++) {
            if (pa4[s] >= 017777777) {
                sim_debug (DBG_CWIN, &pio_dev, "A296: tbl[%s] unmapped\n", sp[s]);
                continue;
                }
            sim_debug (DBG_CWIN, &pio_dev, "A296: tbl[%s] @PA %o:", sp[s], pa4[s]);
            for (k = 0; k < 010; k++)
                sim_debug (DBG_CWIN, &pio_dev, " %06o",
                    RdxMemW (M, ((uint32) pa4[s] + k + k) & 017777777));
            sim_debug (DBG_CWIN, &pio_dev, "\n");
            }
        }
    }
}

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
        if (A303_SWEEP (inst_pc) && a303_valid[pa >> 1]) {          /* A303: echo */
            data = a303_shadow[pa >> 1];
            a303_note (pa, 0);
            }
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
    a305_note (pa, data, 0, cycles[CCYCLE >> 1], 2);
    return data;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        pa = pa ^ 02000000;                             /* yes, invert A19 */
    data = RdxMemW (M, pa);                             /* A273c: assign BEFORE the
                                                           trace - the old call printed
                                                           the UNASSIGNED local (the
                                                           gen-148 ARBPC "zeros" = the
                                                           uninit-local artifact, not the
                                                           cells; the addresses were real). */
    hsc_pmem_trace (pa, data, 6, 0);                    /* A272/A273 */
    return data;
    }
    sim_debug (DBG_CWIN, &pio_dev, "A261c: MEM-RDW NXM pa=%o pc=%o\n", pa, (unsigned) inst_pc);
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
        if (A303_SWEEP (inst_pc) && a303_valid[pa >> 1]) {          /* A303: echo (byte) */
            data = (a303_shadow[pa >> 1] >> ((pa & 1) ? 8 : 0)) & 0377;
            a303_note (pa, 0);
            }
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
    a305_note (pa, data, 0, cycles[CCYCLE >> 1], 1);
    return data;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        pa = pa ^ 02000000;                             /* yes, invert A19 */
    data = RdxMemB (M, pa);                             /* A273c: see the W-path note */
    hsc_pmem_trace (pa, data, 3, 0);                    /* A272/A273 */
    return data;
    }
    sim_debug (DBG_CWIN, &pio_dev, "A261c: MEM-RDB NXM pa=%o pc=%o\n", pa, (unsigned) inst_pc);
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
    else if (A303_SWEEP (inst_pc)) {                    /* A303: divert */
        CCYCLE = 01;
        a303_shadow[pa >> 1] = data & 0177777;
        a303_valid[pa >> 1] = 1;
        a303_note (pa, 1);
        }
    else {
        CCYCLE = 01;                                    /* read/write cycle */
        WrxMemW (CM, pa, data);
        }
    if (sim_log)
        fprintf (sim_log, "CMEM wr (%s): %07o = %06o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
    a305_note (pa, data, 1, cycles[CCYCLE >> 1], 2);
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
        pa = pa ^ 02000000;                             /* yes, invert A19 */
    hsc_pmem_trace (pa, data, 6, 1);                    /* A272/A273 */
    WrxMemW (M, pa, data);
    return;
    }
    sim_debug (DBG_CWIN, &pio_dev, "A261c: MEM-WRW NXM pa=%o pc=%o\n", pa, (unsigned) inst_pc);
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
    else if (A303_SWEEP (inst_pc)) {                    /* A303: divert (byte) */
        CCYCLE = 01;
        if (pa & 1)
            a303_shadow[pa >> 1] = (a303_shadow[pa >> 1] & 0377) |
                                   ((data & 0377) << 8);
        else
            a303_shadow[pa >> 1] = (a303_shadow[pa >> 1] & 0177400) |
                                   (data & 0377);
        a303_valid[pa >> 1] = 1;
        a303_note (pa, 1);
        }
    else {
        CCYCLE = 01;                                    /* read/write cycle */
        WrxMemB (CM, pa, data);
        }
    if (sim_log)
        fprintf (sim_log, "CMEM wr (%s): %07o = %03o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
    a305_note (pa, data, 1, cycles[CCYCLE >> 1], 1);
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    return;
    }
if (ADDR_IS_PMEM (pa)) {                                /* program memory address? */
    if (PCSR & PCSR_PBK)                                /* bank swap? */
        pa = pa ^ 02000000;                             /* yes, invert A19 */
    hsc_pmem_trace (pa, data, 3, 1);                    /* A272/A273 */
    WrxMemB (M, pa, data);
    return;
    }             
    sim_debug (DBG_CWIN, &pio_dev, "A261c: MEM-WRB NXM pa=%o pc=%o\n", pa, (unsigned) inst_pc);
EADR = pa;
setCPUERR (CPUE_NXM);
ABORT (TRAP_NXM);
}
