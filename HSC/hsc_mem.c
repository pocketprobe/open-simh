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
extern DEVICE kh_dev;                                   /* A385: the invisible-write ledger's
                                                           print device (TRACE lane) */

extern int32 calc_ints (int32 nipl, int32 trq);

uint16 *CM = NULL;                                      /* control memory */
uint16 *DM = NULL;                                      /* data memory */

/* A303 RETIRED (gen-353, Dana's call: "cut the lie out").  The gen-180
   sweep shadow diverted the mem-test's CM accesses (pcs 034000-034276,
   the 146314/031463 family) into a private array: writes landed only in
   the shadow, reads echoed it - an experiment to decide whether the
   boot-time mem-test residue was load-bearing.  It stayed in the tree
   for 170+ generations as a lie by the adapter-honesty law's standards:
   the FW's writes to its own CM were being silently swallowed.  The
   gen-352 verdict made the retirement live: the system now WORKS through
   its middle era (the A408/A409 wake: 36 kicks answered, 86+ EMTs where
   351 starved at 11) and dies of the pool walk's exhaustion - 1,149
   block-reads up the chain to the odd terminator at KH+350, no big rung
   anywhere - the A404-staged question ("did the carve-era frees that
   should have coalesced fail on poisoned adjacency?") is now testable in
   a working boot.  With the shadow gone, the mem-test's writes reach
   real CM; if the pool grows rungs and the walk finds them, the shadow
   was the freeze's cause.  The A303_SWEEP define STAYS: the A305 census
   still excludes the sweep pcs from its observer lane (camera hygiene,
   not behavior). */
#define A303_SWEEP(pc)  ((uint16) (pc) >= 034000 && (uint16) (pc) <= 034276)
                                        /* GEN182 hole history: 034000-034276
                                           covers every tracked fill/flip pc
                                           (34054/34064/34104-34116/34144-
                                           34152/34264/34270/34272). */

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
int32 kci_vec_real = 0;                                 /* A407v2 (gen-362q): the vec-134 plant witness -
                                                           1 once a real-handler write lands on the
                                                           physical vector cells 0120-0136 (the A407v2
                                                           block in hsc_WrMemW).  The INT_KCI delivery
                                                           gate in hsc_io.c (the A243/A256 CIE misread's
                                                           replacement - dig #13): the honest bell
                                                           delivers only into REALLY planted vectors.
                                                           Reset in kh_reset (the reboot class). */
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
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (SPAWN): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
if ((((uint32) (pa & ~1)) >= 0206700) && (((uint32) (pa & ~1)) <= 0206740)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (ARB): %07o = %0*o at %o\n",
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
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (MIR): %07o = %0*o at %o\n",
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
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (REC): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
/* A405: THE FORK-CELL WINDOW (gen-348).  Gen-347's three rolls died
   identically - the tick-placement lottery ruled OUT (a c-universe
   tick landed 500 counts before the loop window and the next never
   came; the forks stayed queued regardless).  The pc histogram then
   proved CIMSVC_V (cimgr_portio 0o24612-24676) executed all six
   calls and fired EMT-10 six times - but the fork cell itself went
   DARK: VA 0o142122 through the 27-loop task's D-map (UIPAR6=0o240,
   the 17.0215M launch plant) = PM 0o026122, and every PMEM camera
   class is pc- or pa-filtered outside it (the DSPC/ARBPC filters
   cover pcs 0o11400-014000/016400-017000 only).  PM 0o026122 also
   sits 0o576 words below the ARBITER'S RECORD CELLS (0o26720-40,
   the (REC) class, gen-149/151's walk-sanction story) - Dana's
   arbiter hunch: the fork/gating machinery lives in the arbiter's
   own PM quarter, and the A232-era decode already named "the
   fork-cell waiter list" as a DISPATCH GATE of the trap machinery.
   Watch the cell's full biography - rd+wr, ANY pc: who seeds it,
   who the six EMT-10s really handed R0=154377-class handles to,
   and which pc (if any) ever CONSUMES it (the fork dispatcher's
   true identity).  An observation lane only - no behavior. */
if ((((uint32) (pa & ~1)) >= 026100) && (((uint32) (pa & ~1)) <= 026200)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (FORK): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
/* A407: THE VECTOR-BLOCK WINDOW (gen-350).  Gen-349's first bell
   (A406, since reverted per the adapter-honesty law - its proof is
   banked in the films) DELIVERED: ring #1 at DBG 14.698M, vec-134
   take the same count - and the FW died ON THE TAKE: the handler at
   001066 = console-input code (CMPB R2,#'a / MOVB R2,@6(R3)) running
   on the LOADER task's registers (R3=031107, the DRR-pointer family,
   KDPA[3]=0) - the MOVB @6(R3) wrote unmapped D-page-3 -> SUBSYSTEM
   EXCEPTION within 2 counts -> the FW's own quarantine ("K.ci
   disabled", its console print) -> the arc's first FULL crash dump ->
   a real reboot (the ROM's probes clobbered the fork window with
   003777/007777) -> SDR 2230 = 0o30 "no working K-modules" per the
   service-manual table.  THE QUARTET PROOF THE BED IS A BED: vec 134
   taken at 001066 at 11.42M SURVIVED (the ROM-era context's
   registers were benign for console code) - the same bed is
   context-sensitive, the signature of code never meant to be that
   vector's handler.  THE A208b QUESTION (gen 55: "a real handler PC
   at 134 vs zero/garbage settles it") = SETTLED: the exec NEVER
   installs its real K.ci handler in our boot - the install lives in
   a phase our port's silence starves (the chicken-and-egg, closed:
   the deferred routines that would build the interrupt relationship
   cannot run until the port rings; the port cannot ring - fatally -
   until they have run; on real HW something breaks the circle early).
   This camera films the vector block's biography - PM 0o100-0o140
   (byte pa, the PReadW form the A208b dump uses): vec 100/102 = the
   CLOCK (the positive control - 1691 working takes, its install MUST
   appear; a zero there = the wrong binary, per the gen-338 law), and
   the K quartet 120/122...136.  WHO writes them, WHEN, WHAT VALUE -
   the moment 134 becomes real = the moment the honest bell returns.
   An observation lane only - no behavior. */
if ((((uint32) (pa & ~1)) >= 000100) && (((uint32) (pa & ~1)) <= 000140)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (KVEC): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    /* A407v2: THE PLANT WITNESS (gen-362q; THE GRAMMAR FIXED gen-362r -
       Dana's call from the 362q film).  A real write to the K-INT'S OWN
       physical vector cells 0134-0136 (vec-134 = the cells 0134-0137 at
       the 4-byte vector stride; 0120-0130 = the CB quartet's and the
       clock's cells - THE 362q BUG: the witness keyed the whole 0120-
       0136 range and FALSE-FIRED on the LOADER's vec-120-class install
       (pa=120 = 15634 at pc=6246, DBG 2518362), opening the delivery
       gate at 2.5M and killing the boot at the KINIT's run-completion
       bell).  THE WITNESS = THE DIAGNOSTIC (the delivery = the enable
       gate, hsc_io.c gen-362r): the film names the plant's truth - the
       INTVECTAB family (010126/010510/010636) = the predicted first
       plant, value in the exec image's span.  THE FILTERS: pc < 170000
       (the ROM's mem-test fills excluded - boot-2's 017777 re-fill,
       corpse-examined); the value span excludes the 001066 console-code
       bed (INIPIO's chain-test install = the gen-103/120/122 class).
       Reset in kh_reset (the reboot class). */
    if (iswr && (((uint32) (pa & ~1)) >= 000134) && (((uint32) (pa & ~1)) <= 000136) &&
        ((uint16) inst_pc < 0170000) && (data >= 010000) && (data <= 074000) &&
        !kci_vec_real) {
        kci_vec_real = 1;
        sim_debug (DBG_MEMTRC, &pio_dev,
            "A407v2: vec-134 plant witness pa=%o = %o at pc=%o\n",
            pa, data, (uint16) inst_pc);
        }
    }
/* A436: THE PLANT-WINDOW LENS (gen-362x, dig J's falsifiables #1/#2/#3).
   Dig J settled C1: the film's pcs = BYTE addresses, PA = (VA & 017777) +
   PAR * 0o100 (pdp11_cpu.c:4549, film-calibrated), and the ring/KINIT code
   executing at VA 30574-30744 = RUNTIME-PLANTED into the page-1 window
   (PA 14574-15144) - the copy is silent on every existing window class
   and the ROM's reboot re-deposit erases it, so THE FILM = the only
   record of those bytes.  Three windows, rd+wr, any pc:
   (a) PLANT1 = PA 014000-015777: the KINIT's page-1 window - the ring
       body's plant writes (this run recovers the ring code) plus the
       deposit's task-block-builder traffic that shares the band.
   (b) PLANT2 = PA 006000-006777: the loader's low-image rebuild - the
       plant/bed code at pcs 6172-6734 addresses bytes the deposit does
       not contain (the loader rebuilds its low image at runtime); the
       probe body at its runtime address is capturable here (dig J #3).
   (c) PLANT3 = PA 124110-124137: THE INTVECTAB (PM 124120-124127 =
       010126/030240  010510/030240, deposit-verified gen-362x) - who
       READS the table, WHEN, and under what gate = the deferred
       install's trigger hunt (dig J #2; the A208b chicken-and-egg's
       missing link).  A zero on this window through a whole run = the
       definitive never-read, the install's trigger = in a phase no
       held artifact covers.
   An observation lane only - no behavior. */
if ((((uint32) (pa & ~1)) >= 014000) && (((uint32) (pa & ~1)) <= 015777)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (PLANT1): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
if ((((uint32) (pa & ~1)) >= 006000) && (((uint32) (pa & ~1)) <= 006777)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (PLANT2): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
if ((((uint32) (pa & ~1)) >= 0124110) && (((uint32) (pa & ~1)) <= 0124137)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (PLANT3): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
/* A456: THE DARK-BAND WRITE WINDOWS (gen-396, the abort dig's instrument).
   THE 395 KILL (the dig's verdict, every receipt raw-cited): after the
   FIRST COMPLETE BRING-UP (the fork chain, the registering consume, the
   four-port ladder, 4 asks, zero walk - gen-395's crown), at DBG 23173561
   - BETWEEN asks #3 (23173233) and #4 (23173685) - TRAP_ILOP (vec 10,
   pc_was=25254, film line 12062034): the post-bring-up KI-registry scan
   ran as a USER TASK (the era read the SAME module-table pointer CM
   0010016 = 152104 but IN KERNEL LAND at pc 51532, era-line 4467302 -
   a pc our run NEVER executed, 0 hits), dispatched at VA 41216 via
   `MOVB 52(R2),R4 / ASH R0,R4 / JMP @2006(R4)` with R4=177660: the jump
   target came from user VA 01666 -> PM 0665666 = 025252 - A CELL NO
   FILMED HAND EVER WROTE (the whole band = the fill pattern) - and the
   landing word PM 05252 = an illegal opcode.  BOTH CONSUMED CELLS ARE
   DARK: PM 0664000-0666000 (the user task's page-0 image) and PM
   04000-10000 (its page-1/PM-LOW land) have ZERO filmed writers in the
   whole run - the A436 windows miss both bands.  THE FALSIFIABLE (the
   dig's, pre-declared both ways): a writer appears on these windows
   before t=23173550 (C-side = our bug, named; FW DMA/loader = its own
   image build) - or the cells stay VIRGIN, sealing 'the user task
   dispatched before its image/jump-table was resident' as the FW-side
   sequencing bug, with the era's road (the kernel scan at 51532) as
   the cure's address.  WR ONLY: the bands are polled hot in the idle
   land (a rd window = millions of lines); the write volume = at most
   one image build.  Observation only - no behavior. */
if (iswr && (((uint32) (pa & ~1)) >= 0664000) && (((uint32) (pa & ~1)) <= 0666000)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM wr (DARK1): %07o = %0*o at %o\n",
            pa, w, data, (uint16)inst_pc);
    }
if (iswr && (((uint32) (pa & ~1)) >= 004000) && (((uint32) (pa & ~1)) <= 010000)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM wr (DARK2): %07o = %0*o at %o\n",
            pa, w, data, (uint16)inst_pc);
    }
/* A439: THE WAITER'S WINDOWS (gen-365, the SHOW DISK hang). The era decode:
   SETSHO's item-wait loop (live from the eb6b4c6 corpse, VA 111442+) polls
   the SUBL world-counter @#142026 (the D6 window, KDPAR6=UDPAR6=0240 ->
   PM 026026), spinning while its delta from a snapshot stays < 0o74; the
   heartbeat = the exec clock ISR's tail (TIMEADD, exec_full.lst:2490-2494):
   DEC @#7750 / MOV #5 / ADD #1,@#142026 / ADC @#142030 every 5th tick.
   The modern hang: 2278 clock takes, the counter frozen, the loop spins
   ~104s into the SETSHO-F timeout IOT.  THE QUESTION THIS FILM ANSWERS: do
   the ADD's writes happen (and the task reads stale), does the 7750 gate
   starve them, or do they land elsewhere?  Two windows:
   (a) TICK = PA 026012-026040, WR ONLY - the loop POLLS this band in a
       tight spin (a rd window would print ~a million lines in the hang and
       carry no news; the live disasm already proves the reads).  A beat =
       "PMEM wr (TICK): 026026 = ... at 15316"; TICKRELOAD @26016 and the
       coarse pair @26032/26034 ride along.
   (b) TICKGATE = PA 007734-007760, rd+wr - the ISR's own state: CLKQHEAD
       @7740, the walk stash @7742, the prescalers 7750/7752, CLKTICKS
       @7754 (volume ~ a line per tick).  The healthy refs (the era corpse):
       7750=0o22, 7752=0o104074, CLKQHEAD=0o4737.  Observation only. */
if ((((uint32) (pa & ~1)) >= 026012) && (((uint32) (pa & ~1)) <= 026040) && iswr) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM wr (TICK): %07o = %0*o at %o\n",
            pa, w, data, (uint16)inst_pc);
    }
if ((((uint32) (pa & ~1)) >= 007734) && (((uint32) (pa & ~1)) <= 007760)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (TICKGATE): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
/* A440: THE WAKE-CELL WINDOWS (gen-366, the DEMON decode's verifier). The
   dig + the live corpse: the item IS posted (PM 24015 bit 0o100 = SET, the
   descriptor 26274 = 003242 written) while DEMON (the resident dialog
   daemon, the wait engine at VA 0o111442+) spins past it - the A441
   bus-watcher fix (hsc_cch_WrW/WrB) makes the writer's post visible to the
   cached reader; these windows film WHO writes the wake cells and with
   what CSR special state (LCK/CIE/NMA printed on every line - the
   special-cycle tell): (a) WAKE = PM 024010-024020: the budget byte
   @24014 + the ready byte @24015 (bit 0o100 = "item ready in window");
   (b) WAKED = PM 026270-026276: the item's window descriptor @142274.
   WR ONLY (DEMON's reads = the spin = ~a million lines in a hang; the
   disasm already proves them). */
if ((((uint32) (pa & ~1)) >= 024010) && (((uint32) (pa & ~1)) <= 024020) && iswr) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM wr (WAKE): %07o = %0*o at %o [sp=%o]\n",
            pa, w, data, (uint16)inst_pc, PCSR & (PCSR_LCK | PCSR_CIE | PCSR_NMA));
    }
if ((((uint32) (pa & ~1)) >= 026270) && (((uint32) (pa & ~1)) <= 026276) && iswr) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM wr (WAKED): %07o = %0*o at %o [sp=%o]\n",
            pa, w, data, (uint16)inst_pc, PCSR & (PCSR_LCK | PCSR_CIE | PCSR_NMA));
    }
/* A442: THE TRUE-GATE WINDOW (gen-366's rider, the masker dig's target).
   The clock prescaler's home is UNRESOLVED: the ISR's DEC @#7750 never
   films at PM 007750 (identity, UDPAR0=0 - the TICKGATE window was armed
   and silent for it) nor can PM 0131750 be it (the KDPAR0=0o1240 arm -
   byte-identical "static" values in BOTH corpses, healthy-era and hung).
   This window watches the KDPAR0-resolved band rd+wr; the DEC/MOV#5/ADD
   pcs (15302/15310/15316) appearing HERE name the home; continued silence
   + the ADD still firing at PM 26026 = the map answer is a third place
   (the dig's call). */
if ((((uint32) (pa & ~1)) >= 0131734) && (((uint32) (pa & ~1)) <= 0131762)) {
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "PMEM %s (TGATE2): %07o = %0*o at %o\n",
            iswr ? "wr" : "rd", pa, w, data, (uint16)inst_pc);
    }
if (iswr) {
    uint32 pc = (uint16) inst_pc;
    if (((pc >= 011400) && (pc <= 014000)) ||
        ((pc >= 016400) && (pc <= 017000))) {
        if (sim_log)
            sim_debug (DBG_MEMTRC, &pio_dev, "PMEM wr (DSPC): %07o = %0*o at %o\n",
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
            sim_debug (DBG_MEMTRC, &pio_dev, "PMEM rd (ARBPC): %07o = %0*o at %o\n",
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

/* A320: THE FIRST-PRINCIPLES J-11 CACHE - the A308-A316 rewrite.
   Built from the TM 9.4 text ONLY (see /tmp/opencode/hsc70/REWRITE-SPEC.md
   for the full derivation, sources, and adjudication plan).
   Geometry (TM 9.4.5): 8KB direct-mapped, 4096 word lines, index =
   PA<11:0>, label = PA<20:12>, valid bit (parity not implemented -
   correct parity is always written; CCR<7>/<6>/<10>/<0> accepted).
   PM SCOPE ONLY: the cache hangs on the PROGRAM MEMORY bus - CM, DM
   and IOPAGE cycles never see it (the old model cached CM too).
   Response (Table 9-7 literally): read miss allocates; word-write
   miss allocates; every word write is write-through; byte writes
   never allocate; CCR<9> UNCONDITIONAL BYPASS = reference to memory
   with hit-invalidation (Table 9-1 text + OFLCXT test 9: first
   bypassed access hits, further accesses miss); CCR<3:2> FORCE MISS
   = memory-only and "REPORTED AS CACHE MISSES" (records 0); CCR<8>
   flush = all invalid (fired from pdp11_cpumod.c); CCR<1> diagnostic
   (word writes allocate regardless of NXM) is moot - all PM is
   implemented in this machine, and non-PM writes never enter here.
   PER-PAGE BYPASS (J-11 data chip 3.3.5.2): "the PDR used to
   establish the physical address specified a cache bypass
   (PDR<15>=1, latched)" - relocR/relocW latch it into hsc_cch_byp;
   same semantics as CCR<9> for that reference.  RMW instructions are
   ORDINARY references in V1 (the 3.3.5.2 read-lock bypass is a
   microcode-selected interlock class we do not model; documented
   open in the spec).
   THE CHMR (TM 9.4.1.2 + data chip 3.3.6): the six most recent CPU
   memory references' verdicts, entering at bit<00>, hit=1.  EVERY
   PM-scope bus cycle shifts its TRUE tag-compare verdict - data
   reads, bus writes (3.3.6: "only bus writes", i.e. writes record
   their own compare), and the I-stream consumes (the chip's Operate
   Prefetch/ROI/RDI cycles; simh's fetch-flagged sites).  Force-miss
   shifts 0.  Bypass shifts the compare verdict.  Non-PM cycles shift
   NOTHING.  NO loop buffer, NO stream/span/repeat silences - retired
   forever: the A310-era "vspan" [pc+2,pc+6] rule was literally the
   detector for the simh HISTORY-FILL traffic (cpu_ex at PC+2/+4/+6
   every instruction), now made probe-invisible in pdp11_cpu.c.
   Divergences are physics questions, never skip rules.
   KEPT INSTRUMENTS: the 64-deep reference ring (every reference with
   its REF-TIME CCR/pa/pc/va - the print-time-CCR debt paid), the A312
   line snapshot, the A313/A313F idx-4000 and fill-site watches, A307 +
   the cpumod check-site dumps at 40372/40406/40572/40620/40652/60010. */
#define HSC_CCH_N       4096
static uint16 hsc_cch_dat[HSC_CCH_N];
static uint16 hsc_cch_ctl[HSC_CCH_N];                   /* <15> valid, <8:0> label */
int32 hsc_chmr = 0;                                     /* the Hit/Miss register (masked &077 at the cpumod read) */
extern int32 CCR;                                       /* pdp11_cpumod.c */

int32 hsc_cch_byp_cam = -1;                            /* A333b: the latch camera shadow (-1 = unseen) */
int32 hsc_cch_byp = 0;                                  /* 3.3.5.2: the PDR<15> of the page behind the
                                                            current reference, latched by relocR/relocW
                                                            (pdp11_cpu.c) - the chip's own bypass latch */

extern int32 hsc_cur_va;                                /* A261: the access's VA (pdp11_cpu.c) */

struct hsc_cch_ref {
    uint16 pc;
    uint32 pa;                                          /* the ref-time FULL PA (the key) */
    uint16 va;                                          /* the ref-time VA */
    uint16 ccr;                                          /* the REF-TIME CCR latch (A320: the old
                                                            print-time-CCR debt) */
    uint8  flg;                                         /* <0> wr, <1> byte, <2> the recorded bit,
                                                            <3> I-stream consume tag, <4> force-miss,
                                                            <5> bypass, <7> the raw tag-compare hit */
    };
static struct hsc_cch_ref hsc_cch_hist[64];
static int32 hsc_cch_hix = 0;

void hsc_cache_flush (void)
{
int i;
for (i = 0; i < HSC_CCH_N; i++)
    hsc_cch_ctl[i] = 0;                                 /* Table 9-1 CCR<8>: the whole cache invalid */
}

void hsc_cch_inval (uint32 pa)                          /* foreign (C-side) write */
{
uint32 idx, lab;                                        /* A322: a foreign BYTE write dirties
                                                           the whole word's line - the cache
                                                           watched the bus at word grain (BS7) */
pa = pa & ~01u;                                         /* align BEFORE both bank views */
idx = (pa >> 1) & 07777;                                /* A324: line = PA<12:1> (KDJ11-A UG
                                                          k4-099/102: tag = addr<21:13>, 9 bits;
                                                          4096 word lines, 8KB total) */
lab = (pa >> 13) & 0777;
if ((hsc_cch_ctl[idx] & 0100000) && ((hsc_cch_ctl[idx] & 0777) == lab))
    hsc_cch_ctl[idx] = 0;                               /* line gone */
if (ADDR_IS_CMEM (pa)) {                                /* both CM banks: the FW's view
                                                           may be swapped (PCSR_CBK) */
    idx = ((pa + (CMEMSIZE >> 1)) >> 1) & 07777;
    lab = ((pa + (CMEMSIZE >> 1)) >> 13) & 0777;
    if ((hsc_cch_ctl[idx] & 0100000) && ((hsc_cch_ctl[idx] & 0777) == lab))
        hsc_cch_ctl[idx] = 0;
    }
}

void hsc_cch_dump (void)                                /* the check-site dumps (cpumod hooks) */
{
int i, j;
if (sim_log == NULL)
    return;
sim_debug (DBG_CCHTRC, &pio_dev, "A320: ref ring (chmr=%06o):\n", hsc_chmr & 0177777);
/* A312: THE CACHE-LINE SNAPSHOT - the body's lines' valid/label state at
   the check site.  The gen216 ring showed [1] wr MISS @64010 (the copy
   allocates!) followed by [73] rd MISS @64010 (the fetch misses!) - the
   same PA.  Either the allocation didn't persist or something invalidated
   between.  The cache's own belief = the definitive answer. */
{   uint32 base = 064000 & ~07;
    int k;
    sim_debug (DBG_CCHTRC, &pio_dev, "A312: cache snapshot pa=64000..64016:\n");
    for (k = 0; k < 8; k++) {
        uint32 lpa = base + (k << 1);
        uint16 ctl = hsc_cch_ctl[(lpa >> 1) & 07777];   /* A324: word-grain index */
        sim_debug (DBG_CCHTRC, &pio_dev, "A312:   pa=%o ctl=%06o %s stored-lab=%o raw-lab=%o\n",
            lpa, ctl, (ctl & 0100000) ? "VALID" : "INVAL",
            ctl & 0777, (lpa >> 13) & 0777);
        }
    }
for (j = 0; j < 64; j++) {
    i = (hsc_cch_hix + j) & 077;                        /* oldest..newest */
    sim_debug (DBG_CCHTRC, &pio_dev, "A320:   [%02o] pc=%o va=%o pa=%o ccr=%o %s%s%s%s%s %s%s\n",
        j, hsc_cch_hist[i].pc, hsc_cch_hist[i].va, hsc_cch_hist[i].pa,
        hsc_cch_hist[i].ccr,
        (hsc_cch_hist[i].flg & 1) ? "wr" : "rd",
        (hsc_cch_hist[i].flg & 2) ? "(b)" : "",
        (hsc_cch_hist[i].flg & 010) ? " F" : "",       /* I-stream consume */
        (hsc_cch_hist[i].flg & 020) ? " M" : "",       /* force-miss class */
        (hsc_cch_hist[i].flg & 040) ? " B" : "",       /* bypass class */
        (hsc_cch_hist[i].flg & 4) ? "HIT" : "MISS",     /* the bit the CHMR got */
        (hsc_cch_hist[i].flg & 0200) ?
            ((hsc_cch_hist[i].flg & 4) ? "" : " RAWHIT") : "");
                                                          /* RAWHIT = the tag compared, but a
                                                             force-miss reference recorded 0 */
    }
}

/* Record one PM-scope reference (Table 9-7 + Table 9-1 + data chip 3.3.6).
   Returns 1 = a read HIT the caller serves from the line; 0 = a plain-
   mode read miss whose bus cycle the caller completes and FILLS
   (Table 9-7 read-allocate belongs to the cycle: the wrapper's
   post-bus fill site = the A313F watch); -1 = bypass/force-miss or a
   write: memory goes first, never a fill. */
int32 hsc_cch_probe = 0;                                /* the phantom/instrument bypass: pass-through, invisible */
int32 hsc_cch_fetch = 0;                                /* the I-stream consume tag (pdp11_cpu.c's fetch
                                                            sites) - the stream class for the RECORD
                                                            ring and the A321 pipe */
int32 hsc_cch_pend = 0;                                 /* A321b: the mode-27 immediate one-shot.  The
                                                           immediate word is read by the opcode
                                                           handler, not inside Getea; Getea's case-2
                                                           reg-7 arm leaves the latch here and the
                                                           very next wrapper call consumes it.  The
                                                           IR site clears it per instruction (a fault
                                                           must not leak the tag).  5.4's PB runs at
                                                           WORD grain: every PC+2 consume is a
                                                           stream slot, or multiword macros pull the
                                                           imm word twice (gen-234's 0o12). */

/* A321: THE 5.4 PIPELINE (KDJ11-A UG 2nd ed. / DCJ11-UG 5.4): at steady
   state the chip busses one stream word per consume slot with the PB
   holding the NEXT word - the bus cycle happens one consume EARLY, and
   the served-from-PB consume issues no bus at all.  Model, order-only:
   at each fetch-class consume of the word at key K, (a) if K is the held
   pull, the word is PB-served (its reference already happened at the
   pull); else it is a DEMAND cycle (a PC-write killed the PB - 5.4
   fault) and its reference is taken now; (b) the pipe then pulls the next
   slot (K+2) - taking THAT reference now, miss-filling exactly like the
   chip's PB fill.  Every stream word records EXACTLY ONCE with its true
   verdict; nothing is silenced, no spans, no young/old constants.  The
   derived windows: 40372 = [f364, f370, PLANT, f372, f374, f376] = 0o10;
   40406 b3 = the f40406 pull (miss) = clear; sub-1 six = [f60002..f60014]
   with the JSR demand-miss at 60000 slid to b6 = 0o77 (REWRITE-SPEC 11).
   A329: THE FULL 4.1.2 FAULT SET ON THE LIVE PATHS.  Data chip spec 4.1.2:
   "Explicit writes to PS; Explicit writes to the MMU registers (PARs,
   PDRs, MMR0, MMR3, CCR); Instruction stream overwrites; Writes to PC"
   - hardware-detected, all clear PV + assert MKPB-L in the write's own
   microcycle.  CCR was live since A321 (cpumod); PC writes are native
   (demand-on-mismatch); PS (PSW_wr), PAR/PDR (APR_wr), MMR0 (MMR012_wr)
   and MMR3 (MMR3_wr) kills live in pdp11_cpu.c; the I-stream overwrite
   (a PM write to the PB's held word) kills here in WrW/WrB.  The
   non-sequential IR (pdp11_cpu.c pipe_sync) remains native.  The spec's
   overwrite comparator text is OCR-damaged ("PA<S:1) == PBA<S:1>") -
   full-key compare implemented (the conservative reading); a partial
   low-bits compare is the documented fallback if a film demands it. */
#define HSC_PIPE_NONE   0xFFFFFFFFu
static uint32 hsc_pipe_pull = HSC_PIPE_NONE;             /* the key of the pre-emitted stream word (the PB) */

static uint32 hsc_cch_key (int32 pa);                    /* the cache key (declared below) */
static int hsc_cch_cacheable (int32 pa);                 /* the PM-scope gate (declared below) */
static int hsc_cch_ref (uint32 pa, int iswr, int isbyte, uint16 wdata, int isfetch);
static uint16 hsc_cch_par_gen (uint16 ctl);              /* A332: the update-cycle parity write */

void hsc_cch_pipe_kill (void)                           /* the CCR write kills the PB (5.4 fault) */
{
hsc_pipe_pull = HSC_PIPE_NONE;
}

/* The consume-slot step for fetch-class reads: returns 1 if the word's
   own reference must be taken (demand), 0 if PB-served.  The pull
   candidate advances to the next stream slot (key+2); the pull word's
   own reference + fill fire LATE in the consuming slot (after its
   demand/serve cycles) - the schedule that puts the 40372 plant at b3
   and the JSR demand-miss at b6. */
static int hsc_cch_pipe_step (uint32 key)
{
int take;
if ((CCR & 01014) || hsc_cch_byp) {                     /* bypass (CCR<9>) or memory-only
                                                           (CCR<3:2>): the cache unit's pipe
                                                           degenerates to plain fetches; no PB
                                                           is held across the era boundary (and
                                                           the 5.4 MMU-write fault class) */
    hsc_pipe_pull = HSC_PIPE_NONE;
    return 1;
    }
take = (key != hsc_pipe_pull);
if ((key & 037777) == 037776)
    hsc_pipe_pull = HSC_PIPE_NONE;                      /* A324: the page-cross corner - the MMU
                                                          page is 0o20000 bytes; the OLD test
                                                          (mod 0o10000) fired at every 4KB-block
                                                          boundary (40776!) and suppressed real
                                                          pulls.  Speculate none only at the
                                                          true page edge (RSYNC-class) */
else
    hsc_pipe_pull = key + 2;
return take;
}

/* The 5.4 fill: the pull word's reference, taken one consume slot early.
   A full bus cycle on a miss (the pipe really reads PM into the PB),
   serve-from-cache on a hit (no bus).  Fetch-tagged so the ring names it. */
static void hsc_cch_pipe_pull_word (int32 pa)
{
uint32 key, idx;
int r;
int32 d;
if (hsc_cch_probe)
    return;
pa = pa & ~01;                                          /* A322: the stream is word grain */
if (!hsc_cch_cacheable (pa))
    return;                                             /* the pipe only knows memory words */
key = hsc_cch_key (pa);
idx = (key >> 1) & 07777;                               /* A324: the word-grain line index */
r = hsc_cch_ref (key, 0, 0, 0, 1);                      /* the pull's reference */
if (r == 1)
    return;                                             /* PB filled from the cache: no bus */
d = hsc_RdMemW (pa);                                    /* the miss: the real PM read fills the PB */
if (r == 0) {
    hsc_cch_dat[idx] = d & 0177777;
    hsc_cch_ctl[idx] = hsc_cch_par_gen (0100000 | ((key >> 13) & 0777));   /* A332: the fill's parity write */
    }
if (sim_log && ((idx == 02000) || ((idx >= 02410) && (idx <= 02416))))
                                                       /* A324: the body arena's word-idx;
                                                          A326: + the 41020-block pull fills */
    sim_debug (DBG_CCHTRC, &pio_dev, "A313F: RdW pullfill pc=%o pa=%o key=%o newctl=%06o ccr=%o\n",
        (uint16) inst_pc, pa, key, hsc_cch_ctl[idx], CCR & 0177777);
}

/* A332: THE CACHE PARITY, SIMPLE HACK (per Dana's call; UG 1.6.1 Tab 1-16
   + TM 9.4.5/9.4.1.1 Tab 9-1/9-6 + 9-9).  Two poison bits in the ctl
   word's spare bits: <14> = data parity bad, <13> = tag parity bad
   (bit<15> = V, <8:0> = tag).  GENERATION ("on all update cycles" -
   the UG's literal words, which the gen-250 disasm decode demands: the
   41500 word-write MERGE at CCR=0o2001 (bit 10 ONLY) must poison the
   TAG, or the FW's own first TST finds a clean line): any line update
   cycle - word-write merge, byte-write merge, word-write allocation,
   read-miss fill - writes parity per CCR<10> (tag) and CCR<6> (data),
   and HEALS the respective class when the gate is clear.  CHECK (reads
   of a tag-matched valid line only - the bypass class keeps its own
   law, writes heal/poison instead, force-miss disables the check):
   poison = a parity error event: heal (the refill - "the cache is
   updated"), a MISS verdict, the MSER latch (Table 9-6: CCR<7>=1 ->
   bit15+class; else bits<7:5>=0o340 ALL, regardless of CCR<0>), the
   re-arm rule (TM 9-9: new events only if MSER<7:5> clear), and the
   delivery: CCR<7>=1 -> ABORT; CCR<7>=0,CCR<0>=0 -> the interrupt
   through vector 114 - both via ABORT(TRAP_PAR): the trap machinery
   reads the vector's PC from va 114 (the FW's plant), pushes
   PC=the-aborted-PC (already past the TST word = 41560, the CMP
   R2,#41560 oracle) + PSW; CCR<0>=1 -> silent, the read continues
   (the wrapper's bus read serves the healed line). */
#define HSC_CCH_PTAG   020000                           /* ctl<13>: wrong tag parity */
#define HSC_CCH_PDAT   040000                           /* ctl<14>: wrong data parity */
static uint16 hsc_cch_par_gen (uint16 ctl)              /* the update-cycle parity write */
{
return (uint16) ((ctl & ~(HSC_CCH_PTAG | HSC_CCH_PDAT)) |
    ((CCR & 02000) ? HSC_CCH_PTAG : 0) |
    ((CCR & 0100) ? HSC_CCH_PDAT : 0));
}

static int hsc_cch_ref (uint32 pa, int iswr, int isbyte, uint16 wdata, int isfetch)
{
uint32 wa = pa & ~01u;                                  /* A322: the tag store is WORD
                                                          addressed - a byte reference (BS7
                                                          selects the byte on a 16-bit bus)
                                                          belongs to its word's line.  gen-235's
                                                          40612 drill (BISB @#60001) itched
                                                          exactly this: the odd byte hashed to
                                                          its own slot, the merge never reached
                                                          the real word, and the CMP @ 40630
                                                          served stale data to the FW */
uint32 idx = (wa >> 1) & 07777;                         /* A324: line = PA<12:1>, tag = PA<21:13>
                                                          (KDJ11-A UG k4-099..102: the 9-bit
                                                          label = address bits <21:13>; the
                                                          one-bit-shifted byte-key made a
                                                          2048-word-alias half-cache - the map
                                                          family's sample 2 filmed the phantom
                                                          eviction: [21] pa=50040 killing the
                                                          window line at 16000040 - no real
                                                          collision exists at word grain) */
uint32 lab = (wa >> 13) & 0777;
uint32 odd = pa & 01u;                                  /* which byte of the word */
uint16 *ctl = &hsc_cch_ctl[idx];
uint16 *dat = &hsc_cch_dat[idx];
int hit = ((*ctl & 0100000) != 0) && (((*ctl & 0777)) == lab);
int force = (CCR & 0014) != 0;                          /* CCR<3:2> (Table 9-1) */
int bypass = ((CCR & 01000) != 0) || (hsc_cch_byp != 0); /* CCR<9> + the PDR<15> latch (3.3.5.2) */
int mbit;
struct hsc_cch_ref *h;

if (sim_log && ((idx == 02000) || ((idx >= 02410) && (idx <= 02416)) ||
    ((idx >= 03010) && (idx <= 03232))))
                                                        /* A324: THE BODY-ARENA WATCH (word-idx
                                                           0o2000 = the old byte-idx 0o4000), all classes;
                                                           A326: + THE 41020-BLOCK WATCH (word-idx
                                                           0o2410-0o2416 = pa 0o45020-0o45036): the
                                                           pass-2 CHMR bit1 crux lives on the
                                                           pa-45030 line - this films its whole
                                                           life story, per pass, killer included;
                                                           A336 (gen-256): + THE 42XXX CODE-ROW WATCH
                                                           (word-idx 0o3010-0o3232 = pa 0o46020-0o46464
                                                           = the stuff/verify/mask-check code page):
                                                           the bit2 crux rows (0o3142+ = pc 42304+,
                                                           0o3162 = pc 42344) - films the stuff theft,
                                                           the A336 bypass-miss fills, and every
                                                           killer, verdict by verdict */
    sim_debug (DBG_CCHTRC, &pio_dev, "A313: idx4000 %s pc=%o pa=%o hit=%d ctl=%06o ccr=%o\n",
        iswr ? "wr" : (isfetch ? "fetch" : "rd"),
        (uint16) inst_pc, pa, hit, *ctl, CCR & 0177777);
mbit = hit;                                             /* every reference records its TRUE
                                                           tag-compare verdict (3.3.6) */
if (!force && !bypass && hit && !iswr && (*ctl & (HSC_CCH_PTAG | HSC_CCH_PDAT))) {
                                                       /* A332: the poisoned-line read - the
                                                          parity error event */
    int ptag = (*ctl & HSC_CCH_PTAG) != 0;
    *ctl = (uint16) (*ctl & ~(HSC_CCH_PTAG | HSC_CCH_PDAT));
                                                       /* heal: the refill from memory ("the
                                                          cache is updated" - the data itself
                                                          is fine, only parity was wrong) */
    mbit = 0;                                          /* the verdict: reported as a MISS */
    {   extern int32 MEMERR;                           /* cpumod's latch (the MSER cell) */
    if (!(MEMERR & 0340)) {                            /* TM 9-9: new events only when
                                                          MSER<7:5> clear (re-arm rule) */
        int32 bad = (CCR & 0200) ? (0100000 | (ptag ? 020 : 040))
                                  : 0340;              /* Table 9-6: abort -> bit15+class;
                                                           interrupt -> bits<7:5> ALL (the
                                                           class bits ARE <7:5> - the CMP
                                                           #340 oracle) */
        MEMERR = bad;
        if (sim_log)
            fprintf (sim_log, "A332: PARITY ERR pa=%o pc=%o cls=%s ccr=%o MSER<-%o\n",
                pa, (uint16) inst_pc, ptag ? "tag" : "data",
                CCR & 0177777, bad);
        if (!(CCR & 0200) && (CCR & 01))
            ;                                          /* CCR<7>=0, CCR<0>=1: silent -
                                                          the wrapper's bus read serves */
        else
            ABORT (TRAP_PAR);                          /* the vector through 114 (both the
                                                          abort and the interrupt class) */
        }
    else if (sim_log)
        fprintf (sim_log, "A332: parity suppressed (MSER<7:5> set) pa=%o pc=%o\n",
            pa, (uint16) inst_pc);
    }
    }                                                 /* A332: end of the poisoned-read block */
if (force) {                                            /* memory-only, "reported as cache
                                                           misses" (Table 9-1) */
    mbit = 0;
    }
else if (bypass) {                                      /* the reference goes to memory; a
                                                           HIT INVALIDATES (Table 9-1 text +
                                                           OFLCXT test 9) - THE DATA STREAM
                                                           ONLY.  A339: the INSTRUCTION-stream
                                                           bypassed fetch consults nothing */
    if (isfetch && !(CCR & 01000)) {
        mbit = (CCR & 000400) ? 0 : 1;                /* A339c (gen-263): THE BYPASS RECORD
                                                           LAW SPLITS BY CAUSE.  The
                                                           PDR<15>/PCS<1>-class I-fetch (CCR<9>
                                                           CLEAR): the CHMR record is 1, NOT
                                                           the tag compare - except while
                                                           CCR<8> (flush) is set, when it is 0.
                                                           The CCR<9>-class I-fetch (below, the
                                                           shared arm): the TRUE tag-compare
                                                           verdict + a hit INVALIDATES - TM
                                                           Table 9-1's CCR<9> row says "true
                                                           verdict" LITERALLY, and no such
                                                           sentence exists for the pipe's
                                                           PCS<1> class (Data Chip Spec 3.3.5's
                                                           MBS-H<1> sentence steers both causes
                                                           away from the cache; 3.3.6 + 6.1.5:
                                                           the CHMR records MMISS-L, "asserted
                                                           by the Cache Subsystem" - a cycle
                                                           the cache never served cannot
                                                           indicate a miss, so the pipe's own
                                                           cycle shifts in 1; but during the
                                                           CCR<8> flush (TM 9-9, the ~1.7ms
                                                           gate-array sweep) no cycle can
                                                           record a hit).  THE THREE FW ORACLES
                                                           THAT FORCE EXACTLY THIS SPLIT (no
                                                           single-class law satisfies all
                                                           three): (1) the verify loop L42344
                                                           (CCR=0o2, PDR-only, no flush): the
                                                           mask fires at N = 19+32k iff
                                                           ((0o135431 ^ (0o20000+2N)) & 0o76)
                                                           == 0o76, 128 checks; at N=1651 the
                                                           f42344 fetch reads row 0o3162 one
                                                           iteration after N=1650's OWN verify
                                                           write re-labeled it 0o370 (the
                                                           fetch's label is 2; bit1's demand at
                                                           N=1650 forces the write's label
                                                           there) - no tag compare can hit, the
                                                           FW passes on real HW -> record 1
                                                           (gen-261 proved the slot exists and
                                                           tracks the fetch: the A337 walk).
                                                           (2) the 41172 flush loop (CCR=0o600,
                                                           PDR-only + flush): the BEQ at 41176
                                                           demands bit2 = 0 every iteration ->
                                                           record 0 under flush (gen-262 FILMED
                                                           THIS ERA PASSING under A339b, line
                                                           14.03M of cmemwr_262.log).  (3) the
                                                           41404 check of the 41244-era
                                                           (CCR=0o1200 = CCR<9> + the PDR latch
                                                           BOTH set): bit3 = the f41344 fetch's
                                                           record must be 0 = its TRUE verdict
                                                           (the row was stolen by the 41172-
                                                           walk's data fills: label 3 vs the
                                                           code's label 2 = a real miss) -
                                                           gen-262's ungated-PDR record-1 killed
                                                           it (the ring at the 41420 JSR, [46]
                                                           "rd F B HIT" = the forced record) ->
                                                           CCR<9> DOMINATES the class (the true
                                                           verdict even with the latch set).
                                                           The DATA stream keeps the true-
                                                           verdict + hit-invalidate law in the
                                                           shared arm below (the 44144-family
                                                           and the 41244-era's own data checks
                                                           film-demand it).  This also dissolves
                                                           the PCS<1> live-vs-latched question:
                                                           the PDR class never compares - the
                                                           distinction is unobservable */
        if (sim_log &&
            ((uint16) inst_pc >= 042000) && ((uint16) inst_pc <= 044500))
                                                       /* A335 (gen-255 CAMERA, gen-261 the A339
                                                          readout): every bypassed I-stream fetch
                                                          in the 42xxx era, the RECORDED verdict
                                                          (rec) now printed distinct from the
                                                          line state (hit).  A339 predicts rec=1
                                                          at every fetch with the ctl FROZEN.
                                                          Cameras are free, zero behavior change
                                                          beyond A339 itself */
            sim_debug (DBG_CCHTRC, &pio_dev, "A335: byp fetch pc=%o va=%o pa=%o idx=%o hit=%d rec=%d ctl=%06o ccr=%o\n",
                (uint16) inst_pc, (uint16) hsc_cur_va, pa, idx, hit, mbit,
                *ctl, CCR & 0177777);
        }
    else if (hit)
        *ctl = 0;                                      /* the DATA-stream bypassed reference
                                                           AND the CCR<9>-class I-fetch: the
                                                           TRUE tag-compare verdict records
                                                           (TM Table 9-1's CCR<9> row) and a
                                                           HIT INVALIDATES (Table 9-1 text +
                                                           OFLCXT test 9 + the gen-262 41404
                                                           oracle: CCR<9> fetches keep the true
                                                           verdict even with the PDR latch
                                                           also set) */
    /* A336/A337 (gen-256/257) - DEAD, HONORABLY: "the PDR<15>-bypass miss
       allocates (gated by the flush)" broke the 41172-loop oracle and then
       the verify loop's own bit1 (the code-row/data-row aliasing is REAL:
       idx = N mod 4096, rows 0o3010-0o3217 are BOTH).  The bypass arm is
       PURE NO-FILL (Table 9-1 CCR<9>: hits invalidate, misses change
       nothing).  A338 (gen-258/259) - DEAD TOO: the RMW read half of CLR
       was a BUS-PROTOCOL error (CLR = pure DATO write; COM/INC-class =
       the DATIO/RMW class - simh's original decode was right); the read
       half read poisoned lines through the cache and fired the spurious
       vec-114 parity trap that killed INIPIO's loader (A340/A341 filmed
       the whole mechanism).  The bit2 crux was never a fill law and never
       a window law: it is A339 above - the I-stream bypassed fetch
       RECORDS 1 and touches nothing.  The window stays [f42344, wr,
       f42346]: bit1 = wr (the stuffed line's HIT), bit2 = the fetch's own
       record = 1.  L41172 keeps its own oracle untouched (its fetches are
       PLAIN: pre-41124, no CCR<9>, PDR clear - the true tag-compare MISS
       the BEQ demands). */
    }
else if (hit) {                                        /* plain hit */
    if (iswr) {                                         /* write-through: the line follows
                                                           memory bit for bit */
        if (isbyte) {
            if (odd)
                *dat = (*dat & 000377) | ((wdata & 0377) << 8);
            else
                *dat = (*dat & ~000377) | (wdata & 0377);
            }
        else *dat = wdata;
        *ctl = hsc_cch_par_gen (*ctl);                 /* A332: the merge IS an update cycle -
                                                          poison or heal per CCR<10>/<6> */
        }
    }
else {                                                  /* plain miss */
    if (iswr && !isbyte) {                              /* word-write miss allocates (9-7);
                                                           CCR<1> diagnostic = moot (all PM
                                                           implemented; non-PM never gets here) */
        *dat = wdata;
        *ctl = hsc_cch_par_gen (0100000 | lab);        /* A332: the allocation's parity write */
        }
    }
hsc_chmr = ((hsc_chmr << 1) | (mbit & 1)) & 0177777;     /* TM 9.4.1.2: enter at bit<00> */
h = &hsc_cch_hist[hsc_cch_hix];                         /* the ring: EVERY PM-scope reference,
                                                           with its verdict and class */
h->pc = (uint16) inst_pc;
h->pa = pa;
h->va = (uint16) hsc_cur_va;
h->ccr = (uint16) CCR;                                   /* REF-TIME latch (the print-time debt) */
h->flg = (iswr ? 1 : 0) | (isbyte ? 2 : 0) |
         ((mbit & 1) ? 4 : 0) | (isfetch ? 010 : 0) |
         (force ? 020 : 0) | (bypass ? 040 : 0) |
         (hit ? 0200 : 0);
hsc_cch_hix = (hsc_cch_hix + 1) & 077;
if (iswr || force || bypass)
    return -1;                                          /* the bus cycle to memory, no fill */
return hit ? 1 : 0;                                     /* read: serve the line, or fill after */
}

/* The four wrappers.  Cacheable = PROGRAM MEMORY ONLY (TM 9.4.5: the
   cache hangs on the PM bus - CM, DM, the IOPAGE and the gap are
   straight pass-through and never enter the CHMR).  On a read hit the
   bus cycle vanishes.  SPECIAL-CYCLE GUARD kept as belt: the LCK/CIE/
   NMA PCSR cycles live in hsc_RdMemW's side effects. */
extern int32 PCSR;
#define HSC_CCH_SPECIAL (PCSR_LCK | PCSR_CIE | PCSR_NMA)

static int hsc_cch_cacheable (int32 pa)
{
if (PCSR & HSC_CCH_SPECIAL)                             /* interlock/int/nma: never cached */
    return 0;
if (ADDR_IS_PMEM (pa))
    return 1;                                           /* the cache's whole world = PM */
if (ADDR_IS_CMEM (pa))
    return 1;                                           /* A323: ...AND THE CM WINDOW.
                                                          The gen-236 specimen: L44012 (the
                                                          PDR<15> page-bypass family) demands
                                                          sample 1's `TST @R1` - a read
                                                          through page 1, PAR 160000 -> CM -
                                                          record a HIT (write-miss-allocate
                                                          then read-hit: CHMR bit 2, mask
                                                          0o4).  That only happens if the CM
                                                          window is inside the CHMR/cache
                                                          estate.  TM 9.4.1.2's words: "six
                                                          most recent CPU memory references"
                                                          - no PM qualifier.  The 3.3.5.2
                                                          per-page PDR<15> bypass IS the
                                                          carve-out mechanism, and a carve-
                                                          out only means something inside an
                                                          estate.  Everything else was pre-
                                                          built for this day: the CBK bank-
                                                          swap key normalization, the special-
                                                          cycle guard above, kg.c's foreign-
                                                          write invalidation (TM 9.4.6).
                                                          The gen-236 film: the @R1 refs
                                                          went CM-class and vanished - bit2
                                                          dead - BEQ - SEC - 41100. */
return 0;
}

/* A330: THE IOPAGE-CLASS RECORD (Data chip spec 3.3.6 + 5.5.2.1 + 3.2.5).
   3.3.6: the CHMR samples MMISS-L at T175 "in the six most recent read
   (ALL EXTERNAL I/O MICROINSTRUCTIONS...), write to memory (i.e. only
   bus writes not GP writes), or Operate Prefetch microcycles" - the
   microcycle CLASS records, not the bus: 5.5.2.1's RO explicitly
   handles "cache miss, cache bypass, OR I/O PAGE REFERENCE" as one
   class, and the I/O page is never cached (UG 1.6) so MMISS-L stands =
   every explicit I/O-page reference shifts a MISS into the CHMR.
   Our V1.x silenced them (the DIB dispatches answered inside, no
   record); the gen-247 dig showed that silence is the ONE AND ONLY
   derivable divergence left standing at the super-loop check: the
   block's `TST @R1` (a read of the CHMR itself, va 177752) must land
   its own miss at BIT 1 of the `MOV @R1,R3` sample - the read-twice
   shape (stimulus, then sample, then `BIT #2`) is the FW's own
   instrument for exactly this law.  Every old-world oracle verified
   insensitive on the gen-246 film (all check-sample pairs sit >= 7
   refs apart; the 40372 0o10 oracle's CCRwr insertion lands
   miss-for-miss at b5).  The ring entry carries flg<6> = the I-class
   mark (no F/M/B; verdict always MISS). */
void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte)
{
struct hsc_cch_ref *h;
if (hsc_cch_probe || (PCSR & HSC_CCH_SPECIAL))
    return;                                          /* console/probe/special cycles: invisible
                                                          (the GP class - 3.3.6's "not GP writes") */
hsc_chmr = (hsc_chmr << 1) & 0177777;                /* TM 9.4.1.2: enter at bit<00>; the I/O page
                                                          never hits: the verdict is a MISS */
h = &hsc_cch_hist[hsc_cch_hix];
h->pc = (uint16) inst_pc;
h->pa = (uint32) pa;
h->va = (uint16) hsc_cur_va;
h->ccr = (uint16) CCR;
h->flg = 0100 | (iswr ? 1 : 0) | (isbyte ? 2 : 0);   /* I-class + wr/b; the verdict bit (4)
                                                          stays 0 = MISS */
hsc_cch_hix = (hsc_cch_hix + 1) & 077;
sim_debug (DBG_IOPG, &pio_dev, "A330: iopg %s%s pa=%o va=%o pc=%o\n",
    iswr ? "wr" : "rd", isbyte ? "(b)" : "", pa,
    (uint16) hsc_cur_va, (uint16) inst_pc);
}

/* A308b: THE CACHE KEY = THE POST-BANK-SWAP ADDRESS.  hsc_RdMemW/
   hsc_WrMemW apply the PCSR bank swaps INSIDE (PM: pa ^= 02000000 on
   PCSR_PBK; CM: pa += CMEMSIZE>>1 on PCSR_CBK) - two different banks
   would alias to one cache entry if the wrapper keyed the raw pa.
   Every cache access keys the physical address the memory actually
   answers. */
static uint32 hsc_cch_key (int32 pa)
{
uint32 key = (uint32) pa;
if (ADDR_IS_CMEM (key) && (PCSR & PCSR_CBK))
    key = key + (CMEMSIZE >> 1);
else if (ADDR_IS_PMEM (key) && (PCSR & PCSR_PBK))
    key = key ^ 02000000;
return key;
}

/* A333: THE CCR<1> DIAGNOSTIC NXM CLASS (TM 9.4.1.1 Table 9-1 bit 01: "When
   set, DIAGNOSTIC MODE causes all non-bypass and non-forced-miss WORD
   WRITES to ALLOCATE THE CACHE, regardless of nonexistent memory errors").
   The gen-250 autopsy: the FW's 42304 cache-stuffing loop slides KIPAR1
   (kernel D-space disabled, data refs follow the I-PARs) and word-writes
   4096 lines at pa = PAR*64 in [0o4000000, 0o13760000] - the entire range
   BEYOND the real PM (Dana: the real HSC70 = 1MiB TOTAL memory, tech +
   service manuals confirm; the walk's pa range [0o4020000, 0o13760000]
   tops 512K words of real PM TWICE over - even our generous
   INIMEMSIZE = 1M words starts exactly AT the walk's first pa).  On the real chip the walk is NXM-class BY
   DESIGN - and the loop must still run to completion (the 42344 verify
   loop reads the stuffed lines back through the cache: its `CLR @R1`
   pointer reads must HIT - the CHMR bit1 demand).  The sentence is the
   law: the diagnostic word-write ALLOCATES (the line is the only "memory"
   these addresses ever have), NO memory write happens (there is none),
   and NO NXM ABORT fires - else the FW would die at its first CLR on
   real hardware.  Reads in the diagnostic scope: line lookup (the verify
   path); a MISS is the honest NXM abort (unchanged - the sentence covers
   writes only).  Bypass/force classes keep their own laws (the sentence
   excludes them). */
static int hsc_cch_diag_nxm (int32 pa)                  /* the CCR<1> diagnostic scope */
{
return (!ADDR_IS_PMEM (pa) && !ADDR_IS_CMEM (pa) &&
        !ADDR_IS_DMEM (pa) && (((t_addr) pa) < IOPAGEBASE));
}

int32 hsc_cch_RdW (int32 pa)
{
uint32 key, idx;
int r;
int take = 1;
int pf = hsc_cch_fetch | hsc_cch_pend;                  /* A321b: the stream tag, incl. the
                                                           mode-27 one-shot */
/* A449: THE GATE CAMERA (gen-376, Dana's "the cache is only enabled
   later, after the test" + "put some cameras on it").  The loader's
   queue gate: TST @#020630 at pc 041110 (exec listing) - zero takes
   the BARE terminator path (the 320 + the mark + the consumer's
   eternal poll: the 383 film's whole stall).  THE QUESTION this
   camera answers in one line: what does the cell TRULY hold at the
   moment of the TST?  The branch's filmed outcome is the other half
   of the comparison: fresh-nonzero + bare-path-taken = THE STALE
   LINE (Dana's cache hypothesis - the raw-write door's conviction);
   fresh-zero + bare-path = the honest empty queue (the upstream
   staging fork).  Prints the resolved pa, the fresh array value, and
   the cache's own state (CCR, the PDR<15> bypass latch). */
if (((uint16) inst_pc) == 041110) {
    extern uint16 *M;                                   /* pdp11_cpu.c's PM array */
    uint16 fresh = ADDR_IS_PMEM (pa) ? M[pa >> 1] :
                   (ADDR_IS_CMEM (pa) ? CM[pa >> 1] : 0);
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev,
            "A449: GATE TST pc=41110 pa=%o fresh=%06o CCR=%06o byp=%o (bare-path taken = STALE; clean-zero = upstream)\n",
            pa, fresh, CCR & 0177777, hsc_cch_byp);
    }
/* A450: THE POLL WITNESS (gen-377, the sequencer dig's instrument).
   The 384 film's spawn chain: the engine consumed its one message
   (gate 020630, pa 0144630, fresh=000066 @DBG 27392953) -> the
   EMT-64 send (pc_was=41134, trapnum 9) -> the engine's own
   block-receive at its loop head (pc_was=40024) -> THE SPAWN: the
   window-set copy + USER-RTI at=10124 pc=5226 psw=140000 with
   r1=r5=160760 (the DPB) and the ring's tokens on the stack
   (13174, 11344) - the task that then polls VA 1002 forever (the
   382/384 parks at PC 5216/5226) while its DPB reads blanks (all-
   177777, the 382 corpse) and its flag never sets.  This witness
   prints the stalled world every 4096th access from the loop's
   land (pc 05200-05240): the resolved pa is SELF-LOCATING (the
   loop's operand pas arrive here whatever the live map holds),
   plus the three keyed cells (gate 0144630, flag 0665002 under
   the spawn's UDPAR0=006640, DPB head 01006060 under UDPAR3=
   010051 - shell-computed, the arithmetic law).  Volume-valved
   (1 line / 4096 polls); its first fire doubles as the build
   reporter for the whole gen (the A450 write ledger's keyed
   cells have no guaranteed traffic of their own).  */
{
static uint32 a450_n = 0;
uint16 ipc = (uint16) inst_pc;
if ((ipc >= 05200) && (ipc < 05240) && ((a450_n++ & 07777) == 0)) {
    extern uint16 *M;                                   /* pdp11_cpu.c's PM array (the A449 idiom) */
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev,
            "A450: poll pc=%o pa=%o fresh=%06o gate=%06o flag=%06o dpb=%06o CCR=%06o\n",
            ipc, pa, (ADDR_IS_PMEM (pa) ? M[pa >> 1] : 0),
            M[0144630 >> 1], M[0665002 >> 1], M[01006060 >> 1], CCR & 0177777);
    }
}
hsc_cch_pend = 0;                                       /* the latch is spent whatever comes next */
if (hsc_cch_probe)                                      /* phantom/instrument reads = invisible */
    return hsc_RdMemW (pa);
if (!hsc_cch_cacheable (pa)) {
    if ((CCR & 0002) && hsc_cch_diag_nxm (pa)) {        /* A333: the diagnostic line lookup */
        uint32 dkey = hsc_cch_key (pa);
        uint32 didx = (dkey >> 1) & 07777;
        if ((hsc_cch_ctl[didx] & 0100000) &&
            ((hsc_cch_ctl[didx] & 0777) == ((dkey >> 13) & 0777))) {
            (void) hsc_cch_ref (dkey, 0, 0, 0, 0);     /* the stuffed line serves: record
                                                           the HIT verdict (the 42344 verify
                                                           path - the pre-shift CHMR read's
                                                           bit1 demand) */
            if (sim_log)
                fprintf (sim_log, "A333: diag rd HIT pa=%o pc=%o\n",
                    pa, (uint16) inst_pc);
            return hsc_cch_dat[didx];
            }
        /* miss: the honest NXM bus read (aborts) - the sentence covers
           writes only; an unstuffed diagnostic read stays an error.
           A334: EXCEPT in the RMW/diagnostic reality: the chip's RMW
           read half IS a RO-class cycle (records its verdict); the
           stuff loop's own `CLR (R1)+' reads an NXM cell 4096 times
           and the real FW walks it - the CCR<1> tolerance ("regardless
           of nonexistent memory errors") covers the whole RMW cycle,
           read half included.  Record the miss verdict, serve 0 (the
           cell does not exist), NO abort. */
        (void) hsc_cch_ref (dkey, 0, 0, 0, 0);         /* the verdict: a MISS records */
        if (sim_log)
            fprintf (sim_log, "A333: diag rd MISS pa=%o pc=%o (tolerated, serve 0)\n",
                pa, (uint16) inst_pc);
        return 0;
        }
    return hsc_RdMemW (pa);
    }
key = hsc_cch_key (pa);
idx = (key >> 1) & 07777;                               /* A324: the word-grain line index */
if (pf)
    take = hsc_cch_pipe_step (key);                     /* A321: PB-served or demand */
if (take) {
    r = hsc_cch_ref (key, 0, 0, 0, pf);
    if (r == 1) {                                       /* Table 9-7 read hit: the line serves */
        if (pf && (hsc_pipe_pull != HSC_PIPE_NONE))
            hsc_cch_pipe_pull_word (pa + 2);            /* the 5.4 fill, late in this slot */
        return hsc_cch_dat[idx];
        }
    {   int32 d = hsc_RdMemW (pa);                      /* the real bus cycle */
        uint16 prectl = hsc_cch_ctl[idx];
        if (r == 0) {                                   /* Table 9-7: read miss allocates;
                                                           bypass/force-miss (r == -1) change
                                                           nothing (the gen226 violation, fixed
                                                           by the ref's own verdict) */
            hsc_cch_dat[idx] = d & 0177777;
            hsc_cch_ctl[idx] = hsc_cch_par_gen (0100000 | ((key >> 13) & 0777));   /* A332: the fill's parity write */
            }
        if (sim_log && ((idx == 02000) || ((idx >= 02410) && (idx <= 02416)) ||
            ((idx >= 03010) && (idx <= 03232))))
                                                        /* A324: THE FILL-SITE WATCH (word-idx);
                                                           A326: + the 41020-block fill sites.
                                                           The fills happen OUTSIDE hsc_cch_ref;
                                                           this is the only honest film of an
                                                           eviction (prectl = the pre-gate state);
                                                           A336: + the 42xxx code rows - films the
                                                           bypass-miss fills (r==0 now covers the
                                                           PDR-bypass miss) and every eviction */
            sim_debug (DBG_CCHTRC, &pio_dev, "A313F: RdW fill pc=%o pa=%o key=%o oldctl=%06o newctl=%06o ccr=%o\n",
                (uint16) inst_pc, pa, key, prectl, hsc_cch_ctl[idx], CCR & 0177777);
        if (pf && (hsc_pipe_pull != HSC_PIPE_NONE))
            hsc_cch_pipe_pull_word (pa + 2);            /* the 5.4 fill lands after this slot's
                                                           demand cycle (the MC4 ordering that
                                                           puts the PLANT at b3, 40372) */
        return d;
        }
    }
/* PB-served: this word's bus cycle already happened at the pull; its
   reference is already recorded.  Serve the held word and fire the NEXT
   slot's fill - one consume early, exactly the chip's MC4. */
if (hsc_pipe_pull != HSC_PIPE_NONE)
    hsc_cch_pipe_pull_word (pa + 2);
return hsc_cch_dat[idx];
}

int32 hsc_cch_RdB (int32 pa)
{
uint32 key, idx;
int r;
int32 d;
int take = 1;
int pf = hsc_cch_fetch | hsc_cch_pend;                  /* A321b: the stream tag, incl. the
                                                           mode-27 one-shot */
hsc_cch_pend = 0;                                       /* the latch is spent whatever comes next */
if (hsc_cch_probe)                                      /* phantom/instrument reads = invisible */
    return hsc_RdMemB (pa);
if (!hsc_cch_cacheable (pa))
    return hsc_RdMemB (pa);
key = hsc_cch_key (pa);
idx = ((key & ~01u) >> 1) & 07777;                     /* A322+A324: the byte's line = its
                                                          word's, at word grain */
if (pf)
    take = hsc_cch_pipe_step (key & ~01u);              /* A321+A322: PB-served or demand, word grain */
if (!take) {                                            /* PB-served byte: the pulled word holds
                                                           both bytes; extract, then the fill */
    uint16 w = hsc_cch_dat[idx];
    if (hsc_pipe_pull != HSC_PIPE_NONE)
        hsc_cch_pipe_pull_word (pa + 2);
    return (pa & 1) ? ((w >> 8) & 0377) : (w & 0377);
    }
r = hsc_cch_ref (key, 0, 1, 0, pf);
if (r == 1) {                                           /* read hit */
    d = hsc_cch_dat[idx];
    if (pf && (hsc_pipe_pull != HSC_PIPE_NONE))
        hsc_cch_pipe_pull_word (pa + 2);
    return (pa & 1) ? ((d >> 8) & 0377) : (d & 0377);
    }
d = hsc_RdMemB (pa);                                    /* the real bus cycle */
{   uint16 prectl = hsc_cch_ctl[idx];
    if (r == 0) {                                       /* allocate the WHOLE WORD: the J-11's
                                                            bus is 16 bits (BS7 selects the byte);
                                                            the line holds the full word the bus
                                                            returned - never a stale partner byte */
        int32 lo = hsc_RdMemB (pa & ~1);                /* the partner byte, plain PM read =
                                                            no side effects, no reference */
        int32 hi = hsc_RdMemB (pa | 1);
        hsc_cch_dat[idx] = (pa & 1) ?
            (((d & 0377) << 8) | (lo & 0377)) :
            (((hi & 0377) << 8) | (d & 0377));
        hsc_cch_ctl[idx] = hsc_cch_par_gen (0100000 | ((key >> 13) & 0777));   /* A332: the fill's parity write */
        }
    if (sim_log && ((idx == 02000) || ((idx >= 02410) && (idx <= 02416))))
                                                       /* A324: the fill-site watch (word-idx);
                                                          A326: + the 41020-block byte fills */
        sim_debug (DBG_CCHTRC, &pio_dev, "A313F: RdB fill pc=%o pa=%o key=%o oldctl=%06o newctl=%06o ccr=%o\n",
            (uint16) inst_pc, pa, key, prectl, hsc_cch_ctl[idx], CCR & 0177777);
    if (pf && (hsc_pipe_pull != HSC_PIPE_NONE))
        hsc_cch_pipe_pull_word (pa + 2);
    }
return d;
}

/* A329: the 4.1.2 I-stream overwrite - a PM write to the word the PB
   holds kills the pipe (the spec's fifth fault class).  The pulled
   word's line stays VALID (MKPB kills the buffer, not the cache);
   only the speculative order dies.  Called from both write wrappers
   before hsc_cch_ref mutates anything. */
static void hsc_cch_pipe_ovw (uint32 key, int32 pa, int isbyte)
{
if ((hsc_pipe_pull != HSC_PIPE_NONE) && (key == hsc_pipe_pull)) {
    if (sim_log)
        sim_debug (DBG_CCHTRC, &pio_dev, "A329: I-str OVRWRD kill pc=%o pa=%o%c pull=%o\n",
            (uint16) inst_pc, pa, isbyte ? 'b' : 'w', hsc_pipe_pull);
    hsc_cch_pipe_kill ();
    }
}

void hsc_cch_WrW (int32 pa, int32 data)
{
uint32 key;
int r;
hsc_cch_pend = 0;                                       /* A321b: the one-shot is read-owned; a
                                                           write consumes it untaken */
if (hsc_cch_probe) {                                    /* phantom/instrument writes */
    hsc_WrMemW (pa, data);
    return;
    }
if (!hsc_cch_cacheable (pa)) {
    if ((CCR & 0002) && hsc_cch_diag_nxm (pa)) {        /* A333: the diagnostic word-write:
                                                           ALLOCATE, no memory write (there is
                                                           none), NO abort - the Table 9-1 bit-01
                                                           sentence, the gen-250 42304 stuffing
                                                           loop's own law */
        uint32 dkey = hsc_cch_key (pa);
        (void) hsc_cch_ref (dkey, 1, 0, data & 0177777, 0);
        if (sim_log)
            fprintf (sim_log, "A333: diag wr pa=%o data=%o pc=%o\n",
                pa, data & 0177777, (uint16) inst_pc);
        return;
        }
    hsc_WrMemW (pa, data);
    /* A441: THE BUS-WATCHER LAW (gen-366, the SHOW DISK hang's cure).  A
       special-cycle (LCK/CIE/NMA) write reaches the bus and PM but the
       early return skipped the line handling entirely - leaving a reader's
       earlier-filled valid line STALE forever.  The gen-365/366 receipts:
       the MSCP server's item post lands in PM (corpse: PM 24015 bit 0o100
       SET, the descriptor 26274 = 003242) while DEMON (VA 0o111442+) spins
       past it serving its dead line - the era (eb6b4c6, pre-cache) works.
       The real cache watches the bus at word grain (the A322 law): ANY
       bus write, special or not, kills the affected line.  (The A333 diag
       arm above is exempt - its ALLOCATION is the law there.) */
    hsc_cch_inval (pa);
    return;
    }
key = hsc_cch_key (pa);
hsc_cch_pipe_ovw (key, pa, 0);                          /* A329: 4.1.2 I-stream overwrite */
r = hsc_cch_ref (key, 1, 0, data & 0177777, 0);          /* the verdict + the Table-9-7 line
                                                           mutation (write-through merge on a
                                                           hit, allocation on a word-write miss)
                                                           inside; the returned code is unused */
hsc_WrMemW (pa, data);                                  /* the bus write ALWAYS happens:
                                                           write-through / memory-only */
if (r < 0)                                              /* A441: a bypass/force-miss write
                                                           (r == -1) merges nothing - the same
                                                           bus-watcher law: no write may leave
                                                           a live stale line behind */
    hsc_cch_inval (pa);
(void) r;
}

void hsc_cch_WrB (int32 pa, int32 data)
{
uint32 key;
int r;
hsc_cch_pend = 0;                                       /* A321b: the one-shot is read-owned */
if (hsc_cch_probe) {
    hsc_WrMemB (pa, data);
    return;
    }
if (!hsc_cch_cacheable (pa)) {
    hsc_WrMemB (pa, data);
    hsc_cch_inval (pa);                                 /* A441: the bus-watcher law, byte arm -
                                                           see hsc_cch_WrW for the receipts */
    return;
    }
key = hsc_cch_key (pa);
hsc_cch_pipe_ovw (key, pa, 1);                          /* A329: 4.1.2 I-stream overwrite */
r = hsc_cch_ref (key, 1, 1, data & 0377, 0);             /* Table 9-7: a byte write NEVER
                                                           allocates; a byte write HIT merges
                                                           into the held word (write-through) */
hsc_WrMemB (pa, data);
if (r < 0)                                              /* A441: bypass/force-miss write */
    hsc_cch_inval (pa);
(void) r;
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
        sim_debug (DBG_MEMTRC, &pio_dev, "DMEM rd: %07o = %06o at %o\n", pa, data, (uint16)inst_pc);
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
                                                            /* A426 RETIRED (gen-362o): the
                                                               poll-observed lane-learning fed the
                                                               A421 publish (now retired - the FW
                                                               stages its own pair, pc 7602/7604,
                                                               the gen-361 grammar, on film in
                                                               gen-362n).  The (LCK) poll-watching
                                                               diagnostic rides the film's own
                                                               CMEM rd (LCK) lines; no C-side
                                                               state needed. */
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
            /* A385 (gen-325): THE INVISIBLE-WRITE LEDGER.  The lock
               clobber is the one CM write class with NO film line
               (direct WrxMemW: no CWIN, no KGWW note, no cache
               invalidation) - and the gen-321/322/323 two-arm diff
               left the living-vs-raw fork divergence with every
               VISIBLE layer identical (88,725 PM writes; CM reads;
               waits), while the gen-324 heart proved the service
               body no-ops at the fork era (no queue/KI/TX prints in
               either arm) - cadence was not the mechanism.  The
               remaining carrier: the clobber ORDERINGS.  The old
               cameras' double-dispatched reads clobbered these cells
               TWICE per FW locked-read (and could land after the
               FW's own restore-under-lock, re-clobbering it), and
               the clobber itself never invalidates the J-11 cache -
               so storage and the FW's cached view could legally
               diverge between builds.  Film every clobber: cell,
               requester pc.  Print-only (DBG_TRC on kh_dev, a lane
               every run config carries). */
            sim_debug (KG_DBG_TRC, &kh_dev,
                "A385: lock clobber (rd) pa=%o pc=%o\n",
                pa, (uint16) inst_pc);
            kg_poll (pa, 300);
            }
        else CCYCLE = 01;                               /* read/write cycle */
        CDATA = data;                                   /* data history */
        }
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    if ((pa == 0144404) || (pa == 0015004) || (pa == 0106000))
        sim_debug (DBG_MEMTRC, &pio_dev,                /* A417: the spine-cell READ ledger
                                                           (the CPU-side reads of the three
                                                           dialog spine cells, with the bank/
                                                           lock state).  The KH's own GETWs
                                                           print via A417: spine KH-rd
                                                           (hsc_cmr_note, hsc_kg.c).  Gen-362n:
                                                           sim_debug, not fprintf(sim_log) -
                                                           the fprintf lanes land in the
                                                           cmemwr log, never the film
                                                           (dig-11 instrument law). */
            "A417: spine rd off=%o = %o pc=%o PCSR=%o\n",
            pa, data, (uint16) inst_pc, PCSR);
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "CMEM rd (%s): %07o = %06o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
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

/* A383 v2 (gen-321 re-apply): THE RAW CM READ TWIN.  hsc_RdMemW's CM arm
   performs a full Control-Bus cycle on every call - CADR/CDATA/CCYCLE
   bookkeeping, the NMA/CIE/LCK special cycles (the lock cycle READS THE
   OLD VALUE, CLOBBERS THE CELL TO 0100000, and pulses kg_poll), the
   a305 ledger.  The gen-319 verdict: one camera PReadW = one REAL bus
   dispatch - a Heisenberg camera since gen-286 (the A358 double-dispatch
   corrupted every LCK-armed read in its ranges; ~11M double lock cycles
   in the 317-era ritual spin alone).  The gen-320 round-trip then
   re-ruled the ORIGINAL starvation theory (session 2's "reactive port,
   fed only by camera breaths"): the 320 film's port traffic is
   byte-identical to 317's through the death (the KGWW C-side ledger =
   a strict prefix; identical KINI walk, identical A343/A344 consumes,
   identical staging tour), the .WCS files simply never got ISSUED -
   the loader's task machinery took a different branch (the 40450 EMT
   path vs the 40624 task, different r0 work args) right where the
   line-clock take (INT_V_CLK, vec 0100, the EXEC scheduler tick)
   landed mid-task in 320 only.  The cameras' print volume shifted
   where clock takes land (calibration wobble under `set throttle
   350k` - the honest DCJ11 rate, Dana's bank); the side-effectful
   reads were a TIMING SHIELD, not a request feeder.  So the raw twin
   is safe port-side BY FILM, and the open wall is placement, not
   service.  Bank-swap honored (same PCSR_CBK arithmetic as the real
   arm); anything not CM returns -1 (camera ranges are CM windows by
   construction - CAMERA LAW #4: feed the layer's own address form). */
int32 hsc_rawwin_rd (int32 pa)
{
if (!ADDR_IS_CMEM (pa))
    return -1;
pa = pa & CMEMMASK;
if (PCSR & PCSR_CBK)                                      /* bank swap? */
    pa = pa + (CMEMSIZE >> 1);                            /* select upper half */
#ifdef HSC_BRAKE
{   /* A386 (gen-326): THE BRAKE TEST.  Gen-321..325 eliminated every
       port-side carrier of the living-vs-raw fork divergence (PM
       writes identical to the mailbox; CM traffic identical; TWO
       lock clobbers total, none near the fork; the service body
       provably idle - zero A209/queue/TX prints in both arms; the
       A384 heart sustained from boot-time homing and changed
       nothing; throttle/placement ruled by the 1M roll).  The last
       surviving mechanism: the old cameras' PReadW C-cost inside the
       FW's poll loops = pure wall-time, which shifts the calibrated
       line clock's phase/density against those loops.  This brake
       reproduces the cost WITHOUT the reads: a volatile busy-loop
       where the PReadW used to be.  Falsifiable: raw+brake LIVES =
       the cameras were brakes, the port was never the pacemaker;
       raw+brake DIES = even the cost is innocent and the clock-phase
       question (a fixed-tick build) becomes the next cut. */
volatile int i;
for (i = 0; i < 4000; i++)
    ;
}
#endif
return RdxMemW (CM, pa);                                  /* storage, no cycle */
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
        sim_debug (DBG_MEMTRC, &pio_dev, "DMEM rd: %07o = %03o at %o\n", pa, data, (uint16)inst_pc);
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
            sim_debug (KG_DBG_TRC, &kh_dev,             /* A385: the invisible-
                                                           write ledger (wr) */
                "A385: lock clobber (wr) pa=%o pc=%o\n",
                pa, (uint16) inst_pc);
            }
        else CCYCLE = 01;                               /* read/write cycle */
        CDATA = data;                                   /* data history */
        }
    PCSR = PCSR & ~(PCSR_NMA | PCSR_CIE | PCSR_LCK);    /* reset special cycle */
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "CMEM rd (%s): %07o = %03o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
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
if ((pa >= 0120) && (pa < 0140) && sim_log)         /* A346 (gen-268 CAMERA): the staging
                                                           descriptor - the four stage-result
                                                           cells [0120+k] that the SP-checks
                                                           fill (MOV R2/R1,x(R0) at 014660+);
                                                           the parked gen-267 boot filled only
                                                           stage 1's before the stall.  Rare by
                                                           construction (range-keyed). */
    fprintf (sim_log, "A346: desc wr pa=%o = %o pc=%o\n",
        pa, data & 0177777, (uint16) inst_pc);
if ((pa >= 0410) && (pa < 0430) && sim_log)         /* A349 (gen-274 CAMERA): THE ERROR
                                                           CODE CELLS.  The gen-273 film: the
                                                           error dispatcher at 041264 loads
                                                           R1=[0412], R4=[0410] (R4 filmed =
                                                           177752 = -0o26, the negated blink
                                                           class) before the ROM error report.
                                                           The load machinery is COMPLETE
                                                           (gen-272/273: the staging set, EXEC
                                                           head/middle/tail, SUBLBI's head,
                                                           the manifest re-reads LBN 5/6 ->
                                                           PM 040164/041164), the 0427xx
                                                           validation loop PASSES (CLC exit),
                                                           and the murder happens during the
                                                           EXEC-phase task tour (44120/44130/
                                                           42072/40112/40024/142252/40502/
                                                           40226/21662/20450) that ends with
                                                           PIOCSR -> 100000 and the blink.
                                                           Whoever writes [0410]/[0412] = the
                                                           verdict's author - catch the pc.
                                                           Range 0410-0430 covers the FW's
                                                           low-data block family (410/412/
                                                           414/416/420/422/424) - rare by
                                                           construction. */
    fprintf (sim_log, "A349: errcell wr pa=%o = %o pc=%o\n",
        pa, data & 0177777, (uint16) inst_pc);
if (((pa & 0177776) == 024000) || ((pa & 0177776) == 026004) ||
    ((pa & 0177776) == 0402460))                      /* A374 (gen-310 CAMERA): THE
                                                           MAPPED LANDSCAPE'S THREE
                                                           CELLS.  The gen-309 film:
                                                           the caller's port gate =
                                                           user-0140000 -> PM 024000
                                                           (a manifest-pointer word,
                                                           014200, its bit 9 = the
                                                           load-state flag CLEAR - the
                                                           healthy CMP #111 continuation
                                                           needs it SET and nobody
                                                           stamps it); the status cell
                                                           PM 026004 (= user-0142004,
                                                           our completion writes it);
                                                           the state cell PM 0402460 (=
                                                           user-036460, the 0111 marker
                                                           never stored).  Film every
                                                           writer (word+byte, old->new
                                                           + pc): if NOBODY writes
                                                           024000, the missing load-
                                                           completion stamp IS the
                                                           finding - and the cut. */
    fprintf (sim_log, "A374: cell wr pa=%o -> %o pc=%o\n",
        pa, data & 0177777, (uint16) inst_pc);
if ((pa == CMEMBASE + 0144404) || (pa == CMEMBASE + 0015004) ||
    (pa == CMEMBASE + 0106000))                      /* A417 (gen-362b CAMERA): THE DIALOG
                                                           SPINE-CELL WRITE LEDGER - every
                                                           hsc_WrMemW-path write (the CPU's
                                                           stores, the cwin_wr window writes,
                                                           the A385 lock clobbers) to the three
                                                           dialog spine cells: KG$+4 (CM
                                                           0144404, the request token), the
                                                           response-lane token cell (CM 0015004),
                                                           and the staging arena's first slot
                                                           (CM 0106000).  PCSR = the bank/lock
                                                           state at the write (the SELP1/CBK
                                                           question).  The KH's own PUTWs print
                                                           via KGWW (hsc_cmw_note) - this lane
                                                           catches everything else. */
    sim_debug (DBG_MEMTRC, &pio_dev,                    /* A417 (gen-362n): sim_debug, not
                                                           fprintf(sim_log) - the fprintf lanes
                                                           land in the cmemwr log, never the
                                                           film (dig-11 instrument law) */
        "A417: spine wr off=%o = %o pc=%o PCSR=%o\n",
        pa - CMEMBASE, data & 0177777, (uint16) inst_pc, PCSR);
if ((pa == 0144516) || (pa == 0144517) ||                /* A450 (gen-378 RE-KEY): THE
                                                           SEQUENCER'S WRITE LEDGER, word
                                                           lane - re-aimed at the manager's
                                                           TRUE cells after the 385 film
                                                           decoded the whole round (the
                                                           gen-377 keys that proved dead
                                                           are dropped: the stash 0665002
                                                           and the mirror-residue DPB
                                                           forms).  The cells: 0144516/17 =
                                                           THE MANAGER'S ANSWER-QUEUE HEAD
                                                           (VA 020516 - EMT 4's receive
                                                           queue; the park mark = 1 per the
                                                           era's own qh==1 grammar; the
                                                           43754 checker reads it: 0
                                                           pending / 1 waiting / a pointer
                                                           = the answer arrived); 0144626/
                                                           27 = THE COMPANION (VA 020626 -
                                                           the request state: 0 idle, 1
                                                           in-flight (MOV #1,@#20626,
                                                           pc 42310), 2-5 retries (INC,
                                                           pc 42336), >5 = the giveup error
                                                           0o367 (MOVB, pc 42352));
                                                           0144670-3 = THE 177777 BLANKS
                                                           (JSR 41440's plants, the source
                                                           of the all-177777 DPB reads);
                                                           0144526/27 + 0144532/33 = THE
                                                           STATIC DPB head + its 0o62 code
                                                           word at +4 (MOV #20526,R1; MOV
                                                           #62,4(R1); EMT 64 - the ask);
                                                           0664010/11 = THE WALKER'S DONE
                                                           BIT CELL (VA 0o10, word 037777,
                                                           server.lst:1093 'TST 4(R2); BPL
                                                           $5216' - bit 15 set = the node
                                                           done, the spawn's exit);
                                                           0664022/23 = the node link (VA
                                                           0o22 = 4, the self-loop);
                                                           0144630/31 = THE SEQUENCE COUNTER
                                                           (kept from gen-377: INC @#20630
                                                           at pc 42256, CLR at 41116).
                                                           Every write names its pc. */
    (pa == 0144626) || (pa == 0144627) ||
    (pa == 0144670) || (pa == 0144671) ||
    (pa == 0144672) || (pa == 0144673) ||
    (pa == 0144526) || (pa == 0144527) ||
    (pa == 0144532) || (pa == 0144533) ||
    (pa == 0664010) || (pa == 0664011) ||
    (pa == 0664022) || (pa == 0664023) ||
    (pa == 0144630) || (pa == 0144631) ||
    (pa == 0124156) || (pa == 0124157))                 /* A454 (gen-381): THE CRASHCODE
                                                           CELL (VA 014156, PM 0124156
                                                           under the crash-era KD map
                                                           KDPAR0=0o1240): the 388 dump's
                                                           "caused by (134) Kint" = the
                                                           classifier CMP @#CRASHCODE,#134
                                                           (exec 36416/36622) reading a code
                                                           written during the million-count
                                                           engine era - the writers census
                                                           (MOV #N00 at pcs 25516-25676, ADD
                                                           R0 at 26144) films here with
                                                           every pc - WHO WROTE 134 names
                                                           the fault's author.  Word+byte. */
    sim_debug (DBG_MEMTRC, &pio_dev,
        "A450: seq wr pa=%o = %o pc=%o PCSR=%o\n",
        pa, data & 0177777, (uint16) inst_pc, PCSR);
if ((pa & 0177776) == 0140000)                       /* A363 (gen-293 CAMERA): THE
                                                           SUBLBI HEADER WORD.  The gen-292
                                                           film: CIMGR (the CI manager,
                                                           VA 036000+, caller task launched
                                                           at 036326) gates its post-KSEL
                                                           report on BIT #1000,@#140000 -
                                                           bit 9 of the word at PM 0140000.
                                                           The BEQ was TAKEN: at runtime the
                                                           bit read CLEAR.  But the FLOPPY
                                                           SHIPS IT SET (SUBLBI.INI word 0
                                                           = 005060 = 0o4000+0o1000+0o60 -
                                                           the image's HEADER word, its
                                                           load-state flags), and the boot's
                                                           DMA put that sector at PM 0140000
                                                           (LBN 139, the 15-sector SUBLBI
                                                           load spanning 0140000-0156777).
                                                           Something between the load (DBG
                                                           2.5M) and the caller's test (DBG
                                                           14.69M) cleared a bit the media
                                                           ships set - and the clear path
                                                           skips CMP #111,R0 (the healthy
                                                           continuation BEQ 36620, whose
                                                           demanded R0 = the 0111 marker =
                                                           possibly the real KSTR answer vs
                                                           our fallback-era 013!) straight
                                                           into MOV #1,R0 / EMT 74 -> the
                                                           fault-0o30-family blink ("no
                                                           working K.ci", the manual's next
                                                           gate; R0=3001 x75 in the loader
                                                           tail).  Catch the writer: word
                                                           AND byte lanes, old -> new.
                                                           Camera-only, print-side. */
    fprintf (sim_log, "A363: hdr140000 wr pa=%o -> %o pc=%o\n",
        pa, data & 0177777, (uint16) inst_pc);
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
        sim_debug (DBG_MEMTRC, &pio_dev, "DMEM wr: %07o = %06o at %o\n", pa, data, (uint16)inst_pc);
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
        sim_debug (KG_DBG_TRC, &kh_dev,                 /* A385 (brd) */
            "A385: lock clobber (brd) pa=%o pc=%o\n",
            pa, (uint16) inst_pc);
        }
    else {
        CCYCLE = 01;                                    /* read/write cycle */
        WrxMemW (CM, pa, data);
        }
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "CMEM wr (%s): %07o = %06o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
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
if ((pa >= 0120) && (pa < 0140) && sim_log)         /* A346: the staging descriptor, byte lane */
    fprintf (sim_log, "A346: desc wr(b) pa=%o = %o pc=%o\n",
        pa, data & 0377, (uint16) inst_pc);
if ((pa >= 0410) && (pa < 0430) && sim_log)         /* A349: the error cells, byte lane */
    fprintf (sim_log, "A349: errcell wr(b) pa=%o = %o pc=%o\n",
        pa, data & 0377, (uint16) inst_pc);
if (((pa & 0177776) == 024000) || ((pa & 0177776) == 026004) ||
    ((pa & 0177776) == 0402460))                      /* A374: the three cells, byte lane */
    fprintf (sim_log, "A374: cell wr(b) pa=%o = %o pc=%o\n",
        pa, data & 0377, (uint16) inst_pc);
if ((pa & 0177776) == 0140000)                       /* A363: the header word, byte lane */
    fprintf (sim_log, "A363: hdr140000 wr(b) pa=%o = %o pc=%o\n",
        pa, data & 0377, (uint16) inst_pc);
if (((pa == 030) || (pa == 032)) && sim_log)          /* A364 (gen-294 CAMERA): THE
                                                           EMT VECTOR CELLS.  The
                                                           park's vec-30 (01066/
                                                           0340) decodes abort-
                                                           shaped (clock off +
                                                           ROM read) - if that
                                                           plant happened BEFORE
                                                           CIMGR's EMT 74, the
                                                           caller's report
                                                           trapped into the
                                                           error path and the
                                                           blink was decided
                                                           before the report.
                                                           Film every replant
                                                           of the EMT vector
                                                           (word+byte) with
                                                           the pc - the LAST
                                                           plant before the
                                                           caller names the
                                                           live handler. */
    fprintf (sim_log, "A364: vec30 wr pa=%o -> %o pc=%o\n",
        pa, data & 0177777, (uint16) inst_pc);
if (((pa & 0177774) == 030) && sim_log)              /* A365: the vector cells,
                                                           BYTE lane - the gen-294
                                                           film caught ZERO word
                                                           writes yet the PSW
                                                           cell moved 01066 (at
                                                           the dispatch) -> 0340
                                                           (at the park): the
                                                           replant was byte
                                                           writes (the A349
                                                           word+byte lesson,
                                                           applied late). */
    fprintf (sim_log, "A365: vec30 wr(b) pa=%o = %o pc=%o\n",
        pa, data & 0377, (uint16) inst_pc);
if ((pa == 0144516) || (pa == 0144517) ||                /* A450 (gen-378 RE-KEY): byte lane -
                                                           the giveup's MOVB #367,2(R5) and
                                                           the walker's bit-15 BIS are byte-
                                                           class writers; keys = the word
                                                           lane in hsc_WrMemW */
    (pa == 0144626) || (pa == 0144627) ||
    (pa == 0144670) || (pa == 0144671) ||
    (pa == 0144672) || (pa == 0144673) ||
    (pa == 0144526) || (pa == 0144527) ||
    (pa == 0144532) || (pa == 0144533) ||
    (pa == 0664010) || (pa == 0664011) ||
    (pa == 0664022) || (pa == 0664023) ||
    (pa == 0144630) || (pa == 0144631) ||
    (pa == 0124156) || (pa == 0124157))                 /* A454 (gen-381): THE CRASHCODE
                                                           CELL (VA 014156, PM 0124156
                                                           under the crash-era KD map
                                                           KDPAR0=0o1240): the 388 dump's
                                                           "caused by (134) Kint" = the
                                                           classifier CMP @#CRASHCODE,#134
                                                           (exec 36416/36622) reading a code
                                                           written during the million-count
                                                           engine era - the writers census
                                                           (MOV #N00 at pcs 25516-25676, ADD
                                                           R0 at 26144) films here with
                                                           every pc - WHO WROTE 134 names
                                                           the fault's author.  Word+byte. */
    sim_debug (DBG_MEMTRC, &pio_dev,
        "A450: seq wr(b) pa=%o = %o pc=%o PCSR=%o\n",
        pa, data & 0377, (uint16) inst_pc, PCSR);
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
        sim_debug (DBG_MEMTRC, &pio_dev, "DMEM wr: %07o = %03o at %o\n", pa, data, (uint16)inst_pc);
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
        sim_debug (KG_DBG_TRC, &kh_dev,                 /* A385 (bwr) */
            "A385: lock clobber (bwr) pa=%o pc=%o\n",
            pa, (uint16) inst_pc);
        }
    else {
        CCYCLE = 01;                                    /* read/write cycle */
        WrxMemB (CM, pa, data);
        }
    if (sim_log)
        sim_debug (DBG_MEMTRC, &pio_dev, "CMEM wr (%s): %07o = %03o at %o\n", cycles[CCYCLE >> 1], pa, data, (uint16)inst_pc);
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
