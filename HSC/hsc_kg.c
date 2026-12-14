/* hsc_kg.c: HSC common K requestor functions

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
#include "pdp11_cpumod.h"
#include "hsc_kg.h"

/* GEN-505 (S39cf, 12-13 night; Dana: "Commit and push, and we'll call it 505, and skip the coschedule. :)"): THE PARK TABLE
   HOLDS A WHOLE BATCH - was 20.  A send that finds its queue LOCKED (head 0100000 - the kernel is in the queue for ~8
   instructions) is parked in kg_lkq and completed by kg_svc at a later service; when the table was full the item was
   DROPPED (sim_printf 'kg_send: not enough free entries in lock queue').  THE FILM (kit c3ctl = the committed build at
   Dana's jig settings, HSC 350k / VAX 1M, `set pio debug=trc`, DBG 602840314): the K.ci's service retired 33 finished
   fragments in ONE call (kg_route_frb: each one's data buffers back to the free queue 015050, then the FRB itself to
   its success destination = the kernel's well 015034, KH_WELLQ) while the kernel held the well locked: 20 parked,
   13 dropped - and the 13 never appear again in 6.7 min of lanes, where each parked one recurs ~230 times: a leak of
   the kernel's control blocks, no I/O lost (the route's counter had already completed the operation).  THE FORCED HOLD
   (the well's head := 0100000 for 0.3 s): the committed build 20 parked, 44 dropped, none of the 44 seen again; this
   build 32 parked, 0 dropped, all back.  The batch is bounded by the fragments in flight, not by 20.  Cost: kg_svc
   walks the table once per service call.  A506 is the witness that the old table dropped. */
#define KG_MAX_QUEUE    512

STDEF kg_stc[] = {
    { "KG$TLK", KG_TLK, 2, ST_INT },
    { "KG$SLT", KG_SLT, 1, ST_INT },
    { "KG$TYP", KG_TYP, 1, ST_INT },
    { "KG$VRS", KG_VRS, 2, ST_INT },
    { "KG$FCB", KG_FCB, 2, ST_INT },
    { "KG$FBU", KG_FBU, 2, ST_INT },
    { "KG$BWS", KG_BWS, 2, ST_INT },
    { "KG$TMR", KG_TMR, 2, ST_INT },
    { "KG$DMP", KG_DMP, 2, ST_INT },
    { "KG$DCA", KG_DCA, 2, ST_INT },
    { "KG$TST", KG_TST, 2, ST_INT },
    { "KG$FRS", KG_FRS, 2, ST_INT },
    { "KG$LAS", KG_LAS, 2, ST_INT },
    { "KG$MDL", KG_MDL, 0, ST_INT },
    { "KG$MTY", KG_MTY, 2, ST_INT },
    { "KG$PFL", KG_PFL, 2, ST_INT },
    { "KG$RSL", KG_RSL, 2, ST_INT },
    { "KG$LTR", KG_LTR, 2, ST_INT },
    { "KG$PSA", KG_PSA, 2, ST_INT },
    { "KG$PSB", KG_PSB, 2, ST_INT },
    { "KG$DSA", KG_DSA, 20, ST_INT },
    { "KG$MC0", KG_MC0, 8, ST_INT },
    { "KG$KSA", KG_KSA, 0, ST_INT },
    { NULL }
    };

STDEF v_stc[] = {
    { "V.FLGS", V_FLGS, 1, ST_INT },
    { "V.OPCD", V_OPCD, 1, ST_INT },
    { "V.SUCC", V_SUCC, 2, ST_INT },
    { "V.CTX ", V_CTX , 2, ST_INT },
    { "V.AERR", V_AERR, 2, ST_INT },
    { NULL }
    };

STDEF c_stc[] = {
    { "C.SRVC", C_SRVC, 2, ST_INT },
    { "C.CNT ", C_CNT , 2, ST_INT },
    { NULL }
    };

typedef struct {
    uint32 q;
    uint32 itm;
} KG_LKQ;

KG_LKQ kg_lkq[KG_MAX_QUEUE];

extern int32 trap_req;

extern DEVICE pio_dev;
extern DEVICE kh_dev;
extern int32 ipl;
extern HDIB *KSTS[16];

extern int32 calc_ints (int32 nipl, int32 trq);

/* A270: THE C-SIDE CM WRITE LEDGER.  Every PUTB/PUTW (the kh/ks/kg
   C-side control-memory writes) logs its raw CM byte offset and value
   here, under the kh's TRACE flag.  The hsc_mem.c fprintf lines cover
   ONLY the FW-CPU-driven paths (hsc_RdMemW/hsc_WrMemW); the C-side
   writes bypass them straight into the CM array (WrxMemW = a bare
   macro), so no gen ever showed who wrote what.  With this, "did OUR
   writes touch the FW's dispatch/PCB region" becomes a grep.
   Session 21 cont78 context: the FW's crash dump says "SDI active,
   PCB addr = 033574", which = cma+KG_RSL (0074) if the FW granted
   the KS its KG home at 033500 - and the A258 lane-post records
   (032400-034000, 0o120 stride) live in the same arena.  PUTP/PUTL
   route through PUTW and are covered automatically; the kh's HMB
   payload memcpys stay untraced (their ranges name themselves in
   the existing "Host message: %07o" lines). */
void hsc_cmw_note (uint32 off, uint32 val, int w)
{
/* A308: COHERENCE - every C-side CM write is a DMA from the J-11
   cache's view: invalidate the line so the FW's next read sees the
   new value.  (The kh's DM memcpys never reach the cache - DM is
   not cacheable.) */
hsc_cch_inval (CMEMBASE + off);
/* A280: the low-CM response-pool window.  The ks's GET COMMON/SUBUNIT
   responses land at rsp = GETP(DC_RSB<<2) = CM 12..0o1250 - the same
   region as the FW's 152xxx pointer table and the KI.  Whether the FW
   ever consumes those bodies (the handler at pc 51532 reads SOMETHING
   there), whether the table gets restored over them, and whether the
   C-side bank matches the FW's read bank - all visible from the write
   side.  The reads are covered by the cmemwr log's CMEM rd lines. */
if (off < 02000)
    sim_debug (KG_DBG_TRC, &kh_dev, "KGW%d: LOW %06o = %0*o\n",
        w, off, w == 1 ? 3 : 6, val);
if (w == 1)
    sim_debug (KG_DBG_TRC, &kh_dev, "KGWB: %06o = %03o\n", off, val);
else
    sim_debug (KG_DBG_TRC, &kh_dev, "KGWW: %06o = %06o\n", off, val);
}

/* A490 (gen-443): THE DMEM DIRECT-STORE LEDGER - the parity-census instrument
   (K3.1's 440A).  The direct C-side DM stores (the kh memcpys, the KS/KT
   PUTDW/PUTDB sites) bypass the "DMEM wr" logger: invisible to BOTH the real
   per-byte parity contract (TM 3.6.2.2 - the requestor pre-generates, the
   read post-checks) AND the film.  The ledger makes them visible with
   __func__ provenance so the suspect-buffer census can name the writer. */
void hsc_dmw_note (uint32 off, uint32 val, int w, const char *func)
{
/* S39ab (gen-483): UNDER ITS OWN SWITCH - "set pio debug=DMDIR".  One row per word of every data
   copy, it was 75% of the 482 film (about 5 GB of 6.7, in the read-back as much as in the write);
   MEMTRC keeps the firmware's own traffic (the readers' rows).  The ledger stays, behind its switch. */
if (sim_log)
    sim_debug (DBG_DMDIR, &pio_dev,
        "A490: DMEM direct %s: %07o = %06o (in %s)\n",
        (w == 2) ? "wr" : "wrB", off, val, func);
}

/* A417: THE SPINE-CELL READ LEDGER (the KH side).  The KGWW prints cover
   the KH writes (hsc_cmw_note); the KH reads were invisible.  Keyed on
   the three dialog spine cells (KG$+4 = 0144404, the response-lane
   token cell = 0015004, the staging arena's first slot = 0106000) so
   the gen-362b film shows both sides of every spine access - and names
   the phantom writer of the token-pair zeros (the gen-362 film's
   "KGWW: 144404 = 000000" writes that preceded the A416 read).
   Gen-362n: sim_debug, not fprintf(sim_log) - the fprintf lanes land
   in the cmemwr log, never the film (the dig-11 instrument law; 1129
   A417 lines sat invisible in cmemwr_362k.log).  The phantom writer =
   kg_receive's dequeue relink (hsc_kg.c:512-515) - INNOCENT, the
   correct queue protocol; the real bug was the A416a check positioned
   after the dequeue (see hsc_kh.c's A416a retirement). */
void hsc_cmr_note (uint32 off)
{
if ((off == 0144404) || (off == 0015004) || (off == 0106000))
    sim_debug (KG_DBG_TRC, &kh_dev, "A417: spine KH-rd off=%o = %o\n", off, RdxMemW (CM, off));
}

/* Search control memory to find the KI structure.
 * This starts with a pattern of alternating
 * 1s and 0s. The offset to the K control area can
 * then be found. The following location should be
 * the offset - 1. The software expects the requestor
 * to negate the offset as an indication that it
 * has been read.
 */


uint32 kg_init (t_bool *run)
{
uint32 ki, kg = 0, chk, kia;

*run = 0;                                               /* A282: no match yet - the
                                                           caller's t_bool was
                                                           UNINITIALIZED when no KI
                                                           matched (a stack-garbage
                                                           run flag!) */
for (ki = 0; ki < 20; ki = ki + 2) {                    /* search for KI structure */
    if ((GETW (ki) == 0125252) && (GETW (ki + 2) == 052525)) {
        kia = GETW (ki + KI_KIA);                       /* get offset to KG structure */
        /* A282: THE STALE-KG BUG.  The old code assigned kg from the
           KIA before the gates; the A224 fix (break->continue) never
           cleared it, so a token KI (KIA=2, CHK=1: signature OK,
           verify OK, sane-base REJECT) left kg = 2 - and if no later
           KI matched, kg_init RETURNED THE RAW UNSHIFTED 2.  Gen
           157's startup ledger caught it live: "K.sdi 2 startup:
           KH = 000002" - the ks homed at CM 2 and its DIB/KSA init
           writes landed across the FW's low-CM builder table (the
           zero+rebuild collateral at pcs 144452/144454).  The raw
           KIA now lives in kia; kg only ever holds a verified,
           shifted, sane base. */
        if (GETW (ki + KI_CHK) != (kia - 1))            /* verify offset */
            continue;                                   /* A224: REJECT, don't return it!
                                                           The old `break` exited the scan
                                                           with the UNVERIFIED, UNSHIFTED
                                                           KIA still in kg - and kh_init
                                                           assigned it straight to cma.
                                                           Gen 83: the FW mid-rebuild left
                                                           sig OK + KIA=2 + a stale CHK
                                                           (our old -2 = 177776 != 1) ->
                                                           break -> kg_init returned 2
                                                           UNSHIFTED -> "K.ci startup:
                                                           KH = 000002" -> the heartbeat
                                                           "drained" the KI's own cells
                                                           as work items (the A212
                                                           rsc=777040/777040 pulls).  A
                                                           failed verify = this KI is
                                                           half-built; skip it and keep
                                                           scanning. */
        /* A213: A KI WHOSE KG OFFSET IS TOO SMALL IS NOT A KG ASSIGNMENT.
           The FW's re-init cascade (gens 73+) rebuilds a KI at ki=0 with
           KIA=2 (-> CM 8) as its handshake TOKEN, and this scan starts
           at ki=0 - so the token KI shadowed the diagnostic-era KI at
           ki=4 (the REAL assignment: KIA = 144xxx>>2), and every
           kh_init since gens 74-77 homed the port at CM 8 (the
           "K.ci startup: KH = 000010" lines).  From there the A202
           heartbeat "drained work" from the FW's KI/pattern zone (the
           A212 trace: pull q=000014 = cma 8 + KH_3WK, rsc=000144 =
           pattern bytes, lof=000000), kh_process_frb butchered them
           ("Unknown route opcode for K.ci: 0"), and the FW's own
           builder - whose 0o26-strided table lives across that same
           low-CM region - stalled at entry 4 with our NAD/VRS writes
           and head-zeroing stomping its stride.  The greens (gens
           47-52) never saw this: their boot had no ki=0 token KI, so
           the scan fell through to ki=4 and homed the port at 144xxx.
           Skip token KIs here: only a KG offset big enough to name a
           real control area (>= 0100000 after <<2) may consume AND
           assign.  The heartbeat's A210 gate mirrors this rule for
           the runtime consumes - the token KI still gets consumed
           there (the FW's poll waits for it), it just never moves the
           port. */
        /* A215: SIGNED-AWARE TOKEN GATE.  A213's (kg << 2) < 0100000
           passes ALREADY-CONSUMED KIs: the consume negated the KIA to
           177776, and (177776 << 2) = 0o777370 >= 0100000 - the gate
           reads the negative as huge.  Gen 80 proved the cost: the
           double-consume PUTW(-kg) then TRUNCATED to +2 (PUTW writes
           16 bits: -177776 = 0xFFFF0002, low half = 000002), UN-
           consuming the token KI and leaving the port homed at
           KH = 000002 (garbage queues, polluted traces).  The gate
           now tests the SIGNED KIA: only a positive offset below
           020000 (a real KG word-offset) names an assignment; a
           negative KIA = consumed, skip; a tiny positive = the ki=0
           handshake token, skip. */
        if ((int32) kia <= 0 || (int32) kia < 020000)   /* consumed, or the ki=0 token
                                                           (A216: the A215 gate was inverted -
                                                           it REJECTED the real KI (0o51070 >=
                                                           020000) and PASSED the token (KIA=2,
                                                           tiny positive), re-homing the port
                                                           at CM 8 - gen 81's KH = 000010).  A
                                                           real KG word-offset is >= 020000
                                                           (<<2 = >= 0100000 bytes); a negative
                                                           KIA = consumed; a tiny positive =
                                                           the handshake token. */
            continue;                                   /* keep scanning for the real KI */
        PUTW (ki + KI_KIA, -kia);
        kg = kia << 2;                                  /* convert to byte offset */
        *run = (ki == 4);                               /* run if not diagnostic startup */
        /* A415 (gen-360): THE ENABLE BOUNDARY, MOVED HERE (from the retired
           A361 consume, hsc70_pio.c).  The real K-Init ritual's RUN-SLOT
           consume (ki=4: INIPIO's planted entry + SUBLBI's real KIA/CHK)
           IS the post-enable world - the ceremony runs after the 147000
           K-bus handshake, and the module that homes here owns the card
           from now on.  Clear the phase flag: the pre-init heart
           (hsc_kh.c A384) stops and the card-proper service owns the
           port - Dana's phase design, honestly timed at last (the old
           A361 clear rode the token-negate that the gen-359 film
           convicted: it fired BEFORE the scan, un-consuming the real
           assignment). */
        if (*run) {
            extern int32 hsc_preinit;                   /* hsc70_pio.c */
            extern int32 int_req[];                     /* the CPU's pending-interrupt file
                                                           (PDP11/pdp11_cpu.c) */
            extern DEVICE kh_dev;
            hsc_preinit = 0;
            /* A433 (gen-362t, dig #15): THE STALE-LATCH CLEAR.  The loader
               era's run-completion bells (the A369 canary - intact and
               untouched) leave INT_KCI latched in int_req[7]; the delivery
               gates held it pre-enable, so the residue crosses the enable.
               The gen-362s film: the residue's release-count take (the
               A208b BR7 at DBG 14708287, the ring-test context, benign)
               and - 526 counts later - the exec-era A369 re-raise's fatal
               take (the A340 pc=35566 ipl=6, sp 12102-4 = the dump's
               kernel SP 012076 exactly).  The clear = the honest "the port
               has nothing to say": the loader's waits are done, the wakes
               were consumed by the polls (the boots worked), and post-
               enable the port stays silent until a real door exists.  The
               CB7 quartet (the FW's own PIOCSR bells, the designed vec
               134/130/124/120 family) = untouched - the probe take that
               survives every boot = bit 2, THEIRS, not ours. */
            int_req[7] &= ~(1u << INT_V_KCI);
            sim_debug (KG_DBG_TRC, &kh_dev,
                "A433: stale KCI latch cleared at the enable (the loader-era residue stands down)\n");
            sim_debug (KG_DBG_TRC, &kh_dev,
                "A415: enable boundary crossed (run-slot consume, KH=%o)\n", kg);
            }
        break;
        }
    }
return kg;
}

/* Show the control memory address of a K */

t_stat kg_show_addr (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
DEVICE *dptr;
HDIB *dibp;

if (uptr == NULL)                                       /* unit valid? */
    return SCPE_IERR;
dptr = find_dev_from_unit (uptr);                       /* get associated device */
if (dptr == NULL)                                       /* device valid? */
    return SCPE_IERR;
dibp = (HDIB *) dptr->ctxt;                             /* get associated DIB */
if (dibp == NULL)                                       /* DIB valid? */
    return SCPE_IERR;
if (dibp->cma) {                                        /* control mem addr set? */
    fprintf (st, "address=");                           /* yes, show address */
    fprint_val (st, (t_value) dibp->cma + CMEMBASE, DEV_RDX, 32, PV_LEFT);
    }
else
    fprintf (st, "halted");                             /* no, K is halted */
return SCPE_OK;
}

/* Show the slot number of a K */

t_stat kg_show_req (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
DEVICE *dptr;
HDIB *dibp;
uint32 slot, i;

if (uptr == NULL)                                       /* unit valid? */
    return SCPE_IERR;
dptr = find_dev_from_unit (uptr);                       /* get associated device */
if (dptr == NULL)                                       /* device valid? */
    return SCPE_IERR;
dibp = (HDIB *) dptr->ctxt;                             /* get associated DIB */
if (dibp == NULL)                                       /* DIB valid? */
    return SCPE_IERR;
for (i = 0; i < 10; i++) {                              /* find slot for this DIB */
    if (KSTS[i] == dibp) {
        slot = i;
        break;
        }
    }
fprintf (st, "slot=");
fprint_val (st, (t_value) slot, 10, 32, PV_LEFT);
return SCPE_OK;
}

/* Macro to allow print functions to be used for both debug and show routines */

#define kg_printf(st, uptr, ...) \
    do { \
        if (st) \
            fprintf (st, __VA_ARGS__); \
        else \
            sim_debug_unit (KG_DBG_STRUCT, uptr, __VA_ARGS__); \
    } while (0)

/* Print an integer element of a structure */

void kg_print_word (FILE *st, UNIT *uptr, uint32 addr, char *name, uint16 len)
{
if (len == 0)                                           /* overlay */
    kg_printf (st, uptr, "%s %06o\n", name, addr);
else if (len == 1) {                                    /* byte */
    kg_printf (st, uptr, "%s %06o\\  %03o\n", name, addr, GETB (addr));
    }
else {                                                  /* word or multi-word */
    kg_printf (st, uptr, "%s %06o/", name, addr);
    for (int i = 1; i <= (len >> 1); i++) {
        kg_printf (st, uptr, "  %06o", GETW (addr + ((i - 1) << 1)));
        if (i % 8 == 0)
            kg_printf (st, uptr, "\n              ");
        }
    kg_printf (st, uptr, "\n");
    }
}

/* Print a string element of a structure */

void kg_print_string (FILE *st, UNIT *uptr, uint32 addr, char *name, uint16 len)
{
kg_printf (st, uptr, "%s %06o   ", name, addr);
for (int i = 0; i < len; i++)
    kg_printf (st, uptr, "%c", GETB (addr + i));
kg_printf (st, uptr, "\n");
}

/* Print a control memory structure */

void kg_print_struct (FILE *st, UNIT *uptr, uint32 kg, STDEF *stc)
{
while (stc->name != NULL) {
    if (stc->typ == ST_INT)                             /* integer element */
        kg_print_word (st, uptr, kg + stc->off, stc->name, stc->len);
    else if (stc->typ == ST_STR)                        /* string element */
        kg_print_string (st, uptr, kg + stc->off, stc->name, stc->len);
    else if (stc->typ == ST_LNK)                        /* link to another struct */
        kg_print_struct (st, uptr, kg, stc->lnk);
    stc++;
    }
}

/* Print the items on a queue */

void kg_print_queue (FILE *st, UNIT *uptr, uint32 qh, STDEF *stc)
{
for (;;) {
    qh = GETP (qh);                                     /* get next queue item */
    if ((qh == 0) || qh == 0100000)                     /* empty or locked? */
        break;                                          /* done */
    kg_print_struct (st, uptr, qh, stc);                /* print queue item */
    kg_printf (st, uptr, "---\n");
    }
}

/* Decrement a counter queue */

void kg_dec_ctr (UNIT *uptr, uint32 ctr)
{
uint32 val, cq;

kg_print_struct (NULL, uptr, ctr, c_stc);
val = GETW (ctr + C_CNT);                               /* get counter value */
sim_debug_unit (KG_DBG_TRC, uptr, "CTR %d -> %d\n", val, (val - 1));
val = val - 1;                                          /* another operation completed */
PUTW (ctr + C_CNT, val);                                /* update counter value */
if (val == 0) {                                         /* all operations complete? */
    cq = GETP (ctr);
    sim_debug_unit (KG_DBG_TRC, uptr, "CTR dest = %07o\n", cq);
    PUTP (ctr, 0);                                      /* clear queue pointer */
    kg_send (cq, ctr);                                  /* send counter to completion queue */
    }
}

/* Route a fragment request block to its next station */

void kg_route_frb (UNIT *uptr, uint32 kg, uint32 frb, t_bool sts)
{
uint32 rte, ctr, flg, val, bd, sc, cq, fq;
    
ctr = GETP (frb + F_PCTR);
rte = GETP (frb + F_RTE);                               /* get route */

kg_print_struct (NULL, uptr, rte, v_stc);
kg_print_struct (NULL, uptr, rte + 010, v_stc);
kg_print_struct (NULL, uptr, rte + 020, v_stc);

flg = GETW (rte);                                       /* get opcode/flags from route */

if (sts) {
    if (flg & V_FB) {                                   /* free buffers? */
        sc = GETW (frb + F_SCNT);                       /* get sector count */
        fq = GETP (kg + KG_FBU);                        /* get free buffer queue */
        for (int k = 0; k < sc; k++) {
            bd = kg_receive (frb + F_BFHD);             /* dequeue buffer descriptor */
            if (bd == 0)
                break;
            kg_send (fq, bd);                           /* put to free buffer queue */
            }
        }
    if (flg & V_DC)                                     /* decrement counter? */
        kg_dec_ctr (uptr, ctr);
    rte = rte + 010;                                    /* advance route pointer */
    PUTP (frb + F_RTE, rte);
    cq = GETW (rte + V_SUCC);                           /* get success destination */
    }
else
    cq = GETW (rte + V_AERR);                           /* get error destination */

if (cq & 0177400)
    cq = cq << 2;                                       /* direct address */
else {
    cq = frb + (cq << 2);                               /* offset into FRB */
    cq = GETP (cq);
    }
sim_debug_unit (KG_DBG_TRC, uptr, "FRB - OPC: %o, FLG: %o, STS: %d, DST: %o\n", (flg >> 8), (flg & 0377), sts, cq);
kg_send (cq, frb);                                      /* send FRB to completion queue */
}

/* Receive a resource from a transmission queue */

uint32 kg_receive (uint32 q)
{
uint32 itm;

/* A253: THE QUEUE-ADDRESS GATE.  Gen 119's SEGV (kg_receive <-
   ks_process_drat, the same site as gen 115): the A249d fence gates
   the ITEM (itm) but NOT the queue address - the DRAT lane computes
   fq = dt - (sect*4) from a possibly-wild dt, and Q_LOCKED(q +
   Q_HEAD) derefs BEFORE the fence runs (GETW = RdxMemW(CM, off) =
   UNMASKED: a wild q segfaults at the head-cell read).  The lane
   gates (A249) were never redundant - the DRAT-head gate (A249c)
   never landed in the cleanup era and its absence re-opened the
   class.  THE FIX AT THE CHOKE POINT: a queue head cell must live
   in CM, word-aligned, above the pattern floor - else the queue =
   not staged = EMPTY (return 0, never deref).  This subsumes the
   per-lane dt/frb checks AND protects every future caller. */
if ((q < 0400) || (q >= CMEMSIZE) || (q & 1)) {
    sim_debug (KG_DBG_TRC, &pio_dev,
        "A253: GATED queue (q %06o - poison/zero/misaligned)\n", q);
    return 0;
    }

if (Q_LOCKED (q + Q_HEAD)) {                            /* check if queue locked */
    /* S39bq: a console-LOG lane (HSC_LANE), as kg_svc's below is.  A locked
       queue is the firmware's own wait; this row is a camera, and a camera
       is the console log's, never the console's (kit nolog1, 2026-12-04). */
    HSC_LANE ("kg_receive: queue at address %06o is locked\n", q);
    return 0;
    }
/* A305: THE C-SIDE HALF OF THE DANCE.  Same ranges as hsc_mem.c's
   a305_note: any dequeue attempt on the KG/KSA/queue structures gets
   the full state (raw head/tail words, the decoded item, its link)
   with a sim_gtime stamp (sim_debug carries DBG(t) into ReproKH_*),
   so the anchor-consumption race is visible against the FW's staging
   writes in cmemwr's A305 lines. */
if ((q >= 0155040 && q <= 0155377) ||
    (q >= 0045620 && q <= 0046377) ||
    (q >= 0043000 && q <= 0043100)) {
    uint32 h = GETW (q), t = GETW (q + 2);
    sim_debug (KG_DBG_TRC, &pio_dev,
        "A305: RCV q=%06o head=%06o tail=%06o\n", q, h, t);
    }
if (Q_EMPTY (q + Q_HEAD))                               /* check if queue empty */
    return 0;
itm = GETP (q + Q_HEAD);
/* A249d: THE ITEM-POINTER GATE - kg_receive ITSELF.  The gen-115/116
   SEGVs (kg_receive <- ks_process_drat, the A249c's caller gates =
   TOO LATE!): the dequeue follows the head's LINK FIELD (GETP(itm))
   BEFORE any caller can gate the return - a poison head (the FW's
   crash-reboot half-staging: the 146314/031463/125252 fills) derefs
   as a pointer = the SEGV.  The A249 family rule lands HERE, at the
   single choke point every lane shares: an item must be nonzero,
   even, inside CM, above the KI/pattern floor - else the queue =
   not staged = EMPTY (return 0, never follow the link).  The lanes'
   caller gates stay (defense in depth); this = the real fence. */
if ((itm == 0) || (itm & 1) ||
    (itm < 0400) || (itm >= CMEMSIZE)) {
    sim_debug (KG_DBG_TRC, &pio_dev,
        "A249d: GATED dequeue (q %06o, itm %06o - poison/zero/misaligned)\n",
        q, itm);
    return 0;
    }
if ((q >= 0155040 && q <= 0155377) ||
    (q >= 0045620 && q <= 0046377) ||
    (q >= 0043000 && q <= 0043100))                     /* A305: the dequeue detail */
    sim_debug (KG_DBG_TRC, &pio_dev,
        "A305: DEQ q=%06o itm=%06o link=%06o\n", q, itm, GETP (itm));
PUTP (q + Q_HEAD, GETP (itm));                          /* point queue head to next item */
if (GETP (itm) == 0)                                    /* no next item? */
    PUTP (q + Q_TAIL, 0);                               /* queue now empty */
PUTP (itm, 0);                                          /* remove next link from removed item */
//sim_printf ("Item %06o removed from queue at address %06o\n", itm, q);
return itm;
}

/* S39bj (gen-496, 2026-12-04): IS THIS QUEUE LOCKED - the question the ports ask BEFORE they take.  Same
   address gate as kg_receive's own (A253), so an unstaged cell (zero, poison, odd) never reads as a lock.
   THE FILM THAT ASKED FOR IT (kit 495t2, the grand tour's install, HSC tick 868,388,057 = 11:23:40): the
   firmware was mid-REMQHI on the free data-memory-buffer queue (CM 0015050: the interlocked read of the
   head at SDI 11456, the head rewritten at 11504 - EIGHT instructions apart) when the disk port's READ path
   ran between two of those instructions.  kg_receive saw the head = 0100000, said so on the console
   ('kg_receive: queue at address 015050 is locked') and returned 0 - and the caller took 0 for an answer:
   dma = GETW (bd + 002) with bd = 0, two null buffers chained to FRB 225240, the fragment routed anyway,
   and the CI port's 'A518: send data - FRB 225240 has no buffers (1024 bytes to send)' - nothing sent,
   nothing returned: the fragment was never seen again in 341 million ticks, the host's READ never ended,
   and the firmware's launcher token (CM 0073740) - raised once per disk operation by MSCP, lowered through
   the PORT's own lane (kg_dec_ctr) - ended one completion short and detached, so every later command that
   needed that launcher (thirteen of opcode 9) was parked forever: VMS opened a new connection about every
   70 seconds, for the fourteen minutes to the park.  (Corrected S39bl, 2026-12-04: this note first said the
   token was "stranded at count 4, its last write 33 ticks before the race" - read from the seven-digit
   firmware lanes alone; kit 496t1's film carries the token's writes on the port's six-digit KGWW lane, and
   the raises went on for 7.4 seconds after the race: what was lost was the lost fragment's own decrement.)
   THE RULE: the lock marker means SOMEONE IS IN THE QUEUE - a taker waits; it never takes nothing.
   The ports run between two firmware instructions, so the wait is a breath: each service that takes from
   the free queue asks this first and, on a lock, leaves its work queued for its next breath (the lock
   lasted 8 ticks on film, 11 for the return's INSQTI).  A530 is the film's receipt of each wait. */
/* S39bj: THE ARMED WITNESS.  The real collision is about once in a billion ticks (kit 495t2: one in 1.21 billion), so a
   film of the fix would almost never show the wait being taken.  SET KH KSFAKELOCK=n (hsc_kh.c) arms n DRAT passes of the
   disk port: each takes the wait path on purpose - A530 says so - and the next pass does the work.  The queue itself is
   never touched: the firmware sees nothing.  0 = not armed. */
int32 kg_fake_lock = 0;

t_bool kg_q_locked (uint32 q)
{
if ((q < 0400) || (q >= CMEMSIZE) || (q & 1))
    return FALSE;
return Q_LOCKED (q + Q_HEAD);
}

/* Send a resource to a transmission queue */

void kg_send (uint32 q, uint32 itm)
{
uint32 qh, qt, qn, qf, tq, sq, mask, pcb, i;

/* A451: THE WAITER WITNESS (gen-378, the ask-cycle verdict's follow-on).
   The 385 film sealed the ask cycle COMPLETE: dequeue (KGWW 155204/06=0,
   045620=0) -> the KS STRUCT print -> the FCT write (045626=0, rsz=030)
   -> THE COMPLETION POSTED (KGWW 053744/053746 = 011344 = the DCB's PUTP
   form) - and the item then sat UNCONSUMED forever (zero FW traffic at
   053744 in the whole film): no waiter was ever parked (the queue's prior
   head read 0, not the waiter mark 1), so the era's waiter-interrupt
   (qh==1 -> SET_INT(CB4-7), this function's own 580-block, verbatim from
   the era) never rang, the bell consumer (pcs 10252/10320) never ran,
   and the walker's node never got its bit 15.  This witness films EVERY
   C-side send's prior queue state (head/tail, pre-GETP forms) - the
   next run answers globally whether ANY round in our world ever parks
   the waiter mark, and the ring line (inside the qh==1 block below)
   fires its receipt if one ever does.  C-side sends are rare (dozens
   per run) - one line each, no valve needed. */
sim_debug (KG_DBG_TRC, &pio_dev,
    "A451: kg_send q=%06o itm=%06o pre-head=%06o pre-tail=%06o\n",
    q, itm, GETW (q), GETW (q + 2));

/* A499 (gen-452 OBSERVER): THE PORT-COMP WITNESS - the S36 door kit's
   first half.  The audit's verdict (the GLM heavy commission, main-lane
   cross-checked): the missing producer = the port's CB-interrupt-mediated
   completion event on the FW's queue 0o151666 - the door our own A433
   comment parked "until a real door exists" and A207's never-built window
   service.  This witness films EVERY C-side completion on the cmemwr lane
   (the same file as A366/A340, so the reader correlates in-file): does an
   A366 R2=142236 (the emt 62 veneer's post-pc) with R1=151666 follow
   within 10K lines of a PORT-COMP?  Print-only, zero behavior - the
   honest door cut comes only if the observer shows the FW would consume
   it.  Volume: the A451 class (dozens per run) - no valve needed. */
HSC_LANE ("A499: PORT-COMP q=%06o itm=%06o\n", q, itm);

/* A505 (gen-455): THE DELIVERY - Dana's waiter hunch, corpse-armored.
   The 454 receipts: the connect-era waiter (q053744, mask 007775 armed,
   head=1 parked, its sibling 053760 the same) NEVER receives an item
   from anyone (the A499 census: 0 sends to it, all run); the engine's
   item slot PM 026274 holds the boot's stale microdiagnostic item
   (03242 = CM 015210>>2, whose base cell reads 0 = the no-op -> the
   engine's timeout -> "KMON-F Insufficient resources" = the A483 law);
   the ready byte PM 024015 = SET since DBG 2.5M ("item ready in
   window", the A440/gen-366 law); the WAKED descriptors re-staged
   fresh at the run's end; and the heartbeat census = ZERO (pc 111454
   never executed - the clerk parked at the loop entry, never
   dispatched, its whole run).  THE CUT: when the port completes the
   disk-list item (the 454 film's ONE ring event: kg_send(054760,
   155200) - the S0 drive-state area, the 380/381-era-sealed populated
   record), the port DELIVERS: (1) the engine's slot <- the S0
   descriptor (0155200>>2 = 033240, shell-computed; the A345
   foreign-write idiom - the FW must see it through the cache model);
   (2) the clerk is called: kg_send(053744, 0155200) - the item lands
   (the qh==1 -> qh=0 path: head+tail insert, code-verified) and the
   A501v2 ring rides the armed mask (CB4 -> the pump - the only live
   bed: vec130/134 = the dump stubs at the end state, the 454 corpse's
   own bed read).  The Kimi seal respected: 031110 (the DRR
   waiter-descriptor, gen-428) = the wrong child (the LNK cell is not
   a work record - it never completed initialization); S0 = the
   populated record.  ONE-SHOT (the FLGS_SVC latch class).  The
   pre-declared fork: (i) the heartbeat fires (pc 111454) + the
   dispatcher's stage-arms advance = THE CLERK WAKES -> the enumeration
   road; (ii) a new timeout = the wrong child -> the next item form
   (the WAKED-fresh descriptors, base CM 015154); (iii) the item lands
   + the bell takes but the heartbeat stays 0 = the scheduler's gate
   is deeper (the PCB/run-queue PM 133742) -> the camera gen; (iv) a
   canary break -> STOP. */
/* S39e RETIREMENT (gen-465, 2026-11-23): A505 STANDS DOWN - THE GEN-464 BOOT
   CRASH'S TRIGGER, FOUND ON FILM.  Both actions were built on the gen-453 broken
   forward: until the selector was restored the clerk's post was swallowed, so it
   was never followed.  The day it was (gen-464) it was followed FIRST - this block
   runs inside the disk-list kg_send BEFORE that queue's own forward, so the
   completion queue reached the service queue ahead of the disk list (A499:
   q=037764 itm=053740 THEN itm=054754; the 452 reference order is the reverse) -
   and the SDI disk server (SERVER.SYM; the dump's 'SDI active') was woken on the
   COMPLETION queue object for the first time.  THE FIRMWARE'S PAIRING GRAMMAR:
   SRV$ENTRY (server.lst 6-134) reads the queue object as its work descriptor -
   +4 HEAD -> WADR0 (033240 = the S0 drive-state block), +0o12 -> EX$P7162 = THE
   HANDLER (052056, built for PORT BLOCKS) - and the pump (VA 142-316) hands the
   handler the HEAD..TAIL items.  With a drive-state block in a port block's place:
   'mov 100(r1),r3' reads 0155300 = 0, r3 = 0; the count 'mov 14(r3),r2' comes off
   task data VA 14 (= 1); 'mov -(r1),-(r6)' pushes VA 16 (= 010230 - an RTI); the
   handler's 'ret' (VA 52134) returns INTO that RTI: PC <- [1070] = 000304 (the
   pump's own return slot), PSW <- [1072] - carrying T, as the trap's own class
   says: the J-11 "RTI immed trap" (pdp11_cpu.c: setTRAP (TRAP_TRC)), vec 14 = the
   dump's "(14) BPT" (the firmware names the vector; the sim's trapnum 11 decimal =
   TRAP_TRC): 'SUBSYSTEM EXCEPTION .. User Pc: 000304', R0-R5 = 033240 000016
   043000 000000 164200 077640, SP 1074 - every number the chain above (gen-464,
   t=24846562).  THE RECEIPTS: the reference build has no A505 (eb6b4c6); its
   completion queue carries PORT BLOCKS only (452: q=053744 itm=045620/046000/
   046120); its first forward is the disk list's (the server wakes on 13173 with
   handler 041156 = the staging path that asked the port its 9 commands).  The slot
   write goes with it (PM 026274 is the engine's own cell - the A482 law).
   Print-only witness; no state change. */
if (q == 054760 && itm == 0155200)
    HSC_LANE ("A505r: STANDS DOWN - the disk-list post 054760 <- %06o is the port's own (no slot write, no clerk call; completion head %06o)\n",
        itm, GETW (053744));
if ((q >= 0155040 && q <= 0155377) ||
    (q >= 0045620 && q <= 0046375) ||
    (q >= 0043000 && q <= 0043100))                     /* A305: the enqueue detail */
    sim_debug (KG_DBG_TRC, &pio_dev,
        "A305: SND q=%06o itm=%06o head=%06o tail=%06o\n",
        q, itm, GETW (q), GETW (q + 2));

if (Q_LOCKED (q + Q_HEAD)) {
    sim_debug (KG_DBG_TRC, &pio_dev, "kg_send: queue at %06o locked (latched)\n", q);
    {                                                 /* GEN-505: A506 keeps the pair - the park loop zeroes q */
    uint32 q0 = q, itm0 = itm, npark;
    for (i = 0; i < KG_MAX_QUEUE; i++) {
        if (kg_lkq[i].q == 0) {                         /* free entry? */
            kg_lkq[i].q = q;                            /* add to lock queue */
            kg_lkq[i].itm = itm;
            q = 0;
            }
        }
    if (q != 0)
        sim_printf ("kg_send: not enough free entries in lock queue\n");
    else {
        npark = 0;                                    /* how many are parked right now */
        for (i = 0; i < KG_MAX_QUEUE; i++)
            if (kg_lkq[i].q != 0)
                npark++;
        if (npark > 20)                               /* more than the old table held */
            sim_debug (KG_DBG_TRC, &pio_dev,
                "A506: %d sends parked on locked queues - the table of 20 would have DROPPED this one (q=%06o itm=%06o)\n",
                (int) npark, q0, itm0);
        }
    }
    return;
    }
qh = GETP (q + Q_HEAD);
if (qh == 1) {                                          /* software process waiting on queue */
    qh = 0;
    sim_debug (KG_DBG_TRC, &pio_dev,                    /* A451: THE RING - the waiter-
                                                           interrupt's receipt (a parked PCB
                                                           answered; see the head note).
                                                           gen-379: + the MASK receipt - the
                                                           386 film's ring raised its CB line
                                                           into the unsearched set (the
                                                           int_internal gap, A452) with no
                                                           film of WHICH line the waiter's
                                                           mask chose; the mask word
                                                           (q - Q_SRVC) names it: 010=CB7
                                                           (vec 0134, the KINIT-armed cell!),
                                                           004=CB6, 002=CB5, 001=CB4 */
        "A451: RING q=%06o itm=%06o mask=%06o flags=%03o - waiter parked, CB-mask path entered\n",
        q, itm, GETW (q - Q_SRVC), GETB (q - Q_FLGS));
    qf = GETB (q - Q_FLGS);                             /* get queue flags */
    pcb = GETW (q + Q_WTHD);
    mask = GETW (q - Q_SRVC);                           /* A501 (gen-453): THE DOOR CUT - the
                                                           mask hoisted ABOVE the gate: this
                                                           cell is the WAITER'S OWN ARMED
                                                           DEMAND (the 452 receipts: the FW
                                                           parked qh=1 and armed 007775 on
                                                           q53744 five times at the connect,
                                                           the corpse's stable mask cell).
                                                           The old FLGS_IQ gate read a
                                                           classification bit PLANTED NOWHERE
                                                           in the tree (grep-proof, gen-452) -
                                                           the ring was structurally dead since
                                                           its era, starving the FW's armed
                                                           demand on every film ever made.
                                                           THE WIDENED GATE: the FW's demand
                                                           rings; FLGS_SVC stays as the
                                                           no-storm guard; the dual-semantic
                                                           cell (mask for waiter queues,
                                                           service pointer for transmission
                                                           queues) resolves by the qh==1
                                                           context - a parked waiter reads it
                                                           as the mask, per its planter. */
    /* A501b (gen-453 fix, Dana's catch): THE PHASE GATE - the boot fell over
       pre-banner because the widened ring fired on the BOOT-ERA waiter-marked
       sends (the loader-era mark on q054760) into a loader that has not
       opened the door.  The KCI path's own law applies here too: BEFORE THE
       ENABLE, THE PORT HAS NO VOICE (the A433 enable gate's exact words -
       the silence is post-enable-until-a-door, never pre-enable).  The ring
       fires only post-A415. */
    {
    extern int32 hsc_preinit;                           /* hsc70_pio.c - the A384 phase flag */
    if (hsc_preinit)
        mask = 0;                                       /* no voice yet - the demand waits for the enable */
    }
    /* S39d RETIREMENT (gen-464, 2026-11-23 - THE DISK ENUMERATION'S KILLER, FOUND ON FILM):
       THE A501 WIDENING ("|| (mask & 017)") STANDS DOWN - the selector is the reference
       build's again (eb6b4c6:HSC/hsc_kg.c, kg_send): the queue's OWN FLAGS decide - FLGS_IQ
       set = an interrupt queue, the q-4 cell is the CB mask; no FLGS_IQ = a TRANSMISSION
       queue, the q-4 cell is the SERVICE-QUEUE POINTER (GETP form).  THE FILMS: the disk
       server's queues (q054760 the disk list, q053744 its completion queue; flags = 040,
       no IQ bit) carry 007775 there - the reference's GETP makes it 037764, the server's
       service queue.  Through gen 452 the qh==1 path took the transmission branch:
       'KGWW: 054754 = 0 / A451: kg_send q=037764 itm=054754 / KGWW: 037764 = 013173' = THE
       FORWARD that tells the FW's disk server its list has work - 6 forwards per boot, 9
       asks answered (opc 207/210/011 across the 3 ports), the unit table on the console.
       From gen 453 the widened gate read the pointer's low bits as a mask (the GETP form
       leaves them arbitrary) and took the interrupt branch instead: KGWB q-1 := 240 ("on
       service queue" - it never was) + a CB4 ring, and ZERO forwards on every film 453-463,
       zero asks, "SETSHO-I No Disk units found" from gen 454.  The A501 comment's
       "dual-semantic cell - a parked waiter reads it as the mask" was the misread: qh == 1
       is the EMPTY sentinel, and these queues are transmission queues.  KEPT inside the IQ
       branch: A501b's phase gate and A501v2's CB4-only restriction - true interrupt queues
       only (e.g. PRKSI's per-pass completion queue at CM 015024). */
    if (qf & FLGS_IQ) {                                 /* interrupt queue (the reference selector, restored) */
        if ((qf & FLGS_SVC) == 0) {                     /* no interrupt pending? */
            /* A501v2 (gen-454): THE CB4 RESTRICTION - the A484v3 law
               (hsc_mem.c:1752, gen-429's film-sealed cure): the ring is the
               PUMP'S LINE ALONE (INT_V_CB4=21, IPL 4, vec 120 - the 25-take
               proof + the 15 verified drain cycles).  The S36 film's crash
               = the full-nibble ring's CB7 take -> vec 134 -> THE DUMP-STUB
               BED (the corpse: vec130/134 -> PC 0o25526 -> the stub family
               at media 0o142510-0o142670 -> the SUBSYSTEM-EXCEPTION prologue
               at 0o142734: "User Pc: 144254 caused by (134)" = the SAME
               crash class A484v3's (iv)-failure filmed as "(130)").  The
               mask's other bits = the waiter's own declaration, NOT the
               port's knocker - CB5/CB6/7 consumers are not ready for the
               port's ring (the standing U-item, A484v3's words); their
               vectors hold the dump stubs at this era.  Ring CB4 only, and
               only when bit 0 is armed; the latch rides the ring (a latched
               FLGS_SVC with no bell wedges the waiter against the next
               legit ring).*/
            if (mask & 001) {
                SET_INT (CB4);
                qf |= FLGS_SVC;
                HSC_LANE ("A501v2: ring CB4 q=%06o mask=%03o itm=%06o\n",
                    q, mask, itm);
                }
            else if (mask & 017)
                HSC_LANE ("A501v2: no CB4 in mask %03o (q=%06o) - no ring\n",
                    mask, q);
            trap_req = calc_ints (ipl, trap_req);       /* recalc int req */
            PUTB (q - Q_FLGS, qf);                      /* interrupt now pending */
            //sim_printf ("Interrupt for queue %06o, PCB = %06o\n", q, pcb);
            }
        }
    else {                                              /* transmission queue */
        tq = q - Q_SRVC;                                /* get base of transmission queue */
        sq = GETP (tq);                                 /* get service queue pointer */
        if (((qf & FLGS_SVC) == 0) && (sq)) {           /* not on service queue and queue valid? */
            PUTP (tq, 0);                               /* clear service queue pointer */
            //sim_printf ("Sending transmission queue %06o to service queue %06o, PCB = %06o\n", tq, sq, pcb);
            qf |= FLGS_SVC;
            PUTB (q - Q_FLGS, qf);                      /* now on service queue */
            kg_send (sq, tq);                           /* send transmission queue to service queue */
            /* A453 (gen-391): no raise - the FW's own polls + posts find the
               forwarded item (the era's de facto grammar). */
            }
        }
    }
if (qh == 0) {                                          /* queue empty */
    PUTP (q + Q_HEAD, itm);                             /* set head */
    PUTP (q + Q_TAIL, itm);                             /* set tail */
    /* A259 (gen-370): the wake = the FW's own polls + interrupt machinery -
       never write the FW's bell cells (the insert-is-the-wake lesson). */
    kg_poll (q + Q_HEAD, 0);                            /* poll devices */
    }
else {                                                  /* queue is not empty */
    qt = GETP (q + Q_TAIL);                             /* get the tail pointer */
    /* GEN-501 (S39ca, 2026-12-13): NEVER LINK AFTER A ZERO TAIL.  A non-empty item
       queue always has a tail; a zero tail under a non-zero head is not an item
       queue - it is whatever the record's CQ field happened to name.  THE FILM (my
       kit: MIN + MAX + a VAX running VMS 7.3 from the CI; MAX cold-booted with the
       VAX attached): the boot's loader (SUBLBI) builds its control-memory pool with
       the free list's head in CM word 0 (909 writes at VA 144416, the last 006577);
       then kh_svc -> kh_process_queue -> THIS routine completed a boot-era request
       record into cq = GETP (rsc + HM_CQ) = 035024 - a table word where a queue head
       should be, 0 where the tail should be: qh != 0 took the non-empty branch, the
       tail (0) was dereferenced as an item, PUTP (0, itm) wrote 020600 over the
       pool's head, and the loader's next look-up (VA 144146ff: the head read as a
       link, the second frame empty) returned not-found to its caller, whose code
       004106 is above the fatal line (VA 000662: CMP #13,(SP)+ ; BGT 000740) -
       IOT at 000744 -> the restart continuation's 'K.ci disabled' -> SUBSYSTEM
       EXCEPTION -> the reboot loop.  An HSC alone never meets it: no peer, no
       request at that instant.  THE SAME CRIME, ANOTHER DOOR: the A451/A424 note
       at kh_process_queue's tail filmed the tail (000000) of 015000 dereferenced
       this way and stood down for that one address; the rule here is general, at
       the store itself.  WHAT IS NOT CLAIMED: that the record's completion finds
       another home - it is logged and dropped (the asker's watchdog, if any, is
       the firmware's); the pre-init era keeps its own gates (A424/A433). */
    if (qt == 0) {
        HSC_LANE ("A503: kg_send STANDS DOWN - q=%06o head=%06o tail=0 (not an item queue): itm %06o rec %06o %06o %06o %06o %06o\n",
                   q, qh, itm, GETW (itm), GETW (itm + 2), GETW (itm + 4), GETW (itm + 6), GETW (itm + 010));
        return;
        }
    PUTP (qt, itm);                                     /* add link to item */
    PUTP (q + Q_TAIL, itm);                             /* update queue tail pointer */
    }
//sim_printf ("Item %06o added to queue at address %06o\n", itm, q);
}

/* Notify K devices of control memory activity */

void kg_poll (uint32 addr, int32 interval)
{
uint32 i;
HDIB *dibp;

for (i = 0; i < 16; i++) {                              /* for each HSC device */
    dibp = KSTS[i];
    if (dibp != NULL) {                                 /* device in this slot? */
        if (dibp->dptr->flags & DEV_DIS)                /* disabled? */
            continue;                                   /* skip */
        if (dibp->cma == 0)                             /* not initialised? */
            continue;                                   /* skip */
        if (dibp->poll)                                 /* supports poll? */
            dibp->poll (dibp->dptr, addr, interval);    /* notify device */
        }
    }
}

/* Generic K service routine */

t_stat kg_svc (UNIT *uptr)
{
uint32 i, q, itm;

for (i = 0; i < KG_MAX_QUEUE; i++) {
    q = kg_lkq[i].q;                                    /* get queue head */
    if (q != 0) {                                       /* valid entry? */
        if (!Q_LOCKED (q + Q_HEAD)) {                   /* not locked? */
            itm = kg_lkq[i].itm;                        /* get item */
            kg_lkq[i].q = 0;                            /* clear lock queue entry */
            kg_lkq[i].itm = 0;
            /* S39bq: A CONSOLE-LOG LANE (HSC_LANE).  Until kit nolog1's tour
               (2026-12-04, no log on either side) this camera printed with
               sim_printf - the CONSOLE stream, which neither a missing log nor
               SET CPU QUIET silences - and its twenty rows were the only text
               on the HSC's console all tour besides the firmware's banner.
               Dana: "I agree set cpu quiet should suppress these too."  The
               row is unchanged; the kits read it in their console logs as
               before. */
            HSC_LANE ("kg_svc: completing send for item %07o to queue %07o\n", itm, q);
            kg_send (q, itm);                           /* send to transmission queue */
            }
        }
    }
return SCPE_OK;
}

/* Build the dispatch table for the Ks */

t_stat hsc_build_dib ()
{
DEVICE *dptr;
HDIB *dibp;
t_stat r;
uint32 i, j;

for (i = 0; i < KG_MAX_QUEUE; i++) {                    /* clear lock queue */
    kg_lkq[i].q = 0;
    kg_lkq[i].itm = 0;
    }

for (j = 0; j < 16; j++)
    KSTS[j] = NULL;                                     /* set all slots empty */

for (i = 0; (dptr = sim_devices[i]) != NULL; i++) {     /* locate all HSC devices */
    if ((dptr->flags & DEV_HSC) == 0)                   /* only HSC devices */
        continue;
    if (dptr->flags & DEV_DIS)                          /* skip if disabled */
        continue;
    dibp = (HDIB *)dptr->ctxt;
    dibp->dptr = dptr;                                  /* setup back pointer */
    if (dibp->init == NULL)                             /* K.pio? */
        KSTS[0] = dibp;                                 /* must be in slot 0 */
    else if (dibp->sts == K_CI) {                       /* K.ci? */
        if (CPUT (CPUT_HSC60|CPUT_HSC90))               /* HSC60 or HSC90? */
            dibp->sts = K_CI2_MICRO;                    /* change type to K.ci2 */
        KSTS[1] = dibp;                                 /* must be in slot 1 */
        }
    else if (dibp->sts == K_CI2_MICRO) {                /* K.ci2? */
        if (CPUT (CPUT_HSC40|CPUT_HSC70))               /* HSC40 or HSC70? */
            dibp->sts = K_CI;                           /* change type to K.ci */
        KSTS[1] = dibp;                                 /* must be in slot 1 */
        }
    else {
        for (j = 2; j < 16; j++) {                      /* find a free slot */
            if (KSTS[j] == NULL) {
                KSTS[j] = dibp;
                break;
                }
            }
        }
    }

return SCPE_OK;
}
