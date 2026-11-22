/* hsc_io.c: HSC I/O simulator

   Copyright (c) 2017, Matt Burke
   This module incorporates code from SimH, Copyright (c) 1993-2012, Robert M Supnik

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
   THE AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
   IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
   CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   Except as contained in this notice, the name(s) of the author(s) shall not be
   used in advertising or otherwise to promote the sale, use or other dealings
   in this Software without prior written authorization from the author(s).
*/

#include "pdp11_defs.h"
#include "hsc_kg.h"

/* A160b: THE K.CI's OWN LEVEL-7 LINE (see hsc_kg.h for the define).
   A160 originally rang the port's doorbell as int_req[7] |= INT_PIR7 -
   bit 0 of level 7 - which is the CPU core's PIR7 SOFTWARE interrupt
   line: put_PIRQ() (pdp11_cpu.c:3309, invoked on every PIRQ register
   write AND on every interrupt entry/return context swap) does
   CLR_INT(PIR7) whenever the PIRQ register does not request level 7,
   silently WIPING our pending request.  Gen 58 proved it end to end:
   the FW serviced 3776 clock (level 6) takes plus console BR4s, our
   bells rang 69 times at ipl 0/2/6 - all deliverable priorities - and
   our bit was taken ZERO times.  The K.ci is a DEVICE on the Control
   Bus, not a software interrupt: it now has its own request line at
   level 7 bit 12 (untouched by the PIR machinery and every simh
   device), added below to THIS file's int_internal[7] mask (hsc70
   links this copy of calc_ints/get_vector, not PDP11/pdp11_io.c) so
   it is deliverable at any priority <= 6; its vector 134 is
   registered there (hsc_kh.c kh_init).  get_vector auto-clears the
   bit on take, so the FW's dispatch clears the line exactly like
   real hardware. */

extern uint16 *M;
extern int32 int_req[IPL_HLVL];
extern int32 trap_req, ipl;
extern int32 EADR;

int32 calc_ints (int32 nipl, int32 trq);

extern t_stat cpu_build_dib (void);
extern t_stat hsc_build_dib (void);
extern t_stat pio_build_dib (void);

/* I/O data structures */

t_stat (*iodispR[IOPAGESIZE >> 1])(int32 *dat, int32 ad, int32 md);
t_stat (*iodispW[IOPAGESIZE >> 1])(int32 dat, int32 ad, int32 md);
DIB *iodibp[IOPAGESIZE >> 1];

int32 int_vec[IPL_HLVL][32];                            /* int req to vector */
int32 (*int_ack[IPL_HLVL][32])(void);                   /* int ack routines */

static const int32 pirq_bit[7] = {
    INT_V_PIR1, INT_V_PIR2, INT_V_PIR3, INT_V_PIR4,
    INT_V_PIR5, INT_V_PIR6, INT_V_PIR7
    };

static const int32 int_internal[IPL_HLVL] = {
    0,             INT_INTERNAL1, INT_INTERNAL2, INT_INTERNAL3,
    INT_INTERNAL4 | INT_CB4,                        /* A452: THE CB QUARTET JOINS THE
                                                       SEARCHED SET (gen-379).  The 386
                                                       film's RING receipt: kg_send met a
                                                       parked waiter (A451: pre-head=1 on
                                                       the server's completion queue
                                                       053744) and entered the CB-mask
                                                       path (SET_INT(CB4-7) per the
                                                       waiter's mask, kg_send's 580-block,
                                                       verbatim from the era) - and the
                                                       line was NEVER taken: this custom
                                                       get_vector searches only
                                                       int_req & int_internal[], and the
                                                       stock masks (INT_INTERNAL4..7 =
                                                       PIRn/CLK only - pdp11_defs.h) never
                                                       included INT_CB4-7.  EVERY CB RING
                                                       IN THE MACHINE'S HISTORY WAS RAISED
                                                       INTO AN UNSEARCHED LINE (the era's
                                                       mask = the same gap, verbatim at
                                                       eb6b4c6e hsc_io.c:55 - never-built,
                                                       not a regression).  THE LAW: TM
                                                       Table 7-22 - PORT-initiated CB
                                                       interrupt cycles DELIVER (the
                                                       K.pli rang CB pri-7 unprompted,
                                                       Table 7-5); the vectors VEC_CB4-7
                                                       = 0120/0124/0130/0134 are
                                                       registered in build_dib_tab - and
                                                       0134 is the one the FW's KINIT
                                                       armed (the banked "vec=134 = 1"
                                                       take, the 364 film's canary).  The
                                                       A160b KCI line got its mask seat;
                                                       the quartet now gets its four. */
    INT_INTERNAL5 | INT_CB5,
    INT_INTERNAL6 | INT_CB6,
    INT_INTERNAL7 | INT_KCI | INT_CB7                /* A160b: + the K.ci device line */
    };

/* I/O page lookup and linkage routines

   Inputs:
        *data   =       pointer to data to read, if READ
        data    =       data to store, if WRITE or WRITEB
        pa      =       address
        access  =       READ, WRITE, or WRITEB
   Outputs:
        status  =       SCPE_OK or SCPE_NXM
*/

t_stat iopageR (int32 *data, uint32 pa, int32 access)
{
int32 idx;
t_stat stat;

idx = (pa & IOPAGEMASK) >> 1;
if (iodispR[idx]) {
    stat = iodispR[idx] (data, pa, access);
    if (stat != SCPE_OK)
        EADR = pa;
    trap_req = calc_ints (ipl, trap_req);
    return stat;
    }
EADR = pa;
return SCPE_NXM;
}

t_stat iopageW (int32 data, uint32 pa, int32 access)
{
int32 idx;
t_stat stat;

idx = (pa & IOPAGEMASK) >> 1;
if (iodispW[idx]) {
    stat = iodispW[idx] (data, pa, access);
    if (stat != SCPE_OK)
        EADR = pa;
    trap_req = calc_ints (ipl, trap_req);
    return stat;
    }
EADR = pa;
return SCPE_NXM;
}

/* Calculate interrupt outstanding */

int32 calc_ints (int32 nipl, int32 trq)
{
int32 i, t;
t_bool all_int = (UNIBUS || (nipl < IPL_HMIN));
extern int32 PCSR;                                      /* A243: the PIO's control/status
                                                           (hsc70_pio.c) - the FW's interrupt
                                                           gate lives here */
extern int32 hsc_preinit;                               /* A384: the phase flag (hsc70_pio.c) - 1 until
                                                           the A415 enable */
#define PCSR_CIE 0000002                                /* A243: control mem interrupt enable
                                                           (hsc70_defs.h's value, mirrored to
                                                           avoid the header drag) */

/* A500 (gen-452 OBSERVER): THE KCI TRANSITION WITNESS - the S36 door
   kit's second half.  The audit's verdict: the port's CB interrupt cycle
   (INT_KCI, vec 0o134 per the A160b plant) is THE DOOR our own A433
   comment parked "post-enable the port stays silent until a real door
   exists".  This witness films every SET/CLR transition of the RAW line
   (print-only, zero behavior - sampled here because calc_ints runs on
   every interrupt evaluation) so the reader answers: does the line ever
   move post-enable, and does anything FW-side follow?  The boot-era
   loader bells guarantee traffic (the self-proving class). */
{
static int32 a500_prev = 0, a500_n = 0;
int32 a500_cur = int_req[7] & INT_KCI;
if (a500_cur != a500_prev) {
    a500_prev = a500_cur;
    fprintf (sim_log, "A500: KCI %s (n=%d)\n", a500_cur ? "SET" : "CLR", ++a500_n);
    }
}

for (i = IPL_HLVL - 1; i > nipl; i--) {
    t = all_int? int_req[i]: (int_req[i] & int_internal[i]);
    /* THE ENABLE GATE (gen-362r): the K.ci's attention is the K.ci's VOICE -
       before the enable (the A415 boundary) the port has no voice; the
       completions of the pre-enable eras latch and wait, and the FW's poll
       loops see the queues anyway.  SCOPE (the canary law): INT_KCI = the
       port's bell ONLY; the CB family (the FW's own PIOCSR bells, vec
       134/130/124/120) = untouched. */
    if ((t & INT_KCI) && hsc_preinit)
        t &= ~INT_KCI;                                  /* no K.ci yet - the enable gate */
    if (t)
        return (trq | TRAP_INT);
    }
return (trq & ~TRAP_INT);
}

/* Find vector for highest priority interrupt */

int32 get_vector (int32 nipl)
{
int32 i, j, t, vec;
t_bool all_int = (UNIBUS || (nipl < IPL_HMIN));
extern DEVICE kh_dev;                                   /* A256: the kh's device for the trace */
extern int32 PCSR;
extern int32 hsc_preinit;                               /* A384: the phase flag (hsc70_pio.c) - the
                                                           gen-362r enable gate */
#define PCSR_CIE 0000002                                /* A243/A256: control mem interrupt enable */

for (i = IPL_HLVL - 1; i > nipl; i--) {                 /* loop thru lvls */
    t = all_int? int_req[i]: (int_req[i] & int_internal[i]);
    for (j = 0; t && (j < 32); j++) {                   /* srch level */
        if ((t >> j) & 1) {                           /* irq found? */
            if ((i == 7) && (j == INT_V_KCI) && hsc_preinit)
                continue;                               /* no K.ci yet - the enable gate */
            int_req[i] = int_req[i] & ~(1u << j);       /* clr irq */
#ifdef HSC                                              /* A208b (v2, the LIVE copy -
                                                           the hsc70 links THIS
                                                           get_vector, not
                                                           PDP11/pdp11_io.c): trace
                                                           every take of the K.ci
                                                           bell (level 7 bit 0 =
                                                           INT_PIR7, vector 134 per
                                                           A160) and every take at
                                                           all, so gen 57 shows
                                                           whether the FW's J-11
                                                           EVER services anything.
                                                           A208b v3: routed through
                                                           sim_debug on kh_dev (bit
                                                           DBG_TRC = KG_DBG_TRC =
                                                           0x1000, hsc_kg.h) so the
                                                           trace lands in the
                                                           console DEBUG LOG
                                                           (ReproKH_NN.txt), NOT the
                                                           raw console - Dana's
                                                           tmux stays clean and
                                                           the trace is greppable. */
#include "hsc_kg.h"
extern DEVICE kh_dev;
#define DBG_CWIN_TRC KG_DBG_TRC
#endif
            if (int_ack[i][j])
                vec = int_ack[i][j]();
            else vec = int_vec[i][j];
            /* A208b v4 (gen-379): the print now shows the DELIVERED
               vector (post-ack) - the v2/v3 print read int_vec BEFORE
               the ack override and filmed 3408 phantom "vec 0" takes
               in the 386 run while the dispatches landed fine right
               after them (the A208d receipts); the instrument bug,
               owned and fixed. */
#ifdef HSC
            if ((i == 7) && (j == INT_V_KCI))
                sim_debug (DBG_CWIN_TRC, &kh_dev,
                    "A208b: BR7 take -> vec %o at ipl %d\n",
                    vec, nipl);
            else
                sim_debug (DBG_CWIN_TRC, &kh_dev,
                    "A208b: take lvl %d bit %d -> vec %o at ipl %d\n",
                    i, j, vec, nipl);
#endif
            return vec;                                 /* return vector */
            }                                           /* end if t */
        }                                               /* end for j */
    }                                                   /* end for i */
return 0;
}

/* Functions required by pdp11_cpumod.c */

t_stat ubm_rd (int32 *data, int32 addr, int32 access)
{
return SCPE_OK;
}

t_stat ubm_wr (int32 data, int32 addr, int32 access)
{
return SCPE_OK;
}

/* Build tables from device list */

t_stat build_dib_tab (void)
{
int32 i;
DEVICE *dptr;
DIB *dibp;
t_stat r;

init_ubus_tab ();                                       /* init Unibus tables */
for (i = 0; i < 7; i++)                                 /* seed PIRQ intr */
    int_vec[i + 1][pirq_bit[i]] = VEC_PIRQ;
int_vec[IPL_CB7][INT_V_CB7] = VEC_CB7;
int_vec[IPL_CB6][INT_V_CB6] = VEC_CB6;
int_vec[IPL_CB5][INT_V_CB5] = VEC_CB5;
int_vec[IPL_CB4][INT_V_CB4] = VEC_CB4;
if ((r = cpu_build_dib ()))                             /* build CPU entries */
    return r;
if ((r = hsc_build_dib ()))                             /* build HSC entries */
    return r;
if ((r = pio_build_dib ()))                             /* build PIO entries */
    return r;
for (i = 0; (dptr = sim_devices[i]) != NULL; i++) {     /* loop thru dev */
    dibp = (DIB *) dptr->ctxt;                          /* get DIB */
    if (dibp && !(dptr->flags & DEV_DIS)) {             /* defined, enabled? */
        if ((r = build_ubus_tab (dptr, dibp)))          /* add to Unibus tab */
            return r;
        }                                               /* end if enabled */
    }                                                   /* end for */
return SCPE_OK;
}
