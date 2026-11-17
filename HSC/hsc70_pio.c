/* hsc70_pio.c: HSC70 P.ioj simulation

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
#include "hsc_hsc70_bin.h"
#include "hsc_kg.h"

/* A182 RETIRED (the A254 sweep): the WADR7 0165000 request-bell latch
   once lived here (the FW's "posted AND slept" heuristic that armed
   the A237 one-per-wait bell gate).  The A254 bell follows the
   response queue state (the RSPQ cells at CM 015000/015004, raised
   in hsc_kh.c kh_process_queue, dropped by the A160c KSTR service
   below) - the 165xxx window write is just a window write again.
   Full history: the ledger (session 19 cont33 + close). */

/* switch/display register */

#define SDR_LMP0        0000001                         /* lamp 0 */
#define SDR_LMP1        0000002                         /* lamp 0 */
#define SDR_LMP2        0000004                         /* lamp 0 */
#define SDR_LMP3        0000010                         /* lamp 0 */
#define SDR_LMP4        0000020                         /* lamp 0 */
#define SDR_INHP        0000040                         /* inhibit parity traps */
#define SDR_NXM         0000100                         /* force NXM on control/data memory access */
#define SDR_DIA         0000200                         /* diagnostics passed/failed LED */
#define SDR_SW0         0000400                         /* switch 0 */
#define SDR_SW1         0001000                         /* switch 1 */
#define SDR_SW2         0002000                         /* online switch */
#define SDR_SW3         0004000                         /* fault switch */

#define UNIT_V_INIT     (UNIT_V_UF)                     /* media init (hold fault switch) */
#define UNIT_V_ONL      (UNIT_V_UF + 1)                 /* online */
#define UNIT_INIT       (1u << UNIT_V_INIT)
#define UNIT_ONL        (1u << UNIT_V_ONL)

/* floppy control/status register */

#define FLCSR_PE        0100000                         /* parity err */
#define FLCSR_NXM       0040000                         /* non-existant mem err */
#define FLCSR_IE        0020000                         /* interrupt enable */
#define FLCSR_DIS       0010000                         /* disable request */
#define FLCSR_PT        0004000                         /* parity test */
#define FLCSR_BSY       0002000                         /* busy LED */
#define FLCSR_ME        0001000                         /* motor enable */
#define FLCSR_V_SEL     8                               /* drive select */
#define FLCSR_SEL       0000400
#define FLCSR_CS        0000377                         /* command/status */
#define FLCSR_RW        0037400
#define FLSTS_NRDY      0000200                         /* not ready */
#define FLSTS_RNF       0000020                         /* seek error (type I) / rec not found (II/III) */
#define FLSTS_TRK0      0000004                         /* track 0 */
#define FLSTS_BSY       0000001                         /* busy */

/* floppy memory address register 0 */

#define FLMA0_V_A0      8                               /* mem addr 0-7 */
#define FLMA0_M_A0      0377
#define FLMA0_A0        (FLMA0_M_A0 << FLMA0_V_A0)
#define FLMA0_CT        0000377                         /* current track */
#define FLMA0_RW        0177400

/* floppy memory address register 1 */

#define FLMA1_V_A8      8                               /* mem addr 8-15 */
#define FLMA1_M_A8      0377
#define FLMA1_A8        (FLMA1_M_A8 << FLMA1_V_A8)
#define FLMA1_DS        0000377                         /* desired sector */

/* floppy memory address register 2 */

#define FLMA2_GRN       0100000                         /* green LED */
#define FLMA2_DMA       0040000                         /* DMA test */
#define FLMA2_V_A16     8                               /* mem addr 16-21 */
#define FLMA2_M_A16     077
#define FLMA2_A16       (FLMA2_M_A16 << FLMA2_V_A16)
#define FLMA2_DT        0000377                         /* desired track */

#define TRK             u3
#define CMD             u4
#define DIR             u5

#define FL_WAIT         50

#define FL_NUMTR        80                              /* tracks/disk */
#define FL_NUMSC        15                              /* sectors/track */
#define FL_NUMHD        2                               /* heads */
#define FL_NUMBY        512                             /* bytes/sector */
#define FL_SIZE         (FL_NUMTR * FL_NUMHD * FL_NUMSC * FL_NUMBY) /* bytes/disk */
#define GET_DA(t,h,s)   ((t * FL_NUMHD + h) * FL_NUMSC + (s - 1))

int32 SDR = 0;                                          /* switch/display register */
int32 PCSR = 0;                                         /* Pio control/status */
extern int32 calc_ints (int32 ni, int32 trq);           /* A233: the PS write's trap recalc
                                                           (hsc_io.c's - the live copy) */
int32 WADR[128][8];                                     /* window address registers */
int32 WINDR = 0;                                        /* window index register */
int32 KINI = 0;                                         /* K init register */
int32 hsc_tas_pa = -1;                                  /* A345: the armed TAS cell (PM pa,
                                                           -1 = none) - the staged service's
                                                           atomic answer; see the PIOCSR note */
int32 hsc_kbell_cnt = 0;                                /* A369: the run-completion countdown
                                                           (armed at the A343 ack; fires the
                                                           KSTR mirror + the KCI bell in the
                                                           CPU fetch path - see pdp11_cpu.c) */
int32 hsc_tas_cnt = 0;                                  /* A345: instruction-fetch countdown
                                                           to the transform - the satellite's
                                                           DMA latency inside the FW's
                                                           two-read demand window */
HDIB *KSTS[16];                                         /* A401b: THE SELECT-FIELD WIDTH.
                                                           KINI<3:0> = the module SELECT -
                                                           FOUR bits, slots 0-15.  Dana's
                                                           nodisk chaos boot (no kg/ks)
                                                           walked KINI = 0o30431-0o30433,
                                                           i.e. SELECT 11: the KSTR read's
                                                           KSTS[KINI & 017] fetched
                                                           KSTS[11] = past the old [10]
                                                           array into .bss garbage, and
                                                           the guarded-if saw a wild non-
                                                           NULL "dibp" -> deref at +0o70
                                                           -> the SIGSEGV at DBG 22.86M
                                                           (gdb: movzwl 0x68(%rcx) with
                                                           rcx = 0x1d0000311b, the low 16
                                                           bits = the KINI value family).
                                                           The chassis polls all 16 select
                                                           codes; empty slots stay NULL =
                                                           absent, the honest answer */
int8 kstr_ack[16];                                      /* A343: per-slot run-ack reads
                                                           remaining - the K-chip presents
                                                           KSTR=013 for the first poll(s)
                                                           after the slot's K_RUN; see the
                                                           A343 note at the KSTR read */
int32 hsc_preinit = 1;                                  /* A384: THE PHASE FLAG - 1 while the
                                                           port is in its pre-init states
                                                           (the ARCH manual's Uninitialized/
                                                           Disabled: microcode loading, no
                                                           command processing, structures not
                                                           referenced), cleared at the enable
                                                           boundary (the A361 KSEL-token
                                                           consume = the post-enable ceremony;
                                                           see the A384 heart in hsc_kh.c). */
int32 hsc_ki_answer = 1;                                 /* A380/A404 (gen-346): THE LOOPBACK
                                                           ANSWER - the port's KSTR word
                                                           for the HOST-INIT ceremony.
                                                           The gen-316 grammar: KSTR bit 6
                                                           (0100) = the not-done flag, the
                                                           low 6 bits = the status code;
                                                           0111 = "011 | running" (the A376
                                                           marker, honest), 1 = COMPLETED
                                                           (popcount 1 = odd, parity-safe;
                                                           bit 6 clear; code 1 - the FW's
                                                           own CMPB #1 canon).
                                                           A404 (Dana's call, gen-346): the
                                                           0111-first "dance" was gen-317's
                                                           see-if-it-will-boot experiment -
                                                           answer not-running, flip at the
                                                           SECOND ceremony KSEL.  Gen-345's
                                                           film measured its cost: the FW's
                                                           retry dwell lasted 11M counts
                                                           (ksel #1 at 14.669M, ksel #2 at
                                                           25.5395M) - the whole middle boot
                                                           frozen (zero allocs AND frees
                                                           15M-25.9M, the Q0 completion
                                                           processor parked, the 27-loop
                                                           then starving on the fragment
                                                           pool).  Real HW loops the packet
                                                           in microseconds; the port needs
                                                           no retry window.  Answer 1 FROM
                                                           BOOT: the first ceremony KSEL
                                                           reads COMPLETED, the FW takes the
                                                           CLC path first time (the A379
                                                           path, already film-proven when
                                                           ksel #2 flipped), and the task
                                                           era starts ~11M counts sooner.
                                                           The dance counter (hsc_lbksel)
                                                           stays as observability; its flip
                                                           to 1 is now idempotent. */
int32 fl_csr = 0;
int32 fl_madr0 = 0;
int32 fl_madr1 = 0;
int32 fl_madr2 = 0;
int32 fl_int_pending = 0;                                /* A399 (gen-341): the chip's INTRQ line - LATCHED (held level) */
int32 fl_last_ctype = 0;                                 /* A399: the last command's WD type (bits 7-6: 0=I,1=II,2=III,3=IV) */

extern DIB dli_dib;
extern DEVICE dli_dev;
extern int32 CADR, CDATA, CCYCLE;
extern int32 EADR, DADR;
extern int32 autcon_enb;
extern int16 inst_pc;

t_stat pio_rd (int32 *data, int32 pa, int32 access);
t_stat pio_wr (int32 data, int32 pa, int32 access);
t_stat pio_set_init (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat pio_show_init (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat pio_set_onl (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat pio_show_onl (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat pio_reset (DEVICE *dptr);
t_stat cwin_rd (int32 *data, int32 va, int32 access);
t_stat cwin_wr (int32 data, int32 va, int32 access);
t_stat rom_rd (int32 *data, int32 pa, int32 access);
t_stat rom_boot (int32 unitno, DEVICE *dptr);
t_stat fl_rd (int32 *data, int32 pa, int32 access);
t_stat fl_wr (int32 data, int32 pa, int32 access);
int32 fl_int_ack (void);                                /* A399 (gen-341) */
t_stat fl_svc (UNIT *uptr);
t_stat fl_reset (DEVICE *dptr);
t_stat fl_boot (int32 unitno, DEVICE *dptr);
void fl_setint ();

extern int32 PReadB (int32 pa);
extern int32 ReadB (int32 va);
extern void PWriteB (int32 data, int32 addr);
extern void WriteB (int32 data, int32 addr);

/* Fixed I/O address table entries */

DIB cwin_dib = { IOBA_CWIN, IOLN_CWIN, &cwin_rd, &cwin_wr, 0 };

/* debugging bitmaps */

#define DBG_REG         0x0001                          /* display register read/writes */
#define DBG_CWIN        0x0002                          /* A208a: window-translation trace -
                                                           every cwin access with its VA, the
                                                           WADR-resolved real CM byte address,
                                                           and the value; plus WADR/WINDR/KINI/
                                                           KSTR/CSR writes so the firmware's
                                                           port handshake (CB builds, EMT-60
                                                           doorbells, K-chip select polls) can
                                                           be reconstructed from one boot log.
                                                           Volume note: this is the firehose
                                                           that turns the 16-bit VA log into
                                                           the real control-memory map. */

DEBTAB pio_debug[] = {
    { "REG",  DBG_REG,   "register access" },
    { "CMWIN", DBG_CWIN, "window translation + WADR/doorbell trace" },
    { "IOPG",  DBG_IOPG, "A342: I/O-page ref trace (A330) - forensic; off by default" },
    { "MEMTRC", DBG_MEMTRC, "A342: PM/DM/CM traffic traces - forensic; off by default" },
    { "CCHTRC", DBG_CCHTRC, "A342: cache-era cameras - forensic; off by default" },
    { "TRC",  KG_DBG_TRC, "A305: C-side queue ops + the A249d/A253 gates (hsc_kg.c)" },
    { 0 }
};

HDIB pio_dib = {
    { IOBA_PIO, IOLN_PIO, &pio_rd, &pio_wr,
      0, 0, 0, { NULL } },
    NULL, K_PIO, 0, NULL, NULL
    };

UNIT pio_unit = { UDATA (NULL, UNIT_ONL, 0) };

REG pio_reg[] = {
    { ORDATA (SDR, SDR, 16) },
    { ORDATA (KINI, KINI, 16) },
    { NULL }
    };

MTAB pio_mod[] = {
    { MTAB_XTD|MTAB_VDV, 0, "SLOT", "SLOT",
      NULL, &kg_show_req, NULL, "Backplane slot number" },
    { MTAB_XTD|MTAB_VDV, 0, "ADDRESS", "ADDRESS",
      &set_addr, &show_addr, NULL, "Bus address" },
    { UNIT_ONL, 0, NULL, "OFFLINE",
      &pio_set_onl, NULL, NULL, "Set HSC state to offline" },
    { UNIT_ONL, UNIT_ONL, NULL, "ONLINE",
      &pio_set_onl, NULL, NULL, "Set HSC state to online" },
    { MTAB_XTD|MTAB_VDV, 0, "STATUS", NULL,
      NULL, &pio_show_onl, NULL, "Display HSC online status" },
    { UNIT_INIT, 0, NULL, "NOINIT",
      &pio_set_init, NULL, NULL, "Don't reset media to factory defaults" },
    { UNIT_INIT, UNIT_INIT, NULL, "INIT",
      &pio_set_init, NULL, NULL, "Reset media to factory defaults (hold fault switch)" },
    { MTAB_XTD|MTAB_VDV, 0, "INIT", NULL,
      NULL, &pio_show_init, NULL, "Display media reset status" },
    { 0 }
    };

DEVICE pio_dev = {
    "PIO", &pio_unit, pio_reg, pio_mod,
    1, DEV_RDX, 16, 1, DEV_RDX, 16,
    NULL, NULL, &pio_reset,
    NULL, NULL, NULL,
    &pio_dib, DEV_DEBUG | DEV_UBUS | DEV_HSC,
    0, pio_debug
    };

/* ROM device */

DIB rom_dib = {
    IOBA_ROM, IOLN_ROM, &rom_rd, NULL,
    0, 0, 0, { NULL }
    };

UNIT rom_unit = { UDATA (NULL, 0, 0) };

REG rom_reg[] = {
    { NULL }
    };

MTAB rom_mod[] = {
    { 0 }
    };

DEVICE rom_dev = {
    "ROM", &rom_unit, rom_reg, rom_mod,
    1, DEV_RDX, 12, 1, DEV_RDX, 16,
    NULL, NULL, NULL,
    &rom_boot, NULL, NULL,
    &rom_dib, DEV_UBUS | DEV_QBUS
    };

/* Floppy disk device */

DEBTAB fl_debug[] = {
    { "REG",  DBG_REG,   "register access" },
    { 0 }
};

DIB fl_dib = {
    IOBA_FL, IOLN_FL, &fl_rd, &fl_wr,
    1, IVCL (FL), VEC_FL, { &fl_int_ack }
    };

UNIT fl_unit[] = {
    { UDATA (&fl_svc,
             UNIT_FIX+UNIT_ATTABLE+UNIT_BUFABLE+UNIT_MUSTBUF, FL_SIZE) },
    { UDATA (&fl_svc,
             UNIT_FIX+UNIT_ATTABLE+UNIT_BUFABLE+UNIT_MUSTBUF, FL_SIZE) }
    };

REG fl_reg[] = {
    { NULL }
    };

MTAB fl_mod[] = {
    { UNIT_WLK, 0, "write enabled", "WRITEENABLED", NULL },
    { UNIT_WLK, UNIT_WLK, "write locked", "LOCKED", NULL },
    { MTAB_XTD|MTAB_VDV, 0, "ADDRESS", "ADDRESS",
      &set_addr, &show_addr, NULL },
    { MTAB_XTD|MTAB_VDV, 0, "VECTOR", "VECTOR",
      &set_vec, &show_vec, NULL },
    { MTAB_XTD|MTAB_VDV, 0, "VECTOR", "VECTOR",
      &set_vec, &show_vec, NULL },
    { 0 }
    };

DEVICE fl_dev = {
    "RX", fl_unit, fl_reg, fl_mod,
    2, DEV_RDX, 20, 1, DEV_RDX, 8,
    NULL, NULL, &fl_reset,
    &fl_boot, NULL, NULL,
    &fl_dib, DEV_DEBUG,
    0, fl_debug
    };

int32 parity (int32 val, int32 odd)
{
for ( ; val != 0; val = val >> 1) {
    if (val & 1)
        odd = odd ^ 1;
    }
return odd;
}

t_stat pio_rd (int32 *data, int32 pa, int32 access)
{
int32 rg = (pa >> 1) & 037;
HDIB *dibp;

switch (rg) {                                           /* decode pa<2:1> */

    case 000:                                           /* WADR0 */
    case 001:                                           /* WADR1 */
    case 002:                                           /* WADR2 */
    case 003:                                           /* WADR3 */
    case 004:                                           /* WADR4 */
    case 005:                                           /* WADR5 */
    case 006:                                           /* WADR6 */
    case 007:                                           /* WADR7 */
        *data = WADR[WINDR][rg];                        /* A207 (reverted): the echo experiment
                                                           stopped the firmware from booting -
                                                           the encoding IS real-hardware behavior
                                                           (Dana: this hsc70 emulates the real
                                                           HSC70; dec_ppd was the fake).  The
                                                           correct consequence is the other
                                                           branch: the port must service the
                                                           window region - the real K.ci's DMA
                                                           engine delivers completions THROUGH
                                                           the WADR-mapped windows, which our
                                                           port side has never done.  Keep the
                                                           original encoding until the port-side
                                                           window service exists. */
        *data = (*data & 0177) << 2;
        *data = *data | (rg << 9) | (016 << 12);
        sim_debug (DBG_REG, &pio_dev, "WADR%d rd %o\n", rg, *data);
        return SCPE_OK;

    case 010:                                           /* WINDR */
        *data = WINDR;
        sim_debug (DBG_REG, &pio_dev, "WINDR rd: %o\n", *data);
        return SCPE_OK;

    case 011:                                           /* WBUSR */
        *data = (CADR >> 1);
        sim_debug (DBG_REG, &pio_dev, "WBUSR rd: %o\n", *data);
        return SCPE_OK;

    case 012:                                           /* low error */
        *data = EADR & 0177777;
        /* A454 REVERTED (gen-382, the 389 film's verdict - the
           half-register off-by-one, Dana's "fidelity or an off-by-one"
           steer called it before the film did).  THE REGISTER'S
           CONTRACT, SEALED BY THE 388 FILM'S OWN PROBE: the FW reads
           the HALVES SEPARATELY (low @DBG 2563983 = 177774, then high
           @2563989 = 77 - the NXM's full 22-bit pa 0o17777774) and
           RE-READS BOTH 4213 COUNTS LATER GETTING THE SAME VALUES
           (2568190/91) - EADR IS STICKY ACROSS READS, NOT
           READ-TO-CLEAR.  The gen-381 clear-on-low wiped the high half
           before its read: the 389 probe's high verify read 0 where
           the FW required 0o77 -> the boot test failed -> the
           cache-failure blink (SDR 2010 = code 8) at DBG 2576536, 17
           counts later.  THE GHOST-EADR QUESTION RETURNS TO THE DECODE
           LANE: the stale 0o4000000 latch (the mirror test's edge
           probe) = REAL register behavior - its real-world cure is NOT
           a read (the KINIT select-clear class and the
           diagnostic-NXM-non-latching hypothesis = the candidates,
           the TM's KINIT section = the next citation hunt). */
        sim_debug (DBG_REG, &pio_dev, "low error rd: %o\n", *data);
        return SCPE_OK;

    case 013:                                           /* high error */
        *data = (EADR >> 16) & 077;
        sim_debug (DBG_REG, &pio_dev, "high error rd: %o\n", *data);
        return SCPE_OK;
    case 020:                                           /* Pio CSR */
        *data = PCSR | PCSR_ENA;
        if (CPUT (CPUT_HSC40))                          /* set HSC type bits */
            *data = *data | PCSR_HSC40;
        if (CPUT (CPUT_HSC60))
            *data = *data | PCSR_HSC60;
        if (CPUT (CPUT_HSC90))
            *data = *data | PCSR_HSC90;
        /* A287 v2 (Dana's "are we playing with the lock before we're
           up?"): PIOCSR<0> = LCK ENA = an ENABLE, per iopage.md ("Control-
           Bus lock cycle / atomic TAS") and svc.txt: the FW sets it to
           request that the NEXT Control-Bus cycle be a lock cycle, and
           it is HARDWARE that performs the atomic TAS on the window
           access.  The enable bit belongs to the FW - it clears it
           itself (BIC #1,@#170040).  v1 cleared it on the CSR READ-back,
           so the FW's poll saw the bit self-clear and could read that as
           a lock failure; interfering with a register the FW owns is the
           same class of bug as the old WADR echo.  DO NOT auto-clear on
           CSR read: echo the bit as the FW set it.  The lock/grant
           behavior lives ONLY on the window access (cwin_rd), where the
           FW actually performs the TAS. */
        sim_debug (DBG_REG, &pio_dev, "Pio CSR rd: %o\n", *data);
        return SCPE_OK;

    case 021:                                           /* switch/display reg */
        *data = SDR & 07777;
        if (pio_unit.flags & UNIT_INIT)
            *data = *data | SDR_SW3;                    /* fault switch pressed */
        if (pio_unit.flags & UNIT_ONL)                  /* HSC online? */
            *data = *data | SDR_SW2;                    /* online switch pressed */
        sim_debug (DBG_REG, &pio_dev, "SDR rd: %o\n", *data);
        {                                               /* A289: THE PARK-PC WITNESS.
                                                           The OCP fault blink loop polls SDR
                                                           with no trap/memory activity, so
                                                           neither the dispatch trace nor the
                                                           memory-write log names its PC.  When
                                                           the same SDR value is read back N
                                                           times in a row (a spin, not a poll
                                                           of a changing register), print the
                                                           CPU PC ONCE - that is the blink-loop
                                                           location, which tells us whether we
                                                           are in the ROM ERRDISP (0174xxx) or
                                                           somewhere else. */
            extern int16 inst_pc;
            static int32 a289_last = -1, a289_count = 0, a289_done = 0;
            if ((int32) *data == a289_last && !a289_done) {
                if (++a289_count == 2000) {
                    sim_debug (DBG_REG, &pio_dev,
                        "A289: SDR spin at pc=%o val=%o (blink-loop witness)\n",
                        (unsigned) inst_pc, *data);
                    a289_done = 1;
                    }
                }
            else if ((int32) *data != a289_last)
                a289_count = 0;
            a289_last = *data;
            }
        return SCPE_OK;

    case 022:                                           /* K init reg - NI */
        *data = KINI;
        sim_debug (DBG_REG, &pio_dev, "K init rd\n", *data);
        return SCPE_OK;

    case 023:                                           /* K status reg - NI */
        /* A226: THE KSTR = THE SLOT'S ATTENTION STATUS, NOT ITS TYPE.
           The manual (iopage.md 33): "K status of selected slot (#177 =
           slot absent)" - the KSTR read = the SELECTED SLOT's attention
           word: quiet (K_NONE = 0377) unless that module has a pending
           event.  Our old read returned dibp->sts VERBATIM - and the
           kh's sts = K_CI (0o001) PERMANENTLY (the module TYPE, a
           kg.c slot-management field, not an attention!) - so EVERY
           poll of our slot read "K.ci requests service!" and the FW's
           K-int handler served us inline: the gen-88 trail caught it -
           vec=134 from pc 24670, then an EMT at pc 36224 AT IPL 7 (the
           driver code called from the level-7 handler!), the exec's
           EMT dispatcher bugchecking 40 on the fork-discipline
           violation.  The attention = the INT_KCI bell itself: the
           line pending = we have an event (the A179/A182/A208-era
           rings); the A160c drop clears both together.  Quiet walks
           (the FW's routine slot polls) now find 0377 = absent - the
           handler walks, finds nothing, RTIs, and the driver stays at
           task level where its EMTs are legal. */
        /* A227: REVERT TO THE ALWAYS-PRESENT KSTR.  A226's experiments
           (v1-v3) disproved themselves: (1) the gen-90 stall - the
           attention-only KSTR made slot 0 (THE K.pio ITSELF, the FW's
           own module) read absent, the FW's walk stopped after one
           read, and INIPIO rebooted; (2) the gen-91 trail - the vec-134
           handler reached the driver at IPL 7 IDENTICALLY with the
           attention bit present.  The KSTR = the module's STATUS = its
           type, ALWAYS present for an occupied slot (the FW's OCP dump
           shows the idle requestors as 0377 = the ABSENT code, the
           occupied ones = their types).  The gen-88 EMT-at-IPL-7 was
           never the KSTR's crime: our EVENT CONTENT (the completion
           served inline) drove the driver down an EMT-taking path -
           the real port's completions never do.  The fix lives in the
           completion semantics (A219-A223), not the attention plumbing.
           The SNR fix (v4's case 027, the serials) STANDS - that was
           the genuine gen-90 discovery fix. */
        *data = K_NONE;                                 /* assume no requestor */
        dibp = KSTS[(KINI & 017)];
        if (dibp) {
            /* A343: THE RUN-ACK PRESENTATION (the K-walk's missing answer).
               Grounding = INIKLD.INI disassembled at its runtime base 040000
               (floppy, 2560B) + the gen-264b/265 films.  The FW's K-walk
               driver (040366-040604): BIC idle / CLR @#044052 / BIS run /
               JSR PC,@#043606, retries 0124 (5 for slot 1), TST @#044052
               BGT - the counter the WAITER bumps when it observes the ack.
               The waiter (043606-043656): R0<-@#043660 timeout, R1<-&#170046,
               then THE 0o043622 instruction - CMP #013,(R1) - executed
               1,510,880 times in the 264b film (every slot timed out,
               ~168k polls each; zero INC @#044052 = zero acks ever seen =
               the 0o26 file-load-failed verdict).  Phase two ends the
               handshake when KSTR leaves 013.  So the satellite's answer
               to its K_RUN is: present KSTR=013 (the running/ack state)
               for a poll, then return to the type.  013 = 0b1011:
               popcount 3 = odd, so the odd-parity bit self-clears - the
               raw word IS the bus value.  This is the K-chip's
               PRESENTATION layer only (the selected slot's status bus);
               the module's own guarded init (kh_init's A250/A295 course)
               still runs untouched behind it.  The second half of the
               handshake - the satellite writing the done-value R5 back
               into the window-mapped command word (VA 020060, PM 0444xx
               on film; the CMP R5,(R4) check at 040430) - is the NEXT
               case: the port-side window service (A207's note). */
            if (kstr_ack[KINI & 017] > 0) {
                kstr_ack[KINI & 017]--;
                /* A459 (gen-400, the identification dig's verdict,
                   /tmp/dig-dit/report2.md): THE ARMED READ IS
                   MODULE-FAITHFUL.  V6.5's DIT walk samples the module
                   TYPE on exactly this read (INIPIO PM 0o34534
                   'MOV @#170046,R1' -> BIC #177400 -> the classifier's
                   CMPB #2 at 0o32334 = THE DISK MATCH; the map: 1=K.ci,
                   2=K.sdi, 3=K.sti, 4=K.si-no-microcode, 377=absent),
                   and the 399 film caught this arm serving EVERY slot
                   the K.ci loopback canon (hsc_ki_answer = 1 - the
                   A380 dance, slot-blind): slot 2's sample read 1 ->
                   the panel '2/A Enabled K.ci MC-40 S-2 Pila-0
                   K.pli-0' -> 'Disk server not loaded' (Dana's era
                   note: V6.5 loads no disk server with no valid disk
                   adapter).  The ks DIB's type was ALWAYS right
                   (hsc_ks.c:580 sts = K_SDI = 0o002 - and the
                   hsc_kg.h constants ARE the parity-correct bus
                   canon, Burke's lineage encoding the manual's display
                   codes) - the one-read fuse ate it.  THE FIX: the
                   K.ci keeps its canon (the CMPB #1 ceremony binds the
                   K.ci's own reads; V8.3's waiter exits on ANY value
                   != 013, film-verified on the green 399v83 control);
                   every other module serves its OWN type.  Dana's
                   framing: proper-operation machinery, not V6.5
                   compat.  FALSIFIABLE (forward): the armed read = 2
                   (the value in the A343 print below), the
                   classifier's disk match without the 37664/37617
                   mismatch counters, the panel 'K.sdi' + 'Disk server
                   loaded', the FIRST V6.5 SUBLBI slot-2 posting +
                   'K.sdi startup: KH =' + the disk grammar alive
                   (V6.5's ask opcodes RECORDED, not assumed); (reverse,
                   the 399v83 re-run): the rungs unmoved - A455=4,
                   asks=3, parks=2, KH=155040, with 2 now served where
                   1 was (if any V8.3 site compared slot-2's armed
                   read against 1, the control catches it -
                   pre-declared). */
                *data = (dibp->sts == K_CI) ? hsc_ki_answer : dibp->sts;
                                                        /* A380 (gen-317): THE DANCE - the
                                                           presentation follows the loopback
                                                           answer variable (0111 until the
                                                           ceremony's second KSEL, then 1;
                                                           see hsc_ki_answer's note).  The
                                                           A369 fire mirrors THIS value.
                                                           A376 (gen-312): THE MARKER.
                                                           The gen-311 film: the healthy
                                                           continuation entered (the
                                                           gate stamp worked!) and the
                                                           CMP #111 at 036444 failed on
                                                           R0 = our ack 013 vs the
                                                           demanded 0111 (the state
                                                           marker's own grammar - the
                                                           036742 handler stores 0111,
                                                           the 037016 site compares it).
                                                           The old 013 = the fallback-era
                                                           value.  Parity-safe (three
                                                           set bits either way - the
                                                           KSEL rotate ritual passes
                                                           both).  Falsifiable: the
                                                           caller's BEQ at 036450 TAKEN
                                                           -> 036620 ON FILM (the payoff
                                                           land, never entered). */
                sim_debug (DBG_REG, &pio_dev,
                    "A343: run-ack KSTR<-%o slot %o (A376; value per A459)\n",
                    *data, KINI & 017);
                /* A369 (gen-301): ARM THE RUN COMPLETION.  The gen-300
                   film named the doorbell: the EMT-74's positive form =
                   POST-AND-WAIT for the K-module's run completion, and
                   the wait (a pure NOP/SOB loop at 14674-14676, ~280
                   iterations) can ONLY be woken by an interrupt - the
                   K.ci's completion bell (the A160b line: level 7,
                   INT_KCI bit 12, vector 134).  Our sim acked the run
                   (this presentation) but never COMPLETED it: no bell,
                   no structure update - the FW timed out, CLR'd KINI
                   (14700 = the cancellation!), read the fault code from
                   the K-structure's cell at CM 0142004 (= 030, "no
                   working K.ci"), and blinked.  THE FIX: on the ack,
                   arm a delayed completion (the A345 countdown idiom,
                   ~300 fetches = safely INSIDE the wait loop, past the
                   ack-to-wait distance): at zero, the KSTR mirror
                   lands in the structure (CM 0142004 <- 013, the A238
                   law extended: [0142000]=KINI mirror, [0142004]=KSTR
                   mirror) and the bell rings (int_req[7] |= INT_KCI).
                   Falsifiable: the A208b "BR7 take" line DURING the
                   wait, the vec-134 dispatch, the wake, [0142004] =
                   013 at the FW's read, NEW LAND past the EMT-74 (or
                   the FW's vec-134 handler names its own next demand).
                   The bell fired at the ACK itself would be consumed
                   before the wait - the delay is the design, not a
                   hack. */
                { extern int32 hsc_kbell_cnt;
                  hsc_kbell_cnt = 300; }
                }
            else {
                *data = dibp->sts;
                *data = *data | (parity (*data, 1) << 7);   /* odd parity bit */
                }
            }
#ifdef HSC
/* A160c RETIRED (the jettison lesson, gen-362f): the service-breath drop
   murdered every bell raised in the dialog era - the gen-362b/d films:
   vec-134 taken ONCE (the boot era) while the bells rang through the
   whole dialog, and a 25k-tick service breath between any raise and any
   delivery window = the murder.  The gen-60/62-era crime it guarded
   against (the stale-bell re-dispatch inside the L7 handler's EMT 66 ->
   the 25734 power-fail) belonged to the pre-A233 PS-tracking era; the
   CIE history settles the rest - 134,000+ CSR reads in the gen-362e
   film and the FW NEVER sets PCSR_CIE (the KMTIE interrupt-enable):
   the KCI interrupt is not the dialog's wake path by the FW's own
   design.  The wake = the FW's own fork/queue machinery (the dig-6
   choreography: the fork processor, the lane publications, the consumer
   at pcs 14512-14600 - all filmed working).  The A254 raise-gate (the
   bell arms only while a real entry sits on the response queue) remains
   the bell's honesty: it follows the RSPQ state, never leads it (CI
   Port Architecture 8.2.2, PSR <0> RQA).  Census class: the
   presentation layer preempting the hardware. */
#endif
        sim_debug (DBG_REG, &pio_dev, "K status rd\n", *data);
        return SCPE_OK;

    case 024:                                           /* data mem low addr */
        *data = DADR & 0177777;
        sim_debug (DBG_REG, &pio_dev, "data mem low rd: %o\n", *data);
        return SCPE_OK;

    case 025:                                           /* data mem high addr */
        *data = (DADR >> 16) & 07;
        sim_debug (DBG_REG, &pio_dev, "data mem high rd: %o\n", *data);
        return SCPE_OK;

    case 026:                                           /* ctrl mem low addr */
        *data = (CCYCLE << 1) | (CADR & 1);
        sim_debug (DBG_REG, &pio_dev, "ctrl mem low rd: %o\n", *data);
        return SCPE_OK;

    case 027:                                           /* serial number reg - NI */
        /* A226 v4: THE SNR = THE PRESENCE PROBE.  Gen 90's stall: the
           FW's boot discovery reads the SELECTED SLOT's serial number
           (iopage.md 36: "SNR = module serial number") - 0 = no module
           - and our SNR returned 0 for EVERY slot, so the FW never
           discovered the K.ci and waited forever.  The KSTR's two hats
           separate cleanly: the SNR = presence (a real serial per
           occupied slot), the KSTR = the attention dispatch (the
           dump's requestors 3-9 = 000377 = the FW's absent code).
           Serials = per-slot distinct nonzero values for occupied
           slots (the real modules carry unique serials; any plausible
           nonzero satisfies the discovery). */
        sim_debug (DBG_REG, &pio_dev, "serial num rd\n");
        dibp = KSTS[(KINI & 017)];
        if (dibp)
            *data = 0125252 - (KINI & 017);             /* occupied: a distinct nonzero serial */
        else
            *data = 0;                                  /* empty slot */
        return SCPE_OK;
        }

*data = 0;
return SCPE_NXM;
}

t_stat pio_wr (int32 data, int32 pa, int32 access)
{
int32 rg = (pa >> 1) & 037;
HDIB *dibp = NULL;
uint32 slot = 0;
uint16 action, mask;

switch (rg) {                                           /* decode pa<2:1> */

    case 000:                                           /* WADR0 */
    case 001:                                           /* WADR1 */
    case 002:                                           /* WADR2 */
    case 003:                                           /* WADR3 */
    case 004:                                           /* WADR4 */
    case 005:                                           /* WADR5 */
    case 006:                                           /* WADR6 */
    case 007:                                           /* WADR7 */
        sim_debug (DBG_REG, &pio_dev, "WADR%d wr: %o (pa=%o pc=%o)\n", rg, data, pa, (uint16) inst_pc);
        if (WADR[WINDR][rg] != data)                    /* A208a: log remappings only -
                                                           the FW re-arms the same window
                                                           value ~500k times per boot; the
                                                           CHANGES are the real handshake */
            sim_debug (DBG_CWIN, &pio_dev,
                "WADR%d wr (set %o): %o\n", rg, WINDR, data);
        WADR[WINDR][rg] = data;
        /* A182 RETIRED (the A254 sweep): the 0165000 WADR7 request-bell
           latch (the wait flag + the instant kh wake) stood here - the
           EMT-40/EMT-14 "posted AND slept" heuristic that armed the
           A237 one-per-wait bell gate.  The A254 bell follows the
           RSPQ state instead (raised in hsc_kh.c kh_process_queue,
           dropped by the A160c KSTR service); the 165xxx write is
           just a window write.  History: the ledger (session 19
           cont33 + close). */
        return SCPE_OK;

    case 010:                                           /* WINDR */
        sim_debug (DBG_REG, &pio_dev, "WINDR wr: %o\n", data);
        if (WINDR != (data & 0177))
            sim_debug (DBG_CWIN, &pio_dev, "WINDR wr: %o\n", data & 0177);
        WINDR = data & 0177;
        return SCPE_OK;

    case 020:                                           /* Pio CSR */
        sim_debug (DBG_REG, &pio_dev, "Pio CSR wr: %o\n", data);
        sim_debug (DBG_CWIN, &pio_dev, "PIOCSR wr: %o\n", data);
        /* A345 (gen-270 cut; VERDICT: never fired - the KG already owned
           this law).  The gen-269 film + INIPIO static (the final copy, VA
           030744-031046) pinned the FW's TAS demand: write 125252 to the
           cell (R3 = [420]+10), set PIOCSR|=1 (LCK - filmed "Pio CSR wr:
           100211" x2), read#1 must still see 125252, read#2 must see
           0100000, stable, then the FW's CLR must read 0 twice.  The gen-
           270 film: ALL PASSED with this hook unarmed - the sim's OWN KG
           answered (Q_LOCKED(q) = GETW(q)==0100000, hsc_kg.h; kg_poll on
           the window write - the A208i "TAS-locked window writes" note).
           The real cell = a QUEUE HEAD in CM behind the KPAR2-mapped
           window (VA 040010), which is why this hook's PM guard read 0
           ("A345: LCK set but pa=40010 holds 0" - the stale-array side of
           the FW's cached write).  KEPT as the documented fallback: it
           implements the same 100000-on-lock law for any future LCK post
           whose R3 cell is a plain PM 125252 cell; the guard makes it a
           no-op otherwise (evidence: gen-270's full payoff land, pcs
           031000-031156, linear, each fetched once). */
        if (((PCSR & PCSR_LCK) == 0) && (data & PCSR_LCK)) {
            extern int32 R[8];                          /* pdp11_cpu.c's live registers */
            int32 cell = R[3] & 0177777;
            int32 cur = hsc_RdMemW (cell);
            if (cur == 0125252) {
                hsc_tas_pa = cell;
                hsc_tas_cnt = 4;                        /* I4's fetch: between the reads */
                sim_debug (DBG_REG, &pio_dev,
                    "A345: TAS armed pa=%o (cell=125252, fire in 4 fetches)\n", cell);
                }
            else
                sim_debug (DBG_REG, &pio_dev,
                    "A345: LCK set but pa=%o holds %o - not the TAS, no arm\n",
                    cell, cur);
            }
        PCSR = data;
        return SCPE_OK;

    case 021:                                           /* switch/display reg */
        sim_debug (DBG_REG, &pio_dev, "SDR wr: %o\n", data);
        pio_unit.flags &= ~UNIT_INIT;                   /* clear init flag */
        SDR = (SDR & ~0377) | (data & 0377);
        return SCPE_OK;

    case 022:                                           /* K init reg - NI */
        sim_debug (DBG_REG, &pio_dev, "K init wr: %o\n", data);
        sim_debug (DBG_CWIN, &pio_dev, "KINI wr: %o (was %o)\n", data, KINI);
        for (int i = 6; i < 16; i++) {                  /* loop over K init bits */
            if (i < 8)                                  /* bits 6..7 = slots 8..9 */
                slot = i + 2;
            else if (i > 8)                             /* bits 9..16 = slots 1..7 */
                slot = i - 8;
            else                                        /* bit 8 = slot 0 */
                continue;                               /* no init for K.pio */
            mask = (1u << i);                           /* create a mask for this bit */
            action = K_NOACTION;                        /* assume no action */
            if (~KINI & data & mask)                    /* bit being set */
                action = K_RUN;                         /* action is run */
            else if (~data & KINI & mask)               /* bit being cleared */
                action = K_HALT;                        /* action is halt */
            /* A208e: THE ROUTINE SELECT-WALK CLEAR.  The real FW's KINI
               grammar (gen 55/63): bits <15:6> = per-slot module
               ENABLES, bits <3:0> = SELECT.  The FW's poll walks set
               enable bits once at boot (0 -> 1011), then at RUNTIME
               they routinely clear ALL bits (1011 -> 0 = "select
               none", the end of a module-poll walk - gen 63's
               t=15155670 KINI wr: 0 was exactly this) and re-set them
               on the next poll.  Decoding every clear as K_HALT killed
               our own port mid-handshake: the kh_init halt branch
               tore down rx AND zeroed kh_dib.cma (so every later
               kh+offset deref hit address 0) AND cancelled the
               heartbeat - the FW's report then read a dead port,
               stamped 13400, EMT 66'd, and crash-chained to the 25734
               dump.  Only pass the halt to the DIB when the K.ci's
               OWN enable bit (the slot's) is cleared AND some other
               enable remains or the clear is not the all-zero select-
               none form; the all-zero write = select-none, a no-op
               for the module dispatch. */
            if ((action == K_HALT) && (data == 0))
                action = K_NOACTION;                    /* select-none: not a halt */
            if (action) {                               /* action required? */
                dibp = KSTS[slot];                      /* get DIB for this slot */
                /* A343: arm/clear the run-ack presentation with the
                   dispatch - K_RUN answers the FW's waiter (see the A343
                   note at the KSTR read; the INIKLD driver BISes the run
                   bit then immediately JSRs the 043606 waiter), K_HALT is
                   the driver's idle BIC - drop any unobserved ack so a
                   stale one can never leak into the next walk pass.  An
                   empty slot never acks: no module, no presentation. */
                if (dibp) {                             /* any requestor present? */
                    if (action == K_RUN) {
                        kstr_ack[slot] = 1;
                        sim_debug (DBG_REG, &pio_dev,
                            "A343: run-ack armed slot %o\n", slot);
                        /* A344: THE SATELLITE'S PROOF-OF-LIFE DMA (the
                           handshake's second half).  Live-examined on the
                           parked gen-266 sim (Dana's tmux 40:1.0): R4 =
                           020004 (the seed cell), R5 = 177776 (-R3) -
                           the CMP R5,(R4) at 040430 passes only when the
                           satellite echoes the seed back NEGATED.  THE
                           FILM FACT (264b census): the fills (40266/
                           40272) and the CMP reads (40430/40456) are
                           CMEM cycles - the walk's "buffer" is WINDOW 0
                           into control memory, NOT program memory (124
                           CMEM-STD reads vs 9 PM-MIR at the CMPs).  The
                           geometry closes it completely: fills put
                           125252/052525 at window words 0-1, the seed at
                           word 2 = THE KI STRUCTURE'S KIA CELL (Burke's
                           2023 k_init_common scanned this same structure
                           and negated word 2 as the "consume" - an
                           independent derivation from the FAILSAFE boot;
                           his era's sim never passed INICAC, so his
                           notes are hints, while OUR real-boot film is
                           the authority - Dana's strata caution).  The
                           v1 relocW translation was WRONG (VA 0o20004
                           maps the IO window, not mem).  v2: perform the
                           consume through the FW's OWN path - cwin_rd/
                           cwin_wr with va 0o20004 (rg 0, word 2) - the
                           same window, the same live WADR set the FW's
                           own next CMP read uses, so coherency is by
                           construction.  Expected shape (falsifiable,
                           gen-267): the 040430 CMP takes the BEQ 04464
                           fast path on the first try - the gen-266 retry
                           storms (the 0o702 loop, 10.75M polls) VANISH.
                           The follow-on: the version/revision cells the
                           FW reads back after the consume - Burke's
                           failsafe-era candidates (KH+044 = version >=
                           2.44/3.00, KH+0164, KH+074) and his CI-port
                           read-back shape (vax780_ci.c MDATR synthesized
                           revisions) are the hints; the real boot's film
                           rules the values. */
                        {
                        /* A415 (gen-360): THE WALK-ENTRY LIVENESS GATE - the
                           A344 stands down at SUBLBI's rituals.  The gen-359
                           film sealed the cause: the KI registry hosts TWO
                           overlapping entries - the walk's (ki=0: C1/C2 at
                           bytes 0/2, KIA/CHK at 4/6) and the ritual's (ki=4:
                           C1/C2 at bytes 4/6, KIA/CHK at 8/10, planted by
                           INIPIO at 13.59M).  BYTE 4 IS BOTH the walk entry's
                           KIA cell AND the ritual entry's C1 - the unguarded
                           A344 ate INIPIO's C1 (125252 -> 052526) at every
                           ritual since gen-267, and the scan then read a
                           broken pattern ("no KG" - the fault-02 wall).  The
                           walk refills ITS C1/C2 at bytes 0/2 every pass;
                           the ritual era's bytes 0/2 = the pool anchor
                           (162000/002000-class, post-13.53M).  Gate on the
                           walk's own fresh fills: consume ONLY while bytes
                           0/2 read 125252/052525. */
                        int32 seed, aw0, aw1;
                        if ((cwin_rd (&aw0, 0020000, 0) == SCPE_OK) &&
                            (cwin_rd (&aw1, 0020002, 0) == SCPE_OK) &&
                            (aw0 == 0125252) && (aw1 == 0052525)) {
                            if (cwin_rd (&seed, 0020004, 0) == SCPE_OK) {
                                int32 neg = ((~seed) + 1) & 0177777;
                                cwin_wr (neg, 0020004, 0);
                                sim_debug (DBG_REG, &pio_dev,
                                    "A344: KIA consume (negate) slot %o seed=%o -> %o\n",
                                    slot, seed, neg);
                                }
                            else
                                sim_debug (DBG_REG, &pio_dev,
                                    "A344: seed read failed - no consume\n");
                            }
                        else
                            sim_debug (DBG_REG, &pio_dev,
                                "A344: stands down (walk entry not live: %o/%o)\n",
                                aw0, aw1);
                        }
                        /* A361 (gen-291): THE KSEL TOKEN CONSUME.  The
                           gen-290 film + SUBLBI's K-module select
                           (sublbi 0147000-0147150, raw bytes verified
                           against the floppy image): the FW posts a
                           token into the comm block's word 8 (window va
                           020010 = pa 16000010, the 2WK-shaped cell),
                           K_RUNs the module (BIS R1,@#170044, R1=01000 =
                           slot 1), then polls CMP R0,177776(R2) until
                           the cell STOPS equaling the token (0147010-20,
                           011735 inner x R4 outer = the film's four
                           139016-poll tours, DBG 14.69M-16.25M).  The
                           demand is machine-exact at 0147050-54: NEG R0 /
                           CMP R0,-(R2) / BNE - the cell must hold
                           NEG(token) (031100 -> 146700): the same Burke
                           consume grammar as A344's seed, one layer up.
                           The film's instruction-by-instruction match
                           (KINI 1000 / the tours / BIC #17 no-op / BIS R3
                           -> 1001 / K status rd / the final cell read =
                           031100 / BIC R1 -> 1) pins the site.  The
                           second KINI sets no new enable bit, so the
                           ~KINI&data arming guard already blocks a re-
                           fire; ksel_lastneg additionally refuses to
                           flip an answer we wrote (a halt/re-run must
                           not negate our own answer back).  Fires only
                           on a fresh nonzero token: word 8 holds 0 the
                           whole boot until the KSEL post (gen-290: one
                           CWIN wr = 031100 at DBG 14688865, one clear
                           earlier).  Falsifiable (gen-291): the consume
                           print, the tour collapse (the first poll's
                           BNE exit), NEW LAND past KSEL's EMT-52 return. */
                        {
                        static int32 ksel_lastneg = -1;
                        int32 tok;
                        /* A415 (gen-360): THE ASSIGNMENT-VERIFIABILITY GATE
                           - the A361 stands down at REAL K-Init assignments.
                           Film (gen-359, 14.703M + 19.827M): SUBLBI posts the
                           module's real assignment through window 0 (byte 8
                           <- KIA, byte 10 <- CHK=KIA-1: the K.ci
                           031100/031077, the K.sdi 033210/033207) - and the
                           unguarded A361 negated the KIA BEFORE the module's
                           own scan read it (146700/144570), so the scan's
                           "consumed" gate skipped the fresh entry ("no KG" -
                           the fault-02 wall), while SUBLBI's poll read our
                           negate and BELIEVED the module ran - the Disk
                           Server then read a never-delivered version cell ->
                           fault 02.  A REAL assignment is verifiable (KIA
                           names a KG base: >= 020000 words = 0100000 bytes;
                           CHK guards the pair); on one, the module's own
                           scan (kg_init, called next as dibp->init) performs
                           the HONEST consume (PUTW -kia - the identical
                           value SUBLBI polls for) and homes.  The bare-token
                           fallback (unverified CHK) keeps the old negate -
                           the walk's proof-of-life token KIA=2.  The A384
                           enable clear moved WITH the consume: kg_init's
                           run-slot success (hsc_kg.c) is the honest boundary
                           now - this stand-down path never clears it. */
                        int32 gtok, gchk;
                        if ((cwin_rd (&gtok, 0020010, 0) == SCPE_OK) &&
                            (cwin_rd (&gchk, 0020012, 0) == SCPE_OK) &&
                            (gtok >= 020000) &&
                            (gchk == ((gtok - 1) & 0177777))) {
                            sim_debug (DBG_REG, &pio_dev,
                                "A361: stands down (real K-Init assignment tok=%o chk=%o - the scan consumes)\n",
                                gtok, gchk);
                            }
                        else if ((cwin_rd (&tok, 0020010, 0) == SCPE_OK) &&
                            (tok != 0) && (((uint32) tok) != ((uint32) ksel_lastneg))) {
                            int32 neg = ((~tok) + 1) & 0177777;
                            cwin_wr (neg, 0020010, 0);
                            ksel_lastneg = neg;
                            /* (A384 RETIRED from here, gen-360: the enable
                               boundary moved to kg_init's honest run-slot
                               consume - see the A415 gate note above.  The
                               fallback's bare-token negate never cleared
                               pre-init legitimately: the walk's token era
                               IS pre-init.) */
                            sim_debug (DBG_REG, &pio_dev,
                                "A361: KSEL token consume slot %o tok=%o -> %o\n",
                                slot, tok, neg);
                            /* A380 (gen-317): THE LOOPBACK DANCE.  The
                               031100 token = the HOST-INIT ceremony's
                               KSEL signature (gen-316: exactly two
                               consumes per boot, both ceremony; the
                               K-walk acks never carry it - the era key
                               is the port's own observable, no FW-side
                               peeking).  The dance: the FIRST ceremony
                               KSEL answers 0111 ("loopback running" -
                               the FW then sends the retry command,
                               plants flag 036460<-111, per gen-315's
                               filmed round), every KSEL after = 1 =
                               COMPLETED (the loopback's execution
                               window = the retry dwell, the real K.ci's
                               timeslice).  Falsifiable (gen-317): the
                               pane prints NOT-completed x1 then
                               "Power Hub Loopback COMPLETED" - the
                               first COMPLETED ever - the A379 handler
                               camera takes the CLC path (pc 147110,
                               KSTR=1, return C=0 R0=1), the A378
                               camera films 037016's gate PASSING and
                               037056's byte<-1, and the phase enters
                               the 037104+ land. */
                            if (tok == 031100) {
                                static int32 hsc_lbksel = 0;
                                hsc_lbksel++;
                                if (hsc_lbksel >= 2)
                                    hsc_ki_answer = 1;
                                sim_debug (DBG_REG, &pio_dev,
                                    "A380: loopback dance ksel #%d -> answer %o\n",
                                    hsc_lbksel, hsc_ki_answer);
                                }
                            }
                        }
                    }
                    else if (action == K_HALT)
                        kstr_ack[slot] = 0;
                    dibp->init (slot, action);          /* send action */
                    }
                }
            }
        KINI = data;                                    /* update KINI register */
        /* A238: MIRROR THE KINI INTO ITS DM CELL.  The FW's K-chip
           diagnostics (gen 99: the crash at MOV @#142000,@#... with ALL
           EIGHT windows walking the single cell 003201 = the window
           loopback test) read the K.ini register through the WINDOW
           (the DM-mapped mirror at CM 142000) and compare against the
           PIO's register - the real K-chip mirrors the KINI into its
           control-memory image.  Our DM cell at 142000 held whatever
           the init pattern left: the diagnostic read a mismatch ->
           bugcheck 010337 (the OCP displaying the faulting
           instruction).  The mirror = bidirectional: this write
           updates the DM cell; the window writes landing at CM 142000
           (the A238 cwin_wr hook) update the register. */
        PUTW (0142000, KINI);
        return SCPE_OK;

    case 023:                                           /* K status reg - NI */
        sim_debug (DBG_REG, &pio_dev, "K status wr: %o\n", data);
        dibp = KSTS[0];
        if (dibp == NULL) {                             /* A401: THE NODISK GUARD.
                                                           Dana's chaos boot (kh dis +
                                                           ks disable, the min_nodisk
                                                           era) segfaulted HERE at DBG
                                                           22.9M: the FW's no-module
                                                           walk writes K status after
                                                           its last KINI poll and
                                                           KSTS[0] = NULL when no
                                                           requestor ever registered -
                                                           the film's final line
                                                           truncated mid-KGWW-print
                                                           (the stdio buffer lost at
                                                           the crash).  On the real
                                                           K-bus the write addresses
                                                           slot 0 with no module in
                                                           it: nobody answers, the
                                                           write lands nowhere.  Drop
                                                           it, say so */
            sim_debug (DBG_REG, &pio_dev,
                "A401: K status wr with no requestor in slot 0 - dropped\n");
            return SCPE_OK;
            }
        dibp->sts = data;                               /* can only write to req 0 */
        return SCPE_OK;
        }

return SCPE_NXM;
}

t_stat cwin_rd (int32 *data, int32 va, int32 access)
{
int32 pa;
int32 rg;

/* A233: THE PS READ SIDE.  The FW reads its own PS (the log: "CMEM
   rd: 0177776 = 146314 at 34264" - it was reading CM garbage as its
   priority!).  Return the honest shape: the priority bits <7:5> from
   the ipl global; the condition codes are not tracked here. */
if ((va & 0177777) == 0177776) {
    extern int32 ipl;
    *data = (ipl << 5) & 0340;
    sim_debug (DBG_CWIN, &pio_dev, "A233: PS rd: priority %d\n", ipl);
    return SCPE_OK;
    }
rg = (va >> 9) & 07;                                    /* get window reg for this addr */
pa = (WADR[WINDR][rg] & 0177600) << 2;
pa = pa | (va & 0777);
pa = pa + CMEMBASE;                                     /* add offset to control memory */
if (ADDR_IS_CMEM (pa))                                  /* memory address? */
    *data = hsc_RdMemW (pa);
else {
    sim_printf ("Error: %o is not mem addr\n", pa);
    return SCPE_NXM;
    }
/* A287 v2 (Dana's "are we playing with the lock before we're up?"):
   PIOCSR<0> (LCK ENA) asks hardware to make the next Control-Bus cycle
   a lock cycle.  On real hardware the atomic TAS happens INSIDE the
   window access; the enable bit is the FW's to set and clear (BIC #1).
   This box has a single Control-Bus requester (the one emulated port),
   so the window read always wins the lock immediately and returns the
   real cell - the SDILAMP "NEG; BVS" retry never fires, which is the
   real single-requester fast path.  CRITICAL: do NOT touch PCSR here or
   on the CSR read (v1 did, and clearing a FW-owned enable is the same
   class as the old WADR echo - interference).  If the lock enable is
   set we log it once for visibility but leave the register alone. */
if (PCSR & PCSR_LCK) {
    sim_debug (DBG_CWIN, &pio_dev,
        "A287v2: window rd pa=%o under LCK-ENA (passthrough, PCSR untouched)\n", pa);
    }
/* A291: THE WALKER TRACE.  The SDI task's structure walk lives in the
   0400-0416 loop (cont68/71: 0400 CMP -(R4),-(R4) ; 0410 CMP -(R4),-(R4) ;
   0412 MOV (R4)+,R1 ; 0414 BIT (R4)+,R3).  It reads CM through window 0
   and, at the crash, jumps from the window's HEAD (155000-155022, values
   100000/0) to the window's TAIL (155774/155776 = 031463 free-fill) and
   dies.  We need the register state (R4 = the walking pointer) and the
   cell value that drives the jump.  Log every window read made from the
   0400-0416 loop with inst_pc, R4, R1, R3 and the value: the transition
   from head to tail will show whether a link in a head cell pointed at
   155774 or R4 wrapped/decremented past the window base.  (inst_pc is
   int16 -> cast to uint16; pcs 0400-0416 are small so no overflow, but
   keep the idiom.) */
{
    extern int16 inst_pc;
    extern int32 R[];                                   /* R[4] = the walk pointer */
    uint16 pc16 = (uint16) inst_pc;
    if (pc16 >= 0400 && pc16 <= 0416) {
        sim_debug (DBG_CWIN, &pio_dev,
            "A291: walker pc=%o pa=%o val=%o R4=%o R1=%o R3=%o\n",
            (unsigned) pc16, pa, *data, (unsigned) R[4], (unsigned) R[1], (unsigned) R[3]);
        }
    }
{                                                       /* A160f: DROP THE BELL ON THE HANDLER'S
                                                           FIRST REACH INTO OUR CONTROL AREA.
                                                           Gen 64's A208d trace: our completion
                                                           bell (rung at t=15079740) stayed
                                                           PENDING through the FW's whole
                                                           port-event handler (running at
                                                           ipl 7, masked) and fired INTO the
                                                           handler's own EMT 66 (which lowers
                                                           priority to 6) - the re-entrant
                                                           crash chain to 25734.  Real K-chip
                                                           hardware: the Control-Bus attention
                                                           line is LEVEL-triggered and drops
                                                           when the host TAKES the event - the
                                                           handler's first action is reading
                                                           the port's queue/gate cells (our
                                                           control area, e.g. the gate read at
                                                           01444400), and by then the line is
                                                           already low.  Ours died at the take
                                                           (get_vector auto-clear) and got
                                                           RE-ARMED by our next service breath
                                                           mid-handler - the stale bell.  Drop
                                                           our line on any window READ into the
                                                           K.ci control area (the kh DIB's
                                                           0o2000-byte region): the handler's
                                                           own reach consumes the event.  The
                                                           A160c KSTR drop stays as the explicit
                                                           service handshake. */
    extern int32 int_req[];
    extern HDIB kh_dib;
    if ((pa >= CMEMBASE + kh_dib.cma) &&
        (pa < CMEMBASE + kh_dib.cma + 01777)) {
        /* A160f RETIRED (the interrupt-wedge fix, gen-362d).  The drop's
           premise ("the handler's first action is reading the port's
           queue/gate cells, and by then the line is already low") is
           wrong for the dialog era: the window reads are THE POLLER'S
           POLLS, not the handler's take - every poll murdered the
           pending INT_KCI before simh's vector machinery could deliver
           it.  The gen-362b receipt: vec-134 taken ONCE in the whole
           film (count 11419744, the boot era, ipl=0) and never again,
           while the bells rang through the whole dialog.  The real
           K-chip's attention line is LEVEL-TRIGGERED and held until the
           CPU's interrupt controller TAKES THE VECTOR - which is simh's
           native get_vector auto-clear.  The line now lives until the
           take, like the real chip's.  Dana's "interrupt wedging" call,
           vindicated: this wedge = why no disk completions either (the
           same drop class, the same murder). */
        }
    }
sim_debug (DBG_CWIN, &pio_dev, "CWIN rd va=%o pa=%o = %o (set=%o wadr=%o)\n",
    va, pa, *data, WINDR, WADR[WINDR][rg]);
return SCPE_OK;
}

/* A301 v2 (EXPERIMENT - THEORY VALIDATION, NOT THE FIX): gen 175's
   history ring + the FW crash dump proved the exec dispatcher resumes
   SRV$EVTGO by design at pc 0376 with R4 = the window-segment top,
   R3 = 043066, R1 = 160200 (a deliberately cooked frame from the VA
   142630 context restorer) - the backward walk is MEANT to descend the
   whole CM window page skipping zero/non-matching (name,mask) pairs
   down to the 7174 sentinel.  But CMSPLIT clears only its allocated
   block (~182 words of the 512-word page), leaving boot mem-test
   residue 031463 at the page tail (155774/155776): the walk reads it,
   its BIT vs R3 matches, the pass dispatches EMT 60 on a garbage name,
   and the window-interlock read protocol (BIS #1,@#170040 then
   MOV @R1,R5 at 11770) wraps.  If this theory is right, a tail that is
   zero on healthy hardware lets the boot sail past the vec-4.
   v1 lesson (gen 177): at CALL EXIT the window registers hold count
   garbage, so translating R3 there is useless - capture the page DURING
   the clear.  This tracker rides CMSPLIT's own CLR (R3)+ (pcs
   0144452/0144454) in cwin_wr: the zero-word write pa IS the true CM
   cell; on every write we remember (page base, next free offset), on a
   page CROSSING we zero the previous page's remainder, and at the call
   epilogue (a301_flush_clear_tail, called from pc 0144464 in
   pdp11_cpu.c) we flush the final page.  SCAFFOLDING ONLY - the real
   fix is block-size / KG-pool related; this experiment exists to close
   the causal chain, and ships off. */
static int32 a301_base = -1;                            /* tracked CM page base */
static int32 a301_nextw = 0;                            /* next free word offset */
static void a301_flush_page (int32 base, int32 nextw)
{
int32 w;
if (base < 0) return;
/* GEN178 lesson: NOT every CMSPLIT clear wants a full-page zero.  The
   very first call cleared a block at CM page 0, and the flush zeroed
   0144..01776 - right over the exec's low-CM KG/KSA builder table (and
   the boot fell into the OCP maintenance loop: KINI reset + SDR spin
   forever).  The window-walk wake segments live in the pool ARENA at
   CM >= 0100000 (the 155000 family) - flush only those pages. */
if (base < 0100000) {
    sim_debug (DBG_CWIN, &pio_dev,
        "A301: page %o below pool arena - tail left alone\n", base);
    return;
    }
/* WITNESS ONLY (gen 179 verdict): the blanket fill keeps stomping live
   structures the FW deliberately left in place (page 0 KG table in gen
   178 -> maintenance loop; page 100000 KSA neighbourhood in gen 179 ->
   maintenance loop again).  CMSPLIT's clear boundary IS deliberate:
   the FW clears exactly the block it owns and the residue beyond was
   never its business.  The wake-walk hitting residue is therefore NOT
   a missing-tail problem; the size/shape mismatch is upstream (what
   the walk expects of the segment vs what CMSPLIT was asked to build).
   Log what we WOULD zero, change nothing. */
sim_debug (DBG_CWIN, &pio_dev,
    "A301: (witness) would zero page %o CM %o..%o\n", base, nextw, base + 01776);
}
void a301_flush_clear_tail (void)
{
a301_flush_page (a301_base, a301_nextw);
a301_base = -1;
a301_nextw = 0;
}

t_stat cwin_wr (int32 data, int32 va, int32 access)
{
int32 pa;
int32 rg;

/* A233: THE PS REGISTER LIVES AT 177776 - NOT IN THE WINDOW REGION.
   The FW's priority control = MOVB #300,@#177776 (the J-11's PS
   register at the top of its I/O page): the byte 0o300 = the PS
   priority bits <7:5> = 110 = PRIORITY 6 - the exec's sanctioned
   lower-to-fork-priority before running task-level code (the scout's
   "scheduler entry only after MOVB #300").  The CWIN's DIB range
   (IOPAGEBASE..+07777) swallowed the address: the log shows the PS
   writes landing as CMEM cells ("CMEM wr: 0177776 = 031463 at 34270")
   - the priority write was LOST, the FW's code ran at IPL 7 forever,
   and the report's EMT 66 (the fork-discipline violation) bugchecked
   40.  Intercept the PS address BEFORE the window translation: the
   write sets the CPU's priority (the ipl global, pdp11_cpu.c); the
   flags are not tracked here (the FW's flag writes ride the same
   register but only the priority gates the fork discipline). */
if ((va & 0177777) == 0177776) {                        /* the PS register */
    extern int32 ipl;                                   /* pdp11_cpu.c's priority */
    int32 npri = (data >> 5) & 7;
    int32 trq = 0;                                      /* A233: local trap state - the priority
                                                           drop may unmask a pending request; the
                                                           return value is discarded (the CPU
                                                           recalcs its own traps on the next
                                                           instruction fetch anyway) */
    sim_debug (DBG_CWIN, &pio_dev, "A233: PS wr: %o -> priority %d\n", data, npri);
    ipl = npri;
    trq = calc_ints (ipl, trq);
    return SCPE_OK;
    }
rg = (va >> 9) & 07;                                    /* translate virtual address */
pa = (WADR[WINDR][rg] & 0177600) << 2;
pa = pa | (va & 0777);
pa = pa + CMEMBASE;                                     /* add offset to control memory */
if (ADDR_IS_CMEM (pa)) {                                /* memory address? */
    if (pa == (CMEMBASE + 0142000)) {                   /* A238: the KINI's DM mirror - the FW's
                                                           window writes to the K.ini cell update
                                                           the PIO's register (the real K-chip's
                                                           bidirectional mirror) */
        extern int32 KINI;
        KINI = data & 0177777;
        sim_debug (DBG_CWIN, &pio_dev, "A238: KINI mirror (window wr 142000 <- %o)\n", KINI);
        }
    /* A302: WHO GAVE THE SWEEP A CM WINDOW?  Hypothesis: the boot mem-
       test sweep (VA 034140-034276) destructively fills all it can map -
       on real hardware its scratch window NXMs (or maps nowhere useful),
       so CM pool pages stay power-on zero, which is WHY CMSPLIT can get
       away with clearing only its own block and nobody cares about the
       tail.  On our sim the sweep writes CM (the 'CMEM wr = 146314/
       031463 at 34270' stream) THROUGH a WADR binding - trace exactly
       which binding it uses, once per binding change, so we can compare
       against what the ROMs/INIPIO would have set. */
    if ((uint16) inst_pc >= 034140 && (uint16) inst_pc <= 034276) {
        static int32 a302_last = -1;
        int32 key = (WINDR << 20) | (rg << 17) | WADR[WINDR][rg];
        if (key != a302_last) {
            a302_last = key;
            sim_debug (DBG_CWIN, &pio_dev,
                "A302: sweep CM map: win=%o rg=%o WADR=%o -> pa=%o at pc=%o\n",
                WINDR, rg, WADR[WINDR][rg], pa, (unsigned)(uint16) inst_pc);
            }
        }
    if (access == WRITEB)
        hsc_WrMemB (pa, data);
    else
        hsc_WrMemW (pa, data);
    /* A445: THE WINDOW-WRITE ARM OF THE BUS-WATCHER LAW (gen-372, Dana's
       "maybe it's another caching thing?").  A441 (gen-366) taught the
       cache's own two unmerged-write doors to invalidate; THIS door was
       missed: the window writes go through the RAW accessors
       (hsc_WrMemW/B - no cache layer), so a windowed bus write to a
       cached cell leaves the line STALE.  On real hardware the cache
       watches the CONTROL BUS at word grain (the A322 law) - and a
       window write IS a control-bus write; the CM window is inside the
       cache estate (A323: the gen-236 specimen + TM 9.4.1.2's "six most
       recent CPU memory references", no PM qualifier).  THE FILMED CASE
       (gen-374, the post-victory world): the FW stages its drive record
       via WINDOWED writes (CWIN wr pa=16155100 = 31110, set=14, @17.278M
       - straight to the array, cache untouched), then its post-staging
       branch reads back through the CACHED CPU path - a silent HIT
       returns the pre-staging line, the FW concludes "not staged", and
       SKIPS THE QUEUE POST (the 013173 -> 37764 / 033240 -> 54760 pair
       the registering pass at pc 11352 demands - era cmemwr_eb6d.log
       4466928/4466931); with the pair absent, the pass legally no-ops
       and the machine honestly reports "No Disk units found".  The era
       control: eb6b4c6 PREDATES the CPU cache entirely - every read
       fresh, the post always ran, the four RA82s always known.  The
       A441 law now covers every write door: the cache's internal arms
       AND the window path. */
    hsc_cch_inval (pa);
    {                                                   /* A422: THE REGION-WRITE WAKE (the
                                                           kh's A208i analog, gen-362g): the
                                                           FW's window writes into the KH's
                                                           control region (the inbound queue's
                                                           posts!) wake the drain immediately -
                                                           the module's response latency =
                                                           hardware-class (the heartbeat's
                                                           700K-count drip = the gen-362e/f
                                                           timeout killer).  The ks_poll
                                                           pattern = hsc_ks.c:722. */
        extern void kh_region_wake (uint32 off);
        kh_region_wake (pa - CMEMBASE);
        }
    /* A301 v2: ride CMSPLIT's own CLR (R3)+ (pcs 0144452/0144454): the
       write's pa IS the true CM cell - no register guessing.  Track
       (page base, next free offset); page-crossing flushes the previous
       page's remainder; the call epilogue (a301_flush_clear_tail at pc
       0144464) flushes the final page.  See the A301 v2 block below. */
    if (data == 0 && (((uint16) inst_pc == 0144452) ||
                      ((uint16) inst_pc == 0144454))) {
        int32 off = pa - CMEMBASE;                      /* CM array offset (pa is global) */
        int32 base = off & ~01777;
        int32 nextw = (off - base) + ((access == WRITEB) ? 1 : 2);
        if (a301_base >= 0 && base != a301_base) {
            a301_flush_page (a301_base, a301_nextw);
            sim_debug (DBG_CWIN, &pio_dev,
                "A301: page cross %o -> %o\n", a301_base, base);
            }
        a301_base = base;
        a301_nextw = nextw;
        }
    }
else {
    sim_printf ("Error: %o is not mem addr\n", pa);
    return SCPE_NXM;
    }
/* A193b RESTORED (the H1 test): the idle-bugcheck (007005 = the
   report's EMT at ipl 7, the fork-discipline shape) followed the
   A193b retirement - the gen-59 arming race (the FW zeroes-and-reads
   the record within one dispatch, ~580 instructions ahead of our
   heartbeat) is the H1 suspect.  One-variable test: if the crash
   vanishes/lifetime returns, the race was the trigger. */
if ((pa == CMEMBASE + 036750) &&
    (hsc_RdMemW (pa) == 0)) {
    hsc_WrMemW (pa, 0100000);
    sim_debug (DBG_CWIN, &pio_dev,
        "A193b: report-cell idle restore (036750 <- 0100000)\n");
    }
sim_debug (DBG_CWIN, &pio_dev, "CWIN wr va=%o pa=%o = %o (set=%o wadr=%o)\n",
    va, pa, data, WINDR, WADR[WINDR][rg]);
return SCPE_OK;
}

int32 fl_dma_check (int32 ma, int32 ln);

void fl_write (UNIT *uptr, int32 blk, int32 sz, int32 ma, t_bool mapen)
{
int32 da = blk * 512;
int32 ln = sz * 512;
int32 i;
uint8 *fbuf = uptr->filebuf;

if ((uptr->flags & UNIT_ATT) == 0)                      /* no media connected */
    return;
if (fl_csr & FLCSR_DIS)                                 /* disable DMA request? */
    return;
if ((da < 0) || da >= FL_SIZE) {  /* no such sector (e.g. SREG=0 DMA test) */
    sim_debug (DBG_REG, &fl_dev, "fl: invalid write da %d\n", da);
    return;
    }
if (fl_dma_check (ma, ln))                              /* program-bus window? */
    return;
sim_debug (DBG_REG, &fl_dev, "Boot device write, %o -> %X, %d\n", ma, da, sz);
if (mapen) {                                            /* use reloc? */
    for (i = 0; i < ln; i++)
        fbuf[(da + i)] = ReadB ((ma + i));
    }
else {
	for (i = 0; i < ln; i++)
        fbuf[(da + i)] = PReadB ((ma + i));
    }
}


void fl_read (UNIT *uptr, int32 blk, int32 sz, int32 ma, t_bool mapen)
{
int32 da = blk * 512;
int32 ln = sz * 512;
int32 i;
uint8 *fbuf = uptr->filebuf;

if ((uptr->flags & UNIT_ATT) == 0)                      /* no media connected */
    return;
if (fl_csr & FLCSR_DIS)                                 /* disable DMA request? */
    return;
if ((da < 0) || da >= FL_SIZE) {  /* no such sector (e.g. SREG=0 DMA test) */
    sim_debug (DBG_REG, &fl_dev, "fl: invalid read da %d\n", da);
    return;
    }
sim_debug (DBG_REG, &fl_dev, "Boot device read, %X, %d -> %o\n", da, sz, ma);
if (fl_dma_check (ma, ln))                              /* program-bus window? */
    return;
if (mapen) {                                            /* use reloc? */
    for (i = 0; i < ln; i++)
        WriteB (fbuf[(da + i)], (ma + i));
    }
else {
    for (i = 0; i < ln; i++)
        PWriteB (fbuf[(da + i)], (ma + i));
    }
}

/* K.rx DMA runs on the program bus only (TM 11.7.3.8): an address with
   no memory attached gets no reply within 10us, and the controller
   latches NXM into the CSR (Table 11-3 bit 14).  Anything else on the
   HSC's other bus windows (DMEM/CMEM via NMA) is out of window for the
   K.rx.  Without this gate a wild MAR could otherwise reach data or
   control memory or trip a CPU NXM trap from inside the device service.
   Returns non-zero if NXM was latched (transfer stops at the window). */

int32 fl_dma_check (int32 ma, int32 ln)
{
if ((ma < 0) || ((ma + ln - 1) >= INIMEMSIZE)) {        /* program memory window? */
    fl_csr = fl_csr | FLCSR_NXM;                        /* set non-existent memory (TM Table 11-3) */
    sim_debug (DBG_REG, &fl_dev, "fl: DMA NXM at %o\n", ma);
    return 1;
    }
return 0;
}

t_stat fl_rd (int32 *data, int32 pa, int32 access)
{
int32 rg = (pa >> 1) & 03;
int32 unitno = (fl_csr >> FLCSR_V_SEL) & 1;             /* get drive select */

if ((fl_csr & FLCSR_ME) == 0) {                         /* motor not enabled? */
    *data = 0;                                          /* controller held in reset state */
    if (rg == 003) {                                    /* MADR2 */
        if (CPUT (CPUT_HSC60|CPUT_HSC90))               /* HSC60 or HSC90? */
            *data = 2;                                  /* M.std4 present */
        }
    sim_debug (DBG_REG, &fl_dev, "fl rd (reset): rg %o = %o\n", rg, *data);
    return SCPE_OK;
    }
switch (rg) {                                           /* decode pa<2:1> */

    case 000:                                           /* CSR */
        *data = fl_csr;
        if ((fl_last_ctype == 1) || (fl_last_ctype == 2))   /* A399 (gen-341): S2's class-context.  Table 11-8/
                                                           11-10: bit 2 = TRK0 after a type I command but LOST
                                                           DATA after types II/III.  Ours kept the type-I TRK0
                                                           (set by the boot's auto-restore, only ever cleared
                                                           by type I handlers) visible across type II/III
                                                           reads - and the EXEC's status mask (BIT
                                                           #140235,@#177400; the post-write check at 044274+)
                                                           includes bit 2, so the first honest write would
                                                           read as Lost Data.  After II/III the bit reads
                                                           clear (we never lose data - the atomic transfer). */
            *data = *data & ~FLSTS_TRK0;
        fl_int_pending = 0;                             /* A399: the status read releases the FDC's line (the
                                                           WD law, twin of the command load; the FW's own
                                                           protocol - TM 11.7.3.4 "The CSR must be examined").
                                                           The ROM loader's post-force-int status check lands
                                                           here: the A392 pulse's edge already delivered, the
                                                           read drops the line.  The LINE only - the DC003's
                                                           latched edge is unaffected (v2's lesson). */
        sim_debug (DBG_REG, &fl_dev, "fl_csr rd: %o at %o (line released)\n", *data, (uint16)inst_pc);
        return SCPE_OK;

    case 001:                                           /* MADR0 */
        *data = fl_madr0 | fl_unit[unitno].TRK;
        sim_debug (DBG_REG, &fl_dev, "fl_madr0 rd: %o\n", *data);
        return SCPE_OK;

    case 002:                                           /* MADR1 */
        *data = fl_madr1;
        sim_debug (DBG_REG, &fl_dev, "fl_madr1 rd: %o\n", *data);
        return SCPE_OK;

    case 003:                                           /* MADR2 */
        *data = fl_madr2;
        sim_debug (DBG_REG, &fl_dev, "fl_madr2 rd: %o\n", *data);
        return SCPE_OK;
        }
return SCPE_NXM;
}

t_stat fl_wr (int32 data, int32 pa, int32 access)
{
int32 cmd;
int32 me_prev;
int32 rg = (pa >> 1) & 03;
int32 unitno = (fl_csr >> FLCSR_V_SEL) & 1;             /* get drive select */
switch (rg) {                                           /* decode pa<2:1> */

    case 000:                                           /* CSR */
        sim_debug (DBG_REG, &fl_dev, "fl_csr wr: %o at %o\n", data, (uint16)inst_pc);
        if ((data & FLCSR_IE) && ((fl_csr & FLCSR_IE) == 0) &&
            fl_int_pending)
            SET_INT (FL);                               /* A399 v2: the IE gate OPENS onto a held line - the
                                                           DC003 sees the edge NOW and delivers (the assertion
                                                           that arrived while the gate was closed waits for
                                                           exactly this moment; before the command-load
                                                           dismissal below so the delivery survives it) */
        unitno = (data & FLCSR_SEL) >> FLCSR_V_SEL;     /* select changes with this write */
        me_prev = fl_csr & FLCSR_ME;
        if ((data & FLCSR_ME) && (me_prev == 0))
            fl_madr1 = (fl_madr1 & ~0377) | 0001;       /* SREG init 001 (TM 11.7.1.3.2) */
        if (me_prev && ((data & FLCSR_ME) == 0)) {
            sim_cancel (&fl_unit[0]);                   /* ME clear = internal reset like BINIT */
            sim_cancel (&fl_unit[1]);                   /* (TM Table 11-3 bit 9): terminate */
            }                                           /* any in-flight service event */
        fl_csr = data & FLCSR_RW;
        fl_int_pending = 0;                             /* A399: a command load releases the FDC's line (the WD
                                                           law, twin of the status read) - the LINE only; the
                                                           DC003's already-latched edge (delivered above at the
                                                           gate-opening, or at the assertion) is the bus's own
                                                           latch and stays until its take.  Order: before the
                                                           force-int branch, so a force-int's own pulse asserts
                                                           a fresh edge after its load - the A392 shape. */
        if (fl_csr & FLCSR_ME) {                        /* motor enabled */
            if (me_prev == 0) {                         /* ME 0->1 edge */
                if ((fl_madr2 & FLMA2_DMA) == 0) {      /* DMA test spins motors down (TM 11.7.1.4.3) */
                    fl_unit[unitno].CMD = 0;            /* auto-restore (TM 11.7.4.1.1) */
                    fl_csr = fl_csr | FLSTS_BSY;        /* restore in progress */
                    sim_activate (&fl_unit[unitno], FL_WAIT);
                    }
                }
            }
        /* A448: THE COMMAND DISPATCH LEAVES THE MOTOR GATE (gen-375, the
           382 film's verdict).  The loader's mid-run read: CSR wr 0320 at
           pc 41142 @DBG 30.40M - the WD read command byte, ME (0001000)
           CLEAR (the motor still spinning from the earlier era; the FW
           issues mid-run reads without re-strobing ME) - and the command
           fell into the ME gate's else-silence: ZERO fl_ activity for the
           50M counts to the film's end, the loader polling its VA-1002
           completion flag forever ("KMON-F Program Already Executing", the
           parked spin at 5216-5226).  THE REAL CONTROLLER: the command
           register EXECUTES regardless of the motor bit - ME is the
           spindle output, not a dispatch gate; an unready disk answers
           with error STATUS, never silence (the WD/TM 11.7 family).  The
           ME-edge logic above stays motor-gated; the command path now
           dispatches unconditionally. */
        cmd = data & FLCSR_CS;
        fl_last_ctype = (cmd >> 6) & 03;                /* A399: the WD type field for the S2 class-context */
            if ((cmd >> 4) == 015) {                    /* force interrupt? */
                sim_cancel (&fl_unit[0]);               /* terminate any commands in the */
                sim_cancel (&fl_unit[1]);               /* controller's busy domain (TM 11.7.4.4) */
                fl_csr = fl_csr & ~FLSTS_BSY;           /* set not busy */
                if ((cmd & 05) == 0) {                  /* bare force int: ensure type I status */
                    if (fl_unit[unitno].flags & UNIT_ATT)
                        fl_csr = fl_csr | FLSTS_NRDY;   /* ROM DMA-test probe polls S7 here. S7 set
                                                           matches spin-up-in-progress on real drives
                                                           (probes run right after ME 0->1); emulated
                                                           drives settle instantly, POST does not */
                    }
                else if ((fl_unit[unitno].flags & UNIT_ATT) == 0)
                    fl_csr = fl_csr | FLSTS_NRDY;       /* no diskette installed (TM Table 11-10) */
                /* A400 (gen-342): THE BARE FORCE-INT GOES SILENT - the A392
                   load-pulse RETIRED, honorably.  The A392 story (kept for
                   the record): the gen-333 ROM-loader wait needed a vec-230
                   after the CSR write 0o11320, and the handoff's trace
                   ("vec-230 firing IMMEDIATELY after the bare force-int",
                   HANDOFF.stalecognitohazerd.md:783) was read as the WD's
                   INTRQ pulsing on the command LOAD itself - this line.  But
                   TWO manuals say the opposite - the TM 11.7.4.4: "If 10-13
                   are all set to zero, NO INTERRUPT OCCURS but the command
                   presently being executed will be terminated immediately",
                   and the WD2797 datasheet's own force-int words agree - and
                   the gen-340/341 films caught the pulse's real price: every
                   bare force-int (the FW's terminator JSR 42714 issues them,
                   0o21320 at 041236/042724) delivers a SPURIOUS vec-230 into
                   whatever context is live - the take at pc_was=042730 ran
                   the FW's ISR (`CLR 22(R5)` at 014444) against the WRONG
                   TCB, 8 counts before the FDC-ownership semaphore's double-
                   park (cell 020516 -> 2 -> abort 1513).  The trace's
                   adjacency was most plausibly the PREVIOUS command's
                   completion (the loader's read loop ran IE-ON, 0o23216).
                   THE FALSIFIABLE: (a) the ROM loader survives without the
                   pulse = the adjacency was misattributed and the semaphore
                   protocol uncorrupts - the good future; (b) the 333-class
                   loader wait returns = the pulse is real silicon (a
                   force-int-termination nuance the paraphrases miss) - then
                   the WD datasheet (Dana's standing offer to source it) is
                   the arbiter; (c) the same wall = the poison lives in the
                   audit's remaining ranks.  The S7 stand-in above stays
                   (the ROM's status check needs it).  The ARMED forms below
                   (I0/I1/I2 timer, I3 immediate) keep their interrupt
                   semantics - the TM's words, and A399 v2's edge model. */
                if (cmd & 07) {                         /* I0/I1/I2 conditions armed */
                    fl_unit[unitno].CMD = cmd;          /* the armed condition - TM 11.7.4.4: the interrupt comes
                                                           "when the condition for interrupt is met"; our timer
                                                           stands in for the unmodeled ready-transition/index
                                                           pulse.  GEN-341: the "event-slot lock" BSY re-set is
                                                           REMOVED - TM 11.7.4.4: a force-int TERMINATES any
                                                           command and RESETS BUSY (1397 above already does);
                                                           the lock's gen-311 justification ("nothing polls BSY
                                                           in these windows") went stale the day the boot
                                                           reached the transfer machinery - the exec's
                                                           command-issue path hits exactly these windows, and
                                                           a BSY-locked chip silently eats real commands
                                                           (fl_wr's not-busy guard). */
                    sim_activate (&fl_unit[unitno], FL_WAIT);
                    }
                if (cmd & 010)                          /* I3 */
                    fl_setint ();                       /* immediate interrupt */
                }
            else if ((fl_csr & FLSTS_BSY) == 0) {       /* not busy? */
                fl_unit[unitno].CMD = cmd;
                fl_csr = fl_csr | FLSTS_BSY;            /* set busy */
                sim_activate (&fl_unit[unitno], FL_WAIT);
                }
        return SCPE_OK;

    case 001:                                           /* MADR0 */
        sim_debug (DBG_REG, &fl_dev, "fl_madr0 wr: %o\n", data);
        fl_madr0 = data & FLMA0_RW;
        fl_unit[unitno].TRK = data & FLMA0_CT;
        return SCPE_OK;

    case 002:                                           /* MADR1 */
        sim_debug (DBG_REG, &fl_dev, "fl_madr1 wr: %o\n", data);
        fl_madr1 = data;
        return SCPE_OK;

    case 003:                                           /* MADR2 */
        sim_debug (DBG_REG, &fl_dev, "fl_madr2 wr: %o\n", data);
        fl_madr2 = data;
        return SCPE_OK;
        }
return SCPE_NXM;
}

/* A399 v2 (gen-341): THE LINE LATCH + THE DC003 EDGE.  v1's forever-held
   level re-asserted at every ack and the ROM's own loader taught us the
   physics in one run: the ROM's vec-230 ISR (176572-176576, CLR @#414 +
   RTI) never reads the CSR, so the held line never dismissed - the take
   looped every 2 counts, 1.15M acks, the boot dead in the first
   handshake (gen-341's "didn't even get the loader print").  THE REAL
   MACHINE'S TRUTH (the handoff trace + the TM): the FDC's INTRQ is a
   held LINE, but a DC003 sits between it and the bus (TM 11.7.3.4:
   "Interrupt control and vector timing is done with a DC003") - the
   DC003 presents ONE interrupt per ASSERTION EDGE and its latch clears
   at the vector transaction.  THE MODEL: fl_int_pending = the FDC's
   line (set at assertion, dismissed by a status read or a command load
   - the WD law, the FW's own protocol); the DELIVERY = one SET_INT per
   0->1 edge: at assertion if IE is open, and - the latch's whole value
   - at the IE 0->1 gate-opening when the line was already held (an
   assertion that arrived while the FW had the gate closed waits, then
   delivers the moment it opens: the audit's lost-wake class, without
   the storm).  The A392 bare force-int pulse stays UNgated (the trace;
   load-bearing for the ROM loader test - and the ROM's loader reads the
   status right after, dismissing its line). */
void fl_setint ()
{
if (fl_int_pending == 0) {                               /* a NEW assertion edge (0->1) only */
    fl_int_pending = 1;                                  /* the FDC's line goes up... */
    if (fl_csr & FLCSR_IE)
        SET_INT (FL);                                   /* ...through an open gate: the DC003 latches */
    }
}

int32 fl_int_ack (void)
{
sim_debug (DBG_REG, &fl_dev, "A399: vec230 ack - line %s (the DC003 edge consumed)\n",
    fl_int_pending ? "still held" : "released");
return VEC_FL;
}

t_stat fl_svc (UNIT *uptr)
{
int32 ma, da, sec;

if (((uptr->flags & UNIT_ATT) == 0) && ((fl_madr2 & FLMA2_DMA) == 0)) {
    fl_csr = fl_csr | FLSTS_NRDY;                       /* no diskette: drive not ready (TM Table 11-10) */
    fl_csr = fl_csr & ~FLSTS_BSY;                       /* type commands complete; busy reset (TM 11.7.4) */
    fl_setint ();
    return SCPE_OK;
    }                                                  /* but DMA test runs without media (TM 11.7.1.4.3) */
switch (uptr->CMD >> 5) {
    case 0:
        if (uptr->CMD & 020) {                          /* seek */
            int32 ntk = fl_madr2 & FLMA2_DT;
            if (ntk >= FL_NUMTR) {                      /* target past end of media */
                fl_csr = fl_csr | FLSTS_RNF;            /* seek error (TM Table 11-10 S4) */
                sim_debug (DBG_REG, &fl_dev, "fl: seek error, track %d\n", ntk);
                }
            else {
                uptr->TRK = ntk;
                sim_debug (DBG_REG, &fl_dev, "fl: seek track %d\n", uptr->TRK);
                }
            }
        else {                                          /* restore */
            uptr->TRK = 0;
            sim_debug (DBG_REG, &fl_dev, "fl: restore\n");
            }
        fl_csr = fl_csr & ~FLSTS_TRK0;
        if (uptr->TRK == 0)                             /* now on track 0? */
            fl_csr = fl_csr | FLSTS_TRK0;               /* set flag */
        fl_csr = fl_csr & ~FLSTS_NRDY;                  /* type I complete: drive ready (TM Table 11-10) */
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;

    case 1:                                             /* step */
        if (uptr->DIR) {
            uptr->TRK++;
            sim_debug (DBG_REG, &fl_dev, "fl: step in\n");
            }
        else {
            uptr->TRK--;
            sim_debug (DBG_REG, &fl_dev, "fl: step out\n");
            }
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;

    case 2:                                             /* step in */
        uptr->DIR = 1;
        uptr->TRK++;
        sim_debug (DBG_REG, &fl_dev, "fl: step in\n");
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;

    case 3:                                             /* step out */
        uptr->DIR = 0;
        uptr->TRK--;
        sim_debug (DBG_REG, &fl_dev, "fl: step out\n");
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;

    case 4:                                             /* read sector */
        ma = ((fl_madr2 & FLMA2_A16) << 8) | \
            (fl_madr1 & FLMA1_A8) | \
            ((fl_madr0 & FLMA0_A0) >> 8);
        sec = fl_madr1 & FLMA1_DS;
        da = GET_DA (uptr->TRK, (uptr->CMD & 02 ? 1 : 0), sec);
        if (fl_madr2 & FLMA2_DMA) {                     /* DMA test: no media; SREG byte doubled to memory */
            sim_debug (DBG_REG, &fl_dev, "fl: DMA test read, %o -> %o\n", sec, ma);
            if (fl_dma_check (ma, 2) == 0) {            /* program-bus window? */
                PWriteB (sec, ma);
                PWriteB (sec, (ma + 1));
                }
            ma = ma + 2;                                /* one word transferred */
            }
        else {
            if ((sec < 1) || (sec > FL_NUMSC) ||
                (da >= (FL_NUMTR * FL_NUMHD * FL_NUMSC))) {     /* no such record */
                fl_csr = (fl_csr & ~FLSTS_BSY) | FLSTS_RNF;     /* record not found (TM Table 11-10 S4) */
                sim_debug (DBG_REG, &fl_dev, "fl: read sector RNF, sec %o trk %d\n", sec, uptr->TRK);
                fl_setint ();
                break;
                }
            if (uptr->CMD & 020) {
                sim_debug (DBG_REG, &fl_dev, "fl: read multi sector\n");
                fl_read (uptr, da, (FL_NUMSC - sec + 1), ma, FALSE);   /* sectors x through end (TM 11.7.4.2.1) */
                ma = ma + ((FL_NUMSC - sec + 1) * 512);
                fl_madr1 = (fl_madr1 & ~FLMA1_DS) | (FL_NUMSC + 1);    /* SREG: one past last sector (TM 11.7.1.3.2) */
                }
            else {
                sim_debug (DBG_REG, &fl_dev, "fl: read single sector\n");
                fl_read (uptr, da, 1, ma, FALSE);
                ma = ma + 512;
                }
            }
        fl_madr0 = fl_madr0 & ~FLMA0_A0;
        fl_madr0 = fl_madr0 | ((ma << 8) & FLMA0_A0);
        fl_madr1 = fl_madr1 & ~FLMA1_A8;
        fl_madr1 = fl_madr1 | (ma & FLMA1_A8);
        fl_madr2 = fl_madr2 & ~FLMA2_A16;
        fl_madr2 = fl_madr2 | ((ma >> 8) & FLMA2_A16);
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;

    case 5:                                             /* write sector */
        ma = ((fl_madr2 & FLMA2_A16) << 8) | \
            (fl_madr1 & FLMA1_A8) | \
            ((fl_madr0 & FLMA0_A0) >> 8);
        sec = fl_madr1 & FLMA1_DS;
        da = GET_DA (uptr->TRK, (uptr->CMD & 02 ? 1 : 0), sec);
        if (fl_madr2 & FLMA2_DMA) {                     /* DMA test: no media, no memory data; one word */
            sim_debug (DBG_REG, &fl_dev, "fl: DMA test write, %o <- word\n", ma);
            fl_dma_check (ma, 2);                       /* program-bus window? */
            ma = ma + 2;                                /* one word transferred */
            }
        else {
            if ((sec < 1) || (sec > FL_NUMSC) ||
                (da >= (FL_NUMTR * FL_NUMHD * FL_NUMSC))) {     /* no such record */
                fl_csr = (fl_csr & ~FLSTS_BSY) | FLSTS_RNF;     /* record not found (TM Table 11-10 S4) */
                sim_debug (DBG_REG, &fl_dev, "fl: write sector RNF, sec %o trk %d\n", sec, uptr->TRK);
                fl_setint ();
                break;
                }
            if (uptr->CMD & 020) {
                sim_debug (DBG_REG, &fl_dev, "fl: write multi sector\n");
                fl_write (uptr, da, (FL_NUMSC - sec + 1), ma, FALSE);  /* sectors x through end (TM 11.7.4.2.1) */
                ma = ma + ((FL_NUMSC - sec + 1) * 512);
                fl_madr1 = (fl_madr1 & ~FLMA1_DS) | (FL_NUMSC + 1);    /* SREG: one past last sector (TM 11.7.1.3.2) */
                }
            else {
                sim_debug (DBG_REG, &fl_dev, "fl: write single sector\n");
                fl_write (uptr, da, 1, ma, FALSE);
                if ((da * 512) > uptr->hwmark)             /* update hwmark */
                    uptr->hwmark = (da * 512);
                ma = ma + 512;
                }
            }
        fl_madr0 = fl_madr0 & ~FLMA0_A0;
        fl_madr0 = fl_madr0 | ((ma << 8) & FLMA0_A0);
        fl_madr1 = fl_madr1 & ~FLMA1_A8;
        fl_madr1 = fl_madr1 | (ma & FLMA1_A8);
        fl_madr2 = fl_madr2 & ~FLMA2_A16;
        fl_madr2 = fl_madr2 | ((ma >> 8) & FLMA2_A16);
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;

    case 6:
        if (uptr->CMD & 020) {                          /* force interrupt */
            sim_debug (DBG_REG, &fl_dev, "fl: force interrupt\n");
            fl_csr = fl_csr & ~FLSTS_BSY;               /* set not busy */
            if (uptr->CMD & 017)
                fl_setint ();
            }
        else {                                          /* read address */
            sim_debug (DBG_REG, &fl_dev, "fl: read address\n");
            fl_csr = fl_csr & ~FLSTS_BSY;               /* completes with busy reset (TM 11.7.4.3.1) */
            fl_setint ();
            }
        break;

    case 7:
        ma = ((fl_madr2 & FLMA2_A16) << 8) | \
            (fl_madr1 & FLMA1_A8) | \
            ((fl_madr0 & FLMA0_A0) >> 8);
        da = GET_DA (uptr->TRK, (uptr->CMD & 02 ? 1 : 0), 1);
        if (fl_madr2 & FLMA2_DMA) {                     /* DMA test: no media, no memory data; one word */
            sim_debug (DBG_REG, &fl_dev, "fl: DMA test track op, %o <- word\n", ma);
            if (fl_dma_check (ma, 2) == 0) {            /* program-bus window? */
                PWriteB (fl_madr1 & FLMA1_DS, ma);
                PWriteB (fl_madr1 & FLMA1_DS, (ma + 1));
                }
            ma = ma + 2;                                /* one word transferred */
            }
        else if (da >= (FL_NUMTR * FL_NUMHD * FL_NUMSC)) {      /* no such track on media */
            fl_csr = (fl_csr & ~FLSTS_BSY) | FLSTS_RNF; /* record not found (TM Table 11-10 S4) */
            sim_debug (DBG_REG, &fl_dev, "fl: track op RNF, trk %d\n", uptr->TRK);
            fl_setint ();
            break;
            }
        else if (uptr->CMD & 020) {                     /* write track */
            sim_debug (DBG_REG, &fl_dev, "fl: write track\n");
            if ((da * 512) > uptr->hwmark)              /* update hwmark */
                uptr->hwmark = (da * 512);
            fl_write (uptr, da, FL_NUMSC, ma, FALSE);
            }
        else {                                          /* read track */
            sim_debug (DBG_REG, &fl_dev, "fl: read track\n");
            fl_read (uptr, da, FL_NUMSC, ma, FALSE);
            }
        ma = ma + (FL_NUMSC * 512);
        fl_madr0 = fl_madr0 & ~FLMA0_A0;
        fl_madr0 = fl_madr0 | ((ma << 8) & FLMA0_A0);
        fl_madr1 = fl_madr1 & ~FLMA1_A8;
        fl_madr1 = fl_madr1 | (ma & FLMA1_A8);
        fl_madr2 = fl_madr2 & ~FLMA2_A16;
        fl_madr2 = fl_madr2 | ((ma >> 8) & FLMA2_A16);
        fl_csr = fl_csr & ~FLSTS_BSY;                   /* set not busy */
        fl_setint ();
        break;
        }
return SCPE_OK;
}

t_stat fl_reset (DEVICE *dptr)
{
fl_unit[0].TRK = 0;
fl_unit[0].CMD = 0;
fl_unit[0].DIR = 1;
fl_unit[1].TRK = 0;
fl_unit[1].CMD = 0;
fl_unit[1].DIR = 1;
fl_csr = 0;
fl_madr0 = 0;
fl_madr1 = 0001;                                        /* SREG init 001 on power up/BINIT (TM 11.7.1.3.2) */
fl_madr2 = 0;
fl_int_pending = 0;                                     /* A399: fresh line */
fl_last_ctype = 0;
CLR_INT (FL);                                           /* A399: the ack hook rides the DIB (fl_dib's ack[0] =
                                                           &fl_int_ack) - pdp11_io_lib.c:392 populates int_ack
                                                           from the dib at every dib-tab build, so the dib IS
                                                           the durable wiring (a manual int_ack assignment in
                                                           reset gets clobbered by the io_lib's rebuild) */
return SCPE_OK;
}

/* Direct boot from floppy device (bypass ROM) */

t_stat fl_boot (int32 unitno, DEVICE *dptr)
{
extern int32 REGFILE[6][2];
extern int32 rs;
extern int32 saved_PC;

if (unitno != 0) {
    sim_printf ("Boot only supported from unit 0\n");
    return SCPE_NOFNC;
    }
fl_read (&fl_unit[unitno], 0, 1, 06000, FALSE);         /* read first 8 blocks */
fl_read (&fl_unit[unitno], 2, 7, 07000, FALSE);
REGFILE[1][rs] = 0177400;                               /* boot device CSR */
REGFILE[2][rs] = 06000;                                 /* boot base */
saved_PC = 06000;
return SCPE_OK;
}

t_stat rom_rd (int32 *data, int32 pa, int32 access)
{
uint16 *rom = (uint16*) hsc_hsc70_bin;
uint32 rg = ((pa - IOPAGEBASE - 013000) >> 1);
if (PCSR & PCSR_PG2)                                    /* second page selected? */
    rg = rg + 02000;                                    /* yes, add offset */
*data = sim_rom_read_with_delay (rom[rg]);
return SCPE_OK;
}

t_stat rom_boot (int32 unitno, DEVICE *dptr)
{
extern int32 saved_PC;

saved_PC = IOBA_ROM;
return SCPE_OK;
}

/* Set/clear media reset */

t_stat pio_set_init (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
return SCPE_OK;
}

/* Show media reset status */

t_stat pio_show_init (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
if (uptr->flags & UNIT_INIT)
    fprintf (st, "media init on next boot (hold fault switch)");
return SCPE_OK;
}

/* Set HSC online/offline */

t_stat pio_set_onl (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
return SCPE_OK;
}

/* Show HSC online status */

t_stat pio_show_onl (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
if (uptr->flags & UNIT_ONL)
    fprintf (st, "online");
else fprintf (st, "offline");
return SCPE_OK;
}

/* Build I/O space entries for P.ioj */

t_stat pio_build_dib (void)
{
t_stat r;

autcon_enb = 0;                                         /* turn off autoconfigration */
fl_dev.flags |= (DEV_UBUS | DEV_QBUS);
dli_dev.flags &= ~(DEV_DISABLE | DEV_DIS);
dli_dib.ba = IOBA_DL;
dli_dib.vec = VEC_DL;
if (r = build_ubus_tab (&pio_dev, &cwin_dib))           /* add to dispatch tab */
     return r;
if (CM == NULL) {                                       /* First time init */
    CM = (uint16 *) calloc (CMEMSIZE, sizeof (uint16)); /* 2 banks */
    if (CM == NULL)
        return SCPE_MEM;
    }
if (DM == NULL) {                                       /* First time init */
    DM = (uint16 *) calloc (DMEMSIZE >> 1, sizeof (uint16));
    if (DM == NULL)
        return SCPE_MEM;
    }
return SCPE_OK;
}

t_stat pio_reset (DEVICE *dptr)
{
if (dptr->units[0].flags & UNIT_INIT)
    SDR = SDR | SDR_SW3;                                /* hold fault switch */
return SCPE_OK;
}
