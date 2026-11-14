/* pdp11_cpu.c: PDP-11 CPU simulator

   Copyright (c) 1993-2016, Robert M Supnik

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
   ROBERT M SUPNIK BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
   IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
   CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   Except as contained in this notice, the name of Robert M Supnik shall not be
   used in advertising or otherwise to promote the sale, use or other dealings
   in this Software without prior written authorization from Robert M Supnik.

   cpu          PDP-11 CPU

   30-Nov022    RMS     More 11/45,11/70 trap hackery (Walter Mueller)
   29-Nov-22    RMS     Trap stack abort must clear other traps/aborts (Walter Mueller)
   23-Oct-22    RMS     Fixed priority of MME traps (Walter Mueller)
   02-Sep-22    RMS     Fixed handling of PDR<A> (Walter Mueller)
   31-Aug-22    RMS     MMR0<15:13> != 0 locks bits<15:13> (Walter Mueller)
                        MMR0<12> = 1 disables further traps (Walter Mueller)
   25-Aug-22    RMS     11/45,70 clear MMR1 in trap sequence (Walter Mueller)
   23-Aug-22    RMS     11/45,70 detect red stack abort before memory write
                        in JSR, MFPx (Walter Mueller)
   20-Aug-22    RMS     MMR1 reads as 0 on subset memory mmgt systems
                        11/44, 45, 70 track PC changes (Walter Mueller)
                        J11 tracks PC changes on -(PC) and @-(PC)
   25-Jul-22    RMS     Removed deprecated CPU models (Q22, UHR11, URH70)
   04-Jun-18    RMS     Removed CPU model entries for UC15 (Mark Pizzolato)
   04-Dec-16    RMS     Removed duplicate IDLE entries in MTAB
   30-Aug-16    RMS     Fixed overloading of -d in ex/mod
   14-Mar-16    RMS     Added UC15 support
   06-Mar-16    RMS     Fixed bug in history virtual addressing
   30-Dec-15    RMS     Added NOBEVENT option for 11/03, 11/23
   29-Dec-15    RMS     Call build_dib_tab during reset (Mark Pizzolato)
   05-Dec-13    RMS     Fixed bug in CSM (John Dundas)
   23-Oct-13    RMS     Fixed PS behavior on initialization and boot
   10-Apr-13    RMS     MMR1 does not track PC changes (Johnny Billquist)
   29-Apr-12    RMS     Fixed compiler warning (Mark Pizzolato)
   19-Mar-12    RMS     Fixed declaration of sim_switches (Mark Pizzolato)
   29-Dec-08    RMS     Fixed failure to clear cpu_bme on RESET (Walter Mueller)
   22-Apr-08    RMS     Fixed MMR0 treatment in RESET (Walter Mueller)
   02-Feb-08    RMS     Fixed DMA memory address limit test (John Dundas)
   28-Apr-07    RMS     Removed clock initialization
   27-Oct-06    RMS     Added idle support
   18-Oct-06    RMS     Fixed bug in ASH -32 C value
   24-May-06    RMS     Added instruction history
   03-May-06    RMS     Fixed XOR operand fetch order for 11/70-style systems
   22-Sep-05    RMS     Fixed declarations (Sterling Garwood)
   16-Aug-05    RMS     Fixed C++ declaration and cast problems
   19-May-05    RMS     Replaced WAIT clock queue check with API call
   19-Jan-05    RMS     Fixed bug(s) in RESET for 11/70 (Tim Chapman)
   22-Dec-04    RMS     Fixed WAIT to work in all modes (John Dundas)
   02-Oct-04    RMS     Added model emulation
   25-Jan-04    RMS     Removed local debug logging support
   29-Dec-03    RMS     Formalized 18b Qbus support
   21-Dec-03    RMS     Added autoconfiguration controls
   05-Jun-03    RMS     Fixed bugs in memory size table
   12-Mar-03    RMS     Added logical name support
   01-Feb-03    RMS     Changed R display to follow PSW<rs>, added SP display
   19-Jan-03    RMS     Changed mode definitions for Apple Dev Kit conflict
   05-Jan-03    RMS     Added memory size restore support
   17-Oct-02    RMS     Fixed bug in examine/deposit (Hans Pufal)
   08-Oct-02    RMS     Revised to build dib_tab dynamically
                        Added SHOW IOSPACE
   09-Sep-02    RMS     Added KW11P support
   14-Jul-02    RMS     Fixed bug in MMR0 error status load
   03-Jun-02    RMS     Fixed relocation add overflow, added PS<15:12> = 1111
                        special case logic to MFPI and removed it from MTPI
                        (John Dundas)
   29-Apr-02    RMS     More fixes to DIV and ASH/ASHC (John Dundas)
   28-Apr-02    RMS     Fixed bugs in illegal instruction 000010 and in
                        write-only memory pages (Wolfgang Helbig)
   21-Apr-02    RMS     Fixed bugs in DIV by zero, DIV overflow, TSTSET, RTS,
                        ASHC -32, and red zone trap (John Dundas)
   04-Mar-02    RMS     Changed double operand evaluation order for M+
   23-Feb-02    RMS     Fixed bug in MAINT, CPUERR, MEMERR read
   28-Jan-02    RMS     Revised for multiple timers; fixed calc_MMR1 macros
   06-Jan-02    RMS     Revised enable/disable support
   30-Dec-01    RMS     Added old PC queue
   25-Dec-01    RMS     Cleaned up sim_inst declarations
   11-Dec-01    RMS     Moved interrupt debug code
   07-Dec-01    RMS     Revised to use new breakpoint package
   08-Nov-01    RMS     Moved I/O to external module
   26-Oct-01    RMS     Revised to use symbolic definitions for IO page
   15-Oct-01    RMS     Added debug logging
   08-Oct-01    RMS     Fixed bug in revised interrupt logic
   07-Sep-01    RMS     Revised device disable and interrupt mechanisms
   26-Aug-01    RMS     Added DZ11 support
   10-Aug-01    RMS     Removed register from declarations
   17-Jul-01    RMS     Fixed warning from VC++ 6.0
   01-Jun-01    RMS     Added DZ11 interrupts
   23-Apr-01    RMS     Added RK611 support
   05-Apr-01    RMS     Added TS11/TSV05 support
   05-Mar-01    RMS     Added clock calibration support
   11-Feb-01    RMS     Added DECtape support
   25-Jan-01    RMS     Fixed 4M memory definition (Eric Smith)
   14-Apr-99    RMS     Changed t_addr to unsigned
   18-Aug-98    RMS     Added CIS support
   09-May-98    RMS     Fixed bug in DIV overflow test
   19-Jan-97    RMS     Added RP/RM support
   06-Apr-96    RMS     Added dynamic memory sizing
   29-Feb-96    RMS     Added TM11 support
   17-Jul-94    RMS     Corrected updating of MMR1 if MMR0 locked

   The register state for the PDP-11 is:

   REGFILE[0:5][0]      general register set
   REGFILE[0:5][1]      alternate general register set
   STACKFILE[4]         stack pointers for kernel, supervisor, unused, user
   PC                   program counter
   PSW                  processor status word
    <15:14> = CM         current processor mode
    <13:12> = PM         previous processor mode
    <11> = RS            register set select
    <8> = FPD            first part done (CIS)
    <7:5> = IPL          interrupt priority level
    <4> = TBIT           trace trap enable
    <3:0> = NZVC         condition codes
   FR[0:5]              floating point accumulators
   FPS                  floating point status register
   FEC                  floating exception code
   FEA                  floating exception address
   MMR0,1,2,3           memory management control registers
   APRFILE[0:63]        memory management relocation registers for
                         kernel, supervisor, unused, user
    <31:16> = PAR        processor address registers
    <15:0> = PDR         processor data registers
   PIRQ                 processor interrupt request register
   CPUERR               CPU error register
   MEMERR               memory system error register
   CCR                  cache control register
   MAINT                maintenance register
   HITMISS              cache status register
   SR                   switch register
   DR                   display register

   The PDP-11 has many instruction formats:

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    double operand
   |  opcode   |   source spec   |     dest spec   |    010000:067777
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    110000:167777

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    register + operand
   |        opcode      | src reg|     dest spec   |    004000:004777
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    070000:077777

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    single operand
   |           opcode            |     dest spec   |    000100:000177
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    000300:000377
                                                        005000:007777
                                                        105000:107777

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    single register
   |                opcode                |dest reg|    000200:000207
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    000230:000237

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    no operand
   |                     opcode                    |    000000:000007
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    branch
   |       opcode          |  branch displacement  |    000400:003477
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    100000:103477

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    EMT/TRAP
   |       opcode          |       trap code       |    104000:104777
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+

   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+    cond code operator
   |                opcode             | immediate |    000240:000277
   +--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+--+

   An operand specifier consists of an addressing mode and a register.
   The addressing modes are:

   0    register direct         R               op = R
   1    register deferred       (R)             op = M[R]
   2    autoincrement           (R)+            op = M[R]; R = R + length
   3    autoincrement deferred  @(R)+           op = M[M[R]]; R = R + 2
   4    autodecrement           -(R)            R = R - length; op = M[R]
   5    autodecrement deferred  @-(R)           R = R - 2; op = M[M[R]]
   6    displacement            d(R)            op = M[R + disp]
   7    displacement deferred   @d(R)           op = M[M[R + disp]]

   There are eight general registers, R0-R7.  R6 is the stack pointer,
   R7 the PC.  The combination of addressing modes with R7 yields:

   27   immediate               #n              op = M[PC]; PC = PC + 2
   37   absolute                @#n             op = M[M[PC]]; PC = PC + 2
   67   relative                d(PC)           op = M[PC + disp]
   77   relative deferred       @d(PC)          op = M[M[PC + disp]]

   This routine is the instruction decode routine for the PDP-11.  It
   is called from the simulator control program to execute instructions
   in simulated memory, starting at the simulated PC.  It runs until an
   enabled exception is encountered.

   General notes:

   1. Virtual address format.  PDP-11 memory management uses the 16b
      virtual address, the type of reference (instruction or data), and
      the current mode, to construct the 22b physical address.  To
      package this conveniently, the simulator uses a 19b pseudo virtual
      address, consisting of the 16b virtual address prefixed with the
      current mode and ispace/dspace indicator.  These are precalculated
      as isenable and dsenable for ispace and dspace, respectively, and
      must be recalculated whenever MMR0, MMR3, or PSW<cm> changes.

   2. Traps and interrupts.  Variable trap_req bit-encodes all possible
      traps.  In addition, an interrupt pending bit is encoded as the
      lowest priority trap.  Traps are processed by trap_vec and trap_clear,
      which provide the vector and subordinate traps to clear, respectively.

      Array int_req[0:7] bit encodes all possible interrupts.  It is masked
      under the interrupt priority level, ipl.  If any interrupt request
      is not masked, the interrupt bit is set in trap_req.  While most
      interrupts are handled centrally, a device can supply an interrupt
      acknowledge routine.

   3. PSW handling.  The PSW is kept as components, for easier access.
      Because the PSW can be explicitly written as address 17777776,
      all instructions must update PSW before executing their last write.

   4. Adding I/O devices.  These modules must be modified:

        pdp11_defs.h    add device address and interrupt definitions
        pdp11_sys.c     add to sim_devices table entry
*/

/* Definitions */

#include "pdp11_defs.h"
#include "pdp11_cpumod.h"

#define PCQ_SIZE        64                              /* must be 2**n */
#define PCQ_MASK        (PCQ_SIZE - 1)
#define PCQ_ENTRY       pcq[pcq_p = (pcq_p - 1) & PCQ_MASK] = PC
#define calc_is(md)     ((md) << VA_V_MODE)
#define calc_ds(md)     (calc_is((md)) | ((MMR3 & dsmask[(md)])? VA_DS: 0))
/* Register change tracking actually goes into variable reg_mods; from there
   it is copied into MMR1 if that register is not currently locked.  */
#define calc_MMR1(val)  ((reg_mods)? (((val) << 8) | reg_mods): (val))
#define GET_SIGN_W(v)   (((v) >> 15) & 1)
#define GET_SIGN_B(v)   (((v) >> 7) & 1)
#define GET_Z(v)        ((v) == 0)
#define JMP_PC(x)       PCQ_ENTRY; PC = (x)
#define BRANCH_F(x)     PCQ_ENTRY; PC = (PC + (((x) + (x)) & 0377)) & 0177777
#define BRANCH_B(x)     PCQ_ENTRY; PC = (PC + (((x) + (x)) | 0177400)) & 0177777
#define UNIT_V_MSIZE    (UNIT_V_UF + 0)                 /* dummy */
#define UNIT_MSIZE      (1u << UNIT_V_MSIZE)

#define HIST_MIN        64
#define HIST_MAX        (1u << 18)
#define HIST_VLD        1                               /* make PC odd */
#define HIST_ILNT       4                               /* max inst length */

typedef struct {
    uint16              pc;
    uint16              psw;
    uint16              src;
    uint16              dst;
    uint16              sp;
    uint16              pad;
    uint16              inst[HIST_ILNT];
    } InstHistory;

/* Global state */

uint16 *M = NULL;                                       /* memory */
int32 REGFILE[6][2] = { {0} };                          /* R0-R5, two sets */
int32 STACKFILE[4] = { 0 };                             /* SP, four modes */
int32 saved_PC = 0;                                     /* program counter */
int32 R[8] = { 0 };                                     /* working registers */
int32 PSW = 0;                                          /* PSW */
#ifdef HSC
uint16 hsc_emt_hpc = 0;         /* A366: the live EMT handler pc (armed at the trap site) */
int32 a367_tail = 0;            /* A367: the EMT-74 tail-camera countdown */
int32 a370_chain = 0;            /* A370: the take-chain witness sampler */
#endif
  int32 cm = 0;                                         /*   current mode */
  int32 pm = 0;                                         /*   previous mode */
  int32 rs = 0;                                         /*   register set */
  int32 fpd = 0;                                        /*   first part done */
  int32 ipl = 0;                                        /*   int pri level */
  int32 tbit = 0;                                       /*   trace flag */
  int32 N = 0, Z = 0, V = 0, C = 0;                     /*   condition codes */
int32 wait_state = 0;                                   /* wait state */
int32 trap_req = 0;                                     /* trap requests */
int32 int_req[IPL_HLVL] = { 0 };                        /* interrupt requests */
int32 PIRQ = 0;                                         /* programmed int req */
int32 STKLIM = 0;                                       /* stack limit */
fpac_t FR[6] = { {0} };                                 /* fp accumulators */
int32 FPS = 0;                                          /* fp status */
int32 FEC = 0;                                          /* fp exception code */
int32 FEA = 0;                                          /* fp exception addr */
int32 APRFILE[64] = { 0 };                              /* PARs/PDRs */
int32 MMR0 = 0;                                         /* MMR0 - status */
int32 MMR1 = 0;                                         /* MMR1 - R+/-R */
int32 MMR2 = 0;                                         /* MMR2 - saved PC */
int32 MMR3 = 0;                                         /* MMR3 - 22b status */
#ifdef HSC
int32 hsc_cur_va = 0;                                   /* A261: the VA of the access now in
                                                           flight - set by ReadW/ReadB/WriteW/
                                                           WriteB before the P* physical call,
                                                           so the NXM witness (hsc_nxm_note) can
                                                           report BOTH the VA and the dead PA.
                                                           hsc_mem.c owns the witness itself. */
void hsc_nxm_note (uint32 va, uint32 pa);
void hsc_odd_note (uint32 va);                          /* A283: the odd-abort witness */
#endif
int32 cpu_bme = 0;                                      /* bus map enable */
int32 cpu_astop = 0;                                    /* address stop */
int32 isenable = 0, dsenable = 0;                       /* i, d space flags */
int32 stop_trap = 1;                                    /* stop on trap */
int32 stop_vecabort = 1;                                /* stop on vec abort */
int32 stop_spabort = 1;                                 /* stop on SP abort */
int32 autcon_enb = 1;                                   /* autoconfig enable */
uint32 cpu_model = INIMODEL;                            /* CPU model */
uint32 cpu_type = 1u << INIMODEL;                       /* model as bit mask */
uint32 cpu_opt = INIOPTNS;                              /* CPU options */
uint16 pcq[PCQ_SIZE] = { 0 };                           /* PC queue */
int32 pcq_p = 0;                                        /* PC queue ptr */
REG *pcq_r = NULL;                                      /* PC queue reg ptr */
jmp_buf save_env;                                       /* abort handler */
int32 hst_p = 0;                                        /* history pointer */
int32 hst_lnt = 0;                                      /* history length */
InstHistory *hst = NULL;                                /* instruction history */
int32 dsmask[4] = { MMR3_KDS, MMR3_SDS, 0, MMR3_UDS };  /* dspace enables */
int16 inst_pc;                                          /* PC of current instr */
int32 inst_psw;                                         /* PSW at instr. start */
int16 reg_mods;                                         /* reg deltas */
int32 last_pa;                                          /* pa from ReadMW/ReadMB */
int32 saved_sim_interval;                               /* saved at inst start */
t_stat reason;                                          /* stop reason */

extern int32 CPUERR, MAINT;
extern CPUTAB cpu_tab[];

/* Function declarations */

t_stat cpu_ex (t_value *vptr, t_addr addr, UNIT *uptr, int32 sw);
t_stat cpu_dep (t_value val, t_addr addr, UNIT *uptr, int32 sw);
t_stat cpu_reset (DEVICE *dptr);
t_stat cpu_boot (int32 unitno, DEVICE *dptr);
t_bool cpu_is_pc_a_subroutine_call (t_addr **ret_addrs);
t_stat cpu_set_hist (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat cpu_show_hist (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat cpu_show_virt (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat cpu_help (FILE *st, DEVICE *dptr, UNIT *uptr, int32 flag, const char *cptr);
const char *cpu_description (DEVICE *dptr);
int32 GeteaB (int32 spec);
int32 GeteaW (int32 spec);
int32 relocR (int32 addr);
int32 relocW (int32 addr);
void relocR_test (int32 va, int32 apridx);
void relocW_test (int32 va, int32 apridx);
int32 relocC (int32 va, int32 sw);
t_bool PLF_test (int32 va, int32 apr);
void reloc_abort (int32 err, int32 apridx);
int32 ReadE (int32 addr);
int32 ReadW (int32 addr);
int32 ReadB (int32 addr);
int32 ReadCW (int32 addr);
int32 ReadMW (int32 addr);
int32 ReadMB (int32 addr);
int32 PReadW (int32 addr);
int32 PReadB (int32 addr);
void WriteW (int32 data, int32 addr);
void WriteB (int32 data, int32 addr);
void WriteCW (int32 data, int32 addr);
void PWriteW (int32 data, int32 addr);
void PWriteB (int32 data, int32 addr);
void set_r_display (int32 rs, int32 cm);
t_stat CPU_wr (int32 data, int32 addr, int32 access);
void set_stack_trap (int32 adr);
int32 get_PSW (void);
void put_PSW (int32 val, t_bool prot);
void put_PIRQ (int32 val);

extern void fp11 (int32 IR);
extern t_stat cis11 (int32 IR);
extern t_stat fis11 (int32 IR);
extern t_stat build_dib_tab (void);
extern t_stat iopageR (int32 *data, uint32 addr, int32 access);
extern t_stat iopageW (int32 data, uint32 addr, int32 access);
extern int32 calc_ints (int32 nipl, int32 trq);
extern int32 get_vector (int32 nipl);

/* Trap data structures */

int32 trap_vec[TRAP_V_MAX] = {                          /* trap req to vector */
    VEC_RED, VEC_ODD, VEC_NXM, VEC_MME,
    VEC_PAR, VEC_PRV, VEC_ILL, VEC_BPT,
    VEC_IOT, VEC_EMT, VEC_TRAP, VEC_TRC,
    VEC_YEL, VEC_PWRFL, VEC_FPE
    };

t_bool trap_load_mmr2[TRAP_V_MAX + 1] = {               /* do trap requests load MMR2? */
    TRUE, TRUE, TRUE, TRUE,
    TRUE, FALSE, FALSE, FALSE,
    FALSE, FALSE, FALSE, TRUE,
    TRUE, TRUE, TRUE, TRUE                              /* last is interrupt */
    };

int32 trap_clear[TRAP_V_MAX] = {                        /* trap clears */
    TRAP_RED+TRAP_ODD+TRAP_NXM+TRAP_PAR+TRAP_YEL+TRAP_TRC+TRAP_MME, /* red stack abort */
    TRAP_ODD+TRAP_NXM+TRAP_PAR+TRAP_YEL+TRAP_TRC+TRAP_MME, /* odd address abort */
    TRAP_NXM+TRAP_PAR+TRAP_YEL+TRAP_TRC+TRAP_MME,       /* nxm abort */
    TRAP_MME+TRAP_PAR+TRAP_YEL+TRAP_TRC,                /* mme abort or trap */
    TRAP_PAR+TRAP_YEL+TRAP_TRC,
    TRAP_PRV+TRAP_TRC,                                  /* instruction traps */
    TRAP_ILL+TRAP_TRC,                                  /* occur in fetch or */
    TRAP_BPT+TRAP_TRC,                                  /* initial decode */
    TRAP_IOT+TRAP_TRC,                                  /* no yelstk possible */
    TRAP_EMT+TRAP_TRC,
    TRAP_TRAP+TRAP_TRC,
    TRAP_TRC,
    TRAP_YEL,
    TRAP_PWRFL,
    TRAP_FPE
    };

/* CPU data structures

   cpu_dev      CPU device descriptor
   cpu_unit     CPU unit descriptor
   cpu_reg      CPU register list
   cpu_mod      CPU modifier list
*/

UNIT cpu_unit = { UDATA (NULL, UNIT_FIX|UNIT_BINK, INIMEMSIZE) };

const char *psw_modes[] = {"K", "S", "E", "U"};


BITFIELD psw_bits[] = {
    BIT(C),                                 /* Carry */
    BIT(V),                                 /* Overflow */
    BIT(Z),                                 /* Zero */
    BIT(N),                                 /* Negative */
    BIT(TBIT),                              /* trace trap */
    BITFFMT(IPL,3,%d),                      /* IPL */
    BIT(FPD),                               /* First Part Done */
    BITNCF(2),                              /* MBZ */
    BIT(RS),                                /* Register Set */
    BITFNAM(PM,2,psw_modes),                /* Previous Access Mode */
    BITFNAM(CM,2,psw_modes),                /* Current Access Mode */
    ENDBITS
};

REG cpu_reg[] = {
    { ORDATAD (PC, saved_PC, 16,            "Program Counter") },
    { ORDATAD (R0, REGFILE[0][0], 16,       "General Purpose R0") },
    { ORDATAD (R1, REGFILE[1][0], 16,       "General Purpose R1") },
    { ORDATAD (R2, REGFILE[2][0], 16,       "General Purpose R2") },
    { ORDATAD (R3, REGFILE[3][0], 16,       "General Purpose R3") },
    { ORDATAD (R4, REGFILE[4][0], 16,       "General Purpose R4") },
    { ORDATAD (R5, REGFILE[5][0], 16,       "General Purpose R5") },
    { ORDATAD (SP, STACKFILE[MD_KER], 16,   "Stack Pointer"), },
    { ORDATAD (R00, REGFILE[0][0], 16,      "Register File R00") },
    { ORDATAD (R01, REGFILE[1][0], 16,      "Register File R01") },
    { ORDATAD (R02, REGFILE[2][0], 16,      "Register File R02") },
    { ORDATAD (R03, REGFILE[3][0], 16,      "Register File R03") },
    { ORDATAD (R04, REGFILE[4][0], 16,      "Register File R04") },
    { ORDATAD (R05, REGFILE[5][0], 16,      "Register File R05") },
    { ORDATAD (R10, REGFILE[0][1], 16,      "Register File R10") },
    { ORDATAD (R11, REGFILE[1][1], 16,      "Register File R11") },
    { ORDATAD (R12, REGFILE[2][1], 16,      "Register File R12") },
    { ORDATAD (R13, REGFILE[3][1], 16,      "Register File R13") },
    { ORDATAD (R14, REGFILE[4][1], 16,      "Register File R14") },
    { ORDATAD (R15, REGFILE[5][1], 16,      "Register File R15") },
    { ORDATAD (KSP, STACKFILE[MD_KER], 16,  "Kernel Stack Pointer" ) },
    { ORDATAD (SSP, STACKFILE[MD_SUP], 16,  "Supervisor Stack Pointer" ) },
    { ORDATAD (USP, STACKFILE[MD_USR], 16,  "User Stack Pointer" ) },
    { ORDATADF(PSW, PSW, 16,                "Processor Status Word", psw_bits) },
    { GRDATAD (CM, PSW, 8, 2, PSW_V_CM,     "Current Mode") },
    { GRDATAD (PM, PSW, 8, 2, PSW_V_PM,     "Previous Mode") },
    { FLDATAD (RS, PSW, PSW_V_RS,           "Register Set") },
    { FLDATAD (FPD, PSW, PSW_V_FPD,         "First Part Done") },
    { GRDATAD (IPL, PSW, 8, 3, PSW_V_IPL,   "Interrupt Priority Level") },
    { FLDATAD (T, PSW, PSW_V_TBIT,          "Trace Trap") },
    { FLDATAD (N, PSW, PSW_V_N,             "Condition Code: Negative") },
    { FLDATAD (Z, PSW, PSW_V_Z,             "Condition Code: Zero") },
    { FLDATAD (V, PSW, PSW_V_V,             "Condition Code: Overflow") },
    { FLDATAD (C, PSW, PSW_V_C,             "Condition Code: Carry") },
    { ORDATAD (PIRQ, PIRQ, 16,              "programmed interrupt requests") },
    { ORDATAD (STKLIM, STKLIM, 16,          "stack limit") },
    { ORDATAD (FAC0H, FR[0].h, 32,          "Floating Point: R0 High") },
    { ORDATAD (FAC0L, FR[0].l, 32,          "Floating Point: R0 Low") },
    { ORDATAD (FAC1H, FR[1].h, 32,          "Floating Point: R1 High") },
    { ORDATAD (FAC1L, FR[1].l, 32,          "Floating Point: R1 Low") },
    { ORDATAD (FAC2H, FR[2].h, 32,          "Floating Point: R2 High") },
    { ORDATAD (FAC2L, FR[2].l, 32,          "Floating Point: R2 Low") },
    { ORDATAD (FAC3H, FR[3].h, 32,          "Floating Point: R3 High") },
    { ORDATAD (FAC3L, FR[3].l, 32,          "Floating Point: R3 Low") },
    { ORDATAD (FAC4H, FR[4].h, 32,          "Floating Point: R4 High") },
    { ORDATAD (FAC4L, FR[4].l, 32,          "Floating Point: R4 Low") },
    { ORDATAD (FAC5H, FR[5].h, 32,          "Floating Point: R5 High") },
    { ORDATAD (FAC5L, FR[5].l, 32,          "Floating Point: R5 Low") },
    { ORDATAD (FPS, FPS, 16,                "floating point status") },
    { ORDATAD (FEA, FEA, 16,                "floating exception address") },
    { ORDATAD (FEC, FEC, 4,                 "floating exception code") },
    { ORDATAD (MMR0, MMR0, 16,              "MMR0 - Status") },
    { ORDATAD (MMR1, MMR1, 16,              "MMR1 - R+/-R") },
    { ORDATAD (MMR2, MMR2, 16,              "MMR2 - saved PC") },
    { ORDATAD (MMR3, MMR3, 16,              "MMR3 - 22b status") },
    { GRDATA (KIPAR0, APRFILE[000], 8, 16, 16) },
    { GRDATA (KIPDR0, APRFILE[000], 8, 16, 0) },
    { GRDATA (KIPAR1, APRFILE[001], 8, 16, 16) },
    { GRDATA (KIPDR1, APRFILE[001], 8, 16, 0) },
    { GRDATA (KIPAR2, APRFILE[002], 8, 16, 16) },
    { GRDATA (KIPDR2, APRFILE[002], 8, 16, 0) },
    { GRDATA (KIPAR3, APRFILE[003], 8, 16, 16) },
    { GRDATA (KIPDR3, APRFILE[003], 8, 16, 0) },
    { GRDATA (KIPAR4, APRFILE[004], 8, 16, 16) },
    { GRDATA (KIPDR4, APRFILE[004], 8, 16, 0) },
    { GRDATA (KIPAR5, APRFILE[005], 8, 16, 16) },
    { GRDATA (KIPDR5, APRFILE[005], 8, 16, 0) },
    { GRDATA (KIPAR6, APRFILE[006], 8, 16, 16) },
    { GRDATA (KIPDR6, APRFILE[006], 8, 16, 0) },
    { GRDATA (KIPAR7, APRFILE[007], 8, 16, 16) },
    { GRDATA (KIPDR7, APRFILE[007], 8, 16, 0) },
    { GRDATA (KDPAR0, APRFILE[010], 8, 16, 16) },
    { GRDATA (KDPDR0, APRFILE[010], 8, 16, 0) },
    { GRDATA (KDPAR1, APRFILE[011], 8, 16, 16) },
    { GRDATA (KDPDR1, APRFILE[011], 8, 16, 0) },
    { GRDATA (KDPAR2, APRFILE[012], 8, 16, 16) },
    { GRDATA (KDPDR2, APRFILE[012], 8, 16, 0) },
    { GRDATA (KDPAR3, APRFILE[013], 8, 16, 16) },
    { GRDATA (KDPDR3, APRFILE[013], 8, 16, 0) },
    { GRDATA (KDPAR4, APRFILE[014], 8, 16, 16) },
    { GRDATA (KDPDR4, APRFILE[014], 8, 16, 0) },
    { GRDATA (KDPAR5, APRFILE[015], 8, 16, 16) },
    { GRDATA (KDPDR5, APRFILE[015], 8, 16, 0) },
    { GRDATA (KDPAR6, APRFILE[016], 8, 16, 16) },
    { GRDATA (KDPDR6, APRFILE[016], 8, 16, 0) },
    { GRDATA (KDPAR7, APRFILE[017], 8, 16, 16) },
    { GRDATA (KDPDR7, APRFILE[017], 8, 16, 0) },
    { GRDATA (SIPAR0, APRFILE[020], 8, 16, 16) },
    { GRDATA (SIPDR0, APRFILE[020], 8, 16, 0) },
    { GRDATA (SIPAR1, APRFILE[021], 8, 16, 16) },
    { GRDATA (SIPDR1, APRFILE[021], 8, 16, 0) },
    { GRDATA (SIPAR2, APRFILE[022], 8, 16, 16) },
    { GRDATA (SIPDR2, APRFILE[022], 8, 16, 0) },
    { GRDATA (SIPAR3, APRFILE[023], 8, 16, 16) },
    { GRDATA (SIPDR3, APRFILE[023], 8, 16, 0) },
    { GRDATA (SIPAR4, APRFILE[024], 8, 16, 16) },
    { GRDATA (SIPDR4, APRFILE[024], 8, 16, 0) },
    { GRDATA (SIPAR5, APRFILE[025], 8, 16, 16) },
    { GRDATA (SIPDR5, APRFILE[025], 8, 16, 0) },
    { GRDATA (SIPAR6, APRFILE[026], 8, 16, 16) },
    { GRDATA (SIPDR6, APRFILE[026], 8, 16, 0) },
    { GRDATA (SIPAR7, APRFILE[027], 8, 16, 16) },
    { GRDATA (SIPDR7, APRFILE[027], 8, 16, 0) },
    { GRDATA (SDPAR0, APRFILE[030], 8, 16, 16) },
    { GRDATA (SDPDR0, APRFILE[030], 8, 16, 0) },
    { GRDATA (SDPAR1, APRFILE[031], 8, 16, 16) },
    { GRDATA (SDPDR1, APRFILE[031], 8, 16, 0) },
    { GRDATA (SDPAR2, APRFILE[032], 8, 16, 16) },
    { GRDATA (SDPDR2, APRFILE[032], 8, 16, 0) },
    { GRDATA (SDPAR3, APRFILE[033], 8, 16, 16) },
    { GRDATA (SDPDR3, APRFILE[033], 8, 16, 0) },
    { GRDATA (SDPAR4, APRFILE[034], 8, 16, 16) },
    { GRDATA (SDPDR4, APRFILE[034], 8, 16, 0) },
    { GRDATA (SDPAR5, APRFILE[035], 8, 16, 16) },
    { GRDATA (SDPDR5, APRFILE[035], 8, 16, 0) },
    { GRDATA (SDPAR6, APRFILE[036], 8, 16, 16) },
    { GRDATA (SDPDR6, APRFILE[036], 8, 16, 0) },
    { GRDATA (SDPAR7, APRFILE[037], 8, 16, 16) },
    { GRDATA (SDPDR7, APRFILE[037], 8, 16, 0) },
    { GRDATA (UIPAR0, APRFILE[060], 8, 16, 16) },
    { GRDATA (UIPDR0, APRFILE[060], 8, 16, 0) },
    { GRDATA (UIPAR1, APRFILE[061], 8, 16, 16) },
    { GRDATA (UIPDR1, APRFILE[061], 8, 16, 0) },
    { GRDATA (UIPAR2, APRFILE[062], 8, 16, 16) },
    { GRDATA (UIPDR2, APRFILE[062], 8, 16, 0) },
    { GRDATA (UIPAR3, APRFILE[063], 8, 16, 16) },
    { GRDATA (UIPDR3, APRFILE[063], 8, 16, 0) },
    { GRDATA (UIPAR4, APRFILE[064], 8, 16, 16) },
    { GRDATA (UIPDR4, APRFILE[064], 8, 16, 0) },
    { GRDATA (UIPAR5, APRFILE[065], 8, 16, 16) },
    { GRDATA (UIPDR5, APRFILE[065], 8, 16, 0) },
    { GRDATA (UIPAR6, APRFILE[066], 8, 16, 16) },
    { GRDATA (UIPDR6, APRFILE[066], 8, 16, 0) },
    { GRDATA (UIPAR7, APRFILE[067], 8, 16, 16) },
    { GRDATA (UIPDR7, APRFILE[067], 8, 16, 0) },
    { GRDATA (UDPAR0, APRFILE[070], 8, 16, 16) },
    { GRDATA (UDPDR0, APRFILE[070], 8, 16, 0) },
    { GRDATA (UDPAR1, APRFILE[071], 8, 16, 16) },
    { GRDATA (UDPDR1, APRFILE[071], 8, 16, 0) },
    { GRDATA (UDPAR2, APRFILE[072], 8, 16, 16) },
    { GRDATA (UDPDR2, APRFILE[072], 8, 16, 0) },
    { GRDATA (UDPAR3, APRFILE[073], 8, 16, 16) },
    { GRDATA (UDPDR3, APRFILE[073], 8, 16, 0) },
    { GRDATA (UDPAR4, APRFILE[074], 8, 16, 16) },
    { GRDATA (UDPDR4, APRFILE[074], 8, 16, 0) },
    { GRDATA (UDPAR5, APRFILE[075], 8, 16, 16) },
    { GRDATA (UDPDR5, APRFILE[075], 8, 16, 0) },
    { GRDATA (UDPAR6, APRFILE[076], 8, 16, 16) },
    { GRDATA (UDPDR6, APRFILE[076], 8, 16, 0) },
    { GRDATA (UDPAR7, APRFILE[077], 8, 16, 16) },
    { GRDATA (UDPDR7, APRFILE[077], 8, 16, 0) },
    { BRDATAD (IREQ, int_req, 8, 32, IPL_HLVL, "interrupt pending flags, IPL 0 to 7"), REG_RO },
    { ORDATAD (TRAPS, trap_req, TRAP_V_MAX, "trap pending flags") },
    { FLDATAD (WAIT, wait_state, 0,         "wait state enable flag") },
    { ORDATAD (STOP_TRAPS, stop_trap, TRAP_V_MAX, "stop on trap flags") },
    { FLDATAD (STOP_VECA, stop_vecabort, 0, "stop on read abort in trap or interrupt") },
    { FLDATAD (STOP_SPA, stop_spabort, 0,   "stop on stack abort in trap or interrupt") },
    { FLDATA (AUTOCON, autcon_enb, 0), REG_HRO },
    { BRDATAD (PCQ, pcq, 8, 16, PCQ_SIZE, "PC prior to last jump, branch, or interrupt; Most recent PC change first"), REG_RO+REG_CIRC },
    { ORDATA (PCQP, pcq_p, 6), REG_HRO },
    { ORDATAD (WRU, sim_int_char, 8, "interrupt character") },
    { ORDATA (MODEL, cpu_model, 16), REG_HRO },
    { ORDATA (OPTIONS, cpu_opt, 32), REG_HRO },
    { NULL}
    };

MTAB cpu_mod[] = {
    { MTAB_XTD|MTAB_VDV, 0, "TYPE", NULL,
      NULL, &cpu_show_model },
#if defined (HSC)
    { MTAB_XTD|MTAB_VDV, MOD_HSC50, NULL, "HSC50", &cpu_set_model, NULL, NULL, "Set CPU type to HSC50" },
    { MTAB_XTD|MTAB_VDV, MOD_HSC70, NULL, "HSC70", &cpu_set_model, NULL, NULL, "Set CPU type to HSC70" },
    { MTAB_XTD|MTAB_VDV, MOD_HSC40, NULL, "HSC40", &cpu_set_model, NULL, NULL, "Set CPU type to HSC40" },
    { MTAB_XTD|MTAB_VDV, MOD_HSC60, NULL, "HSC60", &cpu_set_model, NULL, NULL, "Set CPU type to HSC60" },
    { MTAB_XTD|MTAB_VDV, MOD_HSC90, NULL, "HSC90", &cpu_set_model, NULL, NULL, "Set CPU type to HSC90" },
#elif !defined (UC15)
    { MTAB_XTD|MTAB_VDV, MOD_1103, NULL, "11/03", &cpu_set_model, NULL, NULL, "Set CPU type to 11/03" },
    { MTAB_XTD|MTAB_VDV, MOD_1104, NULL, "11/04", &cpu_set_model, NULL, NULL, "Set CPU type to 11/04" },
    { MTAB_XTD|MTAB_VDV, MOD_1105, NULL, "11/05", &cpu_set_model, NULL, NULL, "Set CPU type to 11/05" },
    { MTAB_XTD|MTAB_VDV, MOD_1120, NULL, "11/20", &cpu_set_model, NULL, NULL, "Set CPU type to 11/20" },
    { MTAB_XTD|MTAB_VDV, MOD_1123, NULL, "11/23", &cpu_set_model, NULL, NULL, "Set CPU type to 11/23" },
    { MTAB_XTD|MTAB_VDV, MOD_1123P, NULL, "11/23+", &cpu_set_model, NULL, NULL, "Set CPU type to 11/23+" },
    { MTAB_XTD|MTAB_VDV, MOD_1124, NULL, "11/24", &cpu_set_model, NULL, NULL, "Set CPU type to 11/24" },
    { MTAB_XTD|MTAB_VDV, MOD_1134, NULL, "11/34", &cpu_set_model, NULL, NULL, "Set CPU type to 11/34" },
    { MTAB_XTD|MTAB_VDV, MOD_1140, NULL, "11/40", &cpu_set_model, NULL, NULL, "Set CPU type to 11/40" },
    { MTAB_XTD|MTAB_VDV, MOD_1144, NULL, "11/44", &cpu_set_model, NULL, NULL, "Set CPU type to 11/44" },
    { MTAB_XTD|MTAB_VDV, MOD_1145, NULL, "11/45", &cpu_set_model, NULL, NULL, "Set CPU type to 11/45" },
    { MTAB_XTD|MTAB_VDV, MOD_1153, NULL, "11/53", &cpu_set_model, NULL, NULL, "Set CPU type to 11/53" },
    { MTAB_XTD|MTAB_VDV, MOD_1160, NULL, "11/60", &cpu_set_model, NULL, NULL, "Set CPU type to 11/60" },
    { MTAB_XTD|MTAB_VDV, MOD_1170, NULL, "11/70", &cpu_set_model, NULL, NULL, "Set CPU type to 11/70" },
    { MTAB_XTD|MTAB_VDV, MOD_1173, NULL, "11/73", &cpu_set_model, NULL, NULL, "Set CPU type to 11/73" },
    { MTAB_XTD|MTAB_VDV, MOD_1173B, NULL, "11/73B", &cpu_set_model, NULL, NULL, "Set CPU type to 11/73B" },
    { MTAB_XTD|MTAB_VDV, MOD_1183, NULL, "11/83", &cpu_set_model, NULL, NULL, "Set CPU type to 11/83" },
    { MTAB_XTD|MTAB_VDV, MOD_1184, NULL, "11/84", &cpu_set_model, NULL, NULL, "Set CPU type to 11/84" },
    { MTAB_XTD|MTAB_VDV, MOD_1193, NULL, "11/93", &cpu_set_model, NULL, NULL, "Set CPU type to 11/93" },
    { MTAB_XTD|MTAB_VDV, MOD_1194, NULL, "11/94", &cpu_set_model, NULL, NULL, "Set CPU type to 11/94" },
    { MTAB_XTD|MTAB_VDV, MOD_1173, NULL, "Q22", &cpu_set_model, NULL, NULL, "deprecated: same as 11/73" },
    { MTAB_XTD|MTAB_VDV, MOD_1184, NULL, "URH11", &cpu_set_model, NULL, NULL, "deprecated: same as 11/84" },
    { MTAB_XTD|MTAB_VDV, MOD_1170, NULL, "URH70", &cpu_set_model, NULL, NULL, "deprecated: same as 11/70" },
    { MTAB_XTD|MTAB_VDV, MOD_1145, NULL, "U18", &cpu_set_model, NULL, NULL, "deprecated: same as 11/45" },
    { MTAB_XTD|MTAB_VDV, OPT_EIS, NULL, "EIS", &cpu_set_opt, NULL, NULL, "enable EIS instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_EIS, NULL, "NOEIS", &cpu_clr_opt, NULL, NULL, "disable EIS instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_FIS, NULL, "FIS", &cpu_set_opt, NULL, NULL, "enable FIS instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_FIS, NULL, "NOFIS", &cpu_clr_opt, NULL, NULL, "disable FIS instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_FPP, NULL, "FPP", &cpu_set_opt, NULL, NULL, "enable FPP instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_FPP, NULL, "NOFPP", &cpu_clr_opt, NULL, NULL, "disable FPP instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_CIS, NULL, "CIS", &cpu_set_opt, NULL, NULL, "enable CIS instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_CIS, NULL, "NOCIS", &cpu_clr_opt, NULL, NULL, "disable CIS instructions" },
    { MTAB_XTD|MTAB_VDV, OPT_MMU, NULL, "MMU", &cpu_set_opt, NULL, NULL, "enable MMU functionality" },
    { MTAB_XTD|MTAB_VDV, OPT_MMU, NULL, "NOMMU", &cpu_clr_opt, NULL, NULL, "disable MMU functionality" },
    { MTAB_XTD|MTAB_VDV, OPT_BVT, NULL, "BEVENT", &cpu_set_opt, NULL, NULL, "Enable BEVENT line (11/03, 11/23 only)" },
    { MTAB_XTD|MTAB_VDV, OPT_BVT, NULL, "NOBEVENT", &cpu_clr_opt, NULL, NULL, "Disable BEVENT line (11/03, 11/23 only)" },
    { UNIT_MSIZE, 8192, NULL, "8K", &cpu_set_size, NULL, NULL, "Set memory size to 8Kb"},
    { UNIT_MSIZE, 16384, NULL, "16K", &cpu_set_size, NULL, NULL, "Set memory size to 16Kb"},
    { UNIT_MSIZE, 24576, NULL, "24K", &cpu_set_size, NULL, NULL, "Set memory size to 24Kb"},
    { UNIT_MSIZE, 32768, NULL, "32K", &cpu_set_size, NULL, NULL, "Set memory size to 32Kb"},
    { UNIT_MSIZE, 40960, NULL, "40K", &cpu_set_size, NULL, NULL, "Set memory size to 40Kb"},
    { UNIT_MSIZE, 49152, NULL, "48K", &cpu_set_size, NULL, NULL, "Set memory size to 48Kb"},
    { UNIT_MSIZE, 57344, NULL, "56K", &cpu_set_size, NULL, NULL, "Set memory size to 56Kb"},
    { UNIT_MSIZE, 65536, NULL, "64K", &cpu_set_size, NULL, NULL, "Set memory size to 64Kb"},
    { UNIT_MSIZE, 98304, NULL, "96K", &cpu_set_size, NULL, NULL, "Set memory size to 96Kb"},
    { UNIT_MSIZE, 131072, NULL, "128K", &cpu_set_size, NULL, NULL, "Set memory size to 128Kb"},
    { UNIT_MSIZE, 196608, NULL, "192K", &cpu_set_size, NULL, NULL, "Set memory size to 192Kb"},
    { UNIT_MSIZE, 221184, NULL, "216K", &cpu_set_size, NULL, NULL, "Set memory size to 216Kb"},
    { UNIT_MSIZE, 262144, NULL, "256K", &cpu_set_size, NULL, NULL, "Set memory size to 256Kb"},
    { UNIT_MSIZE, 393216, NULL, "384K", &cpu_set_size, NULL, NULL, "Set memory size to 384Kb"},
    { UNIT_MSIZE, 524288, NULL, "512K", &cpu_set_size, NULL, NULL, "Set memory size to 512Kb"},
    { UNIT_MSIZE, 786432, NULL, "768K", &cpu_set_size, NULL, NULL, "Set memory size to 768Kb"},
    { UNIT_MSIZE, 1048576, NULL, "1024K", &cpu_set_size, NULL, NULL, "Set memory size to 1Mb"},
    { UNIT_MSIZE, 1572864, NULL, "1536K", &cpu_set_size, NULL, NULL, "Set memory size to 1536Kb"},
    { UNIT_MSIZE, 2097152, NULL, "2048K", &cpu_set_size, NULL, NULL, "Set memory size to 2Mb"},
    { UNIT_MSIZE, 3145728, NULL, "3072K", &cpu_set_size, NULL, NULL, "Set memory size to 3Mb"},
    { UNIT_MSIZE, 4186112, NULL, "4096K", &cpu_set_size, NULL, NULL, "Set memory size to 4Mb"},
    { UNIT_MSIZE, 1048576, NULL, "1M", &cpu_set_size, NULL, NULL, "Set memory size to 1Mb"},
    { UNIT_MSIZE, 2097152, NULL, "2M", &cpu_set_size, NULL, NULL, "Set memory size to 2Mb"},
    { UNIT_MSIZE, 3145728, NULL, "3M", &cpu_set_size, NULL, NULL, "Set memory size to 3Mb"},
    { UNIT_MSIZE, 4186112, NULL, "4M", &cpu_set_size, NULL, NULL, "Set memory size to 4Mb"},
    { MTAB_XTD|MTAB_VDV, 1, "AUTOCONFIG", "AUTOCONFIG",
      &set_autocon, &show_autocon, NULL, "Enable/Display Auto Configuration" },
    { MTAB_XTD|MTAB_VDV, 0, NULL, "NOAUTOCONFIG",
      &set_autocon, NULL, NULL, "Disable Auto Configuration" },
#else
    { UNIT_MSIZE, 16384, NULL, "16K", &cpu_set_size, NULL, NULL, "Set memory size to 16Kb"},
    { UNIT_MSIZE, 24576, NULL, "24K", &cpu_set_size, NULL, NULL, "Set memory size to 24Kb"},
#endif
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "IOSPACE", NULL,
      NULL, &show_iospace, NULL, "Show I/O space address assignments" },
    { MTAB_XTD|MTAB_VDV, 0, "IDLE", "IDLE", &sim_set_idle, &sim_show_idle, NULL, "Enable/Display idle detection" },
    { MTAB_XTD|MTAB_VDV, 0, NULL, "NOIDLE", &sim_clr_idle, NULL, NULL, "Disable idle detection" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO|MTAB_SHP|MTAB_NC, 0, "HISTORY", "HISTORY=n",
      &cpu_set_hist, &cpu_show_hist, NULL, "Enable/Display instruction history" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO|MTAB_SHP, 0, "VIRTUAL", NULL,
      NULL, &cpu_show_virt, NULL, "Display address translation" },
    { 0 }
    };

BRKTYPTAB cpu_breakpoints [] = {
    BRKTYPE('E',"Execute Instruction at Virtual Address"),
    BRKTYPE('P',"Execute Instruction at Physical Address"),
    BRKTYPE('R',"Read from Virtual Address"),
    BRKTYPE('S',"Read from Physical Address"),
    BRKTYPE('W',"Write to Virtual Address"),
    BRKTYPE('X',"Write to Physical Address"),
    { 0 }
    };

/* A208d v2 (Kyle's call): the dispatch trace = sim_debug, not sim_printf.
   The fake-era trace flooded the console; the debug-flag idiom routes it
   to the debug sink (the console debug file) under its own switch -
   "set cpu debug=DISPATCH" - and silences it on the console. */
#define DBG_DISPATCH    0x0001                          /* trap/vector dispatch */
#define DBG_RELTRC      0x0002                          /* A342 (the film diet): the MMU/
                                                           relocation cameras (A316/A325/
                                                           A327PQR/A328b/A329) that used to
                                                           fprintf the sim_log unconditionally
                                                           (A333b alone was 7.5M lines of the
                                                           gen-264b film) - forensic, off by
                                                           default; see hsc70_defs.h */

static DEBTAB cpu_debug[] = {
    { "DISPATCH", DBG_DISPATCH, "trap/vector dispatch trace" },
    { "RELTRC", DBG_RELTRC, "A342: MMU/relocation cameras - forensic; off by default" },
    { NULL }
    };

DEVICE cpu_dev = {
    "CPU", &cpu_unit, cpu_reg, cpu_mod,
    1, 8, 22, 2, 8, 16,
    &cpu_ex, &cpu_dep, &cpu_reset,
    &cpu_boot, NULL, NULL,
    NULL, DEV_DYNM | DEV_DEBUG, 0,               /* A208d v3: + DEV_DEBUG - the
                                                           flag-less cpu_dev silently
                                                           rejected "set cpu debug=
                                                           DISPATCH" (the dctrl stayed
                                                           0 = zero dispatch traces in
                                                           ReproKH_110 while the takes
                                                           were live!) */
    cpu_debug, &cpu_set_size, NULL,
    &cpu_help, NULL, NULL, &cpu_description,
    cpu_breakpoints
    };

t_value pdp11_pc_value (void)
{
return (t_value)PC;
}

t_stat sim_instr (void)
{
int abortval, i;
volatile int32 trapea;                                  /* used by setjmp */
InstHistory *hst_ent = NULL;

sim_vm_pc_value = &pdp11_pc_value;

/* Restore register state

        1. PSW components
        2. Active register file based on PSW<rs>
        3. Active stack pointer based on PSW<cm>
        4. Memory management control flags
        5. Interrupt system
*/

reason = build_dib_tab ();                              /* build, chk dib_tab */
if (reason != SCPE_OK)
    return reason;
if (MEMSIZE >= (cpu_tab[cpu_model].maxm - IOPAGESIZE))  /* mem size >= max - io page? */
    MEMSIZE = cpu_tab[cpu_model].maxm - IOPAGESIZE;     /* max - io page */
cpu_type = 1u << cpu_model;                             /* reset type mask */
cpu_bme = (MMR3 & MMR3_BME) && (cpu_opt & OPT_UBM);     /* map enabled? */
PC = saved_PC;
put_PSW (PSW, 0);                                       /* set PSW, call calc_xs */
for (i = 0; i < 6; i++)
    R[i] = REGFILE[i][rs];
SP = STACKFILE[cm];
isenable = calc_is (cm);
dsenable = calc_ds (cm);
put_PIRQ (PIRQ);                                        /* rewrite PIRQ */
STKLIM = STKLIM & STKLIM_RW;                            /* clean up STKLIM */
MMR0 = MMR0 & ~MMR0_IC;                                 /* usually off */

trap_req = calc_ints (ipl, trap_req);                   /* upd int req */
trapea = 0;
reason = 0;

/* Abort handling

   If an abort occurs in memory management or memory access, the lower
   level routine executes a longjmp to this area OUTSIDE the main
   simulation loop.  The longjmp specifies a trap mask which is OR'd
   into the trap_req register.  Simulation then resumes at the fetch
   phase, and the trap is sprung.

   Aborts which occur within a trap sequence (trapea != 0) require
   special handling.  If the abort occured on the stack pushes, and
   the mode (encoded in trapea) is kernel, an "emergency" kernel
   stack is created at 4, and a red zone stack trap taken.

   All variables used in setjmp processing, or assumed to be valid
   after setjmp, must be volatile or global.
*/

abortval = setjmp (save_env);                           /* set abort hdlr */
if (abortval == ABRT_BKPT) {
    /* Breakpoint encountered.  */
    reason = STOP_IBKPT;
    /* Print a message reporting the type and address if it is not a
       plain virtual PC (instruction execution) breakpoint.  */
    if (sim_brk_match_type != BPT_PCVIR)
        sim_messagef (reason, "\r\n%s", sim_brk_message());
    /* Restore the PC and sim_interval. */
    PC = inst_pc;
    sim_interval = saved_sim_interval;
    /* Restore PSW and the broken-out condition code values, provided
       FPD is not currently set.  If it is, that means the instruction
       is interruptible and breakpoints are treated as continuation
       rather than replay.  */
    if (!fpd) {
        PSW = inst_psw;
        put_PSW (inst_psw, 0);
        }
    /* Undo register changes. */
    while (reg_mods) {
        int rnum = reg_mods & 7;
        int delta = (reg_mods >> 3) & 037;
        reg_mods >>= 8;
        if (delta & 020)                                /* negative delta */
            delta = -(-delta & 037);                    /* get signed value */
        if (rnum != 7)
            R[rnum] -= delta;
        }
    }
else {
    if (abortval != 0) {
#ifdef HSC
        /* A261b: THE ABORT-SITE WITNESS.  The per-function hsc_nxm_note
           calls (ReadE/ReadW/P*) missed the SDI crash (vec=4 pc_was=412
           printed NO witness across gens 135-137), which means the
           ABORT(TRAP_NXM) came from a module those calls don't cover.
           This fires for EVERY abort, no matter who longjmp'd: name the
           trap class + the PC/inst_pc at the abort.  If abortval has the
           NXM bit, we finally see WHICH abort raised it. */
        if (abortval & TRAP_NXM) {
            extern DEVICE pio_dev;
            sim_debug (0x0002, &pio_dev,
                "A261b: ABORT-NXM pc=%o inst_pc=%o abortval=%o trapea=%o\n",
                PC, (unsigned) inst_pc, abortval, trapea);
            }
#endif
        trap_req = trap_req | abortval;                 /* or in trap flag */
        if ((trapea > 0) && stop_vecabort)
            reason = STOP_VECABORT;
        if ((trapea < 0) &&                             /* stack push abort? */
            (CPUT (STOP_STKA) || stop_spabort))
            reason = STOP_SPABORT;
        if (trapea == ~MD_KER) {                        /* kernel stk abort? */
            trap_req = trap_req & ~trap_clear[TRAP_RED];/* clear all traps */
            setTRAP (TRAP_RED);                         /* set red stack trap */
            setCPUERR (CPUE_RED);
            STACKFILE[MD_KER] = 4;
            if (cm == MD_KER)
                SP = 4;
            }
        }
    }

/* Main instruction fetch/decode loop

   Check for traps or interrupts.  If trap, locate the vector and check
   for stop condition.  If interrupt, locate the vector.
*/

while (reason == 0)  {

    int32 IR, srcspec, srcreg, dstspec, dstreg;
    int32 src, src2, dst, ea;
    int32 i, t, sign, oldrs, trapnum;

    if (cpu_astop) {
        cpu_astop = 0;
        reason = SCPE_STOP;
        break;
        }

    AIO_CHECK_EVENT;
    if (sim_interval <= 0) {                            /* intv cnt expired? */
        /* Make sure all intermediate state is visible in simh registers */
        PSW = get_PSW ();
        for (i = 0; i < 6; i++)
            REGFILE[i][rs] = R[i];
        STACKFILE[cm] = SP;
        saved_PC = PC & 0177777;
        pcq_r->qptr = pcq_p;                            /* update pc q ptr */
        set_r_display (rs, cm);

        reason = sim_process_event ();                  /* process events */

        /* restore simh register contents into running variables */
        PC = saved_PC;
        put_PSW (PSW, 0);                               /* set PSW, call calc_xs */
        for (i = 0; i < 6; i++)
            R[i] = REGFILE[i][rs];
        SP = STACKFILE[cm];
        isenable = calc_is (cm);
        dsenable = calc_ds (cm);
        put_PIRQ (PIRQ);                                /* rewrite PIRQ */
        STKLIM = STKLIM & STKLIM_RW;                    /* clean up STKLIM */
        MMR0 = MMR0 | MMR0_IC;                          /* usually on */

        trap_req = calc_ints (ipl, trap_req);           /* recalc int req */
        continue;
        }                                               /* end if sim_interval */

#ifdef HSC
    /* A288: THE PARK-TIME FAULT DUMP (Dana's OCP-fault-code reframe,
       svc.txt 8.3.1).  The service manual's code-31 drilldown says the
       REASON for a control-program init crash lives in UPAR7 (17777656)
       bits 8-11, with UPAR1/UPAR2 holding an NXM failing address - and
       the kernel PAR set at 17777640 is APRFILE[0..15] (PAR in the high
       half; APR_rd uses idx&017, PAR = >>16).  So UPARn = (APRFILE[n]
       >> 16) & 07777.  TRIGGER: the manual's own condition - whenever
       UPAR7 bits 8-11 are non-zero (a fault reason has been recorded).
       Dump the whole row once per distinct reason value, so a reboot
       that records a new reason reports again.  This fires wherever the
       FW parks (ROM ERRDISP or an exec-side blink loop); it does NOT
       depend on the park PC, which is invisible when the loop is pure
       I/O polling (no trap dispatch, no memory access). */
    {
        int32 u7 = (APRFILE[7] >> 16) & 07777;
        int32 reason31 = (u7 >> 8) & 017;               /* bits 8-11 */
        static int32 hsc_last_reason = -1;
        if (reason31 != 0 && reason31 != hsc_last_reason) {
            extern DEVICE pio_dev;
            int32 u1 = (APRFILE[1] >> 16) & 07777;
            int32 u2 = (APRFILE[2] >> 16) & 07777;
            static const char *r31[] = {
                "ok/none", "NXM", "illegal-inst", "parity-trap",
                "level-7-int", "MMU-trap", "software-crash", "K.ci-host-reset" };
            const char *rtxt = (reason31 < 8) ? r31[reason31] : "user-reboot?";
            hsc_last_reason = reason31;
            sim_debug (0x0002, &pio_dev,
                "A288: FAULT REASON at pc=%o  UPAR7=%o (bits8-11=%o=%s)\n",
                (unsigned) PC, u7, reason31, rtxt);
            sim_debug (0x0002, &pio_dev,
                "A288: UPAR row = %o %o %o %o %o %o %o %o\n",
                (APRFILE[0]>>16)&07777, (APRFILE[1]>>16)&07777,
                (APRFILE[2]>>16)&07777, (APRFILE[3]>>16)&07777,
                (APRFILE[4]>>16)&07777, (APRFILE[5]>>16)&07777,
                (APRFILE[6]>>16)&07777, u7);
            if (reason31 == 1) {                        /* NXM: full address */
                sim_debug (0x0002, &pio_dev,
                    "A288: NXM failing address = %o (high 6 bits %o, low 16 %o)\n",
                    ((u2 & 0377) << 16) | u1, u2 & 0377, u1);
                }
            }
        }
#endif

    /* A370 (gen-303 DIAGNOSTIC): THE TAKE-CHAIN WITNESS.  The gen-302
       film: the bell raised at ipl 0 (PSW 140001 filmed in the wait),
       calc_ints called at the fire, the loop head checks trap_req
       EVERY iteration - and STILL zero dispatches.  Film the chain
       itself: while the KCI bit pends, print the loop-head state
       (ipl, the bit, trap_req) every 64th pass - the exact link that
       breaks gets named (the bit cleared by something between? the
       flag never set? the check never reached?). */
    if ((int_req[7] & (1u << 12)) && sim_log && ((a370_chain & 077) == 0))
        fprintf (sim_log, "A370: chain ipl=%d KCIbit=1 trap_req=%o pc=%o\n",
            ipl, trap_req, (uint16) PC);
    if (int_req[7] & (1u << 12))
        a370_chain++;
    if (trap_req) {                                     /* check traps, ints */
        trapea = 0;                                     /* assume srch fails */
        if ((t = trap_req & TRAP_ALL)) {                /* if a trap */
            for (trapnum = 0; trapnum < TRAP_V_MAX; trapnum++) {
                if ((t >> trapnum) & 1) {               /* trap set? */
                    trapea = trap_vec[trapnum];         /* get vec, clr */
                    trap_req = trap_req & ~trap_clear[trapnum];
                    if ((stop_trap >> trapnum) & 1)     /* stop on trap? */
                        reason = trapnum + 1;
                    break;
                    }                                   /* end if t & 1 */
                }                                       /* end for */
            }                                           /* end if t */
        else {
            trapea = get_vector (ipl);                  /* get int vector */
            trapnum = TRAP_V_MAX;                       /* defang stk trap */
            }                                           /* end else t */
        if (trapea == 0) {                             /* nothing to do? */
            trap_req = calc_ints (ipl, 0);             /* recalculate */
            continue;                                   /* back to fetch */
            }                                           /* end if trapea */
#ifdef HSC
        /* A340 (gen-259 CAMERA): THE TRAP/ABORT DISPATCH WITNESS.  The
           gen-258 boot died in the loader's NMA/window test: a trap at
           pc 12226 pushed [PS=344, PC=12230] and landed on the DEFAULT
           handler (01066) -> R0=21 -> the OCP blink - and NO witness
           printed (the A261 NXM class prints exist, but this trap was a
           SILENT class: odd-address or MMU-fault abort).  This camera
           names EVERY trap dispatch: the vector, the class (trapnum, or
           'dev' for a device interrupt), the interrupted PC, the PSW,
           and the pushed pair.  Zero behavior change. */
        if (sim_log)
            fprintf (sim_log,
                "A340: trap dispatch vec=%o cls=%s pc=%o PSW=%06o sp=%o (trap_req=%o ipl=%o)\n",
                trapea,
                (trapnum < TRAP_V_MAX) ? "trap" : "dev",
                (unsigned) PC, PSW & 0177777, (unsigned) SP, trap_req, ipl);
#endif

/* Process a trap or interrupt

   1. Exit wait state
   2. Save the current SP and PSW
   3. Read the new PC, new PSW from trapea, kernel data space
   4. Get the mode and stack selected by the new PSW
   5. Push the old PC and PSW on the new stack
   6. Update SP, PSW, and PC
   7. If not stack overflow, check for stack overflow

   If the MMU registers are not frozen, the 11/45 and 11/70 will
   also clear MMR1 and store the trap vector in MMR2, <except>
   for the four instruction traps (EMT, TRAP, IOT, BPT).
*/

        wait_state = 0;                                 /* exit wait state */
#ifdef HSC
{                                                       /* A208d: THE TRAP/VECTOR
                                                           DISPATCH TRACE.  Gen 60
                                                           HALTed the FW at PC
                                                           025734 (the power-fail-
                                                           style dump path: TSTB
                                                           @#7520 ... MOV @#177572,
                                                           @#13742 = the KW clock
                                                           save) with no visible
                                                           route - the exec's
                                                           report stamped 13400
                                                           (36202) then EMT 66,
                                                           then SOMETHING vectored
                                                           there.  Print every
                                                           trap/interrupt DISPATCH
                                                           (the vector + the trap
                                                           class) so the next gen
                                                           names the road to the
                                                           halt.  trapnum < 
                                                           TRAP_V_MAX = a trap
                                                           (red/yel/nxm/par/emt/
                                                           iot/...); TRAP_V_MAX = 
                                                           an interrupt via 
                                                           get_vector.  Volume: a
                                                           few lines/boot - the
                                                           traps are rare and the
                                                           takes are A208b-traced. */
        sim_debug (DBG_DISPATCH, &cpu_dev, "A208d: dispatch vec=%o trapnum=%d ipl=%d pc_was=%o\n",
                    trapea, trapnum, ipl, PC);
/* A364 (gen-294 CAMERA): THE EMT-74 DISPATCH DETAIL.  The gen-292/293
   films: CIMGR's caller ends at 036456 = EMT 74 (R0=1, R1=167440,
   R2=176) and the boot blinks ~210 ticks later with no window traffic.
   The park's vec-30 (new PC 01066, PSW 0340) decodes as MOV #21,R0 /
   MTPS #340 / BIC #1,@#177572 (clock off!) / MOV @#173026,R2 (ROM
   data) - an ABORT-shaped handler, suggesting vec 30 may already be
   re-vectored to the error path by the EMT-74 moment... but the park
   cannot be trusted (vectors get re-planted; the post-failure state).
   Key the ONE dispatch (pc_was = 036460 = the EMT's advanced PC) and
   print: the EMT word itself (raw M[] - the directive's code byte),
   the LIVE vec-30 cells (the handler this trap actually entered), and
   the registers.  Zero dereferences through the memory layer. */
        if ((trapea == 030) && (((uint32) PC & 0177777) == 036460) && sim_log)
            fprintf (sim_log, "A364: EMT74 dispatch IR=%06o vec30=(%06o,%06o) R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
                (unsigned) (M[((uint32) PC - 2) >> 1] & 0177777),
                (unsigned) (M[030] & 0177777),
                (unsigned) (M[032] & 0177777),
                (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
                (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
                (unsigned) R[6]);
/* A365 (gen-295 CAMERA): THE EMT-14 DISPATCHES + THE HANDLER'S OWN
   CODE.  The gen-294 film: the loader loop (the 44xxx runtime land)
   calls EMT 14 ~109 times (R1=20476 the DPB, R2 = block sizes 1000-
   12000, R3=20734) BEFORE CIMGR's EMT 74 - and the live vec-30 =
   (01066,01066) at the EMT-74.  TWO READINGS of the 01066 handler
   (MOV #21,R0 / MTPS #340 / BIC #1,@#177572 = clock off / MOV
   @#173026,R2 = ROM data): (a) the ABORT/error exit - the blink
   decided before the caller; (b) the EMT DISPATCHER ITSELF (IPL
   raised + clock stopped while it works - exactly what a dispatcher
   wants!).  If (b), all 109 EMT-14s reached real service and the
   failure is DOWNSTREAM of the loader.  Settle it: print the vec-30
   cells at the loader's EMT-14 dispatch site too, and film the
   handler's own fetches (01066-0120, the code survives at the park)
   with registers - the handler's behavior per EMT code names it. */
        if ((trapea == 030) && (((uint32) PC & 0177777) == 044130) && sim_log)
            fprintf (sim_log, "A365: EMT14 dispatch IR=%06o vec30=(%06o,%06o) R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
                (unsigned) (M[((uint32) PC - 2) >> 1] & 0177777),
                (unsigned) (M[030] & 0177777),
                (unsigned) (M[032] & 0177777),
                (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
                (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
                (unsigned) R[6]);
}
#endif
        STACKFILE[cm] = SP;
        PSW = get_PSW ();                               /* assemble PSW */
        oldrs = rs;
        if ((CPUT (HAS_MMTR)) && (update_MM)) {         /* 45,70, not frozen? */
            MMR1 = 0;                                   /* clear MMR1 */
            if (trap_load_mmr2[trapnum])                /* load MMR2? */
                MMR2 = trapea;                          /* save vector */
            }
        src = ReadCW (trapea | calc_ds (MD_KER));       /* new PC */
        src2 = ReadCW ((trapea + 2) | calc_ds (MD_KER)); /* new PSW */
#ifdef HSC
        /* A366 (gen-297 CAMERA): THE REAL VECTOR + THE FOLLOW-CAMERA.
           The trap's own vector read goes through ReadCW + the KERNEL
           D-MAP - the raw M[030]/M[032] cells (what A364/A365 printed)
           can DIFFER from the translated words the CPU actually uses.
           The gen-296 film: 324 EMT-14 dispatches through
           "vec30=(01066,01066)" yet ZERO fetches at VA 01066-01120
           (the range-FIXED camera, still vacuous) - the handler
           executes at the TRANSLATED pc.  Print both pairs; arm
           hsc_emt_hpc with the real entry so the fetch camera (at the
           A365 site) can follow it. */
        if ((trapea == 030) &&
            ((((uint32) PC & 0177777) == 044130) ||
             (((uint32) PC & 0177777) == 036460)) && sim_log)
            fprintf (sim_log, "A366: EMT real-vec=(%06o,%06o) raw=(%06o,%06o) pc_was=%o\n",
                (unsigned) (src & 0177777), (unsigned) (src2 & 0177777),
                (unsigned) (M[030] & 0177777), (unsigned) (M[032] & 0177777),
                (uint16) PC);
        if (trapea == 030)
            hsc_emt_hpc = (uint16) src;
#endif
        t = (src2 >> PSW_V_CM) & 03;                    /* new cm */
        trapea = ~t;                                    /* flag pushes */
        WriteCW (PSW, ((STACKFILE[t] - 2) & 0177777) | calc_ds (t));
        WriteCW (PC, ((STACKFILE[t] - 4) & 0177777) | calc_ds (t));
        trapea = 0;                                     /* clear trap flag */
        src2 = (src2 & ~PSW_PM) | (cm << PSW_V_PM);     /* insert prv mode */
        put_PSW (src2, 0);                              /* call calc_is,ds */
        if (rs != oldrs) {                              /* if rs chg, swap */
            for (i = 0; i < 6; i++) {
                REGFILE[i][oldrs] = R[i];
                R[i] = REGFILE[i][rs];
                }
            }
        SP = (STACKFILE[cm] - 4) & 0177777;             /* update SP, PC */
        isenable = calc_is (cm);
        dsenable = calc_ds (cm);
        trap_req = calc_ints (ipl, trap_req);
        JMP_PC (src);
        if ((cm == MD_KER) && (SP < (STKLIM + STKL_Y)) &&
            (trapnum != TRAP_V_RED) && (trapnum != TRAP_V_YEL))
            set_stack_trap (SP);
        continue;                                       /* end if traps */
        }

/* Fetch and decode next instruction */

    if (tbit)
        setTRAP (TRAP_TRC);
    if (wait_state) {                                   /* wait state? */
        sim_idle (TMR_CLK, TRUE);
        continue;
        }

    reg_mods = 0;
    inst_pc = PC;
#ifdef HSC
    /* A290: THE CMSPLIT WITNESS (sublbi_loader 0144404-0144462).  The FW's
       control-memory block builder/clearer: RM1 = block size (halved via
       ASR), R2 = block start (WADR), then it clears the upper half 2 words
       per iteration while R1 >= 0 (BPL at 0144462).  The crash walk reads CM
       155774 = free-fill because CMSPLIT's clear stopped at ~155752, short of
       the structure's true end.  Log the ENTRY (R1 size, R2 start) and the
       LOOP EXIT (final R1/R2/R3) so we see whether the size we hand it is
       short (Dana's build/size hypothesis) or R2 (the window retarget) is
       off.  One line each per invocation - gate on the exact pcs. */
    if ((uint16) inst_pc == 0144404 || (uint16) inst_pc == 0144442) {
        extern DEVICE pio_dev;
        sim_debug (0x0002, &pio_dev,
            "A290: CMSPLIT entry pc=%o R1(size)=%o R2(start)=%o R3=%o\n",
            (unsigned)(uint16) inst_pc, R[1], R[2], R[3]);
        }
    else if ((uint16) inst_pc == 0144462) {
        extern DEVICE pio_dev;
        sim_debug (0x0002, &pio_dev,
            "A290: CMSPLIT loop R1(counter)=%o R2(wadr)=%o R3(winVA)=%o\n",
            R[1], R[2], R[3]);
        }
    else if ((uint16) inst_pc == 0144464) {
        extern DEVICE pio_dev;                          /* A301: the CMSPLIT epilogue
                                                           (ADD #TSKPRO2,SP) - executed
                                                           ONCE after the clear loop; R3
                                                           still holds the last-cleared
                                                           window VA.  Zero the rest of
                                                           that window page so the EVTGO
                                                           wake-walk finds no boot
                                                           residue (EXPERIMENT, see
                                                           hsc70_pio.c). */
        extern void a301_flush_clear_tail (void);
        sim_debug (0x0002, &pio_dev,
            "A290: CMSPLIT exit R3(winVA)=%o R2(wadr)=%o\n", R[3], R[2]);
        a301_flush_clear_tail ();
        }
    else if ((uint16) inst_pc == 0144452) {
        extern DEVICE pio_dev;                          /* A293: the CLEAR loop head -
                                                           log R3 (first cell) once per
                                                           invocation so the cleared SPAN
                                                           (R3 start + R1 iters) is visible
                                                           even when entered at 144442. */
        sim_debug (0x0002, &pio_dev,
            "A293: clearR3 start R1=%o R3=%o R2(wadr)=%o\n",
            R[1], R[3], R[2]);
        }
    /* A298: THE FULL CRASH-PASS TRACE.  A297's dedup hid R3 changes and
       invariant (R1,R4) pcs - gen173 showed the crash pass loses R3
       (11450 -> 43066) and reappears at pc=0376 (the EMT-46 carry path)
       with R4=161034/R1=160200 via dedup-invisible frames.  Arm a 512-line
       RAW pass trace at each SRV$EVTSCAN entry (0352): every pc in the
       0340-0502 window is logged with R1/R3/R4/R5/PSW/SP until the budget
       ends; plus gates on 0430/0440 forever, and a global EMT 4/46/60
       opcode gate (any pc, 256 lines total) so the handler-set system-wide
       is visible. */
    {
        static int a298_armed = 0;
        extern DEVICE pio_dev;
        extern int32 relocC (int32 va, int32 sw);
        if ((uint16) inst_pc == 0352 && a298_armed == 0) {
            a298_armed = 512;
            sim_debug (0x0002, &pio_dev, "A298: PASS-TRACE ARMED\n");
            }
        /* A320: the A298 phantom-IR probe (a ReadE of the not-yet-fetched
           opcode EVERY instruction, cache-masked but a real PM-bus work +
           MIR-trace echo) and its EMT gate are RETIRED with the EVTSCAN
           crash hunt.  The pass-trace and flow gates below remain. */
        if (a298_armed > 0 && (uint16) inst_pc >= 0340 &&
            (uint16) inst_pc <= 0502) {
            if (--a298_armed == 0)
                sim_debug (0x0002, &pio_dev, "A298: PASS-TRACE BUDGET SPENT\n");
            sim_debug (0x0002, &pio_dev,
                "A298: pc=%o R1=%o R3=%o R4=%o R5=%o SP=%o PSW=%o\n",
                (unsigned)(uint16) inst_pc, R[1], R[3], R[4], R[5], SP, PSW);
            }
        else if ((uint16) inst_pc == 0430 || (uint16) inst_pc == 0440)
            sim_debug (0x0002, &pio_dev,
                "A298: flow pc=%o R1=%o R3=%o R4=%o PSW=%o SP=%o\n",
                (unsigned)(uint16) inst_pc, R[1], R[3], R[4], PSW, SP);
        }
    /* A304: THE DISPATCH-PAIR CENSUS.  The interlock protocol (cimgr
       27342 decode: BIS #1/NEG/BVS spin) requires R1 at the EMT dispatch
       to be an even CM-bound cell pointer; every crash flavor violates
       it.  Log EVERY SRV$EVTSCAN/EVTGO dispatch (forward EMT 46 @ 0370,
       backward EMT 60 @ 0420/0422) with R1/R3/R4 and the TWO CELLS of
       the pair just matched ((R4-4)/name, (R4-2)/mask via the task's
       UD map), uncapped.  READ: are healthy dispatches always even-name
       (metal semantics) and does only the doomed one break?  Budget:
       uncapped but intrinsically bounded (a dispatch per event). */
    if ((uint16) inst_pc == 00370 || (uint16) inst_pc == 00420 ||
        (uint16) inst_pc == 00422) {
        extern DEVICE pio_dev;
        extern int32 relocC (int32 va, int32 sw);
        int32 pa4 = relocC ((R[4] - 4) & 077777, SWMASK ('U') | SWMASK ('T'));
        int32 name = -1, mask = -1;
        if (pa4 < 017777777) {
            name = RdxMemW (M, (pa4) & 017777777);
            mask = RdxMemW (M, (pa4 + 2) & 017777777);
            }
        sim_debug (0x0002, &pio_dev,
            "A304: dispatch pc=%o R1=%o R3=%o R4=%o pair=[%o,%o] R5=%o SP=%o PSW=%o\n",
            (unsigned)(uint16) inst_pc, R[1], R[3], R[4], name, mask, R[5],
            SP, PSW);
        }
    /* A300: GATED BREAK AT THE ABUSE POINT.  Halt the emulator to the
       simh console the instant the exec helper at 011770 is about to
       dereference the poisoned event name R1=031463 (with the doomed
       frame's R3=043066) - i.e. one instruction ahead of the odd abort.
       The console lands BEFORE the warp, so the 'set cpu history=512'
       ring, registers, stacks and the saved-context trail are all live
       for interactive digging ('show cpu history', 'examine ...').
       The exact signature stops only the real abuse; other tasks that
       happen to run code at VA 11770 with a sane R1 sail on. */
    if ((uint16) inst_pc == 011770 && R[1] == 031463 && R[3] == 043066)
        ABORT (ABRT_BKPT);
    /* A297: THE EVTSCAN TRAJECTORY.  SRV$EVTSCAN (SERVER task, pcs
       0352-0470): forward scan reads (name,mask) pairs at R4 from
       EX$P7174 until name==0 (BEQ $426), EMT 46 per BIT match; a
       carry-set EMT-46 return falls into the backward EMT-60 pass
       (0400-0416) which walks R4 back down to 7174.  Gen172: the crash
       backward pass entered with R4=161xxx (the CM window aperture), yet
       A296 shows the task's UD mapping of 07174 -> PA 673174 holding a
       POPULATED table with a 0 terminator at pair 4.  A forward scan in
       a stable map cannot pass that terminator - so the map or the cells
       changed between the passes.  Log each EVTSCAN pc with R1/R3/R4/R5,
       PSW, MMR3 and the UD translation of the current R4, deduped on
       (R4|R1 change) and rate-limited at 128 lines per pc to cap spam;
       a suppressed-count line fires at the limit. */
    {
        static const int16 a297_pc[] = {
            0352, 0354, 0360, 0362, 0364, 0366, 0370, 0372, 0374, 0376,
            0400, 0402, 0406, 0420, 0422, 0426, 0432, 0436, 0442, 0470 };
        #define A297_N    20
        #define A297_MAX 128
        static int32 a297_lastr4[A297_N];
        static int32 a297_lastr1[A297_N];
        static int32 a297_count[A297_N];
        int k;
        for (k = 0; k < A297_N; k++) {
            if ((uint16) inst_pc != (uint16) a297_pc[k])
                continue;
            {
                extern DEVICE pio_dev;
                extern int32 relocC (int32 va, int32 sw);
                extern int32 MMR3;
                int32 r4pa = relocC (R[4] & 077777, SWMASK ('U') | SWMASK ('T'));
                if (R[4] == a297_lastr4[k] && R[1] == a297_lastr1[k])
                    break;
                a297_lastr4[k] = R[4];
                a297_lastr1[k] = R[1];
                if (a297_count[k] == A297_MAX) {
                    sim_debug (0x0002, &pio_dev,
                        "A297: pc=%o RATE-LIMITED (lastlog R4=%o)\n",
                        (unsigned)(uint16) inst_pc, R[4]);
                    a297_count[k]++;
                    break;
                    }
                if (++a297_count[k] > A297_MAX)
                    break;
                sim_debug (0x0002, &pio_dev,
                    "A297: pc=%o R1=%o R3=%o R4=%o R4UDpa=%o PSW=%o MMR3=%o SP=%o\n",
                    (unsigned)(uint16) inst_pc, R[1], R[3], R[4], r4pa,
                    PSW, MMR3, SP);
                }
            break;
            }
        }
#endif

    /* Save PSW also because condition codes need to be preserved.  We
       just save the whole PSW because that is sufficient.  If
       restoring is needed, both the PSW and the components that need
       to be restored are handled explicitly.  */
    inst_psw = get_PSW ();
    saved_sim_interval = sim_interval;
    if (BPT_SUMM_PC) {                                  /* possible breakpoint */
        t_addr pa = relocC (PC, 0);                     /* relocate PC */
        if (sim_brk_test (PC, BPT_PCVIR) ||             /* Normal PC breakpoint? */
            sim_brk_test (pa, BPT_PCPHY))               /* Physical Address breakpoint? */
            ABORT (ABRT_BKPT);                          /* stop simulation */
        }

    if (update_MM) {                                    /* if mm not frozen */
        MMR1 = 0;
        MMR2 = PC;
        }
#ifdef HSC
    {   extern int32 hsc_cch_fetch;                     /* A308v2 -> A320: hsc_mem.c's cache layer */
        extern int32 hsc_cch_probe;
        extern int32 hsc_cch_pend;
        hsc_cch_fetch = 1;                              /* the I-stream consume TAG (ring-only
                                                           in V1: fetch consumes RECORD) */
        hsc_cch_probe = 0;                              /* A320: the longjmp-out safety - the
                                                           examine/deposit probe wrap can be
                                                           aborted past its restore inside the
                                                           memory layer; the loop re-arms it */
        hsc_cch_pend = 0;                               /* A321b: same discipline for the mode-27
                                                           immediate latch - a fault between
                                                           Getea and the operand read must not
                                                           leak the tag into the next word */
        }
#endif
    IR = ReadE (PC | isenable);                         /* fetch instruction */
#ifdef HSC
    /* A341 (gen-259 CAMERA): THE 12200-12240 WINDOW - the loader's
       NMA/window-test land (the gen-258 death site: the PIOCSR INMA
       walk at 12220-12224, the probe at 12226 whose trap pushed
       [344,12230], the vector plants at 12066/12216).  Prints the
       already-fetched IR (no extra reference - cameras are free) so
       the exact probe instruction at 12226 is on film. */
    if (sim_log && ((uint16) inst_pc >= 012200) && ((uint16) inst_pc <= 012240))
        fprintf (sim_log, "A341: fetch pc=%o IR=%06o SP=%o R3=%o R4=%o R5=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[6], (unsigned) R[3], (unsigned) R[4], (unsigned) R[5]);
#endif
#ifdef HSC
    /* A352b (gen-277 CAMERA): THE WCS HANDSHAKE LOOP.  INIKLD
       040420-040464 (the file, verified against the gen-267-era banked
       pcs): MOV #5,R3 / JSR @#043606 the waiter / CMP R5,(R4) / BEQ
       040464; MOV #0702,R3 the slow storm / JSR / CMP R5,(R4) at
       040456.  The gen-275 trap caught the FW seeding 177752 at va
       060012 from pc 040456; the gen-276 echo (000026) did not
       satisfy it.  Film the loop: R4 = the CMP's cell, R5 = the
       derived expectation, the next pc after 040460 names the branch
       outcome (040464 pass / 040462 retry). */
    if (sim_log &&
        (((uint16) inst_pc >= 040400) && ((uint16) inst_pc <= 040470)))
        fprintf (sim_log, "A352b: shake pc=%o IR=%06o SP=%o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[6], (unsigned) R[0], (unsigned) R[1],
            (unsigned) R[2], (unsigned) R[3], (unsigned) R[4], (unsigned) R[5]);
#endif
#ifdef HSC
    /* A354 (gen-279 CAMERA): THE WINDOW STUB.  The gen-278 film: the
       65,536x poll of the identity cells executes FROM THE WINDOW
       ITSELF - pcs 020006/020012 reading [020010]=0o177600 and
       [020014]=0o177 - the satellite-side stub (in the window's CM
       view) spinning until the module-structure cells get filled.
       The KG grammar (hsc_kg.h): KG$TLK/SLT/TYP/VRS(=0o44, the
       microcode version - the banked "KH+044 >= 2.44 K.ci"
       candidate); the old A202 note: the FW builder's 0o26-strided
       table across the same low-CM region.  Film the stub's own
       instruction stream (fetches 020000-020030) - its compare
       constants state the demanded identity values directly. */
    if (sim_log &&
        (((uint16) inst_pc >= 020000) && ((uint16) inst_pc <= 020030)))
        fprintf (sim_log, "A354: stub pc=%o IR=%06o SP=%o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[6], (unsigned) R[0], (unsigned) R[1],
            (unsigned) R[2], (unsigned) R[3], (unsigned) R[4], (unsigned) R[5]);
    /* A355 (gen-280 cut): THE SATELLITE QUANTUM.  The stub at 020000
       IS the satellite's own code (the K.ci's size probe: MOV (R2),R3
       / ASR R3 x2 / BIC [020010-imm],R3 / BIC [02014-imm],R4 /
       ADD R3,R4 / RTS - hand-verified from the gen-279 IRs; the
       "polled identity cells" were the BIC immediates, fetched once
       per loop iteration).  On real hardware the K.ci's processor
       runs this IN PARALLEL with the J-11; our sim runs it on the
       J-11 with the satellite's C-side service (the KG/KH queue
       machinery) starved.  The gen-279 accident PROVED the
       starvation: the A353 trap's extra PReadW (the CM read path's
       kg_poll side effect) doubled the service and the WCS download
       STARTED (+101 boot reads, +5 KINI, the film doubled) - yet
       still timed out.  The principled fix: one service quantum per
       stub-loop iteration, at the loop head - the same idiom the CM
       read path itself uses (kg_poll(pa,300)).  Falsifiable
       (gen-280): the 65K spin COLLAPSES (the loop exits on
       progress, not timeout), the download completes, the blink
       verdict moves. */
    if ((uint16) inst_pc == 020000) {
        extern void kh_quantum (void);                  /* A355 v2: the K.ci's REAL
                                                           queue doors (hsc_kh.c) - v1's
                                                           window address fell through
                                                           kh_poll's entire chain */
        kh_quantum ();
        }
#endif
#ifdef HSC
    /* A348 (gen-273 CAMERA): THE LOAD ABORT LANDS - THE ERROR CLASS +
       THE BOUND CHECK.  The gen-272 film (fl lane) + the parked RAM:
       EXEC.INI loads sector-by-sector at PM 044000 (LBN 77 onward,
       MADR-DMA byte-exact in RAM - the cache/DMA path exonerated
       twice), EXEC RUNS (the A347 "land" = EXEC's arriving image; it
       rebuilds per boot because it IS the file), the loader probes the
       next files' headers (SUBLBI LBN 139, HSCODT LBN 154 - the
       track-4/5 single-sector reads), then the FW's own driver raises
       an error: force-ints from pcs 041236/042724 (INIKLD's driver
       land, the CONSEQUENCE not the cause), the error dispatcher at
       041212-041244 (CMPB #15/#16,R4 - error-class counters at
       044237/044240/044241), the error report at 041264 (R1=[0412],
       R4=[0410] - THE ERROR CODE CELLS - then the ROM service JSR),
       and the 042660 land's bound check: JSR @#041754 / BCC /
       SUB #6,R3 / CMP (R3),#156000 / BGT 042710 - a backward walk of
       6-byte entries below 043704 demanding <= 0o156000 (the manual's
       fault-22 "below address 00160000" family).  The failing cells
       are zeroed post-mortem at the park - film them in flight: the
       041264 fetch prints R4 = the class, R1 = the arg; the 042732
       fetch prints R3 = the offending entry.  */
    if (sim_log &&
        ((((uint16) inst_pc >= 041200) && ((uint16) inst_pc <= 041330)) ||
         (((uint16) inst_pc >= 042600) && ((uint16) inst_pc <= 042770))))
        fprintf (sim_log, "A348: abort pc=%o IR=%06o SP=%o R0=%o R1=%o R2=%o R3=%o R4=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[6], (unsigned) R[0], (unsigned) R[1],
            (unsigned) R[2], (unsigned) R[3], (unsigned) R[4]);
#endif
#ifdef HSC
    /* A347 (gen-271 CAMERA): THE EMT-14 LOADER LAND - THE VERSION GATE.
       The gen-270 film + the parked-sim RAM dump: after the staging payoff
       (RTI-launched service at 031636) the FW runs the second K-walk (all
       nine slots, consumes on 1-2 - filmed) and then the loader service in
       a RUNTIME-BUILT land at 044060+ (INIKLD.INI's file tail is zero
       padding there - the land is constructed before use; dump it from a
       parked sim, pdp11dis at base 044060).  The law on film-in-parked:
       MOV 2(R3),R4 = the module descriptor; BIT #40,22(R4) = "carries a
       version stamp"; MOV 44(R4),R1 = the stamp cell pointer; CMP #177771,
       (R1) = THE GATE (~6 = the OLBV8N-shaped stamp, the manual's fault-26
       version-mismatch class); BNE 044312 = the error path (the blink's
       R0=26).  The boot media carries ALL 78 files incl. the .WCS
       downloads (KCIFC2.WCS = the K.ci microcode, verified identical to
       the corpus copy) - so the demanded stamp is the open question, not
       the file's presence.  Cameras: pc 044060-044500, full registers; the
       044152 fetch prints R1 = the stamp cell address (examine it at the
       next park), the fetch after 044164 names the branch outcome. */
    if (sim_log &&
        (((uint16) inst_pc >= 044060) && ((uint16) inst_pc <= 044500)))
        fprintf (sim_log, "A347: loader pc=%o IR=%06o SP=%o R0=%o R1=%o R2=%o R3=%o R4=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[6], (unsigned) R[0], (unsigned) R[1],
            (unsigned) R[2], (unsigned) R[3], (unsigned) R[4]);
#endif
#ifdef HSC
    /* A345 (gen-270): THE TAS FIRE.  The countdown armed by the PIOCSR
       LCK 0->1 write (hsc70_pio.c) reaches zero here, BETWEEN the FW's
       sig-verify read (031004: must still see 125252) and its demand read
       (031014: must see 0100000) - the satellite's answer inside the FW's
       own two-read window.  WrxMemW through hsc_WrMemW + hsc_cch_inval =
       the A344/KG/KH foreign-write idiom (same M-array the FW reads;
       the invalidation keeps a cached line from hiding the transform).
       See the full law in the PIOCSR note. */
    {
    extern int32 hsc_tas_pa, hsc_tas_cnt;
    extern void hsc_WrMemW (int32 pa, int32 d);
    extern void hsc_cch_inval (uint32 pa);
    if ((hsc_tas_cnt > 0) && (--hsc_tas_cnt == 0)) {
        hsc_WrMemW (hsc_tas_pa, 0100000);              /* the atomic answer */
        hsc_cch_inval ((uint32) hsc_tas_pa);
        if (sim_log)
            fprintf (sim_log, "A345: TAS transform pa=%o 125252 -> 100000 at pc=%o\n",
                hsc_tas_pa, (uint16) inst_pc);
        }
    }
#endif
#ifdef HSC
    /* A369 (gen-301): THE RUN COMPLETION FIRE.  The countdown armed at
       the A343 run-ack presentation (hsc70_pio.c) reaches zero here -
       inside the EMT-74's wait loop (a pure NOP/SOB delay, ~280
       iterations: only an interrupt can wake it).  THE COMPLETION = the
       KSTR mirror into the K-structure (CM 0142004 <- 013; the A238
       law extended: [0142000]=KINI mirror, [0142004]=KSTR mirror -
       the gen-300 film: the FW's timeout path reads [0142004] for the
       fault code) + the K.ci's completion bell (level 7, INT_KCI =
       bit 12, vector 134 - the A160b line; the take traces as A208b
       "BR7 take" in get_vector).  One lifecycle step the sim's K-run
       never had: ack (A343, instant) != completion (this, delayed).
       A433 GATE (gen-362t, dig #15): the completion = the LOADER's
       POST-AND-WAIT wake - the 14674-14676 NOP/SOB loop exists only in
       the loader era, pre-enable.  The gen-362s film: the THIRD A369
       fired at pc=26174 = an EXEC-era run-ack presenting outside its
       design context - the bell raised 13 cmemwr-lines before the
       fatal take (the A340 pc=35566 ipl=6 at the dispatcher's IPL-6
       window, sp 12102-4 = the dump's kernel SP 012076 exactly); the
       Kint handler ran with no parked waiter and the FW's own crash
       protocol followed (the guarded HALT = "first crash: stop for
       the operator", the c = its continue).  The fire now stands down
       post-enable: the loader's wakes (pre-init) are untouched - the
       canary holds by construction - and the exec-era run-acks arm a
       countdown that expires silently.  The port's bell = the loader's
       voice only; post-enable the port stays silent until a real door
       exists (the adapter-honesty law). */
    {
    extern int32 hsc_kbell_cnt;
    extern int32 hsc_ki_answer;                        /* A380: the loopback answer */
    extern uint16 *CM;                                 /* the CM array (PUTW's substrate) */
    extern void hsc_cmw_note (uint32 off, uint32 val, int w);
    extern int32 hsc_preinit;                          /* A384: the phase flag (hsc70_pio.c) */
    if ((hsc_kbell_cnt > 0) && (--hsc_kbell_cnt == 0) && hsc_preinit) {
        hsc_cmw_note (0142004, hsc_ki_answer, 2);
        CM[0142004 >> 1] = hsc_ki_answer;              /* PUTW idiom: the KSTR mirror
                                                          (A380: follows the loopback
                                                          answer - 0111 until the
                                                          ceremony's second KSEL, then
                                                          1; A376: the register truth
                                                          was 0111 - the marker grammar;
                                                          the PM status cell stays 0 =
                                                          the no-fault grammar, separate
                                                          semantics) */
        int_req[7] |= (1u << 12);                      /* INT_KCI: the A160b bell */
        /* v2 (gen-302): THE DEAF-EAR FIX.  The gen-301 film: the bell
           raised in the FETCH path sat untaken through the entire
           560-instruction NOP/SOB wait - the CPU re-evaluates int_req
           ONLY at PSW changes and event boundaries (calc_ints at the
           loop head is one-time; the per-instruction checks see only
           the STALE trap_req).  Device raises normally work because
           they happen inside sim_process_event - the recalc right
           after catches them.  Our fetch-path raise = invisible until
           some PSW change - in the wait loop, never.  Force the
           re-evaluation HERE so the take happens at the next
           instruction boundary, inside the wait. */
        trap_req = calc_ints (ipl, trap_req);          /* v2: keep the flag fresh */
        /* A371 (gen-304): THE PM-SIDE STRUCTURE WRITE.  The gen-303
           chain witness rewrote the wake theory: the FW's PSW-mirror
           raise LANDED (the A251 hook raises the priority variable
           WITHOUT the PSW's visible bits - every PSW print reads
           140001 while ipl = 7, filmed) - the wait runs at IPL 7 BY
           DESIGN and the level-7 bell can NEVER interrupt it (the bit
           pends through the whole loop AND the blink, filmed).  The
           decision the FW makes after the loop = R4 = [user-0142004]
           - the PM-side structure cell (the user-D-map translation),
           NOT our CM mirror.  Write the completion status to the PM
           cell THROUGH THE FW'S OWN TRANSLATION: the live user APR
           row (APRFILE[24+N]; MMR3=020 = I/D share one row), page 6
           for VA 0142004: PA = ((PAF + VPN) << 6) | offset - the
           same arithmetic the FW's operand fetch performs a few
           hundred instructions later. */
        {
        /* v3 (gen-307): THE REAL ROW.  The gen-306 arbiter filmed it:
           ReadW(0142004|dsenable)=030 while raw M[0142004>>1]=013 -
           the read translates through relocR's OWN indexing (apridx =
           va<18:13> SIX bits, the dsenable bit baked into the va!),
           NOT my hand-computed APRFILE[24+6] (which read a different,
           zero-PAF row and claimed identity - the wrong row of the
           packed PDR|PAR file).  Write through relocR's exact
           arithmetic so the completion lands where the FW's read
           actually goes. */
        int32 vaa    = 0142004 | dsenable;             /* the FW's own read form */
        int32 apridx = (vaa >> VA_V_APF) & 077;
        int32 aprv   = APRFILE[apridx];
        int32 pa6    = ((vaa & VA_DF) + ((aprv >> 10) & 017777700)) & PAMASK;
        extern void hsc_cch_inval (uint32 pa);
        M[pa6 >> 1] = 0;                                /* v4 (gen-308): the STATUS
                                                          cell wants NO-FAULT, not the
                                                          KSTR ack - the manual: fault
                                                          code 11 (0o13!) = "Kci
                                                          failure" - we were literally
                                                          telling the FW the K.ci failed
                                                          and it faithfully displayed
                                                          our confession (gen-307: R4=13
                                                          -> the same display path).
                                                          Status 0 = the no-fault grammar;
                                                          the CM mirror keeps 013 (the
                                                          register truth, window-visible). */
        hsc_cch_inval ((uint32) pa6);                  /* the A345 idiom */
        /* A375 (gen-311): THE GATE STAMP.  The gen-310 film: the
           caller's port gate (user-0140000) maps to PM 024000, where
           the FW's own early code (pc 04634) planted the manifest
           pointer 014200 - and NOBODY touches the cell again for
           958K lines: the load-state flag (bit 9, 0o1000) never gets
           stamped.  The healthy CMP #111 continuation needs it SET.
           The stamp = the module-side "I'm up" signal - the same
           completion moment that writes the status cell.  |= only:
           the pointer bits survive. */
        {
        int32 mapg = (0140000 | dsenable);
        int32 aprg = APRFILE[(mapg >> VA_V_APF) & 077];
        int32 pag = ((mapg & VA_DF) + ((aprg >> 10) & 017777700)) & PAMASK;
        M[pag >> 1] |= 01000;
        hsc_cch_inval ((uint32) pag);
        if (sim_log)
            fprintf (sim_log, "A375: gate stamp pa=%o -> %06o (bit9=1)\n",
                pag, (unsigned) M[pag >> 1]);
        }
        if (sim_log)
            fprintf (sim_log, "A371: real-row KSTR apridx=%o paf=%o -> pa=%o <- 0\n",
                apridx, (aprv >> 10) & 017777, pa6);
        }
        if (sim_log)
            fprintf (sim_log, "A369: run completion - KSTR mirror 142004<-013 + KCI bell at pc=%o\n",
                (uint16) inst_pc);
        }
    }
#endif
#ifdef HSC
    /* A346 v3 (gen-269/270 CAMERA): THE STAGING SP-CHECKS + THE TAS DEMAND
       LAND.  The gen-268 film + the module identification: the staging =
       INIPIO.INI, the whole file loaded at VA 020000 (the early land at
       024000+ = file offset 04000; the final copy's blocks at 030xxx =
       file 010xxx, the scan/doorbell land at 034xxx = file 014xxx).  The
       v2 keys: VA 034600-034760 (the scan storm + the quartet block of the
       014xxx copy) + the IR net (any fetch of CMP SP,# = 020627) - which
       filmed the FINAL quartet at 030652-030736 (all four passed: the
       ladder takes are self-contained, the FW's own PIOCSR bell writes +
       CLR-PSW windows) and the scan's ~198k fetches (R0 walking the window
       space 04000->140000->160000, the doorbell MOV R3,@#172344 re-posted
       per step - landing in PM, NOT the IO page: zero CWIN lines, the
       22-bit identity proof).  v3 adds VA 030744-031160: the TAS demand
       (LCK read-back 031000, sig verify 031004/031006, the 0100000 demand
       031014/031016, stability 031026, the release CLR + zero reads
       031036-031046) and the payoff land past it (config check 031050,
       the 172304/172306 plants, the staged call JSR 032062, the gate
       posts 400/600 at 031120/031130, the ROM service JSR) - the land the
       A345 answer is supposed to unlock. */
    if (sim_log &&
        ((((uint16) inst_pc >= 034600) && ((uint16) inst_pc <= 034760)) ||
         (((uint16) inst_pc >= 030744) && ((uint16) inst_pc <= 031160)) ||
         ((IR & 0177777) == 020627)))
        fprintf (sim_log, "A346: SP-check pc=%o IR=%06o SP=%o R0=%o R1=%o R2=%o R4=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[6], (unsigned) R[0], (unsigned) R[1],
            (unsigned) R[2], (unsigned) R[4]);
#endif
#ifdef HSC
    /* A412 (gen-356 CAMERA): THE CROSS-CALL DISPATCH TABLE + THE FREE
       ENTRIES.  The gen-355 pool-economics case: the boot's CM pool only
       ever DRAINS - 1,377 allocations carve ~51.5KB of real payload but
       fragment ~65% of CM into unlisted alignment gaps, the walk's 52-byte
       (26-word) demand dies against a chain of ~1,396 uniform 16-word
       fragments, and the free/coalesce path (SUBLBI 0o146422-0o146670:
       size from bytes, exact-adjacency coalesce BOTH directions + the
       0o146642 double-merge through the junction) ran ZERO times in every
       filmed boot (352/355 both, all eleven pcs).  Its ONLY entry = the
       cross-call stub at 0o150052; the table's live entries (0o150030 =
       the CMGET2 stub, ~1.4k calls in the pre-doorbell boots) prove the
       table itself is executed code.  This camera keys every fetch in the
       whole 0o150030-0o150076 table region PLUS the free routine's own
       entry pcs (0o146422 entry, 0o146446 the size calc): any hit at
       150052/146422/146446 = the free EXISTS in-band and suspect 1 falls
       (the hunt moves to its caller); zero hits again = the confirmed
       dead entry.  The IR names each stub's own instruction; the
       registers carry the argument grammar (ptr/size) for the live
       entries.  Bounded: ~5 fetches per stub call. */
    if (sim_log &&
        ((((uint16) inst_pc >= 0150030) && ((uint16) inst_pc <= 0150076)) ||
         ((uint16) inst_pc == 0146422) || ((uint16) inst_pc == 0146446)))
        sim_debug (DBG_DISPATCH, &cpu_dev, "A412: crosscall/free pc=%o IR=%06o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
            (unsigned) R[6]);
#endif
#ifdef HSC
    /* A413 (gen-356 CAMERA): THE CMALLOC2 ARITHMETIC.  The pool case's
       suspect 2: the aligned carve (CMALLOC2, SUBLBI 0o144536-0o144604:
       ADD #1000,R3 / BIC #777,R3 / CMP R1,R3 / BLOS fail, bounds via the
       0o153326 EMT-wrapped helper) is the fragmentation ENGINE - the
       film's uniform +0o1000-word fragment stride is its fingerprint - but
       the units of the #1000/#777 immediates are the dig's one unresolved
       decode (words? bytes? pages? decides whether each carve wastes a
       ~1KB gap vs real HW's).  Ten samples of R1/R2/R3 at the three
       arithmetic pcs settle the units.  Volume: once per acceptance-
       tested candidate (gated by the walk loops, not per-iteration) -
       bounded against the ~22k/pass walk traffic. */
    if (sim_log &&
        (((uint16) inst_pc == 0144536) || ((uint16) inst_pc == 0144566) ||
         ((uint16) inst_pc == 0144600)))
        sim_debug (DBG_DISPATCH, &cpu_dev, "A413: CMALLOC2 pc=%o IR=%06o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o\n",
            (uint16) inst_pc, IR & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[3], (unsigned) R[4], (unsigned) R[5]);
#endif
#ifdef HSC
    /* A362 (gen-292 CAMERA): THE POST-KSEL CALLER.  The gen-291 film:
       A361's answer accepted - the FIRST KSEL SUCCESS (no halt write,
       the tour era gone) - and the boot still blinks 26, now compressed
       to ~600 ticks: the DPBKSEL EMT-52 task (147142, its stack carrying
       our KSTR=013 answer + the 031100 token) returns to the caller,
       which executes ONE directive at pc 036460 (the vec-30 dispatch),
       then the close-out (CSR wr 100010, KINI 0, SDR 2210).  The
       caller's land: VA 036460 is PAST INIPIO's end (036000) - the two
       staging-set sectors DMA'd to PM 036000/037000 (DBG 2.5M) - and
       the static candidates do not match (INICAC.INI+460 decodes a SOB
       at 036460, not an EMT; the parked PM reads zeros there = the
       FW's post-failure zeroing).  So film the land itself: every
       fetch in 036400-036520 with the IR (the directive's own code =
       1040NN visible in the IR) + PSW (kernel or user? - the
       translation question) + the registers (the result tests'
       operands).  ONE visit per boot (the 291 census: a single
       pc_was=36460) - bounded volume.  Falsifiable: the caller's real
       IRs on film, the directive named, the result test that fails. */
    if (sim_log &&
        (((uint16) inst_pc >= 036400) && ((uint16) inst_pc <= 036520)))
        fprintf (sim_log, "A362: caller pc=%o IR=%06o PSW=%06o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
            (uint16) inst_pc, IR & 0177777, PSW & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
            (unsigned) R[6]);
    /* A363 (gen-293 CAMERA, part 2): THE CALLER'S LANDSCAPE - the runtime
       values of the three decisive cells at the decisive fetches (036410-
       036460: the MOVB/CMP byte-gate, the BIT gate, the CMP #111 test the
       clear-path skipped, the EMT).  All raw M[] array reads - side-effect
       free by construction (camera law #1; the gen-279 Heisenberg lesson).
       PM 0140000 = SUBLBI's header word (the BIT #1000 gate - the floppy
       ships bit 9 SET, the film read it CLEAR); PM 036460 = CIMGR's state
       cell (the 0111 marker); the byte at 0156207 = the state byte (read
       = 1 on film).  Volume: one line per fetch in the sub-window (~6). */
    if (sim_log &&
        (((uint16) inst_pc >= 036410) && ((uint16) inst_pc <= 036460))) {
        /* A373 (gen-309): THE CALLER LANDSCAPE, TRANSLATED.  The
           A363 landscape keyed raw M[VA] - WRONG FORM (camera law #4,
           sharpened by gen-306: the FW's user VAs translate through
           relocR's six-bit apridx with dsenable baked in; the A371 v3
           print named the live mapping: apridx 16, paf 4037).  This
           v2 prints the MAPPED cells the caller actually reads: the
           port gate (user 0140000, BIT #1000 - gen-293's "dead code"
           verdict was built on the identity assumption this kills),
           the state cell (user 036460), and the state byte (user
           0156207).  The arithmetic = relocR's own, copied verbatim
           minus the trap paths.  If the mapped gate holds bit 9 SET
           (the SUBLBI header ships it set!), the CMP #111 healthy
           continuation is REACHABLE - and the KSTR=0111 question
           (gen-292's suspect #2) returns. */
        int32 mapw = (0140000 | dsenable);
        int32 aprw = APRFILE[(mapw >> VA_V_APF) & 077];
        int32 pagw = ((mapw & VA_DF) + ((aprw >> 10) & 017777700)) & PAMASK;
        int32 mapst = (036460 | dsenable);
        int32 aprst = APRFILE[(mapst >> VA_V_APF) & 077];
        int32 past = ((mapst & VA_DF) + ((aprst >> 10) & 017777700)) & PAMASK;
        int32 mapb = (0156206 | dsenable);
        int32 aprb = APRFILE[(mapb >> VA_V_APF) & 077];
        int32 pab = ((mapb & VA_DF) + ((aprb >> 10) & 017777700)) & PAMASK;
        fprintf (sim_log, "A373: mapped-landscape gate pa=%o v=%06o (bit9=%d) state pa=%o v=%06o byte@156207=%03o\n",
            pagw, (unsigned) M[pagw >> 1], (M[pagw >> 1] >> 9) & 1,
            past, (unsigned) M[past >> 1],
            (unsigned) ((M[pab >> 1] >> 8) & 0377));
        }
    /* A378 (gen-315 CAMERA): THE LOOPBACK CEREMONY - the whole 036616-
       037106 land on film.  The gen-314 census (A362/A373, 036400-036520)
       + the cimgr_init.lst decode: ONE byte==1 pass (036400-036414, BEQ
       036750), ZERO 036416 fetches, TWO gate-ladder visits - reachable
       ONLY via 037000's BR CIMEVLOOP = the JSR @$120162 directive
       returned C SET twice, R0=0111 both times (the CMPB #111 matched,
       else the EMT-74 fatal would have fired) = the two pane
       NOT-completed logs; the flag 0->0111 on film at the 036742 retry
       plant; then EVERY branch of directive #3's return is excluded (no
       third ladder visit, no completed log, no fatal, no 036400 re-pass)
       - THE TASK PARKS INSIDE $120162 = the 0o16266 idle world is the
       BLOCKED-CIMGR world.  Films the ceremony end to end: the NOT-log
       emits (036620/036640), the EMT-64 retry CB build + send (036644-
       036712), the EMT-14 park (036726), the wake + flag plant (036742),
       the directive setup + JSR (036750/036772), the C-bit return
       (036776), the verdict gate (037002-037024), the COMPLETED emit
       (037034-037050), the FW's own byte write (037056).  Special
       prints: at 036772 the live exec-common service cells (user
       120004/120136/120140/120162 via the A373 translation - names the
       $120162 handler pc for static decode); at 036776 the C bit + the
       flag + the byte (the money print).  Bounded: the boot parks (2-3
       rounds expected). */
    if (sim_log &&
        (((uint16) inst_pc >= 036616) && ((uint16) inst_pc <= 037106))) {
        fprintf (sim_log, "A378: ceremony pc=%o IR=%06o PSW=%06o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
            (uint16) inst_pc, IR & 0177777, PSW & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
            (unsigned) R[6]);
        if (((uint16) inst_pc == 036772)) {            /* the JSR: name the service cells */
            int32 mapc1 = (0120004 | dsenable);
            int32 mapc2 = (0120136 | dsenable);
            int32 mapc3 = (0120140 | dsenable);
            int32 mapc4 = (0120162 | dsenable);
            fprintf (sim_log, "A378: service cells 120004=%06o 120136=%06o 120140=%06o 120162=%06o\n",
                (unsigned) M[(((mapc1 & VA_DF) + ((APRFILE[(mapc1 >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1],
                (unsigned) M[(((mapc2 & VA_DF) + ((APRFILE[(mapc2 >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1],
                (unsigned) M[(((mapc3 & VA_DF) + ((APRFILE[(mapc3 >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1],
                (unsigned) M[(((mapc4 & VA_DF) + ((APRFILE[(mapc4 >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1]);
            }
        if (((uint16) inst_pc == 036776)) {            /* the return: C bit + flag + byte */
            int32 mapf3 = (036460 | dsenable);
            int32 mapb3 = (0156206 | dsenable);
            fprintf (sim_log, "A378: directive return C=%d R0=%o flag=%06o byte=%03o\n",
                PSW & 1, (unsigned) R[0],
                (unsigned) M[(((mapf3 & VA_DF) + ((APRFILE[(mapf3 >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1],
                (unsigned) ((M[(((mapb3 & VA_DF) + ((APRFILE[(mapb3 >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1] >> 8) & 0377));
            }
        }
    /* A379 (gen-316 CAMERA): THE KSEL READOUT - the $120162 handler's
       own anatomy (0147042-0147150, the SUBLBI-loaded common land).
       The gen-315 verdict: $120162 = the K-SELECT directive (handler
       0o146672, named by the A378 service-cell print); both ceremony
       rounds returned C=1 R0=0111 = the STATUS path ("not completed")
       - the port's honest answer, the A376 marker, flowing home.  The
       handler tail: KSTR (170046) -> R4 at 0147042, the popcount
       cascade, then ROL R0 / BCC <status> (SEC at 0147130, R0 = the
       stack word's low byte) vs the fall-through CLC path (0147110,
       R0 = the stack word & 0o77) - the completion grammar.  THIS
       CAMERA names the exact success value: R4 (KSTR) + the live
       stack word at 0147056, the branch path taken (0147110 vs
       0147114 - the dance's falsifiable), and the returned R0 at the
       RTS (0147146).  Volume: one pass per KSEL (2-3/boot). */
    if (sim_log &&
        (((uint16) inst_pc >= 0147042) && ((uint16) inst_pc <= 0147150))) {
        if (((uint16) inst_pc == 0147056)) {            /* R4 = KSTR, fresh */
            int32 mapsk = (((int32) R[6] & ~1) | dsenable);  /* the stack word, translated */
            fprintf (sim_log, "A379: readout KSTR(R4)=%06o SP=%o stacktop=%06o R0=%o R2=%o\n",
                (unsigned) R[4], (unsigned) R[6],
                (unsigned) M[(((mapsk & VA_DF) + ((APRFILE[(mapsk >> VA_V_APF) & 077] >> 10) & 017777700)) & PAMASK) >> 1],
                (unsigned) R[0], (unsigned) R[2]);
            }
        else fprintf (sim_log, "A379: handler pc=%o IR=%06o PSW=%06o R0=%o R1=%o R2=%o R4=%o SP=%o\n",
            (uint16) inst_pc, IR & 0177777, PSW & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[4], (unsigned) R[6]);
        }
    /* A381 (gen-318 CAMERA): THE POLLER CENSUS - who reads the locked
       queue cell 21,985,918 times.  The gen-317 verdict: the dance
       landed (the pane's first "completed"), the FW built pair-3 (head
       = our announced ID 0o74017, the CMSPLIT allocations at DBG
       14.665M), planted 0o40000 at the tail cell CM 0o144402, wrote
       it UNDER LCK during the retry dwell (the manual's law: the cell
       ENDS 0o100000 - our gen-290 ruling), and has polled it 21.9M
       times since KSEL#2 - the cell never leaves the lock state.  THE
       LOCK IS A WORK ORDER: on real hardware the K.ci's arbiter
       services the locked op and the cell leaves 0o100000; our sim
       clobbers faithfully and nobody answers the door.  THREE SUSPECT
       LANDS: (a) 037106-037160 - the post-loopback fork ritual, whose
       BVS loop (037122 BIS #1,@#PIOCSR / 037130 MOV 2(R4),R3 / NEG /
       BVS) exits ONLY when the cell stops being 0o100000 (NEG sets V
       only for exactly 0o100000 - the FW loops on "still locked?");
       (b) 010310-010470 - the exec dispatcher poll (the old
       campaign's waiter-cell reader); (c) 016240-016350 - the idle
       land the USER-RTIs land at (pc=16266/16346).  CAPPED PRINTS:
       first 300 per land, then every 500000th (21.9M spins -> ~45
       more).  Falsifiable: one land hot at the spin's magnitude,
       R3/R4 carrying the locked cell's window - the poller named. */
    if (sim_log) {
        static uint32 a381c[3] = {0, 0, 0};
        uint16 a381pc = (uint16) inst_pc;
        int a381r = -1;
        if ((a381pc >= 037106) && (a381pc <= 037160)) a381r = 0;
        else if ((a381pc >= 010310) && (a381pc <= 010470)) a381r = 1;
        else if ((a381pc >= 016240) && (a381pc <= 016350)) a381r = 2;
        if ((a381r >= 0) &&
            ((++a381c[a381r] <= 300) || ((a381c[a381r] % 500000) == 0)))
            fprintf (sim_log, "A381: poller land=%d n=%u pc=%o IR=%06o PSW=%06o R0=%o R2=%o R3=%o R4=%o SP=%o\n",
                a381r, a381c[a381r], a381pc, IR & 0177777, PSW & 0177777,
                (unsigned) R[0], (unsigned) R[2], (unsigned) R[3],
                (unsigned) R[4], (unsigned) R[6]);
        }
    /* A382 (gen-319 CAMERA): THE RITUAL'S BIRTH - the spin's
       contradictory evidence needs an arbiter.  Cross-reading the
       gen-317/318 films: (a) the CWIN trace: the ritual-era reads of
       CM 0o144402 show 0o40000 ONCE (DBG 25435463) then 0o100000
       forever - read-then-clobber, the manual's own law, so the FIRST
       read saw storage 0o40000; (b) the A381 camera: R3 = 0o100000 at
       the FIRST 037134 fetch - the first MOV already loaded the lock
       value; (c) the fall-through pcs (037140-037152) NEVER fetched -
       yet NEG 0o40000 cannot set V, and no interrupt take fired in
       the window.  Three facts, no single story.  THE CAMERA: the
       whole post-loopback protocol land (037106-037450) with, at
       037122, the PSW's V bit (the previous NEG's actual verdict),
       and at 037130 BOTH R3 and the RAW CM storage of 0o144402
       (storage vs presentation, arbitrated on film).  Capped:
       first 300, then every 500000th. */
    if (sim_log) {
        static uint32 a382c = 0;
        uint16 a382pc = (uint16) inst_pc;
        if ((a382pc >= 037106) && (a382pc <= 037450) &&
            ((++a382c <= 300) || ((a382c % 500000) == 0))) {
            if (a382pc == 037130) {
                extern uint16 *CM;                 /* the CM array (the A369 idiom) */
                fprintf (sim_log, "A382: ritual n=%u pc=%o PSW=%06o R3=%o RAW[144402]=%06o R4=%o\n",
                    a382c, a382pc, PSW & 0177777, (unsigned) R[3],
                    (unsigned) CM[0144402 >> 1], (unsigned) R[4]);
                }
            else fprintf (sim_log, "A382: ritual n=%u pc=%o IR=%06o PSW=%06o R3=%o R4=%o SP=%o\n",
                a382c, a382pc, IR & 0177777, PSW & 0177777,
                (unsigned) R[3], (unsigned) R[4], (unsigned) R[6]);
            }
        }
    /* A365 (gen-295 CAMERA; v2 gen-296 - THE RANGE TYPO FIX; v3
       gen-297 - THE FOLLOW-CAMERA): the handler's fetches with IR +
       PSW + registers.  v1 was vacuous (the range typo 0120 < 01066);
       v2 (range fixed 01066-01120) filmed NOTHING in gen-296 - 324
       EMT dispatches, zero fetches there: the handler executes at the
       TRANSLATED vector pc (the kernel D-map read - see A366 at the
       trap site), not at the raw M[030] cell's value.  v3: follow
       hsc_emt_hpc (armed by A366 at every vec-30 dispatch) - film
       [hpc, hpc+0o100]: the handler's REAL flow, whatever VA it
       lives at, EMT-14 and EMT-74 branches alike. */
    if (sim_log && hsc_emt_hpc &&
        ((uint16) inst_pc >= hsc_emt_hpc) &&
        ((uint16) inst_pc <= (uint16) (hsc_emt_hpc + 0100)))
        fprintf (sim_log, "A366: handler pc=%o IR=%06o PSW=%06o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
            (uint16) inst_pc, IR & 0177777, PSW & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
            (unsigned) R[6]);
    /* A367 (gen-298 CAMERA): THE EMT-74 TAIL CAMERA.  The gen-297
       film closed the dispatcher's ritual: 010720 saves R2, loads
       the trapped PC, MFPI -(R2) pushes the EMT word, MOVB (SP)+,R2
       extracts the code byte, and 010732 = JMP @disp(R2) (NOT RTI -
       0o000172 = JMP @X(R2), the word 0o172 misreads as RTI to the
       tired eye) - the service table indexed by the code.  The
       in-window census (010736+ x2621, 010742+ x2495, 010774+ x126)
       = some codes' short in-window services; the EMT-74's target
       lies OUTSIDE the [hpc,hpc+0o100] window (its journey ends at
       the JMP).  Arm a 60-fetch tail camera at THE JMP when the
       extracted code == 0o74 - films the EMT-74 service routine's
       journey wherever it lands (rare: 1-2 dispatches/boot - tiny
       volume, the one question: where does CIMGR's report go?). */
    if (sim_log && (((uint16) inst_pc == hsc_emt_hpc + 012) &&
        (((unsigned) R[2] & 0377) == 074)))
        a367_tail = 1500;         /* v2 gen-299: the budget must cover the ~280-iteration NOP/SOB delay loop (the gen-298 budget died inside it) + the exit + the post-loop test */
    if (sim_log && (a367_tail > 0)) {
        a367_tail--;
        fprintf (sim_log, "A367: emt74tail pc=%o IR=%06o PSW=%06o R0=%o R1=%o R2=%o R3=%o R4=%o R5=%o SP=%o\n",
            (uint16) inst_pc, IR & 0177777, PSW & 0177777,
            (unsigned) R[0], (unsigned) R[1], (unsigned) R[2],
            (unsigned) R[3], (unsigned) R[4], (unsigned) R[5],
            (unsigned) R[6]);
        }
    /* A368 (gen-300 CAMERA): THE OPERAND WORDS AT THE FOUR KEYED PCS.
       The gen-299 film closed the EMT-74 story's spine: the wait timed
       out with NO wake, 14700 = CLR @#<14702's word> cancelled the
       request (THE DOORBELL ADDRESS), 14002 = MOV @#<14004's word>,R4
       loaded 0o30 = THE FAULT CODE (the result cell the wake should
       have set!), then the ROM display blinked.  The two unfilmed
       words name the doorbell + the result cell - and the posting
       sites' immediates (13732 MOVB #imm,@#addr; 14662 BIC #imm,
       @#addr) name the request itself.  PC-relative immediates are
       I-space: ReadCW with isenable = the same translated read the
       CPU performs microseconds later on these exact words - the
       correct form (camera law #4), minimal volume (4 pcs x 2 arms). */
    if (sim_log && (a367_tail > 0) &&
        ((((uint16) inst_pc == 013732) || ((uint16) inst_pc == 014662) ||
          ((uint16) inst_pc == 014700) || ((uint16) inst_pc == 014002) || ((uint16) inst_pc == 014012))))
        fprintf (sim_log, "A368: operands pc=%o w1=%06o w2=%06o\n",
            (uint16) inst_pc,
            (unsigned) (ReadCW ((((uint32) inst_pc + 2) & 0177777) | isenable) & 0177777),
            (unsigned) (ReadCW ((((uint32) inst_pc + 4) & 0177777) | isenable) & 0177777));
    /* A372 (gen-306 DIAGNOSTIC): THE READ-PATH ARBITER.  The gen-305
       film: our completion write STUCK (PM 0142004 = 013 at the park!)
       yet the FW's `MOV @#0142004,R4` read 030 the same boot.  At the
       14002 fetch, perform the EXACT read the instruction is about to
       perform - ReadW(0142004|dsenable), the D-space operand path -
       and compare against the raw array.  Divergence localizes the
       break: ReadW=030 + raw=013 -> the read path (the cache layer
       despite hsc_cch_inval, or a translation serving a different
       cell); ReadW=013 -> the read would succeed (and something else
       explains R4).  PM 0142004 = plain PM (the HSC layer hooks
       CM/window/IO only) - a safe, behavior-neutral read. */
    if (sim_log && (a367_tail > 0) && (((uint16) inst_pc == 014002)))
        fprintf (sim_log, "A372: readpath ReadW=%06o rawM=%06o dsenable=%o ipl=%d\n",
            (unsigned) (ReadW (0142004 | dsenable) & 0177777),
            (unsigned) M[0142004 >> 1],
            dsenable, ipl);
#endif
#ifdef HSC
    {   extern int32 hsc_cch_fetch;
        hsc_cch_fetch = 0;
        }
#endif
    sim_interval = sim_interval - 1;
    srcspec = (IR >> 6) & 077;                          /* src, dst specs */
    dstspec = IR & 077;
    srcreg = (srcspec <= 07);                           /* src, dst = rmode? */
    dstreg = (dstspec <= 07);
    if (hst_lnt) {                                      /* record history? */
        t_value val;
        uint32 i;
        static int32 swmap[4] = {
            SWMASK ('K') | SWMASK ('V'), SWMASK ('S') | SWMASK ('V'),
            SWMASK ('U') | SWMASK ('V'), SWMASK ('U') | SWMASK ('V')
            };
        hst_ent = &hst[hst_p];
        hst_ent->pc = PC | HIST_VLD;
        hst_ent->sp = SP;
        hst_ent->psw = get_PSW ();
        hst_ent->src = 0;
        hst_ent->dst = 0;
        hst_ent->inst[0] = IR;
        for (i = 1; i < HIST_ILNT; i++) {
            if (cpu_ex (&val, (PC + (i << 1)) & 0177777, &cpu_unit, swmap[cm & 03]))
                hst_ent->inst[i] = 0;
            else hst_ent->inst[i] = (uint16) val;
            }
        hst_p = (hst_p + 1);
        if (hst_p >= hst_lnt)
            hst_p = 0;
        }
    PC = (PC + 2) & 0177777;                            /* incr PC, mod 65k */
    switch ((IR >> 12) & 017) {                         /* decode IR<15:12> */

/* Opcode 0: no operands, specials, branches, JSR, SOPs */

    case 000:
        switch ((IR >> 6) & 077) {                      /* decode IR<11:6> */
        case 000:                                       /* no operand */
            if (IR >= 000010) {                         /* 000010 - 000077 */
                setTRAP (TRAP_ILL);                     /* illegal */
                break;
                }
            switch (IR) {                               /* decode IR<2:0> */
            case 0:                                     /* HALT */
                if ((cm == MD_KER) &&
                    (!CPUT (CPUT_J) || ((MAINT & MAINT_HTRAP) == 0)))
                    reason = STOP_HALT;
                else if (CPUT (HAS_HALT4)) {            /* priv trap? */
                    setTRAP (TRAP_PRV);
                    setCPUERR (CPUE_HALT);
                    }
                else setTRAP (TRAP_ILL);                /* no, ill inst */
                break;
            case 1:                                     /* WAIT */
                wait_state = 1;
                break;
            case 3:                                     /* BPT */
                setTRAP (TRAP_BPT);
                break;
            case 4:                                     /* IOT */
                setTRAP (TRAP_IOT);
                break;
            case 5:                                     /* RESET */
                if (cm == MD_KER) {
                    reset_all (2);                      /* skip CPU, sys reg */
                    PIRQ = 0;                           /* clear PIRQ */
                    STKLIM = 0;                         /* clear STKLIM */
                    MMR0 = 0;                           /* clear MMR0 */
                    MMR3 = 0;                           /* clear MMR3 */
                    cpu_bme = 0;                        /* (also clear bme) */
                    for (i = 0; i < IPL_HLVL; i++)
                        int_req[i] = 0;
                    trap_req = trap_req & ~TRAP_INT;
                    dsenable = calc_ds (cm);
                    }
                break;
            case 6:                                     /* RTT */
                if (!CPUT (HAS_RTT)) {
                    setTRAP (TRAP_ILL);
                    break;
                    }
            case 2:                                     /* RTI */
                src = ReadW (SP | dsenable);
                src2 = ReadW (((SP + 2) & 0177777) | dsenable);
                STACKFILE[cm] = SP = (SP + 4) & 0177777;
                oldrs = rs;
                put_PSW (src2, (cm != MD_KER));         /* store PSW, prot */
                if (rs != oldrs) {
                    for (i = 0; i < 6; i++) {
                        REGFILE[i][oldrs] = R[i];
                        R[i] = REGFILE[i][rs];
                        }
                    }
                SP = STACKFILE[cm];
                isenable = calc_is (cm);
                dsenable = calc_ds (cm);
#ifdef HSC
                /* A271+A277: THE USER-RTI LEDGER + THE CONTINUATION
                   CELLS.  Every kernel->user RTI is logged: the FW's
                   dispatch AND every NXM-resume land here with the exact
                   registers and PC the task inherits (the R4=2 gift
                   question).  The dispatch enters task code that pops
                   its real context off the user stack (the 5322
                   epilogue: MOV (SP)+,R1 / MOV (SP)+,R2 / RTS PC) - the
                   words at the new SP ARE the task's real R1/R2/
                   return-PC, and they get consumed before any crash
                   dump can print them.  Show the first four so the
                   poison question (a fill-pattern return PC vs a sane
                   continuation) is answered at the RTI itself.  Runs
                   AFTER the recalc so the reads use the entering task's
                   D-map and SP.  oldrs = the LEAVING mode's register set
                   (= the old cm); src2<15:14> = the new PSW's cm. */
                if (oldrs == MD_KER && ((src2 >> 14) & 3) == MD_USR) {
                    extern DEVICE pio_dev;
                    /* A277 v2: 16 words - the dispatch's pop chain runs
                       15 deep (5322: R1,R2,PC; 142630: R0, 5 WADRs,
                       R5,R4,R3,R2,R1,PC) - the R4 restore at +0o34 (the
                       walk's base!) and the next PC at +0o44 land in the
                       window before any dump can print them. */
                    int32 kk[16], ki;
                    for (ki = 0; ki < 16; ki++)
                        kk[ki] = ReadW (((SP + 2*ki) & 0177777) | dsenable);
                    /* A285: THE LIVE USER PAR ROW.  The crash-era task
                       reads VA 043000 (page 2) whose UPAR2 (the dump's
                       SAVED row = 005760) would map it to PMEM 601000 =
                       the kernel's high-code region - NOT the CM DU$ our
                       ks filled.  The dump's PAR rows are the FW's saved
                       copies (the A278 lesson); these are the MMU's LIVE
                       cells at the moment the task enters.  The row =
                       APRFILE[24+N] (mode 3 = user, pages 0-7). */
                    sim_debug (0x0002, &pio_dev,
                        "A285: live-UPAR=%o,%o,%o,%o,%o,%o,%o,%o\n",
                        APRFILE[24], APRFILE[25], APRFILE[26], APRFILE[27],
                        APRFILE[28], APRFILE[29], APRFILE[30], APRFILE[31]);
                    sim_debug (0x0002, &pio_dev,
                        "A271: USER-RTI at=%o pc=%o psw=%o sp=%o r0=%o r1=%o r2=%o r3=%o r4=%o r5=%o stk=%o,%o,%o,%o,%o,%o,%o,%o,%o,%o,%o,%o,%o,%o,%o\n",
                        (unsigned) inst_pc, src, src2, SP,
                        R[0], R[1], R[2], R[3], R[4], R[5],
                        kk[0], kk[1], kk[2], kk[3], kk[4], kk[5], kk[6], kk[7],
                        kk[8], kk[9], kk[10], kk[11], kk[12], kk[13], kk[14], kk[15]);
                    }
#endif
                trap_req = calc_ints (ipl, trap_req);
                JMP_PC (src);
                if (CPUT (HAS_RTT) && tbit &&           /* RTT impl? */
                    (IR == 000002))
                    setTRAP (TRAP_TRC);                 /* RTI immed trap */
                break;
            case 7:                                     /* MFPT */
                if (CPUT (HAS_MFPT))                    /* implemented? */
                    R[0] = cpu_tab[cpu_model].mfpt;     /* get type */
                else setTRAP (TRAP_ILL);
                break;
                }                                       /* end switch no ops */
            break;                                      /* end case no ops */

        case 001:                                       /* JMP */
            if (dstreg)
                setTRAP (CPUT (HAS_JREG4)? TRAP_PRV: TRAP_ILL);
            else {
                dst = GeteaW (dstspec) & 0177777;       /* get eff addr */
                if (CPUT (CPUT_05|CPUT_20) &&           /* 11/05, 11/20 */
                    ((dstspec & 070) == 020))           /* JMP (R)+? */
                    dst = R[dstspec & 07];              /* use post incr */
                if (hst_ent)
                    hst_ent->dst = dst;
                JMP_PC (dst);
                }
            break;                                      /* end JMP */

        case 002:                                       /* RTS et al*/
            if (IR < 000210) {                          /* RTS */
                dstspec = dstspec & 07;
                if (hst_ent)
                    hst_ent->dst = R[dstspec];
                JMP_PC (R[dstspec]);
                R[dstspec] = ReadW (SP | dsenable);
                if (dstspec != 6)
                    SP = (SP + 2) & 0177777;
                break;
                }                                       /* end if RTS */
            if (IR < 000230) {
                setTRAP (TRAP_ILL);
                break;
                }
            if (IR < 000240) {                          /* SPL */
                if (CPUT (HAS_SPL)) {
                    if (cm == MD_KER)
                        ipl = IR & 07;
                    trap_req = calc_ints (ipl, trap_req);
                    }
                else setTRAP (TRAP_ILL);
                break;
                }                                       /* end if SPL */
            if (IR < 000260) {                          /* clear CC */
                if (IR & 010)
                    N = 0;
                if (IR & 004)
                    Z = 0;
                if (IR & 002)
                    V = 0;
                if (IR & 001)
                    C = 0;
                break;
                }                                       /* end if clear CCs */
            if (IR & 010)                               /* set CC */
                N = 1;
            if (IR & 004)
                Z = 1;
            if (IR & 002)
                V = 1;
            if (IR & 001)
                C = 1;
            break;                                      /* end case RTS et al */

        case 003:                                       /* SWAB */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = ((dst & 0377) << 8) | ((dst >> 8) & 0377);
            N = GET_SIGN_B (dst & 0377);
            Z = GET_Z (dst & 0377);
            if (!CPUT (CPUT_20))
                V = 0;
            C = 0;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;                                      /* end SWAB */

        case 004: case 005:                             /* BR */
            BRANCH_F (IR);
            break;

        case 006: case 007:                             /* BR */
            BRANCH_B (IR);
            break;

        case 010: case 011:                             /* BNE */
            if (Z == 0) {
                BRANCH_F (IR);
                }
            break;

        case 012: case 013:                             /* BNE */
            if (Z == 0) {
                BRANCH_B (IR);
                }
            break;

        case 014: case 015:                             /* BEQ */
            if (Z) {
                BRANCH_F (IR);
                }
            break;

        case 016: case 017:                             /* BEQ */
            if (Z) {
                BRANCH_B (IR);
                }
            break;

        case 020: case 021:                             /* BGE */
            if ((N ^ V) == 0) {
                BRANCH_F (IR);
                }
            break;

        case 022: case 023:                             /* BGE */
            if ((N ^ V) == 0) {
                BRANCH_B (IR);
                }
            break;

        case 024: case 025:                             /* BLT */
            if (N ^ V) {
                BRANCH_F (IR);
                }
            break;

        case 026: case 027:                             /* BLT */
            if (N ^ V) {
                BRANCH_B (IR);
                }
            break;

        case 030: case 031:                             /* BGT */
            if ((Z | (N ^ V)) == 0) {
                BRANCH_F (IR);
                }
            break;

        case 032: case 033:                             /* BGT */
            if ((Z | (N ^ V)) == 0) { BRANCH_B (IR); }
            break;

        case 034: case 035:                             /* BLE */
            if (Z | (N ^ V)) {
                BRANCH_F (IR);
                }
            break;

        case 036: case 037:                             /* BLE */
            if (Z | (N ^ V)) {
                BRANCH_B (IR);
                }
            break;

        case 040: case 041: case 042: case 043:         /* JSR */
        case 044: case 045: case 046: case 047:
            if (dstreg)
                setTRAP (CPUT (HAS_JREG4)? TRAP_PRV: TRAP_ILL);
            else {
                srcspec = srcspec & 07;
                dst = GeteaW (dstspec);
                if (CPUT (CPUT_05|CPUT_20) &&           /* 11/05, 11/20 */
                    ((dstspec & 070) == 020))           /* JSR (R)+? */
                    dst = R[dstspec & 07];              /* use post incr */
                SP = (SP - 2) & 0177777;
                reg_mods = calc_MMR1 (0366);
                if (update_MM)
                    MMR1 = reg_mods;
                WriteW (R[srcspec], SP | dsenable);
                if ((cm == MD_KER) && (SP < (STKLIM + STKL_Y)))
                    set_stack_trap (SP);
                R[srcspec] = PC;
                if (hst_ent)
                    hst_ent->dst = dst;
                JMP_PC (dst & 0177777);
                }
            break;                                      /* end JSR */

        case 050:                                       /* CLR */
            N = V = C = 0;
            Z = 1;
            if (hst_ent)
                hst_ent->dst = 0;
            if (dstreg)
                R[dstspec] = 0;
            else WriteW (0, GeteaW (dstspec));
            break;

        case 051:                                       /* COM */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = dst ^ 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = 0;
            C = 1;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 052:                                       /* INC */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (dst + 1) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = (dst == 0100000);
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 053:                                       /* DEC */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (dst - 1) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = (dst == 077777);
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 054:                                       /* NEG */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (-dst) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = (dst == 0100000);
            C = Z ^ 1;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 055:                                       /* ADC */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (dst + C) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = (C && (dst == 0100000));
            C = C & Z;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 056:                                       /* SBC */
            dst = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (dst - C) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = (C && (dst == 077777));
            C = (C && (dst == 0177777));
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 057:                                       /* TST */
            dst = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            if (hst_ent)
                hst_ent->dst = dst;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            V = C = 0;
            break;

        case 060:                                       /* ROR */
            src = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (src >> 1) | (C << 15);
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            C = (src & 1);
            V = N ^ C;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 061:                                       /* ROL */
            src = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = ((src << 1) | C) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            C = GET_SIGN_W (src);
            V = N ^ C;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 062:                                       /* ASR */
            src = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (src >> 1) | (src & 0100000);
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            C = (src & 1);
            V = N ^ C;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

        case 063:                                       /* ASL */
            src = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            dst = (src << 1) & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            C = GET_SIGN_W (src);
            V = N ^ C;
            if (hst_ent)
                hst_ent->dst = dst;
            if (dstreg)
                R[dstspec] = dst;
            else PWriteW (dst, last_pa);
            break;

/* Notes:
   - MxPI must mask GeteaW returned address to force ispace
   - MxPI must set MMR1 for SP recovery in case of fault
*/

        case 064:                                       /* MARK */
            if (CPUT (HAS_MARK)) {
                i = (PC + dstspec + dstspec) & 0177777;
                JMP_PC (R[5]);
                R[5] = ReadW (i | dsenable);
                SP = (i + 2) & 0177777;
                }
            else setTRAP (TRAP_ILL);
            break;

        case 065:                                       /* MFPI */
            if (CPUT (HAS_MXPY)) {
                if (dstreg) {
                    if ((dstspec == 6) && (cm != pm))
                        dst = STACKFILE[pm];
                    else dst = R[dstspec];
                    }
                else {
                    i = ((cm == pm) && (cm == MD_USR))? (int32)calc_ds (pm): (int32)calc_is (pm);
                    dst = ReadW ((GeteaW (dstspec) & 0177777) | i);
                    }
                N = GET_SIGN_W (dst);
                Z = GET_Z (dst);
                V = 0;
                SP = (SP - 2) & 0177777;
                reg_mods = calc_MMR1 (0366);
                if (update_MM)
                    MMR1 = reg_mods;
                if (hst_ent)
                    hst_ent->dst = dst;
                WriteW (dst, SP | dsenable);
                if ((cm == MD_KER) && (SP < (STKLIM + STKL_Y)))
                    set_stack_trap (SP);
                }
            else setTRAP (TRAP_ILL);
            break;

        case 066:                                       /* MTPI */
            if (CPUT (HAS_MXPY)) {
                dst = ReadW (SP | dsenable);
                N = GET_SIGN_W (dst);
                Z = GET_Z (dst);
                V = 0;
                SP = (SP + 2) & 0177777;
                reg_mods = 026;
                if (update_MM) MMR1 = reg_mods;
                if (hst_ent)
                    hst_ent->dst = dst;
                if (dstreg) {
                    if ((dstspec == 6) && (cm != pm))
                        STACKFILE[pm] = dst;
                    else R[dstspec] = dst;
                    }
                else WriteW (dst, (GeteaW (dstspec) & 0177777) | calc_is (pm));
                }
            else setTRAP (TRAP_ILL);
            break;

        case 067:                                       /* SXT */
            if (CPUT (HAS_SXS)) {
                dst = N? 0177777: 0;
                Z = N ^ 1;
                V = 0;
                if (hst_ent)
                    hst_ent->dst = dst;
                if (dstreg)
                    R[dstspec] = dst;
                else WriteW (dst, GeteaW (dstspec));
                }
            else setTRAP (TRAP_ILL);
            break;

        case 070:                                       /* CSM */
            if (CPUT (HAS_CSM) && (MMR3 & MMR3_CSM) && (cm != MD_KER)) {
                dst = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
                PSW = get_PSW () & ~PSW_CC;             /* PSW, cc = 0 */
                STACKFILE[cm] = SP;
                WriteW (PSW, ((SP - 2) & 0177777) | calc_ds (MD_SUP));
                WriteW (PC, ((SP - 4) & 0177777) | calc_ds (MD_SUP));
                WriteW (dst, ((SP - 6) & 0177777) | calc_ds (MD_SUP));
                SP = (SP - 6) & 0177777;
                pm = cm;
                cm = MD_SUP;
                tbit = 0;
                isenable = calc_is (cm);
                dsenable = calc_ds (cm);
                PC = ReadW (010 | isenable);
                }
            else setTRAP (TRAP_ILL);
            break;

        case 072:                                       /* TSTSET */
            if (CPUT (HAS_TSWLK) && !dstreg) {
                dst = ReadMW (GeteaW (dstspec));
                N = GET_SIGN_W (dst);
                Z = GET_Z (dst);
                V = 0;
                C = (dst & 1);
                R[0] = dst;                             /* R[0] <- dst */
                if (hst_ent)
                    hst_ent->dst = dst | 1;
                PWriteW (R[0] | 1, last_pa);            /* dst <- R[0] | 1 */
                }
            else setTRAP (TRAP_ILL);
            break;

        case 073:                                       /* WRTLCK */
            if (CPUT (HAS_TSWLK) && !dstreg) {
                N = GET_SIGN_W (R[0]);
                Z = GET_Z (R[0]);
                V = 0;
                WriteW (R[0], GeteaW (dstspec));
                if (hst_ent)
                    hst_ent->dst = R[0];
                }
            else setTRAP (TRAP_ILL);
            break;

        default:
            setTRAP (TRAP_ILL);
            break;
            }                                           /* end switch SOPs */
        break;                                          /* end case 000 */

/* Opcodes 01 - 06: double operand word instructions

   J-11 (and F-11) optimize away register source operand decoding.
   As a result, dop R,+/-(R) use the modified version of R as source.
   Most (but not all) other PDP-11's fetch the source operand before
   any destination operand decoding.

   Add: v = [sign (src) = sign (src2)] and [sign (src) != sign (result)]
   Cmp: v = [sign (src) != sign (src2)] and [sign (src2) = sign (result)]
*/

    case 001:                                           /* MOV */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            ea = GeteaW (dstspec);
            dst = R[srcspec];
            }
        else {
            dst = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            if (!dstreg)
                ea = GeteaW (dstspec);
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = 0;
        if (hst_ent) {
            hst_ent->src = dst;
            hst_ent->dst = dst;
            }
        if (dstreg)
            R[dstspec] = dst;
        else WriteW (dst, ea);
        break;

    case 002:                                           /* CMP */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadW (GeteaW (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            src2 = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            }
        dst = (src - src2) & 0177777;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = src2;
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = GET_SIGN_W ((src ^ src2) & (~src2 ^ dst));
        C = (src < src2);
        break;

    case 003:                                           /* BIT */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadW (GeteaW (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            src2 = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            }
        dst = src2 & src;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = 0;
        break;

    case 004:                                           /* BIC */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadMW (GeteaW (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            src2 = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            }
        dst = src2 & ~src;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = 0;
        if (dstreg)
            R[dstspec] = dst;
        else PWriteW (dst, last_pa);
        break;

    case 005:                                           /* BIS */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadMW (GeteaW (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            src2 = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            }
        dst = src2 | src;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = 0;
        if (dstreg)
            R[dstspec] = dst;
        else PWriteW (dst, last_pa);
        break;

    case 006:                                           /* ADD */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadMW (GeteaW (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            src2 = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            }
        dst = (src2 + src) & 0177777;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = GET_SIGN_W ((~src ^ src2) & (src ^ dst));
        C = (dst < src);
        if (dstreg)
            R[dstspec] = dst;
        else PWriteW (dst, last_pa);
        break;

/* Opcode 07: EIS, FIS, CIS

   Notes:
   - The code assumes that the host int length is at least 32 bits.
   - MUL carry: C is set if the (signed) result doesn't fit in 16 bits.
   - Divide has three error cases:
        1. Divide by zero.
        2. Divide largest negative number by -1.
        3. (Signed) quotient doesn't fit in 16 bits.
     Cases 1 and 2 must be tested in advance, to avoid C runtime errors.
   - ASHx left: overflow if the bits shifted out do not equal the sign
     of the result (convert shift out to 1/0, xor against sign).
   - ASHx right: if right shift sign extends, then the shift and
     conditional or of shifted -1 is redundant.  If right shift zero
     extends, then the shift and conditional or does sign extension.
*/

    case 007:
        srcspec = srcspec & 07;
        switch ((IR >> 9) & 07)  {                      /* decode IR<11:9> */

        case 0:                                         /* MUL */
            if (!CPUO (OPT_EIS)) {
                setTRAP (TRAP_ILL);
                break;
                }
            src2 = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            src = R[srcspec];
            if (GET_SIGN_W (src2))
                src2 = src2 | ~077777;
            if (GET_SIGN_W (src))
                src = src | ~077777;
            dst = src * src2;
            if (hst_ent) {
                hst_ent->src = src;
                hst_ent->dst = dst;
                }
            R[srcspec] = (dst >> 16) & 0177777;
            R[srcspec | 1] = dst & 0177777;
            N = (dst < 0);
            Z = GET_Z (dst);
            V = 0;
            C = ((dst > 077777) || (dst < -0100000));
            break;

        case 1:                                         /* DIV */
            if (!CPUO (OPT_EIS)) {
                setTRAP (TRAP_ILL);
                break;
                }
            src2 = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            src = (((uint32) R[srcspec]) << 16) | R[srcspec | 1];
            if (src2 == 0) {
                N = 0;                                  /* J11,11/70 compat */
                Z = V = C = 1;                          /* N = 0, Z = 1 */
                break;
                }
            if ((((uint32)src) == 020000000000) && (src2 == 0177777)) {
                V = 1;                                  /* J11,11/70 compat */
                N = Z = C = 0;                          /* N = Z = 0 */
                break;
                }
            if (GET_SIGN_W (src2))
                src2 = src2 | ~077777;
            if (GET_SIGN_W (R[srcspec]))
                src = src | ~017777777777;
            dst = src / src2;
            if (hst_ent) {
                hst_ent->src = src;
                hst_ent->dst = dst;
                }
            N = (dst < 0);                              /* N set on 32b result */
            if ((dst > 077777) || (dst < -0100000)) {
                V = 1;                                  /* J11,11/70 compat */
                Z = C = 0;                              /* Z = C = 0 */
                break;
                }
            R[srcspec] = dst & 0177777;
            R[srcspec | 1] = (src - (src2 * dst)) & 0177777;
            Z = GET_Z (dst);
            V = C = 0;
            break;

        case 2:                                         /* ASH */
            if (!CPUO (OPT_EIS)) {
                setTRAP (TRAP_ILL);
                break;
                }
            src2 = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            src2 = src2 & 077;
            sign = GET_SIGN_W (R[srcspec]);
            src = sign? R[srcspec] | ~077777: R[srcspec];
            if (src2 == 0) {                            /* [0] */
                dst = src;
                V = C = 0;
                }
            else if (src2 <= 15) {                      /* [1,15] */
                dst = src << src2;
                i = (src >> (16 - src2)) & 0177777;
                V = (i != ((dst & 0100000)? 0177777: 0));
                C = (i & 1);
                }
            else if (src2 <= 31) {                      /* [16,31] */
                dst = 0;
                V = (src != 0);
                C = (src << (src2 - 16)) & 1;
                }
            else if (src2 == 32) {                      /* [32] = -32 */
                dst = -sign;
                V = 0;
                C = sign;
                }
            else {                                      /* [33,63] = -31,-1 */
                dst = (src >> (64 - src2)) | (-sign << (src2 - 32));
                V = 0;
                C = ((src >> (63 - src2)) & 1);
                }
            if (hst_ent) {
                hst_ent->src = src;
                hst_ent->dst = dst;
                }
            dst = R[srcspec] = dst & 0177777;
            N = GET_SIGN_W (dst);
            Z = GET_Z (dst);
            break;

        case 3:                                         /* ASHC */
            if (!CPUO (OPT_EIS)) {
                setTRAP (TRAP_ILL);
                break;
                }
            src2 = dstreg? R[dstspec]: ReadW (GeteaW (dstspec));
            src2 = src2 & 077;
            sign = GET_SIGN_W (R[srcspec]);
            src = (((uint32) R[srcspec]) << 16) | R[srcspec | 1];
            if (src2 == 0) {                            /* [0] */
                dst = src;
                V = C = 0;
                }
            else if (src2 <= 31) {                      /* [1,31] */
                dst = ((uint32) src) << src2;
                i = (src >> (32 - src2)) | (-sign << src2);
                V = (i != ((dst & 020000000000)? -1: 0));
                C = (i & 1);
                }
            else if (src2 == 32) {                      /* [32] = -32 */
                dst = -sign;
                V = 0;
                C = sign;
                }
            else {                                      /* [33,63] = -31,-1 */
                dst = (src >> (64 - src2)) | (-sign << (src2 - 32));
                V = 0;
                C = ((src >> (63 - src2)) & 1);
                }
            i = R[srcspec] = (dst >> 16) & 0177777;
            if (hst_ent) {
                hst_ent->src = src;
                hst_ent->dst = dst;
                }
            dst = R[srcspec | 1] = dst & 0177777;
            N = GET_SIGN_W (i);
            Z = GET_Z (dst | i);
            break;

        case 4:                                         /* XOR */
            if (CPUT (HAS_SXS)) {
                if (CPUT (IS_SDSD) && !dstreg) {        /* R,not R */
                    src2 = ReadMW (GeteaW (dstspec));
                    src = R[srcspec];
                    }
                else {
                    src = R[srcspec];
                    src2 = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
                    }
                dst = src ^ src2;
                if (hst_ent) {
                    hst_ent->src = src;
                    hst_ent->dst = dst;
                    }
                N = GET_SIGN_W (dst);
                Z = GET_Z (dst);
                V = 0;
                if (dstreg)
                    R[dstspec] = dst;
                else PWriteW (dst, last_pa);
                }
            else setTRAP (TRAP_ILL);
            break;

        case 5:                                         /* FIS */
            if (CPUO (OPT_FIS))
                fis11 (IR);
            else setTRAP (TRAP_ILL);
            break;

        case 6:                                         /* CIS */
            if (CPUT (CPUT_60) && (cm == MD_KER) &&     /* 11/60 MED? */
                (IR == 076600)) {
#ifdef HSC
    {   extern int32 hsc_cch_fetch;                     /* A308v2: hsc_mem.c's cache layer */
        hsc_cch_fetch = 1;                              /* A308v3: the immediate operand = instruction
                                                           stream (gen188's ring: the CMP's own #10
                                                           immediate landed in CHMR bit 0!) */
        }
#endif
                ReadE (PC | isenable);                  /* read immediate */
#ifdef HSC
    {   extern int32 hsc_cch_fetch;
        hsc_cch_fetch = 0;
        }
#endif
                PC = (PC + 2) & 0177777;
                }
            else if (CPUO (OPT_CIS))                    /* CIS option? */
                reason = cis11 (IR);
            else setTRAP (TRAP_ILL);
            break;

        case 7:                                         /* SOB */
            if (CPUT (HAS_SXS)) {
                R[srcspec] = (R[srcspec] - 1) & 0177777;
                if (hst_ent)
                    hst_ent->dst = R[srcspec];
                if (R[srcspec]) {
                    JMP_PC ((PC - dstspec - dstspec) & 0177777);
                    }
                }
            else setTRAP (TRAP_ILL);
            break;
            }                                           /* end switch EIS */
        break;                                          /* end case 007 */

/* Opcode 10: branches, traps, SOPs */

    case 010:
        switch ((IR >> 6) & 077) {                      /* decode IR<11:6> */

        case 000: case 001:                             /* BPL */
            if (N == 0) {
                BRANCH_F (IR);
                }
            break;

        case 002: case 003:                             /* BPL */
            if (N == 0) {
                BRANCH_B (IR);
                }
            break;

        case 004: case 005:                             /* BMI */
            if (N) {
                BRANCH_F (IR);
                }
            break;

        case 006: case 007:                             /* BMI */
            if (N) {
                BRANCH_B (IR);
                }
            break;

        case 010: case 011:                             /* BHI */
            if ((C | Z) == 0) {
                BRANCH_F (IR);
                }
            break;

        case 012: case 013:                             /* BHI */
            if ((C | Z) == 0) {
                BRANCH_B (IR);
                }
            break;

        case 014: case 015:                             /* BLOS */
            if (C | Z) {
                BRANCH_F (IR);
                }
            break;

        case 016: case 017:                             /* BLOS */
            if (C | Z) {
                BRANCH_B (IR);
                }
            break;

        case 020: case 021:                             /* BVC */
            if (V == 0) {
                BRANCH_F (IR);
                }
            break;

        case 022: case 023:                             /* BVC */
            if (V == 0) {
                BRANCH_B (IR);
                }
            break;

        case 024: case 025:                             /* BVS */
            if (V) {
                BRANCH_F (IR);
                }
            break;

        case 026: case 027:                             /* BVS */
            if (V) {
                BRANCH_B (IR);
                }
            break;

        case 030: case 031:                             /* BCC */
            if (C == 0) {
                BRANCH_F (IR);
                }
            break;

        case 032: case 033:                             /* BCC */
            if (C == 0) {
                BRANCH_B (IR);
                }
            break;

        case 034: case 035:                             /* BCS */
            if (C) {
                BRANCH_F (IR);
                }
            break;

        case 036: case 037:                             /* BCS */
            if (C) {
                BRANCH_B (IR);
                }
            break;

        case 040: case 041: case 042: case 043:         /* EMT */
            setTRAP (TRAP_EMT);
            break;

        case 044: case 045: case 046: case 047:         /* TRAP */
            setTRAP (TRAP_TRAP);
            break;

        case 050:                                       /* CLRB */
            N = V = C = 0;
            Z = 1;
            if (dstreg)
                R[dstspec] = R[dstspec] & 0177400;
            else WriteB (0, GeteaB (dstspec));
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = 0;
            }
            break;

        case 051:                                       /* COMB */
            dst = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (dst ^ 0377) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = 0;
            C = 1;
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 052:                                       /* INCB */
            dst = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (dst + 1) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = (dst == 0200);
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 053:                                       /* DECB */
            dst = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (dst - 1) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = (dst == 0177);
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 054:                                       /* NEGB */
            dst = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (-dst) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = (dst == 0200);
            C = (Z ^ 1);
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 055:                                       /* ADCB */
            dst = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (dst + C) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = (C && (dst == 0200));
            C = C & Z;
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 056:                                       /* SBCB */
            dst = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (dst - C) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = (C && (dst == 0177));
            C = (C && (dst == 0377));
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 057:                                       /* TSTB */
            dst = dstreg? R[dstspec] & 0377: ReadB (GeteaB (dstspec));
            if (hst_ent)
                hst_ent->dst = dst;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            V = C = 0;
            break;

        case 060:                                       /* RORB */
            src = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = ((src & 0377) >> 1) | (C << 7);
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            C = (src & 1);
            V = N ^ C;
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 061:                                       /* ROLB */
            src = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = ((src << 1) | C) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            C = GET_SIGN_B (src & 0377);
            V = N ^ C;
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 062:                                       /* ASRB */
            src = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = ((src & 0377) >> 1) | (src & 0200);
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            C = (src & 1);
            V = N ^ C;
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

        case 063:                                       /* ASLB */
            src = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            dst = (src << 1) & 0377;
            N = GET_SIGN_B (dst);
            Z = GET_Z (dst);
            C = GET_SIGN_B (src & 0377);
            V = N ^ C;
            if (dstreg)
                R[dstspec] = (R[dstspec] & 0177400) | dst;
            else PWriteB (dst, last_pa);
            if (hst_ent) {
                if (dstreg)
                    hst_ent->dst = R[dstspec];
                else hst_ent->dst = dst;
            }
            break;

/* Notes:
   - MTPS cannot alter the T bit
   - MxPD must mask GeteaW returned address, dspace is from cm not pm
   - MxPD must set MMR1 for SP recovery in case of fault
*/

        case 064:                                       /* MTPS */
            if (CPUT (HAS_MXPS)) {
                dst = dstreg? R[dstspec]: ReadB (GeteaB (dstspec));
                if (cm == MD_KER) {
                    ipl = (dst >> PSW_V_IPL) & 07;
                    trap_req = calc_ints (ipl, trap_req);
                    }
                N = (dst >> PSW_V_N) & 01;
                Z = (dst >> PSW_V_Z) & 01;
                V = (dst >> PSW_V_V) & 01;
                C = (dst >> PSW_V_C) & 01;
                }
            else setTRAP (TRAP_ILL);
            break;

        case 065:                                       /* MFPD */
            if (CPUT (HAS_MXPY)) {
                if (dstreg) {
                    if ((dstspec == 6) && (cm != pm))
                        dst = STACKFILE[pm];
                    else dst = R[dstspec];
                    }
                else dst = ReadW ((GeteaW (dstspec) & 0177777) | calc_ds (pm));
                N = GET_SIGN_W (dst);
                Z = GET_Z (dst);
                V = 0;
                SP = (SP - 2) & 0177777;
                reg_mods = calc_MMR1 (0366);
                if (update_MM)
                    MMR1 = reg_mods;
                if (hst_ent)
                    hst_ent->dst = dst;
                WriteW (dst, SP | dsenable);
                if ((cm == MD_KER) && (SP < (STKLIM + STKL_Y)))
                    set_stack_trap (SP);
                }
            else setTRAP (TRAP_ILL);
            break;

        case 066:                                       /* MTPD */
            if (CPUT (HAS_MXPY)) {
                dst = ReadW (SP | dsenable);
                N = GET_SIGN_W (dst);
                Z = GET_Z (dst);
                V = 0;
                SP = (SP + 2) & 0177777;
                reg_mods = 026;
                if (update_MM)
                    MMR1 = reg_mods;
                if (hst_ent)
                    hst_ent->dst = dst;
                if (dstreg) {
                    if ((dstspec == 6) && (cm != pm))
                        STACKFILE[pm] = dst;
                    else R[dstspec] = dst;
                    }
                else WriteW (dst, (GeteaW (dstspec) & 0177777) | calc_ds (pm));
                }
            else setTRAP (TRAP_ILL);
            break;

        case 067:                                       /* MFPS */
            if (CPUT (HAS_MXPS)) {
                dst = get_PSW () & 0377;
                N = GET_SIGN_B (dst);
                Z = GET_Z (dst);
                V = 0;
                if (dstreg)
                    R[dstspec] = (dst & 0200)? 0177400 | dst: dst;
                else WriteB (dst, GeteaB (dstspec));
                }
            else setTRAP (TRAP_ILL);
            break;

        default:
            setTRAP (TRAP_ILL);
            break;
            }                                           /* end switch SOPs */
        break;                                          /* end case 010 */

/* Opcodes 11 - 16: double operand byte instructions

   Cmp: v = [sign (src) != sign (src2)] and [sign (src2) = sign (result)]
   Sub: v = [sign (src) != sign (src2)] and [sign (src) = sign (result)]
*/

    case 011:                                           /* MOVB */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            ea = GeteaB (dstspec);
            dst = R[srcspec] & 0377;
            }
        else {
            dst = srcreg? R[srcspec] & 0377: ReadB (GeteaB (srcspec));
            if (!dstreg)
                ea = GeteaB (dstspec);
            }
        N = GET_SIGN_B (dst);
        Z = GET_Z (dst);
        V = 0;
        if (dstreg)
            R[dstspec] = (dst & 0200)? 0177400 | dst: dst;
        else WriteB (dst, ea);
        if (hst_ent) {
            hst_ent->src = srcreg? R[srcspec]: dst;
            hst_ent->dst = dstreg? R[dstspec]: dst;
            }
        break;

    case 012:                                           /* CMPB */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadB (GeteaB (dstspec));
            src = R[srcspec] & 0377;
            }
        else {
            src = srcreg? R[srcspec] & 0377: ReadB (GeteaB (srcspec));
            src2 = dstreg? R[dstspec] & 0377: ReadB (GeteaB (dstspec));
            }
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = src2;
            }
        dst = (src - src2) & 0377;
        N = GET_SIGN_B (dst);
        Z = GET_Z (dst);
        V = GET_SIGN_B ((src ^ src2) & (~src2 ^ dst));
        C = (src < src2);
        break;

    case 013:                                           /* BITB */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadB (GeteaB (dstspec));
            src = R[srcspec] & 0377;
            }
        else {
            src = srcreg? R[srcspec] & 0377: ReadB (GeteaB (srcspec));
            src2 = dstreg? R[dstspec] & 0377: ReadB (GeteaB (dstspec));
            }
        dst = (src2 & src) & 0377;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_B (dst);
        Z = GET_Z (dst);
        V = 0;
        break;

    case 014:                                           /* BICB */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadMB (GeteaB (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadB (GeteaB (srcspec));
            src2 = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            }
        dst = (src2 & ~src) & 0377;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_B (dst);
        Z = GET_Z (dst);
        V = 0;
        if (dstreg)
            R[dstspec] = (R[dstspec] & 0177400) | dst;
        else PWriteB (dst, last_pa);
        break;

    case 015:                                           /* BISB */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadMB (GeteaB (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadB (GeteaB (srcspec));
            src2 = dstreg? R[dstspec]: ReadMB (GeteaB (dstspec));
            }
        dst = (src2 | src) & 0377;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_B (dst);
        Z = GET_Z (dst);
        V = 0;
        if (dstreg)
            R[dstspec] = (R[dstspec] & 0177400) | dst;
        else PWriteB (dst, last_pa);
        break;

    case 016:                                           /* SUB */
        if (CPUT (IS_SDSD) && srcreg && !dstreg) {      /* R,not R */
            src2 = ReadMW (GeteaW (dstspec));
            src = R[srcspec];
            }
        else {
            src = srcreg? R[srcspec]: ReadW (GeteaW (srcspec));
            src2 = dstreg? R[dstspec]: ReadMW (GeteaW (dstspec));
            }
        dst = (src2 - src) & 0177777;
        if (hst_ent) {
            hst_ent->src = src;
            hst_ent->dst = dst;
            }
        N = GET_SIGN_W (dst);
        Z = GET_Z (dst);
        V = GET_SIGN_W ((src ^ src2) & (~src ^ dst));
        C = (src2 < src);
        if (dstreg)
            R[dstspec] = dst;
        else PWriteW (dst, last_pa);
        break;

/* Opcode 17: floating point */

    case 017:
        if (CPUO (OPT_FPP))
            fp11 (IR);                  /* call fpp */
        else setTRAP (TRAP_ILL);
        break;                                          /* end case 017 */
        }                                               /* end switch op */
    }                                                   /* end main loop */

/* Simulation halted */

PSW = get_PSW ();
for (i = 0; i < 6; i++)
    REGFILE[i][rs] = R[i];
STACKFILE[cm] = SP;
saved_PC = PC & 0177777;
pcq_r->qptr = pcq_p;                                    /* update pc q ptr */
set_r_display (rs, cm);
return reason;
}

/* Effective address calculations

   Inputs:
        spec    =       specifier <5:0>
   Outputs:
        ea      =       effective address
                        <15:0> =  virtual address
                        <16> =    instruction/data data space
                        <18:17> = mode

   Data space calculation: the PDP-11 features both instruction and data
   spaces.  Instruction space contains the instruction and any sequential
   add ons (eg, immediates, absolute addresses).  Data space contains all
   data operands and indirect addresses.  If data space is enabled, then
   memory references are directed according to these rules:

        Mode    Index ref       Indirect ref            Direct ref
        10..16  na              na                      data
        17      na              na                      instruction
        20..26  na              na                      data
        27      na              na                      instruction
        30..36  na              data                    data
        37      na              instruction (absolute)  data
        40..46  na              na                      data
        47      na              na                      instruction
        50..56  na              data                    data
        57      na              instruction             data
        60..67  instruction     na                      data
        70..77  instruction     data                    data

   According to the PDP-11 Architecture Handbook, MMR1 records all
   autoincrement and autodecrement operations, including those which
   explicitly reference the PC.  For the J-11, this is only true for
   autodecrement operands, autodecrement deferred operands, and
   autoincrement destination operands that involve a write to memory.
   The simulator follows the Handbook, for simplicity.

   Notes:

   - dsenable will direct a reference to data space if data space is enabled
   - ds will direct a reference to data space if data space is enabled AND if
        the specifier register is not PC; this is used for 17, 27, 37, 47, 57
   - Modes 2x, 3x, 4x, and 5x must update MMR1 if updating enabled
   - Modes 46 and 56 must check for stack overflow if kernel mode
*/

/* Effective address calculation for words */

int32 GeteaW (int32 spec)
{
int32 adr, reg, ds;

reg = spec & 07;                                        /* register number */
ds = (reg == 7)? isenable: dsenable;                    /* dspace if not PC */
switch (spec >> 3) {                                    /* decode spec<5:3> */

    default:                                            /* can't get here */
    case 1:                                             /* (R) */
        return (R[reg] | ds);

    case 2:                                             /* (R)+ */
        R[reg] = ((adr = R[reg]) + 2) & 0177777;
        reg_mods = calc_MMR1 (020 | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
#ifdef HSC
        if (reg == 7) {                                 /* A321b: mode 27 - the immediate word
                                                           at PC is I-stream, but it is read by
                                                           the CALLER: arm the one-shot pend,
                                                           consumed by the very next wrapper
                                                           call (the operand read) */
            extern int32 hsc_cch_pend;
            hsc_cch_pend = 1;
            }
#endif
        return (adr | ds);

    case 3:                                             /* @(R)+ */
        R[reg] = ((adr = R[reg]) + 2) & 0177777;
        reg_mods = calc_MMR1 (020 | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
#ifdef HSC
        if (reg == 7) {                                 /* A321b: mode 37 (@#absolute) - the
                                                           pointer word at PC is I-stream; the
                                                           deferred value read (caller) = data */
            extern int32 hsc_cch_fetch;
            hsc_cch_fetch = 1;
            adr = ReadW (adr | ds);
            hsc_cch_fetch = 0;
            return (adr | dsenable);
            }
#endif
        adr = ReadW (adr | ds);
        return (adr | dsenable);

    case 4:                                             /* -(R) */
        adr = R[reg] = (R[reg] - 2) & 0177777;
        reg_mods = calc_MMR1 (0360 | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
        if ((reg == 6) && (cm == MD_KER) && (adr < (STKLIM + STKL_Y)))
            set_stack_trap (adr);
        return (adr | ds);

    case 5:                                             /* @-(R) */
        adr = R[reg] = (R[reg] - 2) & 0177777;
        reg_mods = calc_MMR1 (0360 | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
        if ((reg == 6) && (cm == MD_KER) && (adr < (STKLIM + STKL_Y)))
            set_stack_trap (adr);
#ifdef HSC
        if (reg == 7) {                                 /* A321b: @-(PC) - self-PC-relative
                                                           pointer word = I-stream (rare) */
            extern int32 hsc_cch_fetch;
            hsc_cch_fetch = 1;
            adr = ReadW (adr | ds);
            hsc_cch_fetch = 0;
            return (adr | dsenable);
            }
#endif
        adr = ReadW (adr | ds);
        return (adr | dsenable);

    case 6:                                             /* d(r) */
#ifdef HSC
        hsc_cch_fetch = 1;                              /* A310: the displacement word = the
                                                            instruction stream - NOT a data ref
                                                            (gen196: the sub-test's self-reads were
                                                            being eaten by the retired window rule;
                                                            the stream class = these flagged sites
                                                            only) */
#endif
        adr = ReadW (PC | isenable);
#ifdef HSC
        hsc_cch_fetch = 0;
#endif
        PC = (PC + 2) & 0177777;
        return (((R[reg] + adr) & 0177777) | dsenable);

    case 7:                                             /* @d(R) */
#ifdef HSC
        hsc_cch_fetch = 1;                              /* A310: the displacement word */
#endif
        adr = ReadW (PC | isenable);
#ifdef HSC
        hsc_cch_fetch = 0;                              /* the SECOND ReadW below = the real
                                                           data access (M[M[PC]] for @#n) */
#endif
        PC = (PC + 2) & 0177777;
        adr = ReadW (((R[reg] + adr) & 0177777) | dsenable);
        return (adr | dsenable);
        }                                               /* end switch */
}

/* Effective address calculation for bytes */

int32 GeteaB (int32 spec)
{
int32 adr, reg, ds, delta;

reg = spec & 07;                                        /* reg number */
ds = (reg == 7)? isenable: dsenable;                    /* dspace if not PC */
switch (spec >> 3) {                                    /* decode spec<5:3> */

    default:                                            /* can't get here */
    case 1:                                             /* (R) */
        return (R[reg] | ds);

    case 2:                                                     /* (R)+ */
        delta = 1 + (reg >= 6);                         /* 2 if R6, PC */
        R[reg] = ((adr = R[reg]) + delta) & 0177777;
        reg_mods = calc_MMR1 ((delta << 3) | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
#ifdef HSC
        if (reg == 7) {                                 /* A321b: byte immediate - the pend is
                                                           consumed by the caller's byte read */
            extern int32 hsc_cch_pend;
            hsc_cch_pend = 1;
            }
#endif
        return (adr | ds);

    case 3:                                             /* @(R)+ */
        R[reg] = ((adr = R[reg]) + 2) & 0177777;
        reg_mods = calc_MMR1 (020 | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
#ifdef HSC
        if (reg == 7) {                                 /* A321b: @#absolute - pointer word first */
            extern int32 hsc_cch_fetch;
            hsc_cch_fetch = 1;
            adr = ReadW (adr | ds);
            hsc_cch_fetch = 0;
            return (adr | dsenable);
            }
#endif
        adr = ReadW (adr | ds);
        return (adr | dsenable);

    case 4:                                             /* -(R) */
        delta = 1 + (reg >= 6);                         /* 2 if R6, PC */
        adr = R[reg] = (R[reg] - delta) & 0177777;
        reg_mods = calc_MMR1 ((((-delta) & 037) << 3) | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
        if ((reg == 6) && (cm == MD_KER) && (adr < (STKLIM + STKL_Y)))
            set_stack_trap (adr);
        return (adr | ds);

    case 5:                                             /* @-(R) */
        adr = R[reg] = (R[reg] - 2) & 0177777;
        reg_mods = calc_MMR1 (0360 | reg);
        if (update_MM && (reg != 7))
            MMR1 = reg_mods;
        if ((reg == 6) && (cm == MD_KER) && (adr < (STKLIM + STKL_Y)))
            set_stack_trap (adr);
#ifdef HSC
        if (reg == 7) {                                 /* A321b: @-(PC) - rare, symmetric */
            extern int32 hsc_cch_fetch;
            hsc_cch_fetch = 1;
            adr = ReadW (adr | ds);
            hsc_cch_fetch = 0;
            return (adr | dsenable);
            }
#endif
        adr = ReadW (adr | ds);
        return (adr | dsenable);

    case 6:                                             /* d(r) */
#ifdef HSC
        hsc_cch_fetch = 1;                              /* A310: the displacement word = the
                                                            instruction stream (GeteaB twin) */
#endif
        adr = ReadW (PC | isenable);
#ifdef HSC
        hsc_cch_fetch = 0;
#endif
        PC = (PC + 2) & 0177777;
        return (((R[reg] + adr) & 0177777) | dsenable);

    case 7:                                             /* @d(R) */
#ifdef HSC
        hsc_cch_fetch = 1;                              /* A310: the displacement word */
#endif
        adr = ReadW (PC | isenable);
#ifdef HSC
        hsc_cch_fetch = 0;                              /* the second ReadW = the real data access */
#endif
        PC = (PC + 2) & 0177777;
        adr = ReadW (((R[reg] + adr) & 0177777) | dsenable);
        return (adr | dsenable);
        }                                               /* end switch */
}

/* Read byte and word routines, read only and read-modify-write versions

   Inputs:
        va      =       virtual address, <18:16> = mode, I/D space
   Outputs:
        data    =       data read from memory or I/O space
*/

int32 ReadE (int32 va)
{
int32 pa, data;

if ((va & 1) && CPUT (HAS_ODD)) {                       /* odd address? */
    setCPUERR (CPUE_ODD);
#ifdef HSC
    hsc_odd_note (va);                                 /* A283: the odd-abort witness */
#endif
    ABORT (TRAP_ODD);
    }
pa = relocR (va);                                       /* relocate */
#ifdef HSC
hsc_cur_va = va;                                        /* A261: for the NXM witness (ReadE =
                                                           the autoinc/autodec operand read -
                                                           the SDI task's (R4)+ / -(R4) path;
                                                           this was the site the first A261
                                                           build missed: vec=4 pc_was=412
                                                           printed NO witness because it
                                                           aborted HERE, not in PReadW) */
#endif
if (BPT_SUMM_RD &&
    (sim_brk_test (va & 0177777, BPT_RDVIR) ||
     sim_brk_test (pa, BPT_RDPHY)))                     /* read breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
if (ADDR_IS_MEM (pa))                                   /* memory address? */
    return RdMemW (pa);
if ((pa < IOPAGEBASE) ||                                /* not I/O address */
    (CPUT (CPUT_J) && (pa >= IOBA_CPU))) {              /* or J11 int reg? */
        setCPUERR (CPUE_NXM);
#ifdef HSC
        hsc_nxm_note (hsc_cur_va, pa);                  /* A261: name the dead operand */
#endif
        ABORT (TRAP_NXM);
        }
#ifdef HSC
{   extern void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte);   /* A330: 3.3.6 - the explicit I/O-page ref records its MISS verdict */
    hsc_cch_iopg_ref (pa, 0, 0);
    }
#endif
if (iopageR (&data, pa, READ) != SCPE_OK) {             /* invalid I/O addr? */
    setCPUERR (CPUE_TMO);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                      /* A261: name the dead operand */
#endif
    ABORT (TRAP_NXM);
    }
return data;
}

int32 ReadW (int32 va)
{
int32 pa;

if ((va & 1) && CPUT (HAS_ODD)) {                       /* odd address? */
    setCPUERR (CPUE_ODD);
#ifdef HSC
    hsc_odd_note (va);                                 /* A283: the odd-abort witness */
#endif
    ABORT (TRAP_ODD);
    }
pa = relocR (va);                                       /* relocate */
#ifdef HSC
hsc_cur_va = va;                                        /* A261: for the NXM witness */
/* A353 (gen-278 CAMERA): THE ANSWER WINDOW, READ SIDE.  The gen-277
   film: after the command block lands in the 060000 window (the MOV
   (R1)+,(R2)+ block move at 040456 - 7 words from [40510]:
   240,240,240,240,13705,177752 - the -26 is a COMMAND WORD, not a
   seed!), the loop at 040462-040470 does TST x(R3) / TST (R3)+ /
   JSR the waiter per word, R3 walking va 020000-020016 (the A344
   K-structure land!) and R4 walking a 7-entry table at 040526 (+4).
   THE ANSWERS ARE EXPECTED IN THE 020000 WINDOW.  This trap prints
   every READ of va 020000-020030 (value+pc) - the TSTs themselves
   fuel it; the cells' values per poll, and the moment one changes
   (or never does), go on film.  A351's echo RETRACTED this gen (the
   block move re-owns the 060012 word every round; an echo there can
   only corrupt a command). */
/* A387 v1 (gen-330): THE INVERTED BISECTION - A353 LIVE, A358 RAW.
   The gen-330 film dig (317 vs 329, the PIO layer - the one layer
   every elimination table missed): (1) the FW reads WBUSR (PIO
   170022 = CADR>>1 = for window accesses the CURRENT WADR BASE)
   EXACTLY 65,536 times in the download probe loop in BOTH builds,
   then the arms part: the LIVING boot's WBUSR=3 read + CMSPLIT exit
   launch the 144530/144064 task family (the RSPQ record walk at
   CM 015000+, WBUSR barrier per rung, 1408 launches) - the RAW boot
   launches NONE (0) and restarts at the manifest (020554).  (2) The
   A358 camera fires ZERO times pre-fork in the dying arm (97
   value-changes in living, all the 144156-ladder/ritual pcs) - IT
   CANNOT CARRY THE FORK, so the agreed A358-first bisection was
   inverted.  (3) THE CARRIER CANDIDATE, NAMED IN CODE: PReadW for
   any memory address returns RdMemW(pa) = the hsc_cch_RdW MACRO -
   THE CACHED WRAPPER (hsc_cch_cacheable: CMEM = cacheable, A323).
   The A353 camera's ~131K download-era reads are NON-LCK, so in the
   living build each is an EXTRA CACHED READ (J-11 cache fill/hit/
   eviction + CHMR verdict machinery) - 131K cache transactions the
   raw twin (hsc_rawwin_rd -> RdxMemW) never performs.  Cache state
   is FW-VISIBLE (stale-vs-fresh hits) - the gen-329 "CADR/CDATA
   bookkeeping residue" basket was wrong; for non-LCK reads those
   regs are overwritten identically by the operand read.  THE CUT:
   restore A353's side-effectful PReadW (cache churn returns), keep
   A358 raw (it never fires pre-fork in the dying arm).  E1 boots ->
   the carrier = the A353 cache churn, named to one camera.  E2 dies
   -> crisis result: no camera can carry it (A358 dead pre-fork,
   heart/ledger print-only) - reopen at the cache-coherency law
   (the port's raw PUTW never invalidates the FW's cached CM view). */
if (((va & 0177777) >= 020000) && ((va & 0177777) < 020100) && sim_log)
    fprintf (sim_log, "A353: ansrd va=%o = %o at pc=%o\n",
        va & 0177777, PReadW (pa), (uint16) inst_pc);
/* A358 (gen-286 CAMERA): THE LATE LOOP'S OWN POLLS.  The gen-285
   film: the stub fetches (pc 020000) cluster in the film's first
   3/4 - the LATE spin never calls the stub; its body = the repeated
   window reads of PAIR3 (CM 0144400/402, currently 032200/0200,
   via wadr=31100 aliases va 17762400-402/17763400-402).  Trap those
   poll VAs read-side: the loop's pcs + every value change.  (The
   CWIN lane sees the same reads but prints no pc; the A357 quantum
   camera never samples in the late window - vacuous, not silent.) */
if ((((va & 0177777) >= 0162400) && ((va & 0177777) <= 0162406)) ||
    (((va & 0177777) >= 0163400) && ((va & 0177777) <= 0163406))) {
    static int32 a358_last = -1;
    extern int32 WADR[128][8];                           /* A388 (gen-330): CAMERA LAW #4
                                                            bit the A383 v2 helper
                                                            ITSELF: this camera's pa
                                                            is the IO-PAGE physical
                                                            form (17762400 = the
                                                            22-bit alias of va
                                                            0162400), not a CMEM
                                                            address - hsc_rawwin_rd
                                                            returned -1 for every
                                                            read since gen-321 (v ==
                                                            a358_last = -1 forever =
                                                            the lane's silent death;
                                                            the gen-330 film: zero
                                                            A358 prints + the A359
                                                            announce prints showing
                                                            the 37777777777 = -1
                                                            form).  Behavior-neutral
                                                            (the announce sites fired
                                                            24x in both boots; the
                                                            FW's own operand reads go
                                                            through cwin_rd
                                                            untouched) - but the lane
                                                            must see true storage
                                                            again.  Translate the VA
                                                            exactly like cwin_rd
                                                            (live WINDR/WADR state),
                                                            THEN raw. */
    extern int32 WINDR;
    int32 rg = (va >> 9) & 07;
    int32 v = hsc_rawwin_rd ((((WADR[WINDR][rg] & 0177600) << 2) |
        (va & 0777)) + CMEMBASE);
    if (sim_log && (v != a358_last))
        fprintf (sim_log, "A358: pair3rd va=%o = %o at pc=%o\n",
            va & 0177777, v, (uint16) inst_pc);
    a358_last = v;
    /* A359 (gen-288) RETIRED (gen-357, Dana's call - the adapter-honesty
       law's cleanest case): the module-announcement write.  Its premise
       (pc 0144156 = the module-recognition ladder polling pair3's ID
       cell) died at gen-292 - pair3's head decoded as the loader's work
       queue - but the key (va 0162400 + pc 0144156 + any non-ladder
       value) matched the POOL WALK's own traffic perfectly: 0144156 =
       CMWALK's `TST @R5' (the current chain node's word0 test) and
       0162400 = window 2 offset 400 = the word0 of every chain node at
       an x400 window position.  Every fire since gen-288 = CHAIN
       POISON: the walk's link (a "non-ladder value" by construction)
       overwritten with 074017 -> the phantom node at 0o360074 {0,0} ->
       the chain truncated past the link.  Film-proven twice in
       ReproKH_352 (console: "A359: module announce ... 40000 -> 074017"
       = the link to rung 2 = CM 160000, severing rungs 2/3/4 =
       196,608 bytes; "... 32200 -> 074017" = the link to the 12KB front
       tail) and once in 356 (identical first truncation) - ~204KB of
       the 256KB pool severed by our own satellite, the direct cause of
       the 52-byte demand's code-22 death against the 2.2KB residue.
       THE FULL-CIRCLE RECEIPTS: gen-352's "odd terminator 74017" =
       A359's phantom, never a protocol; the "SUBLBI planted the
       checksum cell" story = A359 planted it; A410 (the 74017 answer
       cut) was built to ANSWER at a cell our own satellite was
       POISONING.  The write is removed; the A358 read camera above
       stays as the retirement verifier (on the next boot it films the
       walk testing these cells clean, links intact). */
    }
#endif
if (BPT_SUMM_RD &&
    (sim_brk_test (va & 0177777, BPT_RDVIR) ||
     sim_brk_test (pa, BPT_RDPHY)))                     /* read breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
return PReadW (pa);
}

int32 ReadB (int32 va)
{
int32 pa;

pa = relocR (va);                                       /* relocate */
#ifdef HSC
hsc_cur_va = va;                                        /* A261: for the NXM witness */
#endif
if (BPT_SUMM_RD &&
    (sim_brk_test (va & 0177777, BPT_RDVIR) ||
     sim_brk_test (pa, BPT_RDPHY)))                     /* read breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
return PReadB (pa);
}

/* Read word with breakpoint check: if a data breakpoint is encountered,
   set reason accordingly but don't do an ABORT.  This is used when we want
   to break after doing the operation, used for interrupt processing.  */
int32 ReadCW (int32 va)
{
int32 pa;

if ((va & 1) && CPUT (HAS_ODD)) {                       /* odd address? */
    setCPUERR (CPUE_ODD);
#ifdef HSC
    hsc_odd_note (va);                                 /* A283: the odd-abort witness */
#endif
    ABORT (TRAP_ODD);
    }
pa = relocR (va);                                       /* relocate */
if (BPT_SUMM_RD &&
    (sim_brk_test (va & 0177777, BPT_RDVIR) ||
     sim_brk_test (pa, BPT_RDPHY)))                     /* read breakpoint? */
    reason = STOP_IBKPT;                                /* report that */
return PReadW (pa);
}

int32 ReadMW (int32 va)
{
#ifdef HSC
hsc_cur_va = va;                                        /* A261/A310d: the NXM witness's VA (the
                                                           RMW path never set it originally) */
#endif
if ((va & 1) && CPUT (HAS_ODD)) {                       /* odd address? */
    setCPUERR (CPUE_ODD);
#ifdef HSC
    hsc_odd_note (va);                                 /* A283: the odd-abort witness */
#endif
    ABORT (TRAP_ODD);
    }
last_pa = relocW (va);                                  /* reloc, wrt chk */
if (BPT_SUMM_RW &&
    (sim_brk_test (va & 0177777, BPT_RWVIR) ||
     sim_brk_test (last_pa, BPT_RWPHY)))                /* read or write breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
/* A334: THE RMW READ IS A REAL BUS CYCLE (Data chip spec 5.5.2.2: "The
   read operation is identical to a RO microinstruction"; 3.3.6: the
   CHMR samples MMISS-L in ALL external I/O read microcycles).  V1
   routed it through PReadW - the PLAIN path, invisible to the cache:
   no line lookup, no hit-serve, no CHMR record, no fill.  The gen-252
   autopsy: the 42344 verify loop demands CHMR bit2 = the RMW read's
   verdict (its window = [f42344(M), RMW-rd(HIT), wr(H), f42346(M)] on
   the real chip; ours showed the wr with NO read before it - the
   missing [52] slot); with the read routed, every existing oracle was
   re-audited by window arithmetic and survives (the family's 44146
   BIS pair lands >= 6 refs outside sample windows; the crux's 41020
   BIC pair shifts it but bit1 = the TST's own iopg read = 0 either
   way; the 40572/40406/41244 checks' bit positions hold).  The A310j/
   A310d retirement note is superseded by this. */
#ifdef HSC
{   extern int32 hsc_cch_RdW (int32 pa);                 /* the cache layer (A334) */
    if (ADDR_IS_PMEM (last_pa) || ADDR_IS_CMEM (last_pa))   /* A334b: CACHE-SCOPE ONLY -
                                                            the gen-253 boot HALT filmed the
                                                            crime: an iopage RMW read (the
                                                            ROM's own PAR/PDR setup) fell to
                                                            hsc_RdMemW = the RAW path with NO
                                                            DIB dispatch -> NXM abort -> vec 4
                                                            -> dead at ROM boot.  PM/CM route
                                                            through the cache; EVERYTHING ELSE
                                                            (iopage, DM, the gap) keeps PReadW,
                                                            the full plain path.
                                                            A338a dead with A338b (gen-259
                                                            film: the read half's vec-114
                                                            parity trap at INIPIO's 12226
                                                            `CLR (R4)` - CLR is a pure DATO
                                                            write on the bus; the read half
                                                            was a spurious trap source). */
        return hsc_cch_RdW (last_pa);
    }
#endif
return PReadW (last_pa);
}

int32 ReadMB (int32 va)
{
#ifdef HSC
hsc_cur_va = va;                                        /* A310d: the VA consistency */
#endif
last_pa = relocW (va);                                  /* reloc, wrt chk */
if (BPT_SUMM_RW &&
    (sim_brk_test (va & 0177777, BPT_RWVIR) ||
     sim_brk_test (last_pa, BPT_RWPHY)))                /* read or write breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
/* A334: the byte twin - see ReadMW (the RMW read routes through the
   cache layer; 5.5.2.2's read is a full RO-class cycle). */
#ifdef HSC
{   extern int32 hsc_cch_RdB (int32 pa);                 /* the cache layer (A334) */
    if (ADDR_IS_PMEM (last_pa) || ADDR_IS_CMEM (last_pa))   /* A334b: CACHE-SCOPE ONLY -
                                                           the gen-253 boot HALT filmed the
                                                           crime: an iopage RMW read (the
                                                           ROM's own PAR/PDR setup) fell to
                                                           hsc_RdMemW = the RAW path with NO
                                                           DIB dispatch -> NXM abort -> vec 4
                                                           -> dead at ROM boot.  PM/CM route
                                                           through the cache; EVERYTHING ELSE
                                                           (iopage, DM, the gap) keeps PReadW,
                                                           the full plain path. */
        return hsc_cch_RdB (last_pa);
    }
#endif
return PReadB (last_pa);
}

int32 PReadW (int32 pa)
{
int32 data;

/* A394d+A396: THE CELL-READ CAMERA, v2 - PM reads print in no lane (the
   film-visibility law). The session-7 decode (gen-340 era): the gate at
   043754 ran USER mode with MMR3 UDS set (BIS #17,@#172516 at DBG
   12,488,203, the instruction live-read at PM 15740), so its VA 020516
   operand reads take GeteaW's (adr|dsenable) form through UDPAR1 = 0o1440
   -> PM 0o144516 - the task's D-SPACE state cell (holds 2, live-verified
   in the parked corpse). A396 = that cell, read side; A393b (PWrite*) has
   the write side. A394d keeps the three I-file twins (020516/046516/
   064516): their SILENCE in the death era is the exoneration on film.
   V2 LAW: ONE bus cycle. v1's print called RdMemW itself (a SECOND cached
   read: line-fill/hit + CHMR churn) and the return performed a THIRD -
   the camera perturbed the very hit/miss verdicts it filmed. Read once,
   print the served word. */
if (ADDR_IS_MEM (pa)) {                                 /* memory address? */
    int32 dcell = RdMemW (pa);                          /* the ONE cycle */
    if (pa == 0144516)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A396: cell rd 144516 = %06o at %06o\n",
            dcell, (uint16) inst_pc);
    else if (pa == 0020516 || pa == 0046516 || pa == 0064516)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A394d: cell rd %06o = %06o at %06o\n",
            pa, dcell, (uint16) inst_pc);
    else if (pa == 000230 || pa == 000232)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A397: vec230 rd %06o = %06o at %06o\n",
            pa, dcell, (uint16) inst_pc);
    return dcell;
    }
if (pa < IOPAGEBASE) {                                  /* not I/O address? */
    setCPUERR (CPUE_NXM);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                      /* A261: name the dead operand */
#endif
    ABORT (TRAP_NXM);
    }
#ifdef HSC
{   extern void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte);   /* A330: 3.3.6 - the explicit I/O-page ref records its MISS verdict */
    hsc_cch_iopg_ref (pa, 0, 0);
    }
#endif
if (iopageR (&data, pa, READ) != SCPE_OK) {             /* invalid I/O addr? */
    setCPUERR (CPUE_TMO);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                  /* A261: name the dead operand (the iopage-miss path) */
#endif
    ABORT (TRAP_NXM);
    }
return data;
}

int32 PReadB (int32 pa)
{
int32 data;

if (ADDR_IS_MEM (pa))                                   /* memory address? */
    return RdMemB (pa);
if (pa < IOPAGEBASE) {                                  /* not I/O address? */
    setCPUERR (CPUE_NXM);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                      /* A261: name the dead operand */
#endif
    ABORT (TRAP_NXM);
    }
#ifdef HSC
{   extern void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte);   /* A330: 3.3.6 - the explicit I/O-page ref records its MISS verdict */
    hsc_cch_iopg_ref (pa, 0, 1);
    }
#endif
if (iopageR (&data, pa, READ) != SCPE_OK) {             /* invalid I/O addr? */
    setCPUERR (CPUE_TMO);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                  /* A261: name the dead operand (the iopage-miss path) */
#endif
    ABORT (TRAP_NXM);
    }
return ((pa & 1)? data >> 8: data) & 0377;
}

/* Write byte and word routines

   Inputs:
        data    =       data to be written
        va      =       virtual address, <18:16> = mode, I/D space, or
        pa      =       physical address
   Outputs: none
*/

void WriteW (int32 data, int32 va)
{
int32 pa;

if ((va & 1) && CPUT (HAS_ODD)) {                       /* odd address? */
    setCPUERR (CPUE_ODD);
#ifdef HSC
    hsc_odd_note (va);                                 /* A283: the odd-abort witness */
#endif
    ABORT (TRAP_ODD);
    }
pa = relocW (va);                                       /* relocate */
#ifdef HSC
hsc_cur_va = va;                                        /* A261: for the NXM witness */
/* A350 (gen-275 CAMERA): THE -26 AUTHOR TRAP.  The gen-274 film: the
   dispatcher's R4=177752 came from VA 0410 - but the A349 physical
   camera (pa 0410-0430) caught NOTHING after ROM init: the EXEC phase
   reprogrammed KPAR0 (the PAR table at PM 071770, +0o100 per 8KB
   page), so the verdict's store landed at a TRANSLATED pa - and the
   value-keyed PM dump finds -26 only as post-mortem stack copies
   (056776/065202/070664...) and nothing at any pa==0410 mod 020000.
   This trap is MMU-proof and cache-path-proof: every WORD store of
   the negated blink code prints its va/pa/pc - the FIRST store in
   film order = the author; the rest = the report's propagation. */
if (((data & 0177777) == 0177752) && sim_log)
    fprintf (sim_log, "A350: -26 store va=%o pa=%o at pc=%o\n",
        va & 0177777, pa, (uint16) inst_pc);
/* A352 (gen-277 CAMERA): THE WCS WINDOW BLOCK, ALL STORES.  The gen-
   276 film: the A351 echo fired 7/7 (177752 -> 000026 at pa 064012)
   yet the handshake STILL failed (the identical endgame, no WCS
   reads) - so either the expected answer is not +26, or the CMP's
   (R4) reads a different cell than the seed's, or the seed is not
   the -26 store at all.  Film every store into the window block
   va 060000-060076 with value + pc (the A350 trap only keyed -26). */
if (((va & 0177777) >= 060000) && ((va & 0177777) < 060100) && sim_log)
    fprintf (sim_log, "A352: winstore va=%o = %o at pc=%o\n",
        va & 0177777, data & 0177777, (uint16) inst_pc);
/* A351 (gen-276 cut): THE WCS WINDOW'S SEED-AND-ECHO.  The gen-275
   trap CAUGHT the author: the FW itself stores 177752 (= NEG 0o26)
   at va 060012 (pa 064012 - the WCS load window #2's cell, wcs.md's
   060000 window), 7 rounds, from pc 040456 - INIKLD's driver at the
   second CMP R5,(R4) answer check (the file: 040420 MOV #5,R3 / JSR
   @#043606 THE WAITER / CMP R5,(R4); 040446 MOV #0702,R3 - the slow
   storm; 040456 the second check).  The shape = THE A344 LAW
   RELOCATED: the FW seeds the window cell, derives R5 = NEG(seed) at
   runtime, and demands the cell read the negation back - the
   satellite's echo.  Nobody answered (the 0o702 storms, the failure
   verdict = the blink's own 26).  The cut: on the seed store, answer
   immediately with the negation through PWriteW (the same path the
   FW's own store used - cache-coherent by construction; the waiter's
   030115-iteration poll loop ahead of the CMP is the timing window,
   so no countdown needed).  Falsifiable (gen-276): the 0702 storms
   VANISH, the 7 rounds collapse to first-try passes, and the boot
   proceeds into the WCS download proper (the .WCS bytes finally
   read - the vec-100 count jumps; 013440 microwords appear in PM). */
if (((va & 0177777) == 060012) && ((data & 0177777) == 0177752) && sim_log) {
    /* A351 RETRACTED (gen-278): the gen-277 film proved 040456 = the
       command block MOVE (MOV (R1)+,(R2)+, 7 words from [40510]) - the
       -26 is a COMMAND WORD, not a seed; the echo could only corrupt
       it (and the gen-276 boot confirmed: the echo fired 7/7 and the
       handshake still failed).  Print-only now. */
    fprintf (sim_log, "A351: (retracted) cmdword 177752 -> 060012 at pc=%o\n",
        (uint16) inst_pc);
    }
#endif
if (BPT_SUMM_WR &&
    (sim_brk_test (va & 0177777, BPT_WRVIR) ||
     sim_brk_test (pa, BPT_WRPHY)))                     /* write breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
/* A394: THE TASK-PARAM MAILBOX CAMERA (gen-336's verdict: the dispatch tail
   (pc 10040) writes 24 task-param words to VA 177620-177656 - the notes'
   Nov-2 carve "PMEM 0o177620-650, the 12-word task-parameter block" - but
   the film's A330 prints decode every one as an IO-page ref (pa 1777762x):
   IN OUR SIM THE MAILBOX UPDATES MAY NEVER LAND IN PM 177620. On real
   hardware the top page maps identity-ish to PM (the mailbox = PM
   177620+). This camera prints every va-keyed store into the mailbox
   window with its TRANSLATED pa - the pa field = the verdict (PM-form =
   landed; IO-form = lost). The A352 idiom. */
if (((va & 0177777) >= 0177620) && ((va & 0177777) <= 0177657) && sim_log)
    fprintf (sim_log, "A394: mailbox wr va=%o pa=%o = %o at pc=%o\n",
        va & 0177777, pa, data & 0177777, (uint16) inst_pc);
PWriteW (data, pa);
}

void WriteB (int32 data, int32 va)
{
int32 pa;

pa = relocW (va);                                       /* relocate */
#ifdef HSC
hsc_cur_va = va;                                        /* A261: for the NXM witness */
#endif
if (BPT_SUMM_WR &&
    (sim_brk_test (va & 0177777, BPT_WRVIR) ||
     sim_brk_test (pa, BPT_WRPHY)))                     /* write breakpoint? */
    ABORT (ABRT_BKPT);                                  /* stop simulation */
if (((va & 0177777) >= 0177620) && ((va & 0177777) <= 0177657) && sim_log)   /* A394: the byte twin (see WriteW) */
    fprintf (sim_log, "A394: mailbox wrB va=%o pa=%o = %o at pc=%o\n",
        va & 0177777, pa, data & 0377, (uint16) inst_pc);
PWriteB (data, pa);
}

/* Write word with breakpoint check: if a data breakpoint is encountered,
   set reason accordingly but don't do an ABORT.  This is used when we want
   to break after doing the operation, used for interrupt processing.  */
void WriteCW (int32 data, int32 va)
{
int32 pa;

if ((va & 1) && CPUT (HAS_ODD)) {                       /* odd address? */
    setCPUERR (CPUE_ODD);
#ifdef HSC
    hsc_odd_note (va);                                 /* A283: the odd-abort witness */
#endif
    ABORT (TRAP_ODD);
    }
pa = relocW (va);                                       /* relocate */
if (BPT_SUMM_WR &&
    (sim_brk_test (va & 0177777, BPT_WRVIR) ||
     sim_brk_test (pa, BPT_WRPHY)))                     /* write breakpoint? */
    reason = STOP_IBKPT;                                /* report that */
PWriteW (data, pa);
}

void PWriteW (int32 data, int32 pa)
{
if (ADDR_IS_MEM (pa)) {                                 /* memory address? */
    /* A393b: THE STATE-CELL WATCHPOINT, v2 (both map candidates). The gen-334
       IOT = the exec's DMA-state FSM gate (043754) aborting 1513 because cell
       VA 020516 held the illegal state 2. v1 guarded PM 046516 - a TRANSPOSED
       address (PAR1=0640: VA 020516 -> PM 064516); its catches = all innocent
       (ROM memtest 146314@176716, allocator free-fill 031463@34264, fl-DMA
       sector re-reads @176634 - byte-exact vs EXEC.INI). The elimination
       table: image DEAD (real EXEC.INI word = 016037), port-side DEAD (94K
       class-tagged PMEM wr lines - DSPC/SPAWN/MIR/REC/ARB = the PORT's
       classes; the CPU operand path prints nowhere). Remaining suspects =
       CPU operand write or fl DMA at PM 064516 (kernel map) / PM 020516
       (identity map - the A285-era UPARs can be all-zero). Guard BOTH
       candidates + the v1 cell for continuity; labels name the cell. */
    if (pa == 0064516 || pa == 0064517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A393b: 064516 wr W: %06o at %06o\n", data, saved_PC);
    else if (pa == 0020516 || pa == 0020517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A393b: 020516 wr W: %06o at %06o\n", data, saved_PC);
    else if (pa == 0046516 || pa == 0046517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A393b: 046516 wr W: %06o at %06o\n", data, saved_PC);
    /* A396: THE TASK STATE CELL, WRITE SIDE - the session-7 decode: PM
       0o144516 = the task's D-SPACE FSM cell (UDPAR1 = 0o1440 maps VA
       020516-D there after the task install's BIS #17,@#172516 flips
       split I/D). Holds 2 = dispatched-never-finished, a WRITE-class DMA
       task (the abort's saved old R0 = 4 = the direction flag, on the
       user stack by the FW's own hand). This names every write: the stamp
       trampoline's INC (011122) through the D-map, the release CLR at
       041432 IF IT EVER RUNS, and any clobber. The A393b trio above =
       the I-file twins (wrong candidates, kept for the film's
       exoneration-by-silence). */
    else if (pa == 0144516 || pa == 0144517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A396: 144516 wr W: %06o at %06o\n",
            data, (uint16) inst_pc);
    /* A397: THE VEC-230 DOOR, WRITE SIDE - the floppy completion door. The
       predecessors' handoff: "at 175116 the ROM re-installs vector 230 =
       176566" - the ROM and the FW FIGHT over the completion door, and the
       stuck write-class task's release (the CLR at 041432) runs only if
       the completion arrives through the door ITS handler owns. Every
       install/swap names its writer. (gen-340 v1 placement lesson: this
       guard lived in the IO branch first - PM 0o230 is MEMORY land and
       never reaches it; the A394b v2 lesson INVERTED. The read side -
       the dispatch door-reads - lives in PReadW: ReadCW funnels there.) */
    else if (pa == 000230 || pa == 000232)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A397: vec230 wr %06o: %06o at %06o\n",
            pa, data, (uint16) inst_pc);
    /* (gen-340: the A394b copy that lived here guarded IO pas inside the
       MEMORY branch - dead-placed since gen-337, never fireable; removed
       per the adapter-honesty law. The live copy is in the IO branch.) */
    /* A394c: THE PM-FORM MAILBOX TWIN - if any path writes PM 0177620-57
       directly (the identity-top route real hardware uses), this names it. */
    else if (pa >= 00177620 && pa <= 00177657)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A394c: PM mailbox wr %06o: %06o at %06o\n", pa, data, saved_PC);
    WrMemW (pa, data);
    return;
    }
if (pa < IOPAGEBASE) {                                  /* not I/O address? */
    setCPUERR (CPUE_NXM);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                      /* A261: name the dead operand */
#endif
    ABORT (TRAP_NXM);
    }
#ifdef HSC
{   extern void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte);   /* A330: 3.3.6 - the explicit I/O-page ref records its MISS verdict */
    hsc_cch_iopg_ref (pa, 1, 0);
    }
/* A394b v2 (moved from the memory branch where it was dead-placed): the
   PAR-value camera. The gen-337 verdict: the task-param mailbox writes
   (VA 177620-656) decode IO-form = dropped, and the whole case hangs on
   the live PAR7 at those instants - under a PM PAR7 (identity-top, e.g.
   0o1600) the same VAs map to PM 0o177620 (the 18-bit mask leaves pa
   < 0760000 unextended). KIPAR/UIPAR files only; tiny volume.
   GEN-340 HYGIENE: (1) the guards were octal but the INDEX args decimal
   (17772300 = 17.7M, never the pa - the KIPAR[-6790435] garbage on every
   gen-339 print); both now octal. (2) the labels corrected per the
   session-7 dib decode: pa 17772300-16 = the KIPDR file (I PDRs - the
   stock block order I-PDR/D-PDR/I-PAR/D-PAR), pa 17772600-16 = the
   offset-12600 land (VAs 172600-616 - claimed by NO dib in our sim; if
   the FW loads a real file there, these prints name every value that is
   currently DROPPING - the mirror-class question, Dana's cont60/61
   family). (3) saved_PC -> inst_pc (the staleness lesson). */
if (pa >= 017772300 && pa <= 017772316)
    sim_debug (DBG_DISPATCH, &cpu_dev, "A394b: KIPDR[%d] wr %06o at %06o\n", (pa - 017772300) >> 1, data, (uint16) inst_pc);
else if (pa >= 017772340 && pa <= 017772356)
    /* A411: THE KPAR FILE CAMERA (gen-355).  The gen-354 bitflip hunt:
       the verify sub-test at 8.54M writes its result word (0o164000 vs
       0o164001, ONE BIT), then pc 34646 writes KPAR4 - and the verify's
       CM target lands 0o400002 vs 0o400102 (+0o100).  The chain word at
       31366 later carries the same delta (0o100000 vs 0o100020).  The
       KPAR write's VALUE was the one dark datum (A330 prints pa/va/pc
       but no value; A394b covered only the PDRs) - this sibling prints
       it.  Dana's stale-cache + complement theory (the verify loop's
       PM cell = 0o44002, a live D6-stack-window cell under the cache)
       gets its arbiter in the same gen: CCHTRC on in the ini. */
    sim_debug (DBG_DISPATCH, &cpu_dev, "A411: KPAR[%d] wr %06o at %06o\n", (pa - 017772340) >> 1, data, (uint16) inst_pc);
else if (pa >= 017772600 && pa <= 017772616)
    sim_debug (DBG_DISPATCH, &cpu_dev, "A394b: UIPDR12600[%d] wr %06o at %06o\n", (pa - 017772600) >> 1, data, (uint16) inst_pc);
else if (pa >= 017777620 && pa <= 017777657)
    sim_debug (DBG_DISPATCH, &cpu_dev, "A394b: mailbox IO-form wr pa=%06o val=%06o at %06o\n", pa, data, (uint16) inst_pc);
/* A398: THE UDPAR FILE - the one map file every camera missed (the
   mailbox guards above ended at 177657; the user D-space PARs live at
   pa 17777660-17777676, past the cliff - IOBA_UDPAR = IOPAGEBASE+017660,
   a real dib, the loads land but never printed). The session-7 case:
   the dump's UDPA(0-7) DIVERGES from UPAR (UDPA1 = 0o1440 - the gate's
   very mapping!) and its install went unfilmed. This names every D-PAR
   value as it lands. */
else if (pa >= 017777660 && pa <= 017777676)
    sim_debug (DBG_DISPATCH, &cpu_dev, "A398: UDPAR[%d] wr %06o at %06o\n", (pa - 017777660) >> 1, data, (uint16) inst_pc);
#endif
if (iopageW (data, pa, WRITE) != SCPE_OK) {             /* invalid I/O addr? */
    setCPUERR (CPUE_TMO);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                  /* A261: name the dead operand (the iopage-miss path) */
#endif
    ABORT (TRAP_NXM);
    }
return;
}

void PWriteB (int32 data, int32 pa)
{
if (ADDR_IS_MEM (pa)) {                                 /* memory address? */
    if (pa == 0064516 || pa == 0064517)                 /* A393b: both map candidates, byte twin (see PWriteW) */
        sim_debug (DBG_DISPATCH, &cpu_dev, "A393b: 064516 wr B: %06o at %06o\n", data, saved_PC);
    else if (pa == 0020516 || pa == 0020517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A393b: 020516 wr B: %06o at %06o\n", data, saved_PC);
    else if (pa == 0046516 || pa == 0046517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A393b: 046516 wr B: %06o at %06o\n", data, saved_PC);
    /* A396: the task D-space state cell, byte twin (see PWriteW). */
    else if (pa == 0144516 || pa == 0144517)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A396: 144516 wr B: %06o at %06o\n",
            data, (uint16) inst_pc);
    /* A397: the vec-230 door, byte twin (installs are word MOVs; a byte
       write here would itself be news). */
    else if (pa >= 000230 && pa <= 000233)
        sim_debug (DBG_DISPATCH, &cpu_dev, "A397: vec230 wrB %06o: %06o at %06o\n", pa, data, (uint16) inst_pc);
    WrMemB (pa, data);
    return;
    }
if (pa < IOPAGEBASE) {                                  /* not I/O address? */
    setCPUERR (CPUE_NXM);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                      /* A261: name the dead operand */
#endif
    ABORT (TRAP_NXM);
    }
#ifdef HSC
{   extern void hsc_cch_iopg_ref (int32 pa, int iswr, int isbyte);   /* A330: 3.3.6 - the explicit I/O-page ref records its MISS verdict */
    hsc_cch_iopg_ref (pa, 1, 1);
    }
#endif
if (iopageW (data, pa, WRITEB) != SCPE_OK) {            /* invalid I/O addr? */
    setCPUERR (CPUE_TMO);
#ifdef HSC
    hsc_nxm_note (hsc_cur_va, pa);                  /* A261: name the dead operand (the iopage-miss path) */
#endif
    ABORT (TRAP_NXM);
    }
return;
}

/* Relocate virtual address, read access

   Inputs:
        va      =       virtual address, <18:16> = mode, I/D space
   Outputs:
        pa      =       physical address
   On aborts, this routine aborts back to the top level simulator
   with an appropriate trap code.

   Notes:
   - The 'normal' read codes (010, 110) are done in-line; all
     others in a subroutine
   - APRFILE[UNUSED] is all zeroes, forcing non-resident abort
   - Aborts must update MMR0<15:13,6:1> if updating is enabled
*/

int32 relocR (int32 va)
{
int32 apridx, apr, pa;

if (MMR0 & MMR0_MME) {                                  /* if mmgt */
    apridx = (va >> VA_V_APF) & 077;                    /* index into APR */
    apr = APRFILE[apridx];                              /* with va<18:13> */
    if ((apr & PDR_PRD) != 2)                           /* not 2, 6? */
         relocR_test (va, apridx);                      /* long test */
    if (PLF_test (va, apr))                             /* pg lnt error? */
        reloc_abort (MMR0_PL, apridx);
    pa = ((va & VA_DF) + ((apr >> 10) & 017777700)) & PAMASK;
    if ((MMR3 & MMR3_M22E) == 0) {
        pa = pa & 0777777;
        if (pa >= 0760000)
            pa = 017000000 | pa;
        }
    }
else {
    pa = va & 0177777;                                  /* mmgt off */
    if (pa >= 0160000)
        pa = 017600000 | pa;
    if ((va & 0177777) == 0177620 && sim_log)           /* TEMP A395 probe: where does the unmapped mailbox VA go? */
        fprintf (sim_log, "A395probe: reloc-unmapped va=177620 -> pa=%o at pc=%o\n",
            pa, (uint16) inst_pc);
    }
#ifdef HSC
{   extern int32 hsc_cch_byp;                           /* A320: J-11 data chip 3.3.5.2 - "the
                                                            PDR used to establish the physical
                                                            address specified a cache bypass
                                                            (PDR<15>)", latched for the reference
                                                            the cache layer is about to see.  MMU
                                                            off = no PDR = no bypass. */
if (MMR0 & MMR0_MME)
    hsc_cch_byp = (APRFILE[(va >> VA_V_APF) & 077] & 0100000) != 0;
else
    hsc_cch_byp = 0;
#ifdef HSC
    {   extern int32 hsc_cch_byp_cam;                    /* A333b: the latch camera - every
                                                            transition names its setter (the film
                                                            showed the verify-era fetches running
                                                            BYPASSED with every PDR hand-read clear;
                                                            the setter is somewhere unlooked) */
        if (hsc_cch_byp != hsc_cch_byp_cam) {
            hsc_cch_byp_cam = hsc_cch_byp;
            if (sim_log)
                sim_debug (DBG_RELTRC, &cpu_dev, "A333b: byp<-%d va=%o pdr=%06o pc=%o\n",
                    hsc_cch_byp, va,
                    (MMR0 & MMR0_MME)?
                        (APRFILE[(va >> VA_V_APF) & 077] & 0177777): 0,
                    (uint16) inst_pc);
            }
        }
#endif
    }
#endif
#ifdef HSC
/* A264 PROBE: every access to VA offset 177774 (= the boot test's
   deliberate @#177774, and the SDI task's R4 walk target).  Logs the
   FULL translation state so ONE run settles whether this address is
   MMU-gated (Kyle's hunch): the boot test runs MMU-off, the SDI task
   runs MMU-on in some mode - if the PA differs, they are NOT the same
   physical cell and there is no contradiction. */
if ((va & 0177777) == 0177774) {
    extern DEVICE pio_dev;
    sim_debug (0x0002, &pio_dev,
        "A264 RPROBE: va=%o mode=%d MME=%d M22E=%d apridx=%o apr=%o -> pa=%o\n",
        va, (va >> 16) & 7, (MMR0 & MMR0_MME) ? 1 : 0,
        (MMR3 & MMR3_M22E) ? 1 : 0, (va >> VA_V_APF) & 077,
        APRFILE[(va >> VA_V_APF) & 077], pa);
    }
#endif
#ifdef HSC
/* A325: THE IOPAGE-CLASS TRANSLATION WITNESS.  The gen-237 film has the
   CCR/CHMR reads at the test era printing MIRROR pa (0o177777xx) with
   MMU on + PAR7 = 0, while the va 0o170000 WADR0 write vanished without
   a pio print or a ring record.  This reloc's MMU-on path as read can
   produce NEITHER the mirror for 1777xx NOR a silent sink for 170000 -
   so a path I cannot see from the listing is real.  Name every 16xxxx/
   17xxxx-class translation as it happens: the va, the mode, the APR it
   consulted, and the pa it produced.  One run settles it. */
if ((va & 0170000) == 0160000) {
    if (sim_log)
        sim_debug (DBG_RELTRC, &cpu_dev, "A325: relocR va=%o mme=%d m22e=%d apridx=%o apr=%06o -> pa=%o at pc=%o\n",
            va, (MMR0 & MMR0_MME) ? 1 : 0, (MMR3 & MMR3_M22E) ? 1 : 0,
            (va >> VA_V_APF) & 077, APRFILE[(va >> VA_V_APF) & 077],
            pa, (uint16) inst_pc);
    }
#endif
#ifdef HSC
/* A316b: THE MMU-MODE WATCH.  Every MME / MMR3<22E> transition, with the
   triggering va + pc.  relocR's 18-bit wrap hangs on M22E; the cell-map
   question needs the mode timeline, not the write sites. */
{ static int32 a316_last = -1;
  int32 a316_now = ((MMR0 & MMR0_MME)? 1: 0) | ((MMR3 & MMR3_M22E)? 2: 0);
  if (a316_now != a316_last) {
      a316_last = a316_now;
      if (sim_log)
          sim_debug (DBG_RELTRC, &cpu_dev, "A316: MMU mode %s%s at va=%o pc=%o\n",
              (a316_now & 1)? "ON": "off", (a316_now & 2)? " 22bit": " 18bit",
              va, (uint16) inst_pc);
      }
  }
#endif
#ifdef HSC
/* A327Q: THE USER-MODE READ TRANSLATION WITNESS.  gen-241 filmed cm=3
   (the PSW_wr done line) yet every pass-2 fetch still landed on the
   KERNEL image's pa - and the A313/A325 watches are idx/VA-filtered
   blind to the user image (my own gates).  This prints EVERY
   user-mode read translation: the va (with its space bits), the
   APR file index consulted, the APR contents, and the resulting pa.
   One run settles the whole question. */
if ((cm == MD_USR) && sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A327Q: relocR va=%o mme=%d apridx=%o apr=%o -> pa=%o pc=%o\n",
        va, (MMR0 & MMR0_MME) ? 1 : 0, (va >> VA_V_APF) & 077,
        APRFILE[(va >> VA_V_APF) & 077], pa, (uint16) inst_pc);
#endif
#ifdef HSC
/* A327R: THE MACHINE'S OWN ARITHMETIC.  The gen-242 film framed the
   crime: the ROM's last pre-test U-I PAR2 write = 000001 (at 10220,
   after the walking-1s sweep), yet the pass-2 fetches consulted a
   slot whose field produced +4000-class pa (the kernel image's map).
   Our slot does not match what our own ROM wrote into it - OR my
   hand-decode of the interleaved slot is wrong (three public octal
   failures this session; I don't get to guess).  Print the
   relocR's OWN computed pieces: the offset (va & VA_DF) and the
   PAR field ((apr >> 10) & 017777700) - straight from the code, no
   bit-math by hand. */
if ((cm == MD_USR) && sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A327R: relocR va=%o off=%o parfld=%o mme=%d at pc=%o\n",
        va, va & VA_DF,
        (APRFILE[(va >> VA_V_APF) & 077] >> 10) & 017777700,
        (MMR0 & MMR0_MME) ? 1 : 0, (uint16) inst_pc);
#endif
#ifdef HSC
/* A328b: THE PA-CLASS VERDICT, machine-computed.  gen-244's snapshots
   settled store+decode (the array matches the write log; APR[62]
   PAR=000440 = the map family's own table write, per its listing).
   The remaining question is pure arithmetic: with U-I PAR2 PAF=0o440
   (the film's parfld=44000), does user va 40xxx land on a DIFFERENT
   line-set than kernel-D's +4000 image?  Print the whole computed pa
   and its word-idx at each user fetch: the cache can only confuse
   the two passes if the indexes collide, and the column decides. */
if ((cm == MD_USR) && sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A328b: relocR va=%o -> pa=%o (idx %o) pc=%o\n",
        va, pa, (pa >> 1) & 07777, (uint16) inst_pc);
#endif
return pa;
}

/* Read relocation, access control field != read only or read/write

   ACF value            11/45,11/70             all others

   0                    abort NR                abort NR
   1                    trap                    -
   2                    ok                      ok
   3                    abort NR                -
   4                    trap                    abort NR
   5                    ok                      -
   6                    ok                      ok
   7                    abort NR                -
*/

void relocR_test (int32 va, int32 apridx)
{
int32 apr, err;

err = 0;                                                /* init status */
apr = APRFILE[apridx];                                  /* get APR */
switch (apr & PDR_ACF) {                                /* case on ACF */

    case 1: case 4:                                     /* trap read */
        if (CPUT (HAS_MMTR)) {                          /* traps implemented? */
            int32 old_mmr0 = MMR0;
            APRFILE[apridx] |= PDR_A;                   /* set A */
            MMR0 = MMR0 | MMR0_TRAP;                    /* set trap flag */
            if ((MMR0 & MMR0_TENB) != 0) {              /* traps enabled? */
                if (update_MM)                          /* update MMR0 */
                    MMR0 = (MMR0 & ~MMR0_PAGE) | (apridx << MMR0_V_PAGE);
                if ((old_mmr0 & MMR0_TRAP) == 0)        /* first trap? */
                    setTRAP (TRAP_MME);                 /* set trap */
                }
            return;                                     /* continue */
            }                                           /* not impl, abort NR */
    case 0: case 3: case 7:                             /* non-resident */
        err = MMR0_NR;                                  /* set MMR0 */
        break;                                          /* go test PLF, abort */

    case 2: case 5: case 6:                             /* readable */
        return;                                         /* continue */
        }                                               /* end switch */

if (PLF_test (va, apr))                                 /* pg lnt error? */
    err = err | MMR0_PL;
reloc_abort (err, apridx);
return;
}

t_bool PLF_test (int32 va, int32 apr)
{
int32 dbn = va & VA_BN;                                 /* extr block num */
int32 plf = (apr & PDR_PLF) >> 2;                       /* extr page length */

return ((apr & PDR_ED)? (dbn < plf): (dbn > plf));      /* pg lnt error? */
}

void reloc_abort (int32 err, int32 apridx)
{
if (update_MM) {                                        /* MMR0 not frozen? */
    MMR0 = (MMR0 & ~MMR0_PAGE) | (apridx << MMR0_V_PAGE); /* record page */
    MMR0 = MMR0 | err;                                  /* OR in aborts */
    }
ABORT (TRAP_MME);                                       /* abort ref */
return;
}

/* Relocate virtual address, write access

   Inputs:
        va      =       virtual address, <18:16> = mode, I/D space
   Outputs:
        pa      =       physical address
   On aborts, this routine aborts back to the top level simulator
   with an appropriate trap code.

   Notes:
   - The 'normal' write code (110) is done in-line; all others
     in a subroutine
   - APRFILE[UNUSED] is all zeroes, forcing non-resident abort
   - Aborts must update MMR0<15:13,6:1> if updating is enabled
*/

int32 relocW (int32 va)
{
int32 apridx, apr, pa;

if (MMR0 & MMR0_MME) {                                  /* if mmgt */
    apridx = (va >> VA_V_APF) & 077;                    /* index into APR */
    apr = APRFILE[apridx];                              /* with va<18:13> */
    if ((apr & PDR_ACF) != 6)                           /* not writeable? */
        relocW_test (va, apridx);                       /* long test */
    if (PLF_test (va, apr))                             /* pg lnt error? */
        reloc_abort (MMR0_PL, apridx);
    APRFILE[apridx] |= PDR_W;                           /* set W */
    pa = ((va & VA_DF) + ((apr >> 10) & 017777700)) & PAMASK;
    if ((MMR3 & MMR3_M22E) == 0) {
        pa = pa & 0777777;
        if (pa >= 0760000)
            pa = 017000000 | pa;
        }
    }
else {
    pa = va & 0177777;                                  /* mmgt off */
    if (pa >= 0160000)
        pa = 017600000 | pa;
    if ((va & 0177777) == 0177620 && sim_log)           /* TEMP A395 probe: where does the unmapped mailbox VA go? */
        fprintf (sim_log, "A395probe: reloc-unmapped va=177620 -> pa=%o at pc=%o\n",
            pa, (uint16) inst_pc);
    }
#ifdef HSC
{   extern int32 hsc_cch_byp;                           /* A320: the write-side PDR<15> latch
                                                            (relocR's twin) */
if (MMR0 & MMR0_MME)
    hsc_cch_byp = (APRFILE[(va >> VA_V_APF) & 077] & 0100000) != 0;
else
    hsc_cch_byp = 0;
#ifdef HSC
    {   extern int32 hsc_cch_byp_cam;                    /* A333b: the latch camera - every
                                                            transition names its setter (the film
                                                            showed the verify-era fetches running
                                                            BYPASSED with every PDR hand-read clear;
                                                            the setter is somewhere unlooked) */
        if (hsc_cch_byp != hsc_cch_byp_cam) {
            hsc_cch_byp_cam = hsc_cch_byp;
            if (sim_log)
                sim_debug (DBG_RELTRC, &cpu_dev, "A333b: byp<-%d va=%o pdr=%06o pc=%o\n",
                    hsc_cch_byp, va,
                    (MMR0 & MMR0_MME)?
                        (APRFILE[(va >> VA_V_APF) & 077] & 0177777): 0,
                    (uint16) inst_pc);
            }
        }
#endif
    }
#endif
#ifdef HSC
/* A264 PROBE (write side): see relocR. */
if ((va & 0177777) == 0177774) {
    extern DEVICE pio_dev;
    sim_debug (0x0002, &pio_dev,
        "A264 WPROBE: va=%o mode=%d MME=%d M22E=%d apridx=%o apr=%o -> pa=%o\n",
        va, (va >> 16) & 7, (MMR0 & MMR0_MME) ? 1 : 0,
        (MMR3 & MMR3_M22E) ? 1 : 0, (va >> VA_V_APF) & 077,
        APRFILE[(va >> VA_V_APF) & 077], pa);
    }
#endif
#ifdef HSC
/* A325W: THE WRITE-SIDE TRANSLATION WITNESS.  relocR's A325 twin - the
   missing half.  The DMEVFLAG PS writes (BIS/BIC #0o140000,@#0o177776 at
   the test super-loop's pass boundary) translate HERE, and the gen-240
   film showed the mode never flipping despite the psw_dib's PSW_wr
   being the live handler all along.  This names the va, mode, APR and
   RESULTING pa of every 16xxxx/17xxxx-class write translation: pa 0o17777776
   (the mirror) or something else entirely settles where the write lands. */
if ((va & 0160000) == 0160000) {
    if (sim_log)
        sim_debug (DBG_RELTRC, &cpu_dev, "A325W: relocW va=%o mme=%d m22e=%d apridx=%o apr=%06o -> pa=%o at pc=%o\n",
            va, (MMR0 & MMR0_MME) ? 1 : 0, (MMR3 & MMR3_M22E) ? 1 : 0,
            (va >> VA_V_APF) & 077, APRFILE[(va >> VA_V_APF) & 077],
            pa, (uint16) inst_pc);
    }
#endif
return pa;
}

/* Write relocation, access control field != read/write

   ACF value            11/45,11/70             all others

   0                    abort NR                abort NR
   1                    abort RO                -
   2                    abort RO                abort RO
   3                    abort NR                -
   4                    trap                    abort NR
   5                    trap                    -
   6                    ok                      ok
   7                    abort NR                -
*/

void relocW_test (int32 va, int32 apridx)
{
int32 apr, err;

err = 0;                                                /* init status */
apr = APRFILE[apridx];                                  /* get APR */
switch (apr & PDR_ACF) {                                /* case on ACF */

    case 4: case 5:                                     /* trap write */
        if (CPUT (HAS_MMTR)) {                          /* traps implemented? */
            int32 old_mmr0 = MMR0;
            APRFILE[apridx] |= PDR_A;                   /* set PDR <A> */
            MMR0 = MMR0 | MMR0_TRAP;                    /* set trap flag */
            if ((MMR0 & MMR0_TENB) != 0) {              /* traps enabled? */
                if (update_MM)                          /* update MMR0 */
                    MMR0 = (MMR0 & ~MMR0_PAGE) | (apridx << MMR0_V_PAGE);
                if ((old_mmr0 & MMR0_TRAP) == 0)        /* first trap? */
                    setTRAP (TRAP_MME);                 /* set trap */
                }
            return;                               /* continue, set A */
            }                                           /* not impl, abort NR */
    case 0: case 3: case 7:                             /* non-resident */
        err = MMR0_NR;                                  /* MMR0 status */
        break;                                          /* go test PLF, abort */

    case 1: case 2:                                     /* read only */
        err = MMR0_RO;                                  /* MMR0 status */
        break;

    case 6:                                             /* read/write */
        return;                                         /* continue */
        }                                               /* end switch */
if (PLF_test (va, apr))                                 /* pg lnt error? */
    err = err | MMR0_PL;
reloc_abort (err, apridx);
return;
}

/* Relocate virtual address, console access

   Inputs:
        va      =       virtual address
        sw      =       switches
   Outputs:
        pa      =       physical address
   On aborts, this routine returns MAXMEMSIZE
*/

int32 relocC (int32 va, int32 sw)
{
int32 mode, dbn, plf, apridx, apr, pa;

if (MMR0 & MMR0_MME) {                                  /* if mmgt */
    if (sw & SWMASK ('K'))
        mode = MD_KER;
    else if (sw & SWMASK ('S'))
        mode = MD_SUP;
    else if (sw & SWMASK ('U'))
        mode = MD_USR;
    else if (sw & SWMASK ('P'))
        mode = (PSW >> PSW_V_PM) & 03;
    else mode = (PSW >> PSW_V_CM) & 03;
    va = va | ((sw & SWMASK ('T'))? calc_ds (mode): calc_is (mode));
    apridx = (va >> VA_V_APF) & 077;                    /* index into APR */
    apr = APRFILE[apridx];                              /* with va<18:13> */
    dbn = va & VA_BN;                                   /* extr block num */
    plf = (apr & PDR_PLF) >> 2;                         /* extr page length */
    if ((apr & PDR_PRD) == 0)                           /* not readable? */
        return MAXMEMSIZE;
    if ((apr & PDR_ED)? dbn < plf: dbn > plf)
        return MAXMEMSIZE;
    pa = ((va & VA_DF) + ((apr >> 10) & 017777700)) & PAMASK;
    if ((MMR3 & MMR3_M22E) == 0) {
        pa = pa & 0777777;
        if (pa >= 0760000)
            pa = 017000000 | pa;
        }
    }
else {
    pa = va & 0177777;                                  /* mmgt off */
    if (pa >= 0160000)
        pa = 017600000 | pa;
    if ((va & 0177777) == 0177620 && sim_log)           /* TEMP A395 probe: where does the unmapped mailbox VA go? */
        fprintf (sim_log, "A395probe: reloc-unmapped va=177620 -> pa=%o at pc=%o\n",
            pa, (uint16) inst_pc);
    }
return pa;
}

/* Memory management registers

   MMR0 17777572        read/write, certain bits unimplemented or read only
   MMR1 17777574        read only
   MMR2 17777576        read only
   MMR3 17772516        read/write, certain bits unimplemented
*/

t_stat MMR012_rd (int32 *data, int32 pa, int32 access)
{
switch ((pa >> 1) & 3) {                                /* decode pa<2:1> */

    case 0:                                             /* SR */
        return SCPE_NXM;

    case 1:                                             /* MMR0 */
        *data = MMR0 & cpu_tab[cpu_model].mm0;
        break;

    case 2:                                             /* MMR1 */
        *data = MMR1;
        break;

    case 3:                                             /* MMR2 */
        *data = MMR2;
        break;
        }                                               /* end switch pa */

return SCPE_OK;
}

t_stat MMR012_wr (int32 data, int32 pa, int32 access)
{
switch ((pa >> 1) & 3) {                                /* decode pa<2:1> */

    case 0:                                             /* DR */
        return SCPE_NXM;

    case 1:                                             /* MMR0 */
#ifdef HSC
/* A329: THE 4.1.2 MMR0 FAULT - same fault class as PAR/PDR/CCR (4.1.2's
   explicit MMU-register write list names MMR0). */
    {
    extern void hsc_cch_pipe_kill (void);
    hsc_cch_pipe_kill ();                               /* the 5.4 PB fault, every MMR0 write */
    if (sim_log)
        sim_debug (DBG_RELTRC, &cpu_dev, "A329: MMR0 wr kill data=%o at pc=%o\n",
            data & 0177777, (uint16) inst_pc);
    }
#endif
    if (access == WRITEB)
            data = (pa & 1)? (MMR0 & 0377) | (data << 8): (MMR0 & ~0377) | data;
        data = data & cpu_tab[cpu_model].mm0;
        MMR0 = (MMR0 & ~MMR0_WR) | (data & MMR0_WR);
        return SCPE_OK;

    default:                                            /* MMR1, MMR2 */
        return SCPE_OK;
        }                                               /* end switch pa */
}

t_stat MMR3_rd (int32 *data, int32 pa, int32 access)    /* MMR3 */
{
*data = MMR3 & cpu_tab[cpu_model].mm3;
return SCPE_OK;
}

t_stat MMR3_wr (int32 data, int32 pa, int32 access)     /* MMR3 */
{
#ifdef HSC
/* A329: THE 4.1.2 MMR3 FAULT - spec 4.1.2's explicit MMU-register list. */
{
extern void hsc_cch_pipe_kill (void);
hsc_cch_pipe_kill ();                                   /* the 5.4 PB fault, every MMR3 write */
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A329: MMR3 wr kill data=%o at pc=%o\n",
        data & 0177777, (uint16) inst_pc);
}
#endif
if (pa & 1)
    return SCPE_OK;
MMR3 = data & cpu_tab[cpu_model].mm3;
cpu_bme = (MMR3 & MMR3_BME) && (cpu_opt & OPT_UBM);
dsenable = calc_ds (cm);
return SCPE_OK;
}

/* PARs and PDRs.  These are grouped in I/O space as follows:

        17772200 - 17772276     supervisor block
        17772300 - 17772376     kernel block
        17777600 - 17777676     user block

   Within each block, the subblocks are I PDR's, D PDR's, I PAR's, D PAR's

   Thus, the algorithm for converting between I/O space addresses and
   APRFILE indices is as follows:

        idx<3:0> =      dspace'page     =       pa<4:1>
        par     =       PDR vs PAR      =       pa<5>
        idx<5:4> =      ker/sup/user    =       pa<8>'~pa<6>

   Note: the A,W bits are read only; they are cleared by any write to an APR
*/

t_stat APR_rd (int32 *data, int32 pa, int32 access)
{
t_stat left, idx;

idx = (pa >> 1) & 017;                                  /* dspace'page */
left = (pa >> 5) & 1;                                   /* PDR vs PAR */
if ((pa & 0100) == 0)                                   /* 1 for super, user */
    idx = idx | 020;
if (pa & 0400)                                          /* 1 for user only */
    idx = idx | 040;
if (left)
    *data = (APRFILE[idx] >> 16) & cpu_tab[cpu_model].par;
else *data = APRFILE[idx] & cpu_tab[cpu_model].pdr;
return SCPE_OK;
}

t_stat APR_wr (int32 data, int32 pa, int32 access)
{
int32 left, idx, curr;
#ifdef HSC
/* A329: THE 4.1.2 MMU-REGISTER FAULT.  Spec 4.1.2: "Explicit writes to
   the MMU registers (PARs, PDRs, MMR0, MMR3, CCR)" are hardware-detected
   PB faults - the explicit address logic asserts MKPB-L in the write's
   own microcycle.  The families' own PAR/PDR plants (MOV #77406,
   BIS/BIC #100000) now kill the modeled PB mid-test, exactly the chip.
   The line state is NOT touched - MKPB kills the buffer, not the cache. */
{
extern void hsc_cch_pipe_kill (void);
hsc_cch_pipe_kill ();                                   /* the 5.4 PB fault, every PAR/PDR write */
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A329: PAR/PDR wr kill pa=%o at pc=%o\n",
        pa & 017777777, (uint16) inst_pc);
}
#endif
idx = (pa >> 1) & 017;                                  /* dspace'page */
left = (pa >> 5) & 1;                                   /* PDR vs PAR */
if ((pa & 0100) == 0)                                   /* 1 for super, user */
    idx = idx | 020;
if (pa & 0400)                                          /* 1 for user only */
    idx = idx | 040;
if (left)
    curr = (APRFILE[idx] >> 16) & cpu_tab[cpu_model].par;
else curr = APRFILE[idx] & cpu_tab[cpu_model].pdr;
if (access == WRITEB)
    data = (pa & 1)? (curr & 0377) | (data << 8): (curr & ~0377) | data;
#ifdef HSC
/* A316a: THE PAR/PDR FILE DIALOGUE.  Every PAR (page base) or PDR
   (length) write: the decoded APR index (low 4 = page, 020 = super,
   040 = user), old -> new, at the writer's pc.  The sub-suite's alias
   geometry (pa 64000/44000/4000 colliding at idx 4000) is PAR-
   engineered by the FW on purpose; the cross-gen va-100000 ->
   pa-100-vs-44000 divergence = the KIPAR4 story this films. */
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A316: %s wr pa=%06o idx=%02o: %06o -> %06o at %o\n",
        left ? "PAR" : "PDR", pa, idx, curr,
        left ? (data & cpu_tab[cpu_model].par)
             : (data & cpu_tab[cpu_model].pdr), (uint16) inst_pc);
#endif
if (left)
    APRFILE[idx] = ((APRFILE[idx] & 0177777) |
        (((uint32) (data & cpu_tab[cpu_model].par)) << 16)) & ~(PDR_A|PDR_W);
else APRFILE[idx] = ((APRFILE[idx] & ~0177777) |
    (data & cpu_tab[cpu_model].pdr)) & ~(PDR_A|PDR_W);
return SCPE_OK;
}

/* Explicit PSW read */

t_stat PSW_rd (int32 *data, int32 pa, int32 access)
{
if (access == READC)
    *data = PSW;
else *data = get_PSW ();
#ifdef HSC
/* A327P: THE PSW-PATH WITNESS (read side).  The FW's BIC RMW pairs read
   here before their write-backs; the value returned determines whether
   the BIC computes a sane new mode. */
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A327P: PSW_rd -> %o (cm=%o mme=%d) at pc=%o\n",
        *data, cm, (MMR0 & MMR0_MME) ? 1 : 0, (uint16) inst_pc);
#endif
return SCPE_OK;
}

/* Assemble PSW from pieces */

int32 get_PSW (void)
{
return (cm << PSW_V_CM) | (pm << PSW_V_PM) |
    (rs << PSW_V_RS) | (fpd << PSW_V_FPD) |
    (ipl << PSW_V_IPL) | (tbit << PSW_V_TBIT) |
    (N << PSW_V_N) | (Z << PSW_V_Z) |
    (V << PSW_V_V) | (C << PSW_V_C);
}

/* Explicit PSW write - T-bit may be protected */

t_stat PSW_wr (int32 data, int32 pa, int32 access)
{
int32 i, curr, oldrs;

#ifdef HSC
/* A327P: THE PSW-PATH WITNESS (write side).  The psw_dib owns pa
   0o17777776 for every PSW_J model (the HSC70 included - the sanity
   conflict proved it), so the FW's DMEVFLAG writes land HERE on real
   silicon and in this sim.  The gen-239/240 films show the pass-2
   mode never flipping; this names what PSW_wr received and did. */
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A327P: PSW_wr data=%o access=%d cm=%o->%o mme=%d at pc=%o\n",
        data, access, cm, (data >> PSW_V_CM) & 03,
        (MMR0 & MMR0_MME) ? 1 : 0, (uint16) inst_pc);
#endif
if (access == WRITEC) {                                 /* console access? */
    PSW = data & cpu_tab[cpu_model].psw;
    return SCPE_OK;
    }
#ifdef HSC
/* A329: THE 4.1.2 PS FAULT.  Data chip spec 4.1.2: "Explicit writes to
   PS" are hardware-detected PB faults - MKPB-L asserts in the write's
   own microcycle.  The psw_dib IS the explicit PS write path (the FW's
   `BIS #140000,@#PS` mode flip at 41054 lands here); internal put_PSW
   flows (RTI et al) are not explicit I/O writes and stay native.  The
   tombstone lived in the dead CPUJ case-017; this is the live path. */
{
extern void hsc_cch_pipe_kill (void);
hsc_cch_pipe_kill ();                                   /* the 5.4 PB fault, every PS write */
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A329: PS wr kill (PSW_wr) data=%o at pc=%o\n",
        data & 0177777, (uint16) inst_pc);
}
#endif
curr = get_PSW ();                                      /* get current */
oldrs = rs;                                             /* save reg set */
STACKFILE[cm] = SP;                                     /* save curr SP */
if (access == WRITEB) data = (pa & 1)?
    (curr & 0377) | (data << 8): (curr & ~0377) | data;
if (!CPUT (HAS_EXPT))                                   /* expl T writes? */
    data = (data & ~PSW_TBIT) | (curr & PSW_TBIT);      /* no, use old T */
put_PSW (data, 0);                                      /* call calc_is,ds */
if (rs != oldrs) {                                      /* switch reg set */
    for (i = 0; i < 6; i++) {
        REGFILE[i][oldrs] = R[i];
        R[i] = REGFILE[i][rs];
        }
    }
SP = STACKFILE[cm];                                     /* switch SP */
isenable = calc_is (cm);
dsenable = calc_ds (cm);
#ifdef HSC
if (sim_log)
    sim_debug (DBG_RELTRC, &cpu_dev, "A327P: PSW_wr done cm=%o ipl=%o sp=%o\n",
        cm, ipl, SP);
#endif
return SCPE_OK;
}

/* Store pieces of new PSW - implements RTI/RTT protection */

void put_PSW (int32 val, t_bool prot)
{
val = val & cpu_tab[cpu_model].psw;                     /* mask off invalid bits */
if (prot) {                                             /* protected? */
    cm = cm | ((val >> PSW_V_CM) & 03);                 /* or to cm,pm,rs */
    pm = pm | ((val >> PSW_V_PM) & 03);                 /* can't change ipl */
    rs = rs | ((val >> PSW_V_RS) & 01);
    }
else {
    cm = (val >> PSW_V_CM) & 03;                        /* write cm,pm,rs,ipl */
    pm = (val >> PSW_V_PM) & 03;
    rs = (val >> PSW_V_RS) & 01;
    ipl = (val >> PSW_V_IPL) & 07;
    }
fpd = (val >> PSW_V_FPD) & 01;                          /* always writeable */
tbit = (val >> PSW_V_TBIT) & 01;
N = (val >> PSW_V_N) & 01;
Z = (val >> PSW_V_Z) & 01;
V = (val >> PSW_V_V) & 01;
C = (val >> PSW_V_C) & 01;
return;
}

/* PIRQ write routine */

void put_PIRQ (int32 val)
{
int32 pl;

PIRQ = val & PIRQ_RW;
pl = 0;
if (PIRQ & PIRQ_PIR1) {
    SET_INT (PIR1);
    pl = 0042;
    }
else CLR_INT (PIR1);
if (PIRQ & PIRQ_PIR2) {
    SET_INT (PIR2);
    pl = 0104;
    }
else CLR_INT (PIR2);
if (PIRQ & PIRQ_PIR3) {
    SET_INT (PIR3);
    pl = 0146;
    }
else CLR_INT (PIR3);
if (PIRQ & PIRQ_PIR4) {
    SET_INT (PIR4);
    pl = 0210;
    }
else CLR_INT (PIR4);
if (PIRQ & PIRQ_PIR5) {
    SET_INT (PIR5);
    pl = 0252;
    }
else CLR_INT (PIR5);
if (PIRQ & PIRQ_PIR6) {
    SET_INT (PIR6);
    pl = 0314;
    }
else CLR_INT (PIR6);
if (PIRQ & PIRQ_PIR7) {
    SET_INT (PIR7);
    pl = 0356;
    }
else CLR_INT (PIR7);
PIRQ = PIRQ | pl;
return;
}

/* Stack trap routine */

void set_stack_trap (int32 adr)
{
if (CPUT (HAS_STKLF)) {                                 /* fixed stack? */
    setTRAP (TRAP_YEL);                                 /* always yellow trap */
    setCPUERR (CPUE_YEL);
    }
else if (CPUT (HAS_STKLR)) {                            /* register limit? */
    if (adr >= (STKLIM + STKL_R)) {                     /* yellow zone? */
        setTRAP (TRAP_YEL);                             /* still yellow trap */
        setCPUERR (CPUE_YEL);
        }
    else {                                              /* red zone abort */
        setCPUERR (CPUE_RED);
        STACKFILE[MD_KER] = 4;
        SP = 4;
        ABORT (TRAP_RED);
        }
    }
return;                                                 /* no stack limit */
}

/*
 * This sequence of instructions is a mix that mimics
 * a resonable instruction set that is a close estimate
 * to the normal calibrated result.
 */

static const char *pdp11_clock_precalibrate_commands[] = {
    "-m 100 INC 120",
    "-m 104 INC 122",
    "-m 110 BR  100",
    "PC 100",
    NULL};

/* Special boot command - linked into SCP by initial reset

   Syntax: BOOT {CPU}

*/

t_stat pdp11_boot (int32 flag, CONST char *ptr)
{
char gbuf[CBUFSIZE];

if ((ptr = get_sim_sw (ptr)) == NULL)               /* get switches */
    return SCPE_INVSW;
get_glyph (ptr, gbuf, 0);                           /* get glyph */
if (gbuf[0] && strcmp (gbuf, "CPU"))
    return run_cmd (flag, gbuf);                    /* use specified device/unit */
return run_cmd (flag, "CPU");
}


/* Special boot command, overrides regular boot */

CTAB pdp11_cmd[] = {
    { "BOOT", &pdp11_boot, RU_BOOT,
      "bo{ot} {unit}            boot simulator\n", NULL, &run_cmd_message },
    { NULL }
    };


t_stat cpu_boot (int32 unitno, DEVICE *dptr)
{
DEVICE *rom = find_dev ("ROM");

if ((rom == NULL) ||
    ((rom->flags & DEV_DIS) != 0) ||
    (SCPE_NOFNC == rom->boot (unitno, rom)))
    return SCPE_2FARG;
return SCPE_OK;
}

/* Reset routine */

t_stat cpu_reset (DEVICE *dptr)
{
PIRQ = 0;
STKLIM = 0;
if (CPUT (CPUT_T))                                      /* T11? */
    PSW = 000340;                                       /* start at IPL 7 */
else
    PSW = 0;                                            /* else at IPL 0 */
MMR0 = 0;
MMR1 = 0;
MMR2 = 0;
MMR3 = 0;
trap_req = 0;
wait_state = 0;
if (M == NULL) {                    /* First time init */
    M = (uint16 *) calloc (MEMSIZE >> 1, sizeof (uint16));
    if (M == NULL)
        return SCPE_MEM;
    sim_set_pchar (0, "01000023640"); /* ESC, CR, LF, TAB, BS, BEL, ENQ */
    sim_brk_dflt = SWMASK ('E');
    sim_brk_types = sim_brk_dflt|SWMASK ('P')|
                    SWMASK ('R')|SWMASK ('S')|
                    SWMASK ('W')|SWMASK ('X');
    sim_brk_type_desc = cpu_breakpoints;
    sim_vm_is_subroutine_call = &cpu_is_pc_a_subroutine_call;
    sim_clock_precalibrate_commands = pdp11_clock_precalibrate_commands;
    auto_config(NULL, 0);           /* do an initial auto configure */
    }
pcq_r = find_reg ("PCQ", NULL, dptr);
if (pcq_r)
    pcq_r->qptr = 0;
else
    return SCPE_IERR;
set_r_display (0, MD_KER);
sim_vm_cmd = pdp11_cmd;
return build_dib_tab ();            /* build, chk dib_tab */
}

static const char *cpu_next_caveats =
"The NEXT command in the PDP11 simulator currently will enable stepping\n"
"across subroutine calls which are initiated by the JSR instruction.\n"
"This stepping works by dynamically establishing breakpoints at the\n"
"10 memory addresses immediately following the instruction which initiated\n"
"the subroutine call.  These dynamic breakpoints are automatically\n"
"removed once the simulator returns to the sim> prompt for any reason.\n"
"If the called routine returns somewhere other than one of these\n"
"locations due to a trap, stack unwind or any other reason, instruction\n"
"execution will continue until some other reason causes execution to stop.\n";

t_bool cpu_is_pc_a_subroutine_call (t_addr **ret_addrs)
{
#define MAX_SUB_RETURN_SKIP 10
static t_addr returns[MAX_SUB_RETURN_SKIP + 1] = {0};
static t_bool caveats_displayed = FALSE;
static int32 swmap[4] = {
    SWMASK ('K') | SWMASK ('V'), SWMASK ('S') | SWMASK ('V'),
    SWMASK ('U') | SWMASK ('V'), SWMASK ('U') | SWMASK ('V')
    };
int32 cm = ((PSW >> PSW_V_CM) & 03);

if (!caveats_displayed) {
    caveats_displayed = TRUE;
    sim_printf ("%s", cpu_next_caveats);
    }
if (SCPE_OK != get_aval (relocC(PC, swmap[cm]), &cpu_dev, &cpu_unit))/* get data */
    return FALSE;
if ((sim_eval[0] & 0177000) == 0004000) {               /* JSR */
    int32 dst, dstspec;
    t_addr i, max_returns = MAX_SUB_RETURN_SKIP;
    int32 save_Regs[8];

    memcpy (save_Regs, R, sizeof(R));       /* save register state */
    PC = PC + 2;                            /* account for instruction fetch */
    dstspec = sim_eval[0] & 077;
    dst = GeteaW (dstspec);
    if (CPUT (CPUT_05|CPUT_20) &&           /* 11/05, 11/20 */
        ((dstspec & 070) == 020))           /* JSR (R)+? */
        dst = R[dstspec & 07];              /* use post incr */
    memcpy (R, save_Regs, sizeof(R));       /* restore register state */
    returns[0] = PC + (1 - fprint_sym (stdnul, PC, sim_eval, &cpu_unit, SWMASK ('M')));
    if (((t_addr)dst > returns[0]) && ((dst - returns[0]) < max_returns*2))
        max_returns = (dst - returns[0])/2;
    for (i=1; i<max_returns; i++)
        returns[i] = returns[i-1] + 2;      /* Possible skip return */
    returns[i] = 0;                         /* Make sure the address list ends with a zero */
    *ret_addrs = returns;
    return TRUE;
    }
return FALSE;
}

/* Boot setup routine */

void cpu_set_boot (int32 pc)
{
saved_PC = pc;
PSW = 000340;
return;
}

/* Memory examine */

t_stat cpu_ex (t_value *vptr, t_addr addr, UNIT *uptr, int32 sw)
{
int32 iodata;
t_stat stat;

if (vptr == NULL)
    return SCPE_ARG;
if (sw & SWMASK ('V')) {                                /* -v */
    if (addr >= VASIZE)
        return SCPE_NXM;
    addr = relocC (addr, sw);                           /* relocate */
    if (addr >= MAXMEMSIZE)
        return SCPE_REL;
    }
if (ADDR_IS_MEM (addr)) {
#ifdef HSC
    {   extern int32 hsc_cch_probe;
        int32 d;                                        /* A320: the console examine is the
                                                            FRONT PANEL - the real 11/70 reads
                                                            PM by its own path, never a J-11 bus
                                                            cycle: probe-wrapped it neither
                                                            consults, records, nor allocates.
                                                            This also covers the HISTORY FILL
                                                            below (cpu_ex at PC+2/+4/+6 every
                                                            instruction was the stream-echo
                                                            traffic the A310-era vspan rule was
                                                            unknowingly built to swallow) */
        hsc_cch_probe = 1;
        d = RdMemW (addr);
        hsc_cch_probe = 0;
        *vptr = d & 0177777;
        }
#else
    *vptr = RdMemW (addr) & 0177777;
#endif
    return SCPE_OK;
    }
if (addr < IOPAGEBASE)
    return SCPE_NXM;
stat = iopageR (&iodata, addr, READC);
*vptr = iodata;
return stat;
}

/* Memory deposit */

t_stat cpu_dep (t_value val, t_addr addr, UNIT *uptr, int32 sw)
{
if (sw & SWMASK ('V')) {                                /* -v */
    if (addr >= VASIZE)
        return SCPE_NXM;
    addr = relocC (addr, sw);                           /* relocate */
    if (addr >= MAXMEMSIZE)
        return SCPE_REL;
    }
if (ADDR_IS_MEM (addr)) {
#ifdef HSC
    {   extern int32 hsc_cch_probe;
        hsc_cch_probe = 1;                              /* A320: the front-panel deposit - PM
                                                            by its own path, no J-11 cycle, no
                                                            line touched (a deposit leaves a
                                                            valid line STALE, exactly like the
                                                            real panel) */
        WrMemW (addr, val & 0177777);
        hsc_cch_probe = 0;
        }
#else
    WrMemW (addr, val & 0177777);
#endif
    return SCPE_OK;
    }
if (addr < IOPAGEBASE)
    return SCPE_NXM;
return iopageW ((int32) val, addr, WRITEC);
}

/* Set R, SP register display addresses */

void set_r_display (int32 rs, int32 cm)
{
REG *rptr;
int32 i;

rptr = find_reg ("R0", NULL, &cpu_dev);
if (rptr == NULL)
    return;
for (i = 0; i < 6; i++, rptr++)
    rptr->loc = (void *) &REGFILE[i][rs];
rptr->loc = (void *) &STACKFILE[cm];
return;
}

/* Set history */

t_stat cpu_set_hist (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
int32 i, lnt;
t_stat r;

if (cptr == NULL) {
    for (i = 0; i < hst_lnt; i++)
        hst[i].pc = 0;
    hst_p = 0;
    return SCPE_OK;
    }
lnt = (int32) get_uint (cptr, 10, HIST_MAX, &r);
if ((r != SCPE_OK) || (lnt && (lnt < HIST_MIN)))
    return SCPE_ARG;
hst_p = 0;
if (hst_lnt) {
    free (hst);
    hst_lnt = 0;
    hst = NULL;
    }
if (lnt) {
    hst = (InstHistory *) calloc (lnt, sizeof (InstHistory));
    if (hst == NULL)
        return SCPE_MEM;
    hst_lnt = lnt;
    }
return SCPE_OK;
}

/* Show history */

t_stat cpu_show_hist (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
int32 j, k, di, lnt, ir;
const char *cptr = (const char *) desc;
t_value sim_eval[HIST_ILNT];
t_stat r;
InstHistory *h;

if (hst_lnt == 0)                                       /* enabled? */
    return SCPE_NOFNC;
if (cptr) {
    lnt = (int32) get_uint (cptr, 10, hst_lnt, &r);
    if ((r != SCPE_OK) || (lnt == 0))
        return SCPE_ARG;
    }
else lnt = hst_lnt;
di = hst_p - lnt;                                       /* work forward */
if (di < 0)
    di = di + hst_lnt;
fprintf (st, "PC     SP     PSW     src    dst     IR\n\n");
for (k = 0; k < lnt; k++) {                             /* print specified */
    h = &hst[(di++) % hst_lnt];                         /* entry pointer */
    if (h->pc & HIST_VLD) {                             /* instruction? */
        ir = h->inst[0];
        fprintf (st, "%06o %06o %06o|", h->pc & ~HIST_VLD, h->sp, h->psw);
        if (((ir & 0070000) != 0) ||                    /* dops, eis, fpp */
            ((ir & 0177000) == 0004000))                /* jsr */
            fprintf (st, "%06o %06o  ", h->src, h->dst);
        else if ((ir >= 0000100) &&                     /* not no opnd */
            (((ir & 0007700) <  0000300) ||             /* not branch */
             ((ir & 0007700) >= 0004000)))
            fprintf (st, "       %06o  ", h->dst);
        else fprintf (st, "               ");
        for (j = 0; j < HIST_ILNT; j++)
            sim_eval[j] = h->inst[j];
        if ((fprint_sym (st, h->pc & ~HIST_VLD, sim_eval, &cpu_unit, SWMASK ('M'))) > 0)
            fprintf (st, "(undefined) %06o", h->inst[0]);
        fputc ('\n', st);                               /* end line */
        }                                               /* end else instruction */
    }                                                   /* end for */
return SCPE_OK;
}

/* Virtual address translation */

t_stat cpu_show_virt (FILE *of, UNIT *uptr, int32 val, CONST void *desc)
{
t_stat r;
const char *cptr = (const char *) desc;
uint32 va, pa;

if (cptr) {
    va = (uint32) get_uint (cptr, 8, VAMASK, &r);
    if (r == SCPE_OK) {
        pa = relocC (va, sim_switches);                 /* relocate */
        if (pa < MAXMEMSIZE)
            fprintf (of, "Virtual %-o = physical %-o\n", va, pa);
        else fprintf (of, "Virtual %-o is not valid\n", va);
        return SCPE_OK;
        }
    }
fprintf (of, "Invalid argument\n");
return SCPE_OK;
}

const char *cpu_description (DEVICE *dptr)
{
return "PDP-11 CPU";
}

t_stat cpu_help (FILE *st, DEVICE *dptr, UNIT *uptr, int32 flag, const char *cptr)
{
int i;

fprintf (st, "The %s (%s) device help\n\n", dptr->description (dptr), dptr->name);
fprintf (st, "The CPU options include CPU type, CPU instruction set options for the\n");
fprintf (st, "specified type, and the size of main memory.\n\n");
fprint_set_help (st, dptr);
fprintf (st, "\n");
fprintf (st, "The CPU types and their capabilities are shown in the following table:\n\n");
fprintf (st, "    cpu         max           Unibus\n");
fprintf (st, "    type   bus  mem     MMU?  map?   EIS?  FIS?  FPP?  CIS?  BEVENT?\n");
fprintf (st, "    ================================================================\n");
#define _OPT(OPT) ((cpu->std & OPT) ? ((cpu->opt & OPT) ? "opt" : "std") : ((cpu->opt & OPT) ? "opt" : "no"))
for (i = 0; i < MOD_MAX; i++) {
    CPUTAB *cpu = &cpu_tab[i];

    fprintf (st, "    %-6s  %s   %-7s %-3s   %-3s    %-3s   %-3s   %-3s   %-3s   %-3s\n",
                     cpu->name,
                     (cpu->std & BUS_U) ? "U" : "Q",
                     (cpu->maxm == MEMSIZE64K) ? "64K" : ((cpu->maxm == MAXMEMSIZE) ? "4M" : ((cpu->maxm == UNIMEMSIZE) ? "256K" : "UNK")),
                     _OPT(OPT_MMU), _OPT(OPT_UBM), _OPT(OPT_EIS), _OPT(OPT_FIS),
                     _OPT(OPT_FPP), _OPT(OPT_CIS), _OPT(OPT_BVT));
    }
fprintf (st, "\n");
fprintf (st, "If a capability is standard, it cannot be disabled; if a capability\n");
fprintf (st, "is not included, it cannot be enabled.\n\n");
fprint_show_help (st, dptr);
fprintf (st, "\n");
fprintf (st, "If memory size is being reduced, and the memory being truncated contains\n");
fprintf (st, "non-zero data, the simulator asks for confirmation.  Data in the truncated\n");
fprintf (st, "portion of memory is lost.  Initial memory size is 256KB.  If memory size\n");
fprintf (st, "is increased to more than 256KB, or the bus structure is changed, the\n");
fprintf (st, "simulator disables peripherals that can't run in the current bus structure.\n\n");
fprintf (st, "These switches are recognized when examining or depositing in CPU memory:\n\n");
fprintf (st, "      -v           interpret address as virtual\n");
fprintf (st, "      -t           if mem mgt enabled, force data space\n");
fprintf (st, "      -k           if mem mgt enabled, force kernel mode\n");
fprintf (st, "      -s           if mem mgt enabled, force supervisor mode\n");
fprintf (st, "      -u           if mem mgt enabled, force user mode\n");
fprintf (st, "      -p           if mem mgt enabled, force previous mode\n\n");
fprintf (st, "CPU registers include the architectural state of the PDP-11 processor as\n");
fprintf (st, "well as the control registers for the interrupt system.\n\n");
fprint_reg_help (st, dptr);
fprintf (st, "\n");
fprintf (st, "The CPU attempts to detect when the simulator is idle.  When idle, the\n");
fprintf (st, "simulator does not use any resources on the host system.  Idle detection\n");
fprintf (st, "is controlled by the SET IDLE and SET NOIDLE commands:\n\n");
fprintf (st, "     SET CPU IDLE             enable idle detection\n");
fprintf (st, "     SET CPU NOIDLE           disable idle detection\n\n");
fprintf (st, "Idle detection is disabled by default.  The CPU is considered idle if a\n");
fprintf (st, "WAIT instruction is executed.  This will work for RSTS/E and RSX-11M+, but\n");
fprintf (st, "not for RT-11 or UNIX.\n\n");
fprintf (st, "The CPU can maintain a history of the most recently executed instructions.\n");
fprintf (st, "This is controlled by the SET CPU HISTORY and SHOW CPU HISTORY commands:\n\n");
fprintf (st, "     SET CPU HISTORY          clear history buffer\n");
fprintf (st, "     SET CPU HISTORY=0        disable history\n");
fprintf (st, "     SET CPU HISTORY=n        enable history, length = n\n");
fprintf (st, "     SHOW CPU HISTORY         print CPU history\n");
fprintf (st, "     SHOW CPU HISTORY=n       print first n entries of CPU history\n\n");
fprintf (st, "The maximum length for the history is 262144 entries.\n\n");

fprintf (st, "Unibus and Qbus DMA Devices\n\n");
fprintf (st, "DMA peripherals function differently, depending on whether the CPU type\n");
fprintf (st, "supports the Unibus or the Qbus, and whether the Unibus supports 22b direct\n");
fprintf (st, "memory access (11/70 with RH70 controllers):\n\n");
fprintf (st, "       peripheral   11/70      all         Qbus\n");
fprintf (st, "                    +RH70      other\n");
fprintf (st, "                               Unibus\n");
fprintf (st, "       ==========================================================\n");
fprintf (st, "       CD           18b        18b         disabled\n");
fprintf (st, "       RC           18b        18b         disabled\n");
fprintf (st, "       RF           18b        18b         disabled\n");
fprintf (st, "       RK           18b        18b         disabled if mem > 256K\n");
fprintf (st, "       HK           18b        18b         disabled if mem > 256K\n");
fprintf (st, "       RL           18b        18b         22b RLV12\n");
fprintf (st, "       RP           22b        18b         22b third party\n");
fprintf (st, "       RQ           18b        18b         22b RQDX3\n");
fprintf (st, "       RY           18b        18b         disabled if mem > 256K\n");
fprintf (st, "       TC           18b        18b         disabled\n");
fprintf (st, "       TM           18b        18b         disabled if mem > 256K\n");
fprintf (st, "       TS           18b        18b         22b TSV05\n");
fprintf (st, "       TQ           18b        18b         22b TQK50\n");
fprintf (st, "       TU           22b        18b         22b third party\n");
fprintf (st, "       VH           18b        18b         22b DHQ11\n");
fprintf (st, "       XQ           disabled   disabled    22b DELQA\n");
fprintf (st, "       XU           18b        18b         disabled\n\n");
fprintf (st, "Non-DMA peripherals work the same in all configurations.  Unibus-only\n");
fprintf (st, "peripherals are disabled in a Qbus configuration, and Qbus-only peripherals\n");
fprintf (st, "are disabled in a Unibus configuration.  In addition, Qbus DMA peripherals\n");
fprintf (st, "with only 18b addressing capability are disabled in a Qbus configuration\n");
fprintf (st, "with more than 256KB memory.\n\n");
fprintf (st, "I/O Device Addressing\n\n");
fprintf (st, "PDP-11 I/O space and vector space are not large enough to allow all\n");
fprintf (st, "theoretically possible devices to be configured simultaneously at\n");
fprintf (st, "fixed addresses.  Instead, many devices have floating addresses and\n");
fprintf (st, "vectors; that is, the assigned device address and vector depend on the\n");
fprintf (st, "presence of other devices in the configuration:\n\n");
fprintf (st, "       DZ11           all instances have floating addresses\n");
fprintf (st, "       DHU11/DHQ11    all instances have floating addresses\n");
fprintf (st, "       RL11           first instance has fixed address, rest floating\n");
fprintf (st, "       RX11/RX211     first instance has fixed address, rest floating\n");
fprintf (st, "       DEUNA/DELUA    first instance has fixed address, rest floating\n");
fprintf (st, "       MSCP disk      first instance has fixed address, rest floating\n");
fprintf (st, "       TMSCP tape     first instance has fixed address, rest floating\n\n");
fprintf (st, "In addition, some devices with fixed I/O space addresses have floating\n");
fprintf (st, "vector addresses.  DCI/DCO and DLI/DLO have floating vector addresses.\n\n");
fprintf (st, "To maintain addressing consistency as the configuration changes, the\n");
fprintf (st, "simulator implements DEC's standard I/O address and vector autoconfiguration.\n");
fprintf (st, "This allows the user to enable or disable devices without needing to\n");
fprintf (st, "manage I/O addresses and vectors.  For example, if RY is enabled while\n");
fprintf (st, "RX is present, RY is assigned an I/O address in the floating I/O space\n");
fprintf (st, "range; but if RX is disabled and then RY is enabled, RY is assigned the\n");
fprintf (st, "fixed \"first instance\" I/O address for floppy disks.\n\n");
fprintf (st, "Autoconfiguration cannot solve address conflicts between devices with\n");
fprintf (st, "overlapping fixed addresses.  For example, with default I/O page addressing,\n");
fprintf (st, "the PDP-11 can support either a TM11 or a TS11, but not both, since they\n");
fprintf (st, "use the same I/O addresses.\n\n");
fprintf (st, "In addition to autoconfiguration, most devices support the SET <device>\n");
fprintf (st, "ADDRESS command, which allows the I/O page address of the device to be\n");
fprintf (st, "changed, and the SET <device> VECTOR command, which allows the vector of\n");
fprintf (st, "the device to be changed.  Explicitly setting the I/O address of any device\n");
fprintf (st, "DISABLES autoconfiguration for that device and for the entire system.  As\n");
fprintf (st, "a consequence, the user may have to manually configure all other\n");
fprintf (st, "autoconfigured devices, because the autoconfiguration algorithm no longer\n");
fprintf (st, "recognizes the explicitly configured device.  A device can be reset to\n");
fprintf (st, "autoconfigure with the SET <device> AUTOCONFIGURE command.\n");
fprintf (st, "autoconfiguration can be restored for the entire system with the SET\n");
fprintf (st, "CPU AUTOCONFIGURE command.\n\n");
fprintf (st, "The current I/O map can be displayed with the SHOW CPU IOSPACE command.\n");
fprintf (st, "Addresses that have set by autoconfiguration are marked with an asterisk (*).\n");
fprintf (st, "All devices support the SHOW <device> ADDRESS and SHOW <device> VECTOR\n");
fprintf (st, "commands, which display the device address and vector, respectively.\n\n");
return SCPE_OK;
}
