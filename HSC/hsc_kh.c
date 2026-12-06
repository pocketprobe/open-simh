/* hsc_kh.c: HSC K.ci simulation

   Copyright (c) 2023-2024, Matt Burke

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
#include "dec_ci.h"
#include "dec_ppd.h"
#include "dec_scs.h"

/* K.ci control area */

#define KH_LNK          0000
#define KH_FLG          0002
#define KH_3WK          0004                            /* work queues */
#define KH_2WK          0010
#define KH_1WK          0014
#define KH_0WK          0020
#define KH_EQ           0024
#define KH_SRR          0030                            /* sequence receive buffers */

#define KH_NHMB         32                              /* A161: pool depth */

#define KH_HMBLEN       0000700                         /* A161: per-buffer bytes (12 hdr + 384 CI body) */

#define KH_HMBBASE      0410000                         /* A163: 0400000 would PUTP-encode as 0100000 =

                                                            the tombstone; a byte home whose encoded

                                                            form is clean */

int32 kh_rbdelay = 0;                                  /* A255: the deferred-ring flag - one
                                                           heartbeat of CI loop latency per
                                                           arrived frame batch (the honest
                                                           hardware turnaround: real CI loops
                                                           take real time; UDP echoes do not) */
int32 kh_ki_ack = 0;                                   /* A276: the KI-ack toggle (GEN 151 = 0
                                                          = THE NO-TOUCH TEST; flip to 1 to
                                                          restore the A275 acks) (1 = ack
                                                          the KI handshakes, 0 = the no-touch
                                                          test - see the consume site) */
#define KH_HEART_TICK   100                             /* A384 v2 (gen-327, Dana's call): the
                                                            pre-init cadence cranked 300 -> 100.
                                                            Gen-324 (300) died at the fork; the
                                                            gen-325/326 eliminations left the
                                                            service body seemingly idle - but
                                                            the heart's tick count was never
                                                            actually confirmed (the census
                                                            printed too sparsely), and the
                                                            service's socket poll (ci_receive,
                                                            up to 20 packets a breath) runs at
                                                            BREATH CADENCE - a real, unfilmed
                                                            difference carrier if anything CI
                                                            ever arrives.  Faster heart + a
                                                            1-in-1000 census print = the tick
                                                            count AND the fork in one film. */
/* S39aj (gen-486): THE PORT LOOKS AT THE WIRE EVERY 1,000 TICKS, NOT EVERY 25,000.  The heartbeat is
   the only time the port reads its sockets: the firmware's door writes pull the breath in
   (kh_region_wake, +10 ticks), but nothing on the wire does - a command, a data confirmation or
   an END from the host waits for the next breath.  THE FILMS: in the 483b boot (the first boot of
   VMS from the HSC's disk) every one-block READ took 50,866 HSC ticks end to end, of which the
   firmware's own work was about 1,000: the command waited 25,000 ticks for the breath (the END
   ONLINE left at 29,771,288, the READ beside it was taken at 29,796,288), the data went out 1,058
   ticks later, its confirmation then sat about 23,900 ticks in the socket (the VAX sent it by
   29,798,400; the port took it at 29,822,346) and the END left in that same breath.  VMB gives up
   on an I/O after 5,616,000 of its own ticks; while the VAX simulator runs unthrottled (the first
   second or so of a boot) that is about 146 ms against 143 ms of port - 138 lucky rolls in 483b
   (5.08 to 5.29 million ticks a READ), and in both 485 runs the third or fourth READ lost the roll:
   the VAX film's "activating unit" 5,616,000 ticks after that READ, the VC closed (the port's
   device reset), and every later session dying at ONLINE (the unit block's flag 4, S39ah - the
   reconnect wall, the next cut).  THE CUT: 25,000 -> 1,000 (2.9 ms at the 350,000 throttle).  A
   READ is two socket waits of at most 1,000 ticks around the firmware's own 1,000.  The door wake,
   the pre-init heart (KH_HEART_TICK) and everything the breath does are untouched; the census keeps
   its density (one row per 25,000 ticks, the same as before).  THE FALSIFIABLE (read486.sh E26):
   the HSC's own service latency a READ falls from about 25,900 ticks to a few thousand, and the
   VAX film's first session has no "activating unit". */
#define KH_SVC_TICK     1000                            /* A202: K.ci heartbeat - instructions

                                                            between service passes.  A real K.ci is

                                                            a self-timed device: it polls the FW's

                                                            queues and arms on its own clock, never

                                                            waiting for the FW to knock first. */
#define KH_DRR          0034                            /* datagram receive buffers */
#define KH_TLK          0040
#define KH_D2T          0140
#define KH_CIM          0142                            /* CI manager queue pointer */
#define KH_D1T          0144
#define KH_VA           0146
#define KH_D0T          0150
#define KH_CVS          0152
#define KH_TMR          0154                            /* timer */
#define KH_BFR          0160
#define KH_NAD          0164                            /* node address */
#define KH_PDS          0166
#define KH_KDS          0167
#define KH_MBA          0170
#define KH_MXD          0171
#define KH_BSV          0172
#define KH_ABQ          0174

static STDEF kh_stc[] = {
    { "KH$LNK", KH_LNK, 2, ST_INT },
    { "KH$FLG", KH_FLG, 2, ST_INT },
    { "KH$3WK", KH_3WK, 4, ST_INT },
    { "KH$2WK", KH_2WK, 4, ST_INT },
    { "KH$1WK", KH_1WK, 4, ST_INT },
    { "KH$0WK", KH_0WK, 4, ST_INT },
    { "KH$EQ ", KH_EQ,  4, ST_INT },
    { "KH$SRR", KH_SRR, 4, ST_INT },
    { "KH$DRR", KH_DRR, 4, ST_INT },
    { "KH$TLK", KH_TLK, 0, ST_LNK, kg_stc },
    { "KH$D2T", KH_D2T, 2, ST_INT },
    { "KH$CIM", KH_CIM, 2, ST_INT },
    { "KH$D1T", KH_D1T, 2, ST_INT },
    { "KH$VA ", KH_VA,  2, ST_INT },
    { "KH$D0T", KH_D0T, 2, ST_INT },
    { "KH$CVS", KH_CVS, 2, ST_INT },
    { "KH$TMR", KH_TMR, 4, ST_INT },
    { "KH$BFR", KH_BFR, 4, ST_INT },
    { "KH$NAD", KH_NAD, 2, ST_INT },
    { "KH$PDS", KH_PDS, 1, ST_INT },
    { "KH$KDS", KH_KDS, 1, ST_INT },
    { "KH$MBA", KH_MBA, 1, ST_INT },
    { "KH$MXD", KH_MXD, 1, ST_INT },
    { "KH$BSV", KH_BSV, 2, ST_INT },
    { "KH$ABQ", KH_ABQ, 2, ST_INT },
    { NULL }
    };

/* host message block */

#define HM_LNK          0000                            /* link to next */
#define HM_DUO          0002
#define HM_CTX          0002                            /* context? */
#define HM_CQ           0004                            /* completion queue */
#define HM_DX           0004                            /* pointer to DX$ structure */
#define HM_ERR          0006
#define HM_LOF          0010                            /* length, opcode, flags */
#define HM_CB           0012                            /* connection block */
#define HM_MSG          0014                            /* CI message */

static STDEF hm_stc[] = {
    { "HM$LNK", HM_LNK, 2, ST_INT },
    { "HM$DUO", HM_DUO, 0, ST_INT },
    { "HM$CTX", HM_CTX, 2, ST_INT },
    { "HM$CQ ", HM_CQ,  0, ST_INT },
    { "HM$DX ", HM_DX,  2, ST_INT },
    { "HM$ERR", HM_ERR, 2, ST_INT },
    { "HM$LOF", HM_LOF, 2, ST_INT },
    { "HM$CB ", HM_CB,  2, ST_INT },
    { NULL }
    };

static STDEF hmm_stc[] = {
    { "HM$LNK", HM_LNK, 0, ST_LNK, hm_stc },
    { "HM$MSG", HM_MSG, 12, ST_INT },
    { NULL }
    };

/* host message block - data */

#define HM_BC           0014                            /* byte count */
#define HM_CN           0016
#define HM_BMB          0020                            /* block message buffer? */

static STDEF hmd_stc[] = {
    { "HM$LNK", HM_LNK, 0, ST_LNK, hm_stc },
    { "HM$BC ", HM_BC,  2, ST_INT },
    { "HM$CN ", HM_CN,  2, ST_INT },
    { "HM$BMB", HM_BMB, 12, ST_INT },
    { NULL }
    };

/* host message block - virtual circuit */

#define HM_CF           0014                            /* function */
#define HM_CN           0016                            /* node */
#define HM_VCF          0020                            /* virtual circuit flags */
#define HM_MK           0022                            /* mask */
#define HM_TB           0024

static STDEF hmvc_stc[] = {
    { "HM$LNK", HM_LNK, 0, ST_LNK, hm_stc },
    { "HM$CF ", HM_CF,  2, ST_INT },
    { "HM$VCF", HM_VCF, 2, ST_INT },
    { "HM$MK ", HM_MK,  2, ST_INT },
    { "HM$TB ", HM_TB,  2, ST_INT },
    { NULL }
    };

/* host message block - counters */

#define HM_AKA          0020                            /* ACKs path A */
#define HM_NKA          0024                            /* NAKs path A */
#define HM_NRA          0030                            /* no response path A */
#define HM_AKB          0034                            /* ACKs path A */
#define HM_NKB          0040                            /* NAKs path A */
#define HM_NRB          0044                            /* no response path A */
#define HM_DGD          0050                            /* discarded datagrams */
#define HM_RDR          0054                            /* discarded RTNDATs */

static STDEF hmct_stc[] = {
    { "HM$LNK", HM_LNK, 0, ST_LNK, hm_stc },
    { "HM$AKA", HM_AKA, 4, ST_INT },
    { "HM$NKA", HM_NKA, 4, ST_INT },
    { "HM$NRA", HM_NRA, 4, ST_INT },
    { "HM$AKB", HM_AKB, 4, ST_INT },
    { "HM$NKB", HM_NKB, 4, ST_INT },
    { "HM$NRB", HM_NRB, 4, ST_INT },
    { "HM$DGD", HM_DGD, 4, ST_INT },
    { "HM$RDR", HM_RDR, 4, ST_INT },
    { NULL }
    };

/* A492 (gen-444): THE PORT'S OWN DM BLOCK POOL - THE GRANT SIDE OF THE STAGING.
   The 443 dig + the film: the FW's per-reception stager (CIMSVC_U, pcs
   24530-24556: JSR CIMSVC_V x2 -> BMB[0]->+0016, BMB[1]->+0020 = HM$BMB ->
   EMT-10 R1=0o70 port registration) NEVER RAN - 0 rows in both lanes - and
   the boot farm stamp @40300 armed only the 032400 LCMD farm (32 blocks,
   155777 descending).  The DRR's datagram DQEs (the 0103000 family) arrive
   at the delivery read with HM$BMB = 0 (boot-zeroed at pc 144452, scrubbed
   by pc 25400, never re-armed) and every real VAX MSCP datagram (opc=01,
   len 55/69, DBG 83773354-91472983) died at the A168 gate.
   WHO OWNS THE ECONOMY: the film's 101 chain pops (DMEM rd @24652,
   155777 -> ... -> 143376) read a DM-resident chain whose head cell is
   written NOWHERE the MEMTRC films - not CM/STD, not NMA, not PMEM - the
   head = the PORT'S INTERNAL STATE.  The kh IS the port (the A160b voice;
   the A486 ring the FW's ear).  So the grant side lives here: the kh
   continues the filmed stocking descent BELOW the deployed frontier - the
   101st pop's next-link = 0143376 (DBG 21399458) = the deepest deployed
   block; 0143375-descending = never stocked, never granted.  DM = the
   port's own memory; granting virgin blocks = the port's legitimate
   authority (the self-parity-class precedent: the stand-in does its own
   resource work with the machine's own shapes).
   GEOMETRY (film-derived, the dig's law): BMB = 0o140000 + (DM byte
   offset >> 6) - a 64-byte-buffer index biased by 0o140000; the kh's
   (bmb << 6) & DMEMMASK debiases (bit 15 -> bit 21, beyond the 19-bit
   mask).  The arming shape = the FW's own farm post-loop: HM$CN = 1 at
   +0016, one block at +0020, the block cleared 32 words per CIMSVC_V
   @24670.  No reuse yet: the FW's frees (the collector, pcs 13534-13610+
   = the band check -> the map -> the chain-head touch) push to the port's
   internal state - when those pushes become visible on film, this pool
   grows a push side.  Falsifiable both ways: the collector's band check
   accepts the in-band stamps and the walks proceed past the 8 drops, or
   the machine's slip names the missing contract. */

static uint32 kh_dmb_next = 0143375;                    /* the virgin frontier */

static uint32 kh_dmb_alloc (void)
{
if (kh_dmb_next < 0140000)
    return 0;                                           /* the arena floor - the named-dry receipt */
return kh_dmb_next--;                                   /* the stocking's own descent */
}

/* host message block - transfers */

#define HM_CR           0000                            /* counter queue */
#define HM_BCT          0030                            /* byte count */
#define HM_OFF          0034                            /* buffer offset */
#define HM_BNM          0040                            /* buffer name */
#define HM_CON          0044                            /* connection ID */
#define HM_BLK          0050
#define HM_SCT          0060
#define HM_SLB          0064
#define HM_RSB          0064
#define HM_RPL          0066
#define HM_ISC          0070
#define HM_RF           0070
#define HM_SCA          0072
#define HM_OMD          0074
#define HM_OBC          0076
#define HM_CST          0102
#define HM_VUP          0102
#define HM_DCH          0104
#define HM_SCQ          0104
#define HM_CCX          0104
#define HM_XTN          0106
#define HM_FLG          0106
#define HM_CFL          0107
#define HM_XFL          0110
#define HM_DUB          0112
#define HM_SCX          0114
#define HM_RTN          0116

static STDEF hmxf_stc[] = {
    { "HM$CR ", HM_CR,  4, ST_INT },
    { "HM$DX ", HM_DX,  2, ST_INT },
    { "UNUSED", 0006,   2, ST_INT },
    { "HM$LOF", HM_LOF, 2, ST_INT },
    { "HM$CB ", HM_CB,  2, ST_INT },
    { "UNUSED", 0014,  12, ST_INT },
    { "HM$BCT", HM_BCT, 4, ST_INT },
    { "HM$OFF", HM_OFF, 4, ST_INT },
    { "HM$BNM", HM_BNM, 4, ST_INT },
    { "HM$CON", HM_CON, 4, ST_INT },
    { "HM$BLK", HM_BLK, 4, ST_INT },
    { "UNUSED", 0054,   4, ST_INT },
    { "HM$SCT", HM_SCT, 4, ST_INT },
    { "HM$SLB", HM_SLB, 0, ST_INT },
    { "HM$RSB", HM_RSB, 2, ST_INT },
    { "HM$RPL", HM_RPL, 2, ST_INT },
    { "HM$ISC", HM_ISC, 0, ST_INT },
    { "HM$RF ", HM_RF,  2, ST_INT },
    { "HM$SCA", HM_SCA, 2, ST_INT },
    { "HM$OMD", HM_OMD, 2, ST_INT },
    { "HM$OBC", HM_OBC, 4, ST_INT },
    { "HM$CST", HM_CST, 0, ST_INT },
    { "HM$VUP", HM_VUP, 2, ST_INT },
    { "HM$DCH", HM_DCH, 0, ST_INT },
    { "HM$SCQ", HM_SCQ, 0, ST_INT },
    { "HM$CCX", HM_CCX, 2, ST_INT },
    { "HM$XTN", HM_XTN, 0, ST_INT },
    { "HM$FLG", HM_FLG, 1, ST_INT },
    { "HM$CFL", HM_CFL, 1, ST_INT },
    { "HM$XFL", HM_XFL, 2, ST_INT },
    { "HM$DUB", HM_DUB, 2, ST_INT },
    { "HM$SCX", HM_SCX, 2, ST_INT },
    { "HM$RTN", HM_RTN, 2, ST_INT },
    { NULL }
    };

/* system block */

#define SB_LNK          0000                            /* link to next */
#define SB_CBN          0002
#define SB_CBQ          0004                            /* connection block queue? */
#define SB_NCB          0010                            /* connection block pointer */
#define SB_CNT          0012                            /* connection count */
#define SB_FL2          0013
#define SB_SCS          0014                            /* SCS request message buffer? */
#define SB_BMB          0016                            /* block message buffer? */
#define SB_TIM          0022
#define SB_PAS          0023
#define SB_VCS          0024                            /* virtual circuit state */
#define SB_FLG          0026
#define SB_NOD          0030                            /* node */
#define SB_NDC          0031                            /* node complement */
#define SB_MDG          0032                            /* max datagram size? */
#define SB_MDM          0034                            /* max message size? */
#define SB_DID          0036                            /* SCS system ID */
#define SB_MID          0044
#define SB_NAM          0050                            /* node name */
#define SB_IOC          0060
#define SB_PRO          0062

static STDEF sb_stc[] = {
    { "SB$LNK", SB_LNK, 2, ST_INT },
    { "SB$CBN", SB_CBN, 2, ST_INT },
    { "SB$CBQ", SB_CBQ, 4, ST_INT },
    { "SB$NCB", SB_NCB, 2, ST_INT },
    { "SB$CNT", SB_CNT, 1, ST_INT },
    { "SB$FL2", SB_FL2, 1, ST_INT },
    { "SB$SCS", SB_SCS, 2, ST_INT },
    { "SB$BMB", SB_BMB, 4, ST_INT },
    { "SB$TIM", SB_TIM, 1, ST_INT },
    { "SB$PAS", SB_PAS, 1, ST_INT },
    { "SB$VCS", SB_VCS, 2, ST_INT },
    { "SB$FLG", SB_FLG, 2, ST_INT },
    { "SB$NOD", SB_NOD, 1, ST_INT },
    { "SB$NDC", SB_NDC, 1, ST_INT },
    { "SB$MDG", SB_MDG, 2, ST_INT },
    { "SB$MDM", SB_MDM, 2, ST_INT },
    { "SB$DID", SB_DID, 6, ST_INT },
    { "SB$MID", SB_MID, 4, ST_INT },
    { "SB$NAM", SB_NAM, 8, ST_STR },
    { "SB$IOC", SB_IOC, 2, ST_INT },
    { "SB$PRO", SB_PRO, 1, ST_INT },
    { NULL }
    };

/* connection block */

#define CB_LNK          0000                            /* link to next */
#define CB_REF          0002
#define CB_SND          0004
#define CB_STA          0006                            /* connection state */
#define CB_BLK          0007                            /* connection block state */
#define CB_ACT          0010
#define CB_TYP          0011
#define CB_CMX          0012
#define CB_TLK          0014                            /* link to next connection */
#define CB_DIR          0016
#define CB_CID          0020                            /* source connection ref */
#define CB_VTI          0024                            /* destination connection ref (low) */
#define CB_INC          0026                            /* destination connection ref (high) */
#define CB_SRS          0030                            /* source reason (for reject or disconnect) */
#define CB_DRS          0032                            /* destination reason (for reject or disconnect) */
#define CB_MSC          0034                            /* minimum send credits */
#define CB_RCC          0036                            /* receive credit count */
#define CB_MRC          0040                            /* minimum receive credits */
#define CB_PC           0042                            /* pending receive credits */
#define CB_RQC          0044                            /* requested credits */
#define CB_RTC          0046                            /* returned credits */
#define CB_RN           0050                            /* cancel credit requests */
#define CB_SB           0052                            /* back pointer to system block */
#define CB_ED           0054
#define CB_EM           0056
#define CB_CTX          0060
#define CB_NOD          0062                            /* node */
#define CB_SVR          0064                            /* server queue pointer? */
#define CB_SIU          0066
#define CB_PRN          0070                            /* remote process name */
#define CB_REQ          0110
#define CB_ICT          0114
#define CB_DDL          0120
#define CB_DDF          0122
#define CB_CRN          0124
#define CB_CMI          0126
#define CB_CMA          0127
#define CB_CDF          0130
#define CB_CCG          0131
#define CB_SMX          0132
#define CB_STO          0134
#define CB_VCT          0136
#define CB_DBG          0137

/* S39br (gen-498): THE CONNECTION WALK CAN END.  A link word is the byte offset of a connection
   block's CB$TLK (GETP: a word with bits <14:1> set, shifted left two); the list of a node's
   connections ends in a link word of 0, and "no connection from this node" is SB$NCB = 0.
   kh_appmsg folded the subtraction of CB_TLK into its walk variable and tested THAT for zero -
   so an empty list began at 37777777764 (0 - CB_TLK, unsigned) and a list's end came back round
   to control memory word 0 (0 - CB_TLK + CB_TLK wraps to 0); the end-of-list test could pass only
   on a link word equal to CB_TLK itself, and the port chased whatever the words pointed at, for
   ever: one thread spinning in kh_appmsg, kh_svc, sim_process_event, and the console never
   polled.  Two films of it, both on a 53-byte APPMSG from node 0 with both connection ids ZERO
   (an MSCP READ, opcode 0x21 - the disk class driver's ordinary command, sent on a connection
   that was never established): the HSC of kit quiet1 stopped answering its console at about
   22:38 on 2026-12-04, at the install's shutdown, on an EMPTY list; and the old build on side
   kit u1 wedged on the BRINGUP, 25 seconds after the HSC's banner, with ONE connection in the
   list - the walk took its link word of 0 and fell into an eight-step ring through control
   memory.  Every filmed tour before had passed because no such packet came to one (zero in the
   9.5 GB films of kits lanes1 and 497t1).  The walk now tests each link BEFORE subtracting (the
   form the SHOW KH CB handler always had), refuses a link that is not a word-aligned byte
   offset inside control memory, and is bounded; a message that finds no connection is dropped
   with an A531 row. */
#define KH_MAX_CB_WALK   256                             /* the connection walk's bound (the list is a few long) */
#define KH_CB_LINK_OK(p) (((p) >= 0040) && (((p) & 1) == 0) && ((p) < (CMEMSIZE * 2)))

static STDEF cb_stc[] = {
    { "CB$LNK", CB_LNK, 2, ST_INT },
    { "CB$REF", CB_REF, 2, ST_INT },
    { "CB$SND", CB_SND, 2, ST_INT },
    { "CB$STA", CB_STA, 1, ST_INT },
    { "CB$BLK", CB_BLK, 1, ST_INT },
    { "CB$ACT", CB_ACT, 1, ST_INT },
    { "CB$TYP", CB_TYP, 1, ST_INT },
    { "CB$CMX", CB_CMX, 2, ST_INT },
    { "CB$TLK", CB_TLK, 2, ST_INT },
    { "CB$DIR", CB_DIR, 2, ST_INT },
    { "CB$CID", CB_CID, 4, ST_INT },
    { "CB$VTI", CB_VTI, 2, ST_INT },
    { "CB$INC", CB_INC, 2, ST_INT },
    { "CB$SRS", CB_SRS, 2, ST_INT },
    { "CB$DRS", CB_DRS, 2, ST_INT },
    { "CB$MSC", CB_MSC, 2, ST_INT },
    { "CB$RCC", CB_RCC, 2, ST_INT },
    { "CB$MRC", CB_MRC, 2, ST_INT },
    { "CB$PC ", CB_PC,  2, ST_INT },
    { "CB$RQC", CB_RQC, 2, ST_INT },
    { "CB$RTC", CB_RTC, 2, ST_INT },
    { "CB$RN ", CB_RN,  2, ST_INT },
    { "CB$SB ", CB_SB,  2, ST_INT },
    { "CB$ED ", CB_ED,  2, ST_INT },
    { "CB$EM ", CB_EM,  2, ST_INT },
    { "CB$CTX", CB_CTX, 2, ST_INT },
    { "CB$NOD", CB_NOD, 2, ST_INT },
    { "CB$SVR", CB_SVR, 2, ST_INT },
    { "CB$SIU", CB_SIU, 2, ST_INT },
    { "CB$PRN", CB_PRN, 16, ST_STR },
    { "CB$REQ", CB_REQ, 4, ST_INT },
    { "CB$ICT", CB_ICT, 4, ST_INT },
    { "CB$DDL", CB_DDL, 2, ST_INT },
    { "CB$DDF", CB_DDF, 2, ST_INT },
    { "CB$CRN", CB_CRN, 2, ST_INT },
    { "CB$CMI", CB_CMI, 1, ST_INT },
    { "CB$CMA", CB_CMA, 1, ST_INT },
    { "CB$CDF", CB_CDF, 1, ST_INT },
    { "CB$CCG", CB_CCG, 1, ST_INT },
    { "CB$SMX", CB_SMX, 2, ST_INT },
    { "CB$STO", CB_STO, 2, ST_INT },
    { "CB$VCT", CB_VCT, 1, ST_INT },
    { "CB$DBG", CB_DBG, 1, ST_INT },
    { NULL }
    };

/* Fragment request block - K.ci */

#define F_SFLG          0054
#define F_SBFH          0054
#define F_CHO           0056
#define F_SSCT          0056
#define F_QSLT          0060
#define F_CB            0064
#define F_NODE          0066
#define F_NBFR          0070
#define F_SCR           0070
#define F_BFCT          0072

static STDEF frb_stc[] = {
    { "F$LINK", F_LINK, 2, ST_INT },
    { "F$PCTR", F_PCTR, 2, ST_INT },
    { "F$RTE ", F_RTE , 2, ST_INT },
    { "F$MOD ", F_MOD , 2, ST_INT },
    { "F$CTRL", F_CTRL, 2, ST_INT },
    { "F$OFF ", F_OFF , 4, ST_INT },
    { "F$LLBN", F_LLBN, 2, ST_INT },
    { "F$RT1 ", F_RT1 , 2, ST_INT },
    { "F$HLBN", F_HLBN, 2, ST_INT },
    { "F$SCT ", F_SCT , 0, ST_INT },
    { "F$RT2 ", F_RT2 , 2, ST_INT },
    { "F$TRK ", F_TRK , 1, ST_INT },
    { "UNUSED", 027,    1, ST_INT },
    { "F$GRP ", F_GRP , 0, ST_INT },
    { "F$RT3 ", F_RT3 , 2, ST_INT },
    { "F$RSB ", F_RSB , 2, ST_INT },
    { "F$SCNT", F_SCNT, 1, ST_INT },
    { "UNUSED", 035,    1, ST_INT },
    { "F$SRTE", F_SRTE, 2, ST_INT },
    { "F$BFHD", F_BFHD, 2, ST_INT },
    { "F$BFTL", F_BFTL, 2, ST_INT },
    { "UNUSED", 044,    8, ST_INT },
    { "F$SBFH", F_SBFH, 0, ST_INT },
    { "F$SFLG", F_SFLG, 2, ST_INT },
    { "F$SSCT", F_SSCT, 0, ST_INT },
    { "F$CHO ", F_CHO , 2, ST_INT },
    { "F$QSLT", F_QSLT, 2, ST_INT },
    { "UNUSED", 062,    2, ST_INT },
    { "F$CB  ", F_CB  , 2, ST_INT },
    { "F$NODE", F_NODE, 2, ST_INT },
    { "F$SCR ", F_SCR , 0, ST_INT },
    { "F$NBFR", F_NBFR, 2, ST_INT },
    { "F$BFCT", F_BFCT, 2, ST_INT },
    { "F$DSTR", F_DSTR, 2, ST_INT },
    { "F$ESUM", F_ESUM, 2, ST_INT },
    { "UNUSED", 0100,   8, ST_INT },
    { "F$CRUN", F_CRUN, 1, ST_INT },
    { "F$CFLG", F_CFLG, 1, ST_INT },
    { "UNUSED", 0112,   6, ST_INT },
    { NULL }
    };


extern int32 tmxr_poll;

extern int32 int_req[];                              /* A160: pending requests, [7] = BR7 */

extern int32 int_vec[][32];                          /* A160: level/bit -> vector */                                 /* calibrated delay */

uint32 kh_req[CI_MAX_NODES];                            /* pending request buffers */
uint32 kh_vcf[CI_MAX_NODES];                            /* virtual circuit flags */

/* S39am (gen-489): THE DEAD CIRCUIT'S FRAGMENTS COME HOME.  A data fragment the port has put on the
   wire is the port's until the host confirms it (kh_cnfrec routes it home with success).  When the
   circuit to that host dies nothing confirms it, and until now nothing else did either: the
   firmware's transfer never completed.  THE FILM (486, VMB's first session): the 127-block READ's
   second batch of fifteen fragments went out at 26,884,413; the circuit closed at 26,892,413; the
   disk server task - a single sequential fork waiting for that transfer - executed no instruction of
   its own from 26,861,042 to the park four million ticks later, and every later session's ONLINE sat
   in its work queue unanswered (eight sessions, "commands the HSC took and never answered: ONLINE
   x7").  The 483 run's dead READs did complete - their END records' sends failed, and the A204
   completion carried them home - which is why that run's server kept serving while this one's never
   moved.  THE CUT: kh_out[] lists each node's fragments on the wire; a confirmation removes its
   fragment; a breath that finds a node's circuit gone (ci_check_vc) releases every fragment still
   listed down the route's SUCCESS path, and kh_send_data does the same on the spot when the
   circuit is already gone or its send fails.  A526 prints each one.
   S39ar (gen-490) - WHY THE SUCCESS PATH AND NOT THE ERROR DESTINATION: gen-489 sent them by
   the route's ERROR destination (kg_route_frb with FALSE) and the 490 run filmed what that is:
   the DISK ERROR RECOVERY task (ERROR.SYM).  Its handler at 041034 switches the fragment to a
   recovery route and calls IDENTIFY (056612), which looks the fragment's error word (F$ESUM)
   up in a table of ten masks and, finding none, executes "mov r1,(sp); mov #4040,-(sp); iot" -
   service manual bugcheck 004040, "Undefined error bit in error word from K: the error recovery
   routine IDENTIFY found an undefined bit in the error word stored by either a K.sdi/K.si or
   K.ci".  Our fragments carried no error word (the dump: R1 = 0; all 33 on the error queue by
   +2,226 ticks; SUBSYSTEM EXCEPTION at 48,757,847).  And every mask the table knows (020000,
   000002, 040000, 016000, 000140, 000200, 001000, 000020, 100000, 000001) leads to the same
   tail - the fragment re-routed to be re-read and re-sent: that task is for a K that cannot get
   good DATA, not for a circuit that is gone.  The reference build's own disk port (hsc_ks.c
   ks_process_frb) releases a failed fragment the other way: it marks F$ESUM and routes it TRUE.
   No server module reads F$ESUM on a completion (SDI, MSCP, MSCX, SERVER: no reference to +0o76
   of a fragment), so a fragment routed TRUE simply completes: its buffers go back to the K.ci's
   free list (V_FB), the transfer's counter is decremented (V_DC), the fragment is retired to the
   well (the next station, opcode 0) - and when the counter reaches zero the disk server finishes
   the command, tries to send its END on the dead circuit, fails, and the A204 completion carries
   it home, as on the 483 run.  The circuit is dead: nobody can observe the data that did not
   arrive; the host retries the I/O when it reconnects.  (The real K.ci reports a VC break its own
   way - KH$FLG bits KHF$PD and KHF$EQ and the K.ci error queue KH$EQ, service manual "K.ci
   exception detected" - which this port does not yet emulate: the next fidelity item.) */
#define KH_OUT_MAX      128                             /* fragments on the wire to one node (the largest filmed transfer: 33) */
uint32 kh_out[CI_MAX_NODES][KH_OUT_MAX];                /* fragments sent, not yet confirmed */
uint32 kh_out_n[CI_MAX_NODES];                          /* how many */
void kh_out_forget (uint32 frb);                        /* a confirmation: the fragment is home */
void kh_out_home (uint32 node, const char *why);        /* the circuit is gone: release them down the success route */
uint8  kh_rstnode;

t_stat kh_svc (UNIT *uptr);
t_stat kh_reset (DEVICE *dptr);
t_stat kh_init (uint16 req, uint16 act);
t_stat kh_poll (DEVICE *dptr, uint32 addr, int32 interval);
t_stat kh_show_ctrl (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat kh_show_sb (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat kh_show_cb (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat kh_show_node (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat kh_set_node (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat kh_show_ctype (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat kh_drop_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc);      /* S39an: the circuit-drop test instruments */
t_stat kh_dropat_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat kh_ksfakelock_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc);   /* S39bj: gen-496's armed witness */
t_stat kh_ksfakelock_show (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
void kh_drop_vc (uint32 node, const char *why);
extern uint32 kh_drop_at;                                   /* armed: the one-shot's fragment count (0 = not armed) */

DEBTAB kh_debug[] = {
    { "REG",   DBG_REG },
    { "WARN",  DBG_WRN },
    { "DIAG",  DBG_DIAG },
    { "CONF",  DBG_CONF },
    { "PPD",   DBG_PPD },
    { "SCS",   DBG_SCS },
    { "BLK",   DBG_BLK },
    { "LCMD",  DBG_LCMD },
    { "CONN",  DBG_CONN },
    { "TRACE", (DBG_TRC | KG_DBG_TRC), "trace routine calls" },
    { "PKT",   DBG_PKT },
    { "STRUCT", KG_DBG_STRUCT, "dump structures" },
    { 0 }
    };

HDIB kh_dib = {
    { 0, 0, NULL, NULL,
      0, 0, 0, { NULL } },
    NULL, K_CI, 0, &kh_init, &kh_poll
    };

UNIT kh_unit = { UDATA (&kh_svc, 0, 0) };

REG kh_reg[] = {
    { NULL }
    };

MTAB kh_mod[] = {
    { MTAB_XTD|MTAB_VDV, 0, "SLOT", "SLOT",
      NULL, &kg_show_req, NULL, "Backplane slot number" },
    { MTAB_XTD|MTAB_VDV, 0, "ADDRESS", "ADDRESS",
      NULL, &kg_show_addr, NULL, "Control memory address" },
    { MTAB_XTD | MTAB_VDV, 0, "TYPE", NULL,
      NULL, &kh_show_ctype, NULL, "Display controller type" },
    { MTAB_XTD|MTAB_VDV, 0, "NODE", "NODE",
      &ci_set_node, &ci_show_node, NULL, "Display CI node number" },
    { MTAB_XTD|MTAB_VDV, 0, "GROUP", "GROUP",
      &ci_set_group, &ci_show_group, NULL, "Display CI group" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "LINKS", NULL,
      NULL, &ci_show_links, NULL, "Display established CI links" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "CONTROL", NULL,
      NULL, &kh_show_ctrl, NULL, "Display K.ci control memory area" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO|MTAB_SHP, 0, "SB", NULL,
      NULL, &kh_show_sb, NULL, "Display system block for a specific node" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO|MTAB_SHP, 0, "CB", NULL,
      NULL, &kh_show_cb, NULL, "Display connection blocks for a specific node" },
/* S39bs: THE THREE TEST ACTIONS ARE NOT VALUES.  SHOW KH / SHOW DEV lists a modifier that has a print string and nothing to
   display as its bare name - and so read "..., group=..., NODE / N, armed lock-waits of the disk port: 0, N" to our
   collaborator (2026-12-05: "What does ... mean?").  MTAB_NMO keeps an action out of SHOW DEV; each stays settable,
   and SHOW KH MODIFIERS still names it with its help. */
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "NODE", "DROP",        /* print string, then match string */
      &kh_drop_set, NULL, NULL, "Drop the circuit to a node now (the reconnect test)" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "N", "DROPAT",
      &kh_dropat_set, NULL, NULL, "Arm the one-shot circuit drop: it closes when N fragments are unconfirmed on the wire (0 disarms)" },
    { MTAB_XTD|MTAB_VDV, 0, "KSFAKELOCK", NULL,               /* S39bj: gen-496's armed witness */
      NULL, &kh_ksfakelock_show, NULL, "Show the disk port's armed lock-waits" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "N", "KSFAKELOCK",
      &kh_ksfakelock_set, NULL, NULL, "Arm N lock-waits of the disk port - gen-496's witness: each of the next N DRAT passes waits one breath (0 disarms)" },
    { 0 }
    };

DEVICE kh_dev = {
    "KH", &kh_unit, kh_reg, kh_mod,
    1, DEV_RDX, 16, 1, DEV_RDX, 16,
    NULL, NULL, &kh_reset,
    NULL, &ci_attach, &ci_detach,
    &kh_dib, DEV_DEBUG | DEV_HSC | DEV_CI | DEV_DISABLE,
    0, kh_debug
    };



/* A460 (gen-402): THE PORT ANNOUNCER - the identify cycle's other half.
   GEN-401's lockstep film sealed the demand: VMS answered-swept us (we
   answered 12/12 heard IDREQs - kh_request_id is green), it received
   every ID - and still could not open a VC ("VC attempts with node 2:
   0"), because on this transport a node's TCP endpoint is learned ONLY
   from RECEIVING that node's own IDREQs (dec_ci.c:578 - ci_poll_mc
   stores the sender's port tail into nodes[src].host; ci_open_vc
   refuses "No remote address" without it).  We never send IDREQs - so
   VMS knows WHO we are but never WHERE.  The one-wall hypothesis: the
   FW's own SCS silence (12 STARTs delivered + belled + staged, zero
   STACKs) may share the root - on real CI the port runs its own
   identify cycle, and ours never has, so the FW's peer table may be as
   empty as VMS's was (the "message from unknown node" complaint, both
   directions).
   THE REFERENCE (the badge HSC - "a good unit, and it being 'weird' is
   how we got to fixing the real hsc sim"): dec_hsc.c hsc_svc ->
   ppd_timer every 10s (sim_activate_after 10000000us): alternate poll
   path A/B, then one IDREQ to EVERY node address (dec_ppd.c:503-516) -
   the announcement that fills every peer's node table.  THE ENGINE
   DOES THE REST: ci_send_packet appends our TCP port to every IDREQ
   (dec_ci.c:743) and the send self-reports on the CONF lane
   (==> IDREQ, dst: N).  ADAPTER-HONEST SHAPE: identification is
   PORT-level on real HW (the K.ci's own microcode; the J-11 FW never
   sees ID traffic) - C-side port behavior, armed with rx on the K_RUN
   run path, stopped at halt/reset (A208e: K_HLT stops the PORT).
   Cadence KH_ANN_TICK = 3.5M counts ~ 10s at the honest 350k throttle
   (the ppd_timer reference's period); sim-time based so the rig's
   cadence holds under throttle without unit surgery on the
   single-unit kh. */

#define KH_ANN_TICK 3500000                            /* ~10s at throttle 350k (ppd_timer's period) */

static t_bool kh_ann_path_b = 0;                       /* alternate A/B per tick */
static t_bool kh_ann_on = 0;                           /* armed with rx (kh_init's run path) */
static double kh_ann_next = 0;                          /* next tick, sim_gtime - a double, as sim_gtime is (gen-499) */

void kh_announce_tick (void)
{
CI_PKT pkt;
uint32 i;
kh_ann_path_b = !kh_ann_path_b;                        /* alternate paths per tick (the ppd_timer shape) */
memset (&pkt, 0, sizeof (pkt));
pkt.path = kh_ann_path_b ? CI_PATH_B : CI_PATH_A;
sim_debug (DBG_TRC, &kh_dev, "A460: announce tick path=%c\n", kh_ann_path_b ? 'B' : 'A');
for (i = 0; i < CI_MAX_NODES; i++) {                   /* every node address, self included - the reference sweeps all */
    pkt.node = i;
    pkt.length = LEN_IDREQ;
    pkt.data[CI_OPC] = OPC_IDREQ;
    pkt.data[CI_FLAGS] = 0;
    ci_send (&kh_unit, &pkt);                          /* ci_send builds the header; the engine stamps our TCP port (dec_ci.c:743) */
    }
}

/* GEN-499 (S39bv, 2026-12-05): THE ANNOUNCER's DEADLINE COULD CROSS 2^32.  sim_gtime() is a
   double; this deadline was its low 32 bits plus KH_ANN_TICK, compared with a plain >=.
   In the last KH_ANN_TICK counts before each multiple of 2^32 the sum truncated, the
   compare was true at once, and the announcer fired on EVERY kh_svc until sim_gtime
   itself crossed the multiple - 338 announce ticks a second for up to 3.5M counts, each
   one an IDREQ to every node address.  THE FILM (kit seven2, VMS 5.5-2 installing, the
   K.ci's CONN + TRACE in ReproKH_seven2.txt): the regular ticks 3,500,0xx apart up to
   4288827145, then 3,181 ticks one per kh_svc from 4292327532 to 4294966833 - 463 counts
   below the wrap - 10,819 headers and 10,141 multicast IDREQs a second - and the VAX
   answered each one: 3,181 ten-byte replies and 3,061 ID packets in 8.6 seconds, 725
   incoming packets a second where four is the traffic.  2,374 of those met no buffer
   ('No buffer for incoming packet', 20:52:59 - 20:53:07 wall, Dana's mark
   'buffer_storm_noticed') while the disk traffic went on at its own pace - 15 commands
   delivered in the window, the same rate as the 28 seconds before - and all was clean
   at the wrap.  Kit seven1's two bursts (2,371 and 3,007 rows) stood at the
   crossings of 2^32 and 2^33.  THE CURE's FILM (side kit wrap1: an HSC alone at throttle
   50M with the K.ci's CONN trace, the old binary and then this one): announce ticks per
   period of 3.5M counts - the old binary 1, 2, 3,036 in the last period before 2^32, 0
   in the first after, 1; this one 1, 2, 1, 1, 1, its ticks 4291932564, 4295432564,
   4298932564 exactly KH_ANN_TICK apart across the wrap.  THE RULE: the deadline stays
   a double - exact for whole counts to 2^53 - and the compare is the one it was.  The
   A513 ask-back's stamp keeps its 32-bit form: it compares a DIFFERENCE, which is
   wrap-safe. */
void kh_announce_check (void)
{
if (kh_ann_on && (sim_gtime() >= kh_ann_next)) {
    kh_announce_tick ();
    kh_ann_next = sim_gtime() + KH_ANN_TICK;
    }
}

/* A513 (gen-469): THE IDENTIFY ASK-BACK - the identify cycle's event-driven half.
   THE RACE (the 467 and 468 films, one binary path apart).  The J-11's CI
   manager walks each node through four states (its node record, byte +0o24;
   on film as window VA 161740 for node 0 = the VAX):
     state 0 + an ID packet (opc 0o13) from the node   -> it sends its STACK, state 1
             + a START from the node                   -> the greeting datagram only
     state 1 + a START from the node                   -> it sends its STACK, state 2
             + an ACK from the node                    -> nothing
             + an SCS message from the node            -> bugcheck 7007
     state 2 + an ACK or a STACK from the node         -> state 3 = the circuit is open.
   So the controller can answer a VAX's START only AFTER it has seen the VAX's
   identification packet.  VMS identifies itself only when asked (its ID is the
   reply to an IDREQ), and it asks in a cycle of its own - IDREQ, then a START
   about 25 ms later, repeated while it has no circuit; on a STACK it answers
   ACK, opens its side, and stops sending STARTs.
     gen 467, the right phase: our announce tick 32284001 -> the VAX's ID
       32309001 -> state 1 (32309600) -> the VAX's START 32384911 -> state 2
       (32386155) -> its ACK 32436309 -> state 3 (32436619).  The circuit opened
       and the CONNECT_REQ was answered.
     gen 468, the wrong phase: the VAX's STARTs 33852653 and 35628906 arrived
       before any ID (state 0: greeted, not answered); the ID 35829641 - the
       reply to the tick at 35804630 - put the node in state 1 (35830240); the
       VAX, with STARTs outstanding, opened on that STACK and sent only the ACK,
       which state 1 ignores; its CONNECT_REQ 37740647 met bugcheck 7007.
   Which order the ID and the START reach the controller is decided by where our
   announce tick (A460, every KH_ANN_TICK) falls against the VAX's boot.
   THE CUT: the port asks a node to identify itself at first contact.  When a
   node's IDREQ arrives, the port sends that node an IDREQ BEFORE it answers with
   its own ID, so the peer's reply falls due on the same poll as the START our ID
   provokes in it - and, read in arrival order, ahead of it.  The reference port
   has the same reflex for the same reason - "START received while the circuit is
   closed -> request its ID" (dec_ppd.c: ppd_dg, the VC_CLOSED arm calls
   ppd_reqid) - but in this tree the START belongs to the firmware, which cannot
   use it until the ID has been seen, so the ask has to come from the port.  This
   is port-level identification, the same traffic A460 already sends, event-driven
   instead of timed; nothing in the firmware's world is forged - it still sees the
   peer's real ID and START and walks its own ladder.  One ask per node per
   announcer period (an open peer's steady-state IDREQs do not multiply); the
   announce tick itself is unchanged. */
static uint32 kh_ask_stamp[CI_MAX_NODES];                /* A513: sim_gtime of the last ask, per node */

void kh_identify_ask (CI_PKT *pkt)
{
uint32 node = pkt->node;
uint32 now = (uint32) sim_gtime ();
CI_PKT req;

if ((node >= CI_MAX_NODES) || (node == (uint32) ci_get_node (&kh_unit)))
    return;
if (kh_ask_stamp[node] && ((now - kh_ask_stamp[node]) < KH_ANN_TICK))
    return;                                             /* asked within this period already */
kh_ask_stamp[node] = now ? now : 1;
memset (&req, 0, sizeof (req));
req.node = node;
req.path = pkt->path;                                   /* ask on the path the request arrived on */
req.length = LEN_IDREQ;
req.data[CI_OPC] = OPC_IDREQ;
req.data[CI_FLAGS] = 0;
sim_debug (DBG_TRC, &kh_dev, "A513: identify ask-back - IDREQ heard from node %u on path %u: asking it to identify\n",
    (unsigned) node, (unsigned) pkt->path);
ci_send (&kh_unit, &req);
}

/* The version must be at least DS = 2, MC = 44 */

t_stat kh_init (uint16 req, uint16 act)
{
uint8 node = ci_get_node (&kh_unit);
uint32 kg_new;                                          /* A224: the scan's result */
t_bool run;
if (act == K_RUN) {
    /* A224: only a sane KG base (>= 0100000) may (re)home the port;
       a failed scan keeps the current home (one kg_init call - it
       consumes the KI it accepts).  History: the ledger. */
    kg_new = kg_init (&run);
    if (kg_new >= 0100000)
        kh_dib.cma = kg_new;                            /* the FW's assignment wins */
    sim_debug (DBG_TRC, &kh_dev, "K.ci startup: KH = %06o at %o\n", kh_dib.cma, (uint16)inst_pc);
    /* A295: ONLY WRITE THE IDENTITY CELLS ON A VALID HOME.  A K_RUN that
       finds no consumable KI (kg_new < 0o100000) leaves cma at its POWER-UP
       value 0 - and the two PUTWs below then land at CM 0+KH_NAD / 0+KG_VRS,
       spraying the port's identity over the exec's low-CM builder table.
       Gen 170 caught the premature start live: the floppy/K.rx vec-230 storm
       at t=11.4M fires the K-module init EARLY, before the exec has built
       the KG home; kg_init fails, cma stays 0, "K.ci startup: KH = 000000"
       and KGW2 writes 000044=001511 / 000164=000002 - poison in low CM.
       The REAL home (KH=144400) only appears at t=17.7M.  The A250 rule
       already says a failed K_RUN "must leave the port DEAD" - honour it for
       the writes too: no valid home, no cma-relative writes.  (The port
       arms and rx-enables below are already gated on kg_new >= o100000.) */
    if (kg_new >= 0100000) {                            /* A295: homed -> write identity */
        /* A242: no pre-seeding - the FW owns its queue heads; the port
           writes only its identity cells (KH$NAD/KG$VRS).  History: the
           ledger (session 19, the A242 audit). */
        PUTW (kh_dib.cma + KH_NAD, node);               /* KH$NAD - CI node address */
        /* A415 (gen-360): THE VALUE CORRECTED (was (3<<8)|73 = 0o1511, the
           A403-era audit's guess).  With the A344/A361 gates in place, this
           identity block fires at the K.ci's REAL ritual (SUBLBI's
           assignment KIA=031100 -> home 144400) for the first time since
           gen-267 - and the FW's CIMGR validator (task VA 041650, the
           gen-292/A390 decode) demands high byte == 2 (node) and MC in
           [045,054): 0o1511 FAILS it and the A390 breath (gated "while the
           cell reads 0") would stand down forever.  (2<<8)|050 = 0o1050
           passes - and matches the A390 delivery's own (2<<8)|0o50 family,
           the same grammar the KS version delivery carries (0o1452 =
           DS 3 / MC 42). */
        PUTW (kh_dib.cma + KG_VRS, (2 << 8) | 0050);     /* KG$VRS - version (DS = 2, MC = 50) */
        }
    /* A250: ARM ONLY ON THE REAL ENABLE - a K_RUN that HOMED the port
       (kg_init returned a sane KG base = a consumable KI was found).
       The FW's true enable = the K-bus handshake at the end of CIMGR
       staging (KI assignment + KINI slot-1 K_RUN at PC 147000, then
       proof-of-life: negated KIA, KH$NAD, KG$VRS).  Earlier K_RUNs
       legitimately find no KI and must leave the port DEAD - the
       manual's Uninitialized/Disabled states.  Full history: the
       ledger (session 19 cont28). */
    if (kg_new >= 0100000)                             /* A250: homed = enabled */
        sim_activate_abs (&kh_unit, KH_SVC_TICK);       /* A202+A209 v3+A250: arm on the REAL enable */
    if (!run)
        return SCPE_OK;
    ci_rx_enable (&kh_unit, (CI_PATH_A | CI_PATH_B));   /* rx on (the run path) */
    kh_ann_on = 1;                                      /* A460: the announcer arms with rx */
    kh_ann_next = sim_gtime() + KH_ANN_TICK;                /* first tick after one full interval */
    sim_debug (DBG_TRC, &kh_dev, "A460: announcer armed, cadence %d counts\n", KH_ANN_TICK);
    }
else {
    sim_debug (DBG_TRC, &kh_dev, "K.ci halt at %o\n", (uint16)inst_pc);
    ci_rx_enable (&kh_unit, 0);
    kh_ann_on = 0;                                      /* A460: the port stops announcing with rx (A208e) */
    /* A208e: K_HLT stops the PORT (rx) but not the module: keep cma
       and the heartbeat - the next K_RUN re-enables.  History: the
       ledger. */
    }
return SCPE_OK;
}

static int32 kh_q_last1 = -1;
void kh_quantum (void)                                     /* A355 v3 (gen-283): THE CONDITIONAL
                                                           JETTISON - the healthy-path enable.
                                                           The gen-282 film: the FW BUILDS ITS
                                                           HOME at CM 0144000+ (the sweep at
                                                           DBG 14708274-301: the clear of
                                                           0144000-0144006, the queue writes at
                                                           0144140+ = 40000/16020->15720) and
                                                           THEN the download loop spins - the
                                                           quantum runs post-build by
                                                           construction.  The port never homes
                                                           on this path (A250's homing shape =
                                                           the fallback-era CIMGR/PC-147000
                                                           enable; the A202 token-skip ignores
                                                           the healthy KIA=2 token KI; the
                                                           host-reset at DBG 2.57M left it
                                                           dead).  THE JETTISON, CONDITIONAL
                                                           (Dana's call + the film): the
                                                           healthy path's own evidence (the
                                                           download driver running = this
                                                           function being called) arms the
                                                           port - homed at the REAL HOME
                                                           (A250's own note: KH=0144400; the
                                                           sweep covers the neighborhood).
                                                           THE INVARIANTS KEPT (the era's
                                                           filmed crimes): A295 - identity
                                                           writes only at a VALID home (never
                                                           cma==0); A242 - only the identity
                                                           cells KH$NAD/KG$VRS, never the
                                                           queue heads. */
{
/* A356 (gen-284 CAMERA): THE THREE MODULE QUEUE PAIRS, per quantum.
   The 282/283 films: the healthy FW's queue pairs at CM 0144140/0144300/
   0144400 (head=040000, tail advancing 16020->15720->15640 - the insert
   protocol, one pair per module; our v3 home 0144400 = pair #3's head
   cell itself; the KH_xWK offsets point PAST the pair - the healthy
   geometry is not the fallback era's).  Print the pairs via GETW (the
   plain array read - Heisenberg-safe, unlike PReadW) each quantum: do
   the tails advance during the spin (the service has work it is not
   finding) or freeze (the FW waits on something else)? */
{
int32 p1h = GETW (0144140), p1t = GETW (0144142);
int32 p2h = GETW (0144300), p2t = GETW (0144302);
int32 p3h = GETW (0144400), p3t = GETW (0144402);
int32 qkey = (p1t << 20) ^ (p2t << 10) ^ p3t ^ (p3h << 5); /* A357: ALL pairs tracked -
                                                           the v1 camera keyed pair1's tail
                                                           only and went blind while pair3
                                                           moved (the 284 film: pair3 =
                                                           0o32200/0o200 during the loop,
                                                           written between build and spin) */
if (sim_log && (qkey != kh_q_last1)) {
    kh_q_last1 = qkey;
    HSC_LANE ( "A357: pair1 h=%06o t=%06o | pair2 h=%06o t=%06o | pair3 h=%06o t=%06o at pc=%o\n",
        p1h, p1t, p2h, p2t, p3h, p3t, (uint16) inst_pc);
    }
}
kg_poll (kh_dib.cma + KH_3WK, 300);                    /* the five real doors (A355 v2) */
kg_poll (kh_dib.cma + KH_2WK, 300);
kg_poll (kh_dib.cma + KH_1WK, 300);
kg_poll (kh_dib.cma + KH_0WK, 300);
kg_poll (kh_dib.cma + KH_LNK, 300);
}


/* A422: THE REGION-WRITE WAKE (the kh's A208i analog, gen-362g).  The
   gen-362e/f films: the module's publications = HEARTBEAT-PACED (one per
   ~700K counts - the drain = the service breath's cadence) while the
   FW's chain walk races SETSHO's timeout.  The real K-chip answers in
   hardware time.  THE FIX: the FW's window WRITES into the KH's control
   region (the inbound queue's posts!) wake the drain IMMEDIATELY - the
   A408's sooner-of wake = the mechanism; the KS's ks_poll (hsc_ks.c,
   the DRAT-traffic wake) = the pattern.  The response latency collapses
   from heartbeat-paced to post+300 counts. */
static void kh_wake_sooner (int32 delay);               /* the A408's sooner-of (below) */
void kh_region_wake (uint32 off)
{
if (off >= (uint32) kh_dib.cma && off < (uint32) kh_dib.cma + 02000)
    kh_wake_sooner (10);                                /* the drain breathes at post+10 (gen-362p:
                                                           HW-CLASS DOOR LATENCY).  The real K-chip's
                                                           door-walk is continuous hardware; the A408
                                                           300-count fast wake lost SETSHO's 25-unit
                                                           race by 274 counts (dig #12: the wait's
                                                           expiry = the door write + 48, the A408
                                                           path = the door write + 322, the breath's
                                                           own work = ~22 counts film-measured - so
                                                           post+10 lands the answer ~16 counts inside
                                                           the window).  The sooner-of law still holds
                                                           (the pending 25K heartbeat absorbs it). */
}


/* A420: THE STAGING-ARENA KEY (the Muntz cut, gen-362c).  The gen-362b
   film convicted the legacy completion ceremony: its A258 splices stamped
   the completion DWs into the cells the FW's staging records' own fields
   name (KG$+0o36 <- 021450/021600, the SHOW-CI registry base 0106120 <-
   021450) - the phantom writer.  CM 0105000-0107400 = the FW's live
   staging arena (the pointer rounds' records 021400-021640 live there).
   Records IN the arena = the FW's own staging - the legacy ceremony (the
   cleanses + the splice + the notice) STANDS DOWN for them; the honest
   fill (per the staging-grammar dig) = the only writer.  OWNERSHIP IS
   DECODED, NOT ASSUMED. */
static int32 a420_arena (int32 rsc)
{
return (rsc >= 0105000) && (rsc < 0107400);
}

/* A408: THE SOONER-OF WAKE (gen-351).  The whole datagram story was
   one wrong primitive: the FW's window posts trigger kg_poll(pa, 300)
   on the CM-write path (hsc_mem.c) - a 300-count fast wake, exactly
   right - but kh_poll armed it with sim_activate_abs, which in SIMH
   is a NO-OP WHEN THE UNIT IS ALREADY ACTIVE.  The 25k heartbeat is
   always pending, so every fast wake the FW ever requested was
   silently eaten: the 36-kick datagram burst (gen-350, ~269-count
   cadence, a ~10k-count window) always closed before the port's next
   breath could answer - the FW's poll timed out at 15.008M while our
   kh_local_cmd completion (status 006624, on the corpse) landed a
   breath later into a mailbox nobody watched.  The port was never
   deaf; it was silently never woken.  This helper re-arms the
   service to the SOONER of the pending breath and the requested
   delay - work landing on any queue door pulls the breath in.  The
   census print fires only when the wake actually moved earlier (the
   build reporter: zero pulls in a post-enable film = wrong binary). */
static void kh_wake_sooner (int32 delay)
{
int32 rem = 0;
if (sim_is_active (&kh_unit))
    rem = sim_activate_time (&kh_unit);
if (rem == 0) {                                  /* no pending breath: plain arm */
    sim_activate (&kh_unit, delay);
    return;
    }
if (rem <= delay)                                /* pending breath already sooner: leave it */
    return;
sim_cancel (&kh_unit);                           /* pull the pending breath in */
sim_debug (DBG_TRC, &kh_dev,
    "A408: work-queue fast wake (pending breath %d -> %d)\n", rem, delay);
sim_activate (&kh_unit, delay);
}

t_stat kh_poll (DEVICE *dptr, uint32 addr, int32 interval)
{
if (addr == kh_dib.cma + KH_3WK) {
    {                                                  /* A208i v2: THE POST-TIME HMB DUMP -
                                                         ON THE COMPLETED INSERT.
                                                         Gen 68/71: v1 raced the FW's insert -
                                                         the poll fired on the FIRST link
                                                         write (the tail cell, KH_3WK+2 =
                                                         144406), read a stale/empty head,
                                                         and dumped garbage (the "HMB
                                                         100000" = the head cell's own
                                                         address).  The FW's insert
                                                         (pcs 12246/12254, live-decoded):
                                                         12246 writes 2(R1) = the TAIL
                                                         cell first, 12254 writes @R1 =
                                                         the HEAD cell (KH_3WK = 144404)
                                                         LAST - the insert is COMPLETE
                                                         only when the HEAD cell changes.
                                                         Dump only then: a head cell whose
                                                         GETP names a real item (nonzero,
                                                         in CM, not the poison sentinels),
                                                         and dump THAT item - the fresh
                                                         command's true class + args,
                                                         before any report stamps it. */
    int i;
    uint32 hm = GETP (addr - 2);                       /* the HEAD cell of the 3WK, decoded */
    if (hm && (hm != 0031463) && (hm != 0146314) &&
        ADDR_IS_CMEM (hm)) {
        sim_debug (DBG_TRC, &kh_dev, "A208i: 3WK post (head) - HMB %06o dump:\n", hm);
        for (i = 0; i < 16; i += 4)
            sim_debug (DBG_TRC, &kh_dev, "  %06o+%02o: %06o %06o %06o %06o\n",
                hm, i, GETW (hm + i), GETW (hm + i + 2),
                GETW (hm + i + 4), GETW (hm + i + 6));
        }
    }
    kh_wake_sooner (interval);                    /* A408: the sooner-of wake */
    }
else if (addr == kh_dib.cma + KH_2WK)
    kh_wake_sooner (interval);                    /* A408 */
else if (addr == kh_dib.cma + KH_1WK)
    kh_wake_sooner (interval);                    /* A408 */
else if (addr == kh_dib.cma + KH_0WK)
    kh_wake_sooner (interval);                    /* A408 */
else if (addr == kh_dib.cma + KH_LNK) {                 /* A240 RETIRED (the A246 era): the
                                                           same-breath inbox drain = the
                                                           fake-era "eating" (dequeue-and-
                                                           drop!).  The FW's real requests
                                                           (the SNDLB self-test among them!)
                                                           are NOT to be consumed silently -
                                                           the port's job = executing them,
                                                           not draining them.  The heartbeat
                                                           arm on the enqueue stays. */
    kh_wake_sooner (interval);                    /* A408: the sooner-of wake */
    }
return SCPE_OK;
}

/* Request ID received */

t_stat kh_request_id (CI_PKT *pkt)
{
CI_PUTB (pkt->data, CI_OPC, OPC_ID);                    /* set opcode */
if (pkt->path == CI_PATH_A)
    CI_PUTB (pkt->data, CI_FLAGS, CI_PATH_0);           /* same as received path */
else
    CI_PUTB (pkt->data, CI_FLAGS, CI_PATH_1);
CI_PUTL (pkt->data, CI_MAINT_ID, (ID_DUAL | ID_HSC));   /* remote port type */
CI_PUTL (pkt->data, CI_CODE_REV, 0x03060D22);           /* code revision */
CI_PUTL (pkt->data, CI_PORT_FCN, 0xFFFF0D00);           /* function mask */
CI_PUTB (pkt->data, CI_RST_PORT, kh_rstnode);           /* resetting port */
CI_PUTB (pkt->data, CI_SYS_STATE, CI_PTST_ENA);         /* port state */
memset (&pkt->data[CI_ID_MBZ], 0, LEN_ID - CI_ID_MBZ);  /* S39bb (gen-493): the unused fields are zero (B + 24
                                                           through B + 49 of the ID): the datagram is the IDREQ's
                                                           own buffer, and until now the reply carried the IDREQ's
                                                           bytes there - 507 of 757 IDs on the 491 films */
pkt->length = LEN_ID;

return ci_send (&kh_unit, pkt);
}

/* Block data received */

t_stat kh_receive_data (CI_PKT *pkt)
{
uint32 bct, len, bd, dma, frb;
uint32 hm, scnt, pos, src, k, off, n, nb;
uint32 kh = kh_dib.cma;
uint8 *dmb = (uint8 *) DM;                                /* data memory, by bytes (DM is an array of 16-bit words) */

frb = CI_GETL (pkt->data, CI_RBNAM);
len = pkt->length - CI_DATA;

sim_debug (DBG_TRC, &kh_dev, "FRB: %07o, receive data\n", frb);

/* S39s (gen-478): A DATA PACKET IS A BYTE RANGE OF THE FRB, NOT A BLOCK - a NEW port rule.
   The reference build (and this function until now) gave every received data packet one
   free data-memory buffer and copied the whole packet into it, as if a packet were a
   sector.  It is not: the host answers a data request (DATREQ0, one per fragment request
   block) with RETURN-DATA packets of at most CI_MAXDAT = 576 bytes each, carrying the
   FRB's byte stream in order - the offset field CI_RBOFF is the host message's HM_OFF
   plus the bytes sent so far (VAX/vax_ci.c ci_send_data: "rboff += len").  On the 477b
   film a 4-block write (FRB 0166620, F_SCNT 4) came back as 576 + 576 + 576 + 320 bytes;
   four buffers got four misaligned slices (the second starting 64 bytes into block 2) -
   and stand-alone BACKUP's verify then failed on every block of a file except the first
   of each transfer: 1,860 "%BACKUP-E-VERIFYERR" lines, none for block 1, the first block
   of every 4-block group (5, 9, 13 ...) failing a third as often as its neighbours.
   THE CONSUMER'S GRAMMAR IS ONE BUFFER OF 512 BYTES PER BLOCK (hsc_kg.h: B_DATA +0o40;
   hsc_ks.c ks_process_frb: "for each sector: dma = (GETW (bd + 002) << 6) + B_DATA;
   ks_write_lbn (...); bd = GETP (bd)"), and the firmware's FRB names the count: F_SCNT.
   So: place each packet's bytes where CI_RBOFF says they belong, splitting the packet at
   block boundaries; take a free buffer (KG_FBU) and append it to the FRB's buffer list
   (F_BFHD) the first time a block is touched.  The route on the last packet (CI_LP) is
   the reference's line, unchanged.  A518 prints only what is dropped. */
hm = GETP (frb + F_PCTR);                                  /* the host message the FRB belongs to */
scnt = GETB (frb + F_SCNT);                                /* the FRB's blocks - one buffer each */
pos = CI_GETL (pkt->data, CI_RBOFF) - GETL (hm + HM_OFF);  /* this packet's first byte, from the start of the FRB's data */
src = 0;

while ((src < len) && (pos < (scnt * 512))) {
    k = pos / 512;                                        /* the block this piece belongs to */
    off = pos % 512;
    n = 512 - off;
    nb = 0;
    if (n > (len - src))
        n = len - src;
    bd = GETP (frb + F_BFHD);
    while ((bd != 0) && (nb < k)) {                       /* walk to the k-th buffer of the list */
        bd = GETP (bd);
        nb++;
        }
    while ((bd == 0) && (nb < (k + 1))) {                 /* a block not seen before gets its buffer, in order */
        bd = GETP (kh + KG_FBU);                          /* get a free data memory buffer */
        bd = kg_receive (bd);
        if (bd == 0)
            break;
        kg_send (frb + F_BFHD, bd);
        nb++;
        }
    if (bd == 0) {                                        /* the free list is empty */
        sim_debug (DBG_TRC, &kh_dev, "A518: data in - FRB %06o: no free buffer for block %u (%u bytes dropped)\n",
            frb, (unsigned) k, (unsigned) (len - src));
        break;
        }
    dma = GETW (bd + 002);
    dma = (dma << 6) & DMEMMASK;                          /* data memory address */
    dma = dma + B_DATA;                                   /* point to sector data */
    memcpy (&dmb[dma + off], &pkt->data[CI_DATA + src], n);
    sim_debug (DBG_TRC, &kh_dev, "A490: DMEM bulk fill %07o..%07o (%u bytes) from FRB %07o\n",
        dma + off, dma + off + n - 1, (unsigned) n, frb);
    pos += n;
    src += n;
    }
if (src < len)
    sim_debug (DBG_TRC, &kh_dev, "A518: data in - FRB %06o: %u of %u bytes lie beyond its %u block(s) - dropped\n",
        frb, (unsigned) (len - src), (unsigned) len, (unsigned) scnt);

if (pkt->data[CI_FLAGS] & CI_LP)                        /* last packet? */
    kg_route_frb (&kh_unit, kh, frb, TRUE);
return SCPE_OK;
}

/* S39am (gen-489): the fragments on the wire - see the table above. */

void kh_out_forget (uint32 frb)
{
for (uint32 n = 0; n < CI_MAX_NODES; n++) {
    for (uint32 k = 0; k < kh_out_n[n]; k++) {
        if (kh_out[n][k] == frb) {
            kh_out[n][k] = kh_out[n][--kh_out_n[n]];
            return;
            }
        }
    }
}

void kh_out_home (uint32 node, const char *why)
{
if ((node >= CI_MAX_NODES) || (kh_out_n[node] == 0))
    return;
for (uint32 k = 0; k < kh_out_n[node]; k++)
    kg_route_frb (&kh_unit, kh_dib.cma, kh_out[node][k], TRUE);    /* S39ar (gen-490): the success path - buffers freed, the counter decremented, the fragment retired */
sim_debug (DBG_TRC, &kh_dev, "A526: the circuit to node %d is gone (%s) - %u fragment(s) on the wire released down the success route\n",
    (int) node, why, (unsigned) kh_out_n[node]);
kh_out_n[node] = 0;
}

/* Confirmation received */

t_stat kh_cnfrec (CI_PKT *pkt)
{
uint32 frb;
uint32 kh = kh_dib.cma;

frb = CI_GETL (pkt->data, CI_XCTID + 4);                /* local response ID */
kh_out_forget (frb);                                   /* S39am (gen-489): confirmed - no longer ours */
kg_route_frb (&kh_unit, kh, frb, TRUE);
return SCPE_OK;
}

/* Get a free message buffer */

/* A517 (gen-476, S39q, 2026-11-24): THE RING EMPTY - TAKE FROM THE WELL.  A NEW PORT RULE (the
   reference has none: kh_get_srr returns 0, the caller prints "No buffer for incoming packet"
   and the packet is dropped).
   THE FILM (gen 475): the HSC's idle timer dropped the last SCS connection (57.03M); the
   kernel's audit then walked EVERY buffer off the message ring into its own free pool - "the
   well", queue 1 at CM 015034 (REMQHI of 0144430 at pcs 11456/11504, INSQTI onto 0015034 at
   11760-12034: twelve buffers, then ten finds-empty) and printed "Resource lost to K.ci --
   243. HMBs"; 25 ms later VMS's CONNECT_REQ (73 bytes) found "the message ring is empty (len
   68)" and was dropped, and no message landed again.  The four large buffers the kernel had
   posted (037620, 040000, 040120, 107360: CN 2, armed) were in the well at that moment.  The
   kernel's own stock routine moves well -> ring (eight times in the same run: REMQHI of 0015034
   at 11504, INSQTI onto 0144430 at 12034); after the audit it does not, and the HSC is deaf.
   THE RULE: when the message ring yields no suitable buffer, the same search runs on the well -
   the same size rule (a large packet: LOF & 077 == 077 and CN == 2; a small one: not 077), the
   same gates (kg_receive), unsuitable records put back, the walk bounded by the tail - and the
   buffer found is used for this message.  After use it returns the way every received record
   does (the receive stamp clears +4; the CI manager's reply completes to the ring), so the ring
   is re-stocked by the same move the kernel makes.  The well is the kernel's free pool (2,451
   inserts and ~350 takes on the 475 film; the head cell 0015034 is written only by the kernel's
   queue code and by the port's own +4 completions): a record on it is free by definition. */
#define KH_WELLQ        015034                          /* the kernel's queue 1 (GETP of 003207 = CMACTIVE) */
static uint32 kh_get_well (uint32 len)
{
uint32 hm, last, sz, cn;

last = GETP (KH_WELLQ + Q_TAIL);                         /* the tail as found: the walk's bound */
for (;;) {
    hm = kg_receive (KH_WELLQ);                          /* same take, same gates */
    if (hm == 0)
        return 0;                                        /* empty, locked, or not staged */
    sz = GETW (hm + HM_LOF) & 077;
    cn = GETW (hm + HM_CN);
    if (((sz == 077) && (len >= 077)) && (cn == 2))
        break;                                           /* a large buffer, armed with two blocks */
    if ((sz != 077) && (len < 077))
        break;                                           /* a small one */
    if (hm == last) {
        kg_send (KH_WELLQ, hm);                          /* back where it was found */
        return 0;
        }
    kg_send (KH_WELLQ, hm);                              /* put to back of queue */
    }
return hm;
}

uint32 kh_get_srr (uint32 len)
{
uint32 kh = kh_dib.cma;
uint32 hm, last, sz, cn;

/* A174: the non-destructive scan.  The V6.5 pop-and-rotate walk captured
   the tail at entry; A172's postings splice BEYOND that tail during the
   dialog, so the wrap-check declared the queue exhausted with the FW's
   real larges sitting unread past its tail (gen 22's forensic line, the
   same values as gen 17).  Scan the chain once, guard every link against
   the FW's sentinel empties, surgically unlink the first match.  The queue
   cells carry the >>2 pointer form, which the FW's <<2 reads correctly. */
/* S39h RETIREMENT (gen-468, 2026-11-23): A174/A175 STAND DOWN - the reference's
   take is restored (eb6b4c6:HSC/hsc_kh.c, kh_get_srr: the standard kg_receive
   loop).  THE GEN-467 CRASH, ON FILM: with the receive layout restored the
   firmware recognized the VAX's START (a STACK went out, the VAX opened the
   VC) and the first SCS message of the machine's life arrived - CONNECT_REQ,
   68 bytes - through THIS routine.  The surgical unlink returns the buffer
   with ITS OWN WORD 0 STILL POINTING AT ITS OLD RING SUCCESSOR ("HM$LNK
   037620/ 010000" at the delivery); kg_receive's last act is "PUTP (itm, 0);
   remove next link from removed item".  The CI manager takes the head item
   of its queue and then FOLLOWS WORD 0 for the next queued item - right for
   its own queue, where kg_send's chain lives in word 0 - so it stepped off
   the delivered message into the buffer still on the message ring (token
   010000, pool form LOF 060077) and its completion handler bugchecked on the
   class: CIMGR 31542 "cmp r1,#60000 / beq 31566" -> "mov #15,-(r6); iot" at
   31574 - the dump: "User Pc: 031576 caused by (20) IOT", R0-R5 = 160000
   060000 163500 122120 000000 031106, WADR0 = 160000 (translated 010000),
   the stack holding 000015 060000.  Datagram buffers always arrived with
   word 0 cleared (kg_receive); message buffers never did.  A175's premise -
   a ring with buffers spliced past its tail by the port's own postings
   (A172) - is gone with A172: the ring is the firmware's (two "enqueue
   message buffer" commands at boot).  ONE CORRECTION OF A REFERENCE CORNER:
   where the only buffer is unsuitable the reference returns 0 with the
   buffer already dequeued - dropped from the ring for good; it is put back
   here (a real K.ci does not lose the firmware's buffers). */
last = GETP (kh + KH_SRR + Q_TAIL);                    /* save last buffer address */
for (;;) {
    hm = kg_receive (kh + KH_SRR);                      /* get next buffer (its link cleared) */
    if (hm == 0) {
        sim_debug (DBG_TRC, &kh_dev, "A175r: STANDS DOWN - the reference's take: the message ring is empty (len %d)\n", (int)len);
        break;                                          /* no buffers available */
        }
    sz = GETW (hm + HM_LOF) & 077;                      /* get buffer size */
    cn = GETW (hm + HM_CN);
    if (((sz == 077) && (len >= 077)) && (cn == 2)) {
        sim_debug (DBG_TRC, &kh_dev, "A175r: STANDS DOWN - the reference's take: served %06o (LOF %06o, BMB %06o, CN %06o) for len %d - link cleared by kg_receive\n",
            hm, GETW (hm + HM_LOF), GETW (hm + HM_BMB), cn, (int)len);
        break;                                          /* found buffer for large packet */
        }
    if ((sz != 077) && (len < 077)) {
        sim_debug (DBG_TRC, &kh_dev, "A175r: STANDS DOWN - the reference's take: served %06o (LOF %06o, BMB %06o, CN %06o) for len %d - link cleared by kg_receive\n",
            hm, GETW (hm + HM_LOF), GETW (hm + HM_BMB), cn, (int)len);
        break;                                          /* found buffer for small packet */
        }
    if (hm == last) {                                   /* reached last buffer? */
        kg_send (kh + KH_SRR, hm);                      /* S39h: back on the ring - never dropped */
        sim_debug (DBG_TRC, &kh_dev, "A175r: STANDS DOWN - the reference's take: no suitable buffer for len %d (last %06o, LOF %06o, CN %06o) - put back\n",
            (int)len, hm, GETW (hm + HM_LOF), cn);
        hm = 0;
        break;                                          /* no buffers available */
        }
    kg_send (kh + KH_SRR, hm);                          /* put to back of queue */
    }
if (hm == 0) {                                          /* S39q (gen-476): the ring had nothing - the well */
    hm = kh_get_well (len);
    if (hm != 0)
        sim_debug (DBG_TRC, &kh_dev, "A517: the ring had nothing for len %d - took %06o from the well (LOF %06o, CN %06o, BMB %06o, +4 %06o)\n",
            (int)len, hm, GETW (hm + HM_LOF), GETW (hm + HM_CN), GETW (hm + HM_BMB), GETW (hm + HM_CQ));
    }
return hm;
}

/* Application sequenced message received */

t_stat kh_appmsg (CI_PKT *pkt)
{
uint32 srccon, dstcon;
uint32 kh = kh_dib.cma;
uint32 sb, cb, cq, cbp, cbp0;
uint32 hm, dma, lof, len, rcc;
int32 n;
t_bool found;

sb = GETP (kh - (32 * 2) + (pkt->node * 2));            /* get system block for source node */
if (sb == 0)
    return SCPE_OK;
/* S39br (gen-498): the link word is tested BEFORE CB_TLK comes off it, every link must be a
   word-aligned byte offset inside control memory, and the walk is bounded - so it cannot begin
   on an empty list, nor follow a stale link out of the list and through memory. */
cbp = GETP (sb + SB_NCB);                               /* the link to the first connection (0 = none) */
cbp0 = cbp;
found = FALSE;
for (n = 0; KH_CB_LINK_OK (cbp) && (n < KH_MAX_CB_WALK); n++) {
    cb = cbp - CB_TLK;                                  /* the connection block */
    srccon = GETW (cb + CB_CID);
    srccon = srccon | (GETW (cb + CB_CID + 002) << 16);
    dstcon = GETW (cb + CB_VTI) | (GETW (cb + CB_INC) << 16);
    if ((srccon == CI_GETL (pkt->data, SCS_SRCCON)) &&
        (dstcon == CI_GETL (pkt->data, SCS_DSTCON))) {
        found = TRUE;                                   /* valid connection found */
        break;
        }
    cbp = GETP (cb + CB_TLK);                           /* try next connection */
    }
if (!found) {                                           /* no valid connection: the message is dropped */
    if (cbp0 == 0)
        sim_debug (DBG_TRC, &kh_dev, "A531: appmsg from node %d DROPPED - that node has NO connection (SB$NCB is 0); the message names SRCCON %o, DSTCON %o\n",
            (int) pkt->node, (unsigned) CI_GETL (pkt->data, SCS_SRCCON), (unsigned) CI_GETL (pkt->data, SCS_DSTCON));
    else
        sim_debug (DBG_TRC, &kh_dev, "A531: appmsg from node %d DROPPED - no connection of that node matches (SRCCON %o, DSTCON %o): %d step(s), the list %s (link word 0o%o)\n",
            (int) pkt->node, (unsigned) CI_GETL (pkt->data, SCS_SRCCON), (unsigned) CI_GETL (pkt->data, SCS_DSTCON), (int) n,
            (n >= KH_MAX_CB_WALK) ? "ran to the walk's bound:" : "ends in", (unsigned) cbp);
    return SCPE_OK;
    }
cq = GETP (cb + CB_SVR);                                /* get server queue */
if (cq == 0)  
    return SCPE_OK;

len = pkt->length - SCS_APPL;
hm = kh_get_srr (len);

if (hm == 0) {
    sim_printf ("No buffer for incoming packet\n");
    return SCPE_OK;
    }

lof = 0 | len;                                   /* S39n (gen-474, 2026-11-23): THE REFERENCE'S RULE (eb6b4c6 kh_appmsg:
                                                  "lof = 0 | len").  A168's "preserve class bits" stood here:
                                                  "(GETW (hm + HM_LOF) & ~0074000) | len" ORs the buffer's OWN old
                                                  length bits onto the new length.  THE FILM (gen 472, the first run
                                                  in which the VAX's disk class driver reached the HSC's MSCP disk
                                                  server): its first command (36 bytes of application data) landed
                                                  in buffer 114000 - the one small buffer on the ring, still stamped
                                                  LOF 030220 by the CI MANAGER (its own credit and disconnect replies
                                                  went out in it) - so our LOF came out 000264 = 0220 | 044: length
                                                  bits 064 = 52.  The server (MSCP.SYM) dispatches on the class bits
                                                  (051154 "bic #103777,r0; bne" - a received command must have class 0)
                                                  and tests the length (051656 "bic #177700,r2"; 051662 "cmp r2,#44;
                                                  ble" = a command in the record; 051670 "cmp r2,#77" = one in data
                                                  memory; else 052220 "mov #4006,-(r6); iot"): "User Pc: 052226 caused
                                                  by (20) IOT", "MSCP active, PCB addr = 032764".  With 0 | len the
                                                  length is 044 = the command's own size, as the reference writes it
                                                  (the 473 film: the server took the small path on LOF 000044).
                                                  THE TEXT STAYS AT +0o14 FOR EVERY SERVER, as the reference writes
                                                  it below (gen-473 moved the disk server's to +0o24 - retired): an
                                                  MSCP message is [command reference number (4 bytes)][unit number (2)]
                                                  [reserved (2)][opcode (1)][flags (1)][modifiers (2)][parameters]
                                                  (S39o: bytes 4-5 are the unit number and 6-7 the reserved word - the
                                                  474 film's GET UNIT STATUS commands carry 1, 2, 3 in bytes 4-5)
                                                  (MSCP specification 2.4.0, section 5.3), so its opcode IS record
                                                  +0o24 = +0o14 + 8: the server's "movb 24(r5),r4" (051776), its
                                                  "clrb 25(r5)" and its modifiers test "bit 26(r5),(r4)+" (052042)
                                                  read the message's bytes 8, 9 and 10-11; in an end message byte 8
                                                  is the endcode and bytes 10-11 the status ("mov r0,26(r5)", 052052).
                                                  Gen-473 misread the VAX's first command: "02 00 37 86" is its
                                                  command reference number 0x86370002, not opcode 02 - the command is
                                                  SET CONTROLLER CHARACTERISTICS (opcode 04, MSCP version 0,
                                                  controller flags 00D0).  With the text at +0o24 the server read 02
                                                  as the opcode and 0x8637 as the modifiers: status 0x0A01 ("invalid
                                                  command / invalid modifiers", 052242), a bare 0x80 endcode - and
                                                  VMS reset the circuit 250 ms later. */
rcc = GETW (cb + CB_RCC);
rcc = rcc + CI_GETW (pkt->data, SCS_CREDIT);
PUTW (cb + CB_RCC, rcc);
PUTW (hm + HM_CTX, GETW (cb + CB_CTX));
PUTP (hm + HM_CB, cb);                                  /* save connection block */
PUTP (hm + HM_CQ, 0);
PUTW (hm + HM_LOF, lof);

memcpy (&CM[(hm + HM_MSG) >> 1], &pkt->data[SCS_APPL], len);
{                                                       /* A308: bulk CM write = DMA to
                                                           the J-11 cache: invalidate */
uint32 a;
for (a = (hm + HM_MSG) & ~1; a < (hm + HM_MSG) + len; a += 2)
    hsc_cch_inval (CMEMBASE + a);
}
sim_debug (DBG_TRC, &kh_dev, "A515: appmsg -> HM %06o: LOF %06o, %d bytes of application data at +014 (byte 8 = %o, bytes 10-11 = %06o: an MSCP opcode and its modifiers if this is MSCP), to queue %06o, CN %06o BMB %06o\n",
    hm, lof, (int) len, GETB (hm + HM_MSG + 8), GETW (hm + HM_MSG + 012), cq, GETW (hm + HM_CN), GETW (hm + HM_BMB));   /* A515 (gen-474): print-only; S39o: the second field is the word at TEXT bytes 10-11 (010 read bytes 8-9) */
kg_print_struct (NULL, &kh_unit, hm, hmm_stc);

kg_send (cq, hm);

return SCPE_OK;
}

/* New incoming packet received (internal version) */

t_stat kh_receive_int (CI_PKT *pkt)
{
uint32 kh = kh_dib.cma;
uint32 hm, dma, opc, lof, len, sb, node, cq;
uint16 dg_type = CI_GETW (pkt->data, PPD_MTYPE) & PPD_M_MTYPE;
uint16 scs_type = CI_GETW (pkt->data, SCS_MTYPE);

opc = pkt->data[CI_OPC];
node = pkt->node;
len = pkt->length - LEN_HEADER;

if (opc == OPC_MSG) {
    if ((dg_type == PPD_SCSMSG) && (scs_type == SCS_APPMSG))
        return kh_appmsg (pkt);
    if ((kh_req[node]) && (dg_type == PPD_SCSMSG) && (scs_type & 0x1)) {  /* SCS response packet? */
        hm = kh_req[node];
        lof = GETW (hm + HM_LOF);
        lof = lof & ~0074000;
        lof = lof | 0040000;
        }
    else {
        hm = kh_get_srr (len);
        /* S39z (gen-482): A168's CLASS-BIT RULE RETIRED - THE REFERENCE'S STAMP (eb6b4c6
           kh_receive_int: "lof = 0040000 ... lof = lof | len").  A received SCS message that is
           neither an application message nor a pending request's answer goes to the CI manager,
           whose record router (CIMGR 031356 -> 031506) classes it by the LOF's top bits:
           "bic #103777,r1; cmp r1,#4000; blos 31566" - and 31566 is "mov r1,-(r6); mov
           #15,-(r6); iot".  Class 040000 is its own path (031526: "cmp r1,#40000; blos
           31644"): the record goes back on the message ring (031644; a flagless 040000
           through the EMT 20 at 031732).
           WHAT A168 REALLY WROTE: "(GETW (hm + HM_LOF) & ~0074000) | len" clears the three
           class bits and ORs the new length onto the buffer's old ones - so EVERY such
           message was stamped class 0 (on the 479 film 205 of the 215 the port received),
           whatever its note said about keeping them.  The CI manager's own handlers never
           looked - until a record of theirs reached this router: on the 473 film, and on the
           479 film at t=651480861.  There the VAX's 16-byte CREDIT_REQ (t=651478964) had
           landed in a ring buffer whose old LOF was 040240 and been stamped 000260 - class
           0, and 040 | 020 = 060 for sixteen bytes - and the manager's main loop (CIMGR
           030404, the record's +0o12 looked up; released from 24270 through 031352) handed
           it to the router: "User Pc: 031576 caused by (20) IOT ... HOST active".
           A168's premise - that the bits must be left alone or the buffers leak ("the
           241-HMB CERF ledger") - was the audits emptying the ring on a negative credit
           count (S39v, S39y), not this stamp. */
        lof = 0040000;
        if (len >= 0100)
            lof = lof | 077;
        else
            lof = lof | len;
        }
    }
else {
    hm = kg_receive (kh + KH_DRR);                      /* datagram */
    if (pkt->path == CI_PATH_A)
        lof = 0044000 | 077;
    else
        lof = 0064000 | 077;
    }

if (hm == 0) {
    sim_printf ("No buffer for incoming packet\n");
    return SCPE_OK;
    }

/* A201: THE DQE IS THE FW'S WORK ITEM - ITS FIELDS ARE SACRED.
   The gen-48 cmemwr trace decoded the full lifecycle of the datagram
   DQE (CM 032400 family, 0o120-byte records): the FW allocates it
   (pc 144354: +0 = 040000 allocated, +2 = 062600 type), the fork
   dispatcher chains it via +0 (>>2 pointers: 006500->032400,
   006524->032520), pc 25400 zeroes it, then the post loop (pcs
   40154/40162/40170/40300/40310) writes ALL 35 datagram DQEs with
   LOF = 060000 (the local-command class - kh_process_queue dispatches
   on exactly this!), BC = 000004 (the 4-byte LCMD message length),
   +4 = 031107 (GETP-expands to 0144434 = dib+0o34 = THE DRR - the
   DQE's own home queue; the dib lives at CM 144400 per the second
   "K.ci startup: KH = 144400" print), CN = 000001, and a descending
   BMB (155777, 155776, 153777 ... - 64-byte DMEM buffers that pc
   24670 zeroes, each buffer's first word holding the NEXT BMB: a
   DMEM free list).  We then stomped LOF with 044077 and BC with the
   received length, destroying the FW's opcode class and message
   length, and delivered the DQE to GETP(kh + KH_CIM) - but the CIM
   pointer cell (dib+0o142 = 0144542) was NEVER written by anyone:
   it still held the walk token 031463, so the delivery landed on a
   garbage queue.  The kernel is the DRR's consumer: its request
   record at CM 0155100 carries +0 = 031110 (-> the DRR's waiter
   cells at 0144440), it polled its wait flag 0155134 forty times,
   woke, found nothing on the DRR, ran the six-pc error chain
   (116632-116762) reading 000401 - the bytes the CIMGR (pcs
   36220/36226/37062) had left in the DRR's +6 - and bugchecked
   000401 (HME$FP|HME$BM).  The FW's dispatcher (pcs 274/1770/41164)
   meanwhile consumed the A188 records normally (flags 020000 ->
   120000 -> OR 044000 = 164000; the +0o12 pointers 043000..044276).
   The fix: on the datagram path touch ONLY the received data - the
   FW's LOF/BC stay exactly as posted - and return the DQE to the
   home queue its own +4 names (the DRR), falling back to the CIM
   pointer only if +4 is zero. */
/* S39f RETIREMENT (gen-466, 2026-11-23): FOR DATAGRAMS A201 STANDS DOWN - both of its
   premises died with the honesty cut (the CIM cell IS written by the executive's K.ci
   init; "the kernel", the DRR's consumer, was PRKSI's walk on a forged record).  The
   datagram tail at the end of this function now delivers to the CI manager's queue, as
   the reference build does.  The MSG path keeps A201's rule for its own gen. */
/* S39g (gen-467, 2026-11-23): THE RECEIVE LAYOUT RESTORED - both copies start at the packet's
   OPCODE byte (CI_OPC), as in the reference build (eb6b4c6: "memcpy (..., &pkt->data[CI_OPC],
   (pkt->length - CI_OPC))"), not at the text byte (A205's CI_TEXT - a send-side correction
   that was applied to the receive side too).  THE FILM (gen-466, the first run in which the
   CI manager ever saw a datagram): its completion handler (CIMGR VA 31352-32064, read off
   the parked sim) allocates the packet's queue entries (VA 30614 "alloc DQE/MQE") and then
   tests THE FIRST BYTE OF THE DATA BLOCK against 2 to decide which pool the buffer goes
   back to - "movb 0(r4),2(r6) ... cmpb #2,(r6)+": with the opcode first that is "is this a
   MESSAGE" (OPC_MSG = 2; OPC_DG = 1 = datagram); with the text first it reads the PPD type
   instead (0 START, 1 STACK, 2 ACK, 3 SCSDG, 4 SCSMSG, 5 ELOG) - datagrams sorted right by
   accident, a message or an ACK sorted into the wrong pool.  The byte count the port writes
   (BC = pkt->length - LEN_HEADER, LEN_HEADER = CI_OPC = 5) has always counted from the
   opcode: with the text-first copy it overstates the block by two bytes.  And the firmware
   reads a datagram's TYPE at a fixed offset of this block: with the block shifted by two
   it reads the wrong byte, so a START is never recognized as one (466: 21 datagrams
   delivered, read, and returned; zero replies; CIMGR's START path - CERF's "VC closed with
   node !UB ... due to START received", CIMGR's "R.ID - About to send START" - never ran).
   THE SEND SIDE IS UNCHANGED (text-first): the firmware's send blocks carry the PPD text
   and the port supplies the opcode and flags from the command's class - the ELOGs go out
   correctly that way.
   CORRECTION, same day: an earlier draft of this note called the destination
   "&CM[(hm + HM_MSG) >> 1]" a half-address bug and "fixed" it.  It is not a bug:
   the port's offsets are byte-style addresses and the accessors shift
   (hsc70_defs.h: RdxMemW(x,pa) = x[pa >> 1], WrxMemW likewise), so that
   expression IS the word at hm + HM_MSG - the same cell PUTW (hm + HM_MSG)
   addresses.  The destination is the reference's, unchanged. */
if (opc == OPC_MSG) {
    uint32 oldlof = GETW (hm + HM_LOF), oldcq = GETW (hm + HM_CQ);   /* A516: the record as the ring had it */
    PUTW (hm + HM_CQ, 0);                                 /* S39o (gen-475, 2026-11-23): THE REFERENCE'S LINE (eb6b4c6 kh_receive_int:
                                                           "PUTW (hm + HM_CQ, 0);" ahead of the LOF write) - a received message's
                                                           record starts with NO completion queue.  It was missing here, and on
                                                           the 474 film that cost the run its ending.  Buffer 116360 had carried
                                                           an MSCP reply: kh_appmsg writes HM_CTX := CB_CTX (020000) and the disk
                                                           server stamps its records' +4 := the K.ci work queue, 031102 (MSCP.SYM
                                                           051636 "mov @#142402,4(r5)"); the port's "020000 -> the SRR" rule
                                                           returned it to the message ring with both fields still in it; at
                                                           t=63343279 the VAX's CREDIT_REQ took it off the ring and this path
                                                           left +4 = 031102 standing.  The CI manager built its CREDIT_RSP in
                                                           that record and posted it as a class-030000 send; kh_process_queue
                                                           did what the record said ("cq = GETP (rsc + HM_CQ)") and returned it
                                                           onto the K.ci work queue - the queue the port itself drains, whose
                                                           writes wake the port at zero delay (A408): dequeue, send, complete
                                                           to +4, dequeue ...  59,005 credit responses reached the wire and
                                                           4,289,558 more sends failed with CISE_NOPATH after the VAX's port
                                                           (its message free queue emptied: PSR = MFQE) reinitialized and closed
                                                           the socket - all inside ONE tick (t=63344306; 145 million film
                                                           lines: Dana's "it gets crunchy").  A204 (the error stamp) was
                                                           innocent: the loop ran at full speed while every send succeeded.
                                                           With +4 = 0 a send's completion follows the port's own rule instead:
                                                           CTX nonzero -> "kh_req[node] = hm" (a pending request), CTX zero ->
                                                           the ring.  The reference writes the line for datagrams too; the
                                                           datagram DQE's +4 is A201's territory and is not touched here. */
    PUTW (hm + HM_LOF, lof);
    PUTW (hm + HM_ERR, 0);                                 /* S39aw (gen-492): HM$ERR is the manual's flag word, set for
                                                           one operation: a record that failed a send goes back to the
                                                           ring with its HME$ flag, and must not carry it into the
                                                           next message received into it (the receive path never
                                                           touched +6, so a stale 7 - "insufficient BMBs / no credits"
                                                           - rode into every later delivery from that buffer) */
    sim_debug (DBG_TRC, &kh_dev, "A516: receive - HM %06o: its own LOF was %06o, CTX %06o, CQ was %06o -> now LOF %06o, CQ 0\n",
        hm, oldlof, GETW (hm + HM_CTX), oldcq, lof);   /* A516 (gen-475): print-only */
    }
PUTB (hm + HM_CB + 00, node);                           /* source */
PUTB (hm + HM_CB + 01, ~node);                          /* complement */

if (((lof & 077) != 077) && (opc == OPC_MSG)) {
//    sim_printf ("Receive packet to control memory\n");
    memcpy (&CM[(hm + HM_MSG) >> 1], &pkt->data[CI_OPC], (pkt->length - CI_OPC));   /* S39g: opcode-first; the destination = the accessors' own indexing */
    {                                                   /* A308: bulk CM write = DMA: invalidate */
    uint32 a, n = pkt->length - CI_OPC;
    for (a = (hm + HM_MSG) & ~1; a < (hm + HM_MSG) + n; a += 2)
        hsc_cch_inval (CMEMBASE + a);
    }
    kg_print_struct (NULL, &kh_unit, hm, hmm_stc);
    }
else {
    if (opc == OPC_MSG)
        PUTW (hm + HM_BC, len);                         /* A201: datagram DQEs keep the
                                                           FW's own BC (its LCMD message
                                                           length, posted as 4) */
    dma = GETW (hm + HM_BMB);                           /* data mem addr */
    if (!ADDR_IS_DMEM (dma << 6)) {                     /* A492: the unarmed slot - stage it */
        /* A492 (gen-444): THE KH STAGES THE MISSING ARMING - THE PORT'S OWN GRANT.
           The FW's Venue-1 stager never ran (the dig); the DQE's +0020 slot
           was born zero and stayed zero.  The kh = the port: grant a virgin
           block from the pool above (the stocking descent continued), arm
           the DQE in the farm's own shape (CN=1, BMB at +0020), clear the
           block CIMSVC_V-faithfully (the 32-word clear @24670), then fall
           through - the memcpy below = the port's DMA into the granted
           block, exactly what the EMT-10 registration + the window transfer
           would have done on the real machine. */
        uint32 bmb = kh_dmb_alloc ();
        if (bmb == 0) {
            sim_printf ("A492: DM block pool exhausted, packet %o unarmed\n", hm);
            return SCPE_OK;                                /* the named-dry receipt, never hard-stop */
            }
        PUTW (hm + HM_CN, 1);                           /* HM$CN = 1 BMB - the farm post-loop's shape */
        PUTW (hm + HM_BMB, bmb);                        /* HM$BMB (+0020) armed */
        {
        uint32 i, blk = (bmb << 6) & DMEMMASK;          /* the debias law: (BMB-140000)<<6 */
        for (i = 0; i < 040; i++)                       /* CIMSVC_V's 32-word clear */
            PUTDW (blk + (i << 1), 0);
        }
        sim_debug (DBG_TRC, &kh_dev, "A492: staged DQE %07o: HM$CN=1 HM$BMB=%07o block %07o cleared\n",
            hm, bmb, (bmb << 6) & DMEMMASK);
        dma = (bmb << 6);                               /* the RAW window form - the A168 gate
                                                           tests this shape; the debias mask
                                                           happens in the existing line below */
        }
    else
        dma = (dma << 6);

    if (!ADDR_IS_DMEM (dma)) {
        sim_printf ("Invalid data memory address %o in packet %o\n", dma, hm);
        return SCPE_OK;                                    /* A168: drop, never hard-stop - now
                                                              only a corrupted-stamp guard */
        }
    dma = dma & DMEMMASK;
//    sim_printf ("Receive packet to data memory: %o\n", dma);

    memcpy (&DM[dma >> 1], &pkt->data[CI_OPC], (pkt->length - CI_OPC));      /* S39g: opcode-first, the reference's layout */
    sim_debug (DBG_TRC, &kh_dev, "A490: DMEM bulk fill %07o..%07o (%u bytes) host message\n",
        dma, (unsigned) (dma + (pkt->length - CI_OPC) - 1), (unsigned) (pkt->length - CI_OPC));
    kg_print_struct (NULL, &kh_unit, hm, hmd_stc);
    }

if ((kh_req[node]) && (dg_type == PPD_SCSMSG) && (scs_type & 0x1)) {  /* pending request? */
    sim_debug (DBG_TRC, &kh_dev, "Complete pending request for %07o\n", kh_req[node]);
    kh_req[node] = 0;
    }

{
    uint32 rec, staged = 0;                             /* A188: THE TRANSFER-READY MARK.
                                                           The FW stages reception records in the
                                                           DQE farm at 0155200 (stride 020): +0 =
                                                           requestor id, +2 = 0164000 flags, +0o12 =
                                                           the datagram pointer, +0o16 = the ready
                                                           cell.  The K.ci's dispatcher (L35636)
                                                           polls +0o16 twenty times expecting 0100000
                                                           before splicing the entry; on exhaustion
                                                           it writes failure status 013400 to +0o10
                                                           and reports via EMT 66 -> the HME flags ->
                                                           bugcheck 000401.  The port's half of that
                                                           handshake = the mark: once we have copied
                                                           the packet, every staged record is ready. */
/* S39r RETIREMENT (gen-477, 2026-11-24): A188 STANDS DOWN - print-only.  Its records are not the K.ci's: CM 0155200 + 020*n are
   the K.sdi's DRIVE STATE AREAS (its control area 0155040 + KG$KSA 0140, one per port; hsc_kg.h: KSA_SRV is word 0 - the manual's
   "Attention/Available Service Queue" - the state is byte 3, the DCB ("DeB") list is +4/+6, and +0o16 is KSA_IND, "the drive state
   area lock").  Bit 15 of KSA_IND is the PORT'S OWN BUSY FLAG - the HSC70 service manual's bugcheck 004036: "the drive state
   indicator in the K control area indicates a K.sdi is processing a DCB, but the DeB queue is empty".  The firmware waits for it to
   CLEAR, at priority 7: SDI.SYM 041430, 052724 and 053206 ("bis #1,@#170040; mov 16(r5),rN; neg rN; bvs") and SERVER.SYM 002072 - the
   loop the 476 film ended in.  THE 476 FILM (the whole life of the three indicators, 0155216/0155236/0155256): 0 through the boot
   ladder (twelve locked reads at 041436/052732 between 26148514 and 26154301, each followed by a 0 at 041466/053040; the nine boot
   commands answered); 0100000 from the FIRST DATAGRAM on (A188's three rows at t=38912616: 155216, 155236, 155256) - and nothing
   ever clears it, here or in the firmware.  From then on the disk server's MSCP ONLINE (unit 0, t=71535201) parked in SERVER
   002100: "mov 16(r5),r1; neg r1; bvs 2072" read 0100000 5,649,460 times, from t=71535646 to the end of the film, at PSW
   priority 7 - the HSC dead to ^Y.  (It also blinded this port's own disk side: hsc_ks.c gates ks_notify and
   ks_process_dcb on !Q_LOCKED (ksa + KSA_IND).)  On that film no reader waits for the bit to be set: every one
   before the mark found 0 and went on.  The reference build has no such rule.  The mark is gone; the
   witness stays. */
    for (rec = 0155200; rec < 0155300; rec += 020) {
        if (GETW (rec + 002) == 0164000)
            staged++;
        }
    if (staged != 0)
        sim_debug (DBG_TRC, &kh_dev, "A188r: STANDS DOWN - %u drive state area(s) in the staged state; the K.sdi's indicators: %06o %06o %06o %06o (its own busy flags; untouched)\n",
            (unsigned) staged, GETW (0155216), GETW (0155236), GETW (0155256), GETW (0155276));
    }

/* A486 (gen-441): THE DRR ARRIVAL RING - the kernel's wait flag.  The gen-403
   decode: the kernel polls 0155134 and bails; the 439 lane-read proved the flag
   is init-zeroed (pc 144452, DBG 20282985) and NEVER touched again - the bell
   is dead.  Ring it when the DRR holds entries (the head cell 0144434 = dib+
   0o34 = KH_DRR, the GETP link non-zero), hsc_WrMemW + the A345 inval (the
   six-pc chain reads through windowed/cached views).  The wake value = 1 (the
   non-zero TST-class poll, pre-declared; failure = candidate #3, the token
   form or the exec's own bell).  THE DOORBELL-CLASS WATCH: this ring = the
   A462-idiom cousin - retirement review when the DRR waiter's own grammar
   lands (the jettison sixth-sense applies). */
/* S39 RETIREMENT (gen-463, 2026-11-23): THE RING STANDS DOWN - print-only.
   The 462 film + the corpse's own listing: CM 0155134 is the K.sdi's
   KG$RSL - its MICRODIAGNOSTIC RESULT cell (the firmware's module record =
   the KG$ layout: cma 0o155040 + 0o74; service manual 8.3.4 - the requestor
   status IS the microdiagnostic result).  The firmware's PRKSI clears it
   (engine VA 0o115330 'clr 74(r1)'), posts the DCB to the K.sdi's KSA, and
   polls it for eleven world-ticks; our own ks_svc head is the designed
   answerer (hsc_ks.c: 'if (GETW (ks + KG_RSL) == 0) { PUTW ...; dc =
   kg_receive (ksa + KSA_DHD); ... kg_send (cq, dc); }' - filmed answering
   at t=44424236).  A datagram arrival is not a disk module's self-test:
   this ring forged a PASS into another module's result cell (17 fires on
   the 462 run), and a fire inside PRKSI's poll window would satisfy the
   poll before the DCB came back - the 115612 GET would spin to its
   timeout and take the FAILURE path (117010).  The only firmware reader of
   the cell is PRKSI's zero/nonzero poll (pc 115530: 43 reads, the whole
   run).  The cell is the K.sdi's to answer - the watch the original comment
   asked for is hereby held. */
if (GETP (0144434) != 0)
    sim_debug (DBG_TRC, &kh_dev, "A486r: STANDS DOWN - the K.sdi's result cell 0155134 = %06o (its own module's to write; untouched)\n",
        GETW (0155134));

/* A461 (gen-403): THE DRR STATUS CLEAR - the stale error stamp.  The
   dig-scs decode (/tmp/dig-scs/report.md): the DRR's +6 status word
   (CM 0144442) was zeroed by FW init (pc 144454, DBG 14719031), then
   STAMPED 000401 = HME$FP|HME$BM ("reception buffer parity error /
   insufficient BMBs") by CIMGR's report path (pcs 36220/36226/37062,
   DBG 14719252 - 200 counts BEFORE the port armed) and never rewritten
   again.  The kernel's ONLY DRR consume attempt (pc 115406, DBG
   43094923) found our A188 mark SATISFIED - then read the stale stamp
   via the six-pc chain (116632-116762) and BAILED: all 13 delivered
   STARTs sat unconsumed in the DRR (corpse: head 007274, tail 007250),
   CIMSTARTCB never ran, zero STACKs.  New healthy work arriving = the
   old error no longer describes the queue: clear the stamp when we
   mark the records ready.  THE A345 FOREIGN-WRITE LAW APPLIES (a raw
   PUTW would be cache-invisible to the six-pc chain's windowed reads):
   hsc_WrMemW + hsc_cch_inval.  FALSIFIABLE (both ways): the kernel's
   next 115306-115406 pass consumes the DRR -> the DQE BMB buffers read
   -> CIMSTARTCB fires -> the first STACK CIHDR-TX -> "Opening VC with
   node 2" on the VAX film; failure = the dig's candidate #2 (the DRR
   waiter needs a park/ring).  The honesty follow-up stays queued: WHY
   CIMGR stamped at init (the BMB-band check class?) - if our init-time
   state caused an honest complaint, the deep fix is upstream. */
/* A461v3 (gen-441): the predicate = the EXACT stale stamp (000401 = HME$FP|
   HME$BM).  The 439 lane-read proved the FW writes its own LIVE status into the
   DRR's ERR byte (003 to 0144443 at every START receipt, pcs 10720/10722/10726/
   111752/11406 - the A477 "the walk's own request" class = the word 001400) and
   the old != 0 predicate was erasing the FW's own completions at every START,
   recreating the gen-403 "found nothing on the DRR" symptom with a clean face.
   The mask draft (& 000401) ALSO caught the live status - the FP bit 0400 is
   shared - so the form = the EXACT stale value: only the known error stamp is
   cleared; ANY other value = the machine's live voice = untouched.  (The A204's
   CISE_NOPATH = 7, dec_ci.h:59 - the send-failure stamps would read 000007 and
   NEVER fired in the 439: zero A204 prints, zero stalls - the sends were
   healthy.  dec_ci.c:525-528: the reference design signals loss through error
   completions, "not by forging datagrams, which derail the peer into a
   re-handshake with a ghost" - the A486 ring = the semaphore class, not the
   forged-datagram class.) */
/* S39 RETIREMENT (gen-463, 2026-11-23): THE CLEAR STANDS DOWN - print-only.
   The "stale stamp" IS THE FIRMWARE'S OWN HEALTHY RECORD: CM 0144442 is the
   K.ci's module-inventory record (cma 0o144400) at +0o42/+0o43 - the SLOT
   byte (1 = requestor 1) and the STATUS byte (1 = "a properly functioning
   host interface module set (Kci)", service manual 8.3.4) - written by the
   firmware's own K.ci init (byte writes at pc 36220 'MOVB #1,43(R5)' and
   36226, t=14725227-8 on 462).  000401 is not HME$FP|HME$BM; it is 1/1.
   This clear erased it at the first delivery of every run (t=43977060 on
   462) and A477 below then re-wrote the status as 3.  The six-pc chain
   (116632-116762) that "bailed" on it is PRKSI's disk-module service walk
   testing the status byte against its service classes - with the firmware's
   1 the walk SKIPS the K.ci's record, the designed behavior for a healthy
   CI port.  The record is the firmware's. */
sim_debug (DBG_TRC, &kh_dev, "A461r: STANDS DOWN - 0144442 = %06o (the firmware's K.ci slot/status word; untouched)\n",
    GETW (0144442));


/* A462 (gen-404): THE MASK-NAMED WAITER RING.  Dig-scs report2's Q-B:
   the FW is a waiter/interrupt design - a waiter has been parked on the
   response lane's queue at CM 015004 since boot (head <- 1, the mark,
   by pc 3356 at DBG 13636874; the mask cell at q-Q_SRVC = 015000 <-
   000001 = CB4 at 13636876; the watchdog family polls the mark, 231
   reads), and the legal per-delivery wake is kg_send's qh==1 ceremony
   (hsc_kg.c:593-619) - which our port has never once fired, because no
   delivery ever went to the lane where the waiter parks.  The result:
   the ask-cycle maintenance pass ran ONCE per run (its 115406 farm
   check found our A188 mark satisfied, then read the DRR's waiter word
   0144440 = 0 and serviced only its own bookkeeping), 13 STARTs sat
   unconsumed in the DRR, CIMSTARTCB (0026636) never entered, zero
   STACKs.
   SHAPE (deliberately the ring ONLY - no item link): kg_send's full
   call would link an item onto the parked queue (head/tail <- itm) and
   the woken task's dequeue grammar for that lane is not yet decoded
   (the dig's precision pass is in flight) - a wrong-shaped item is the
   A201 sacred-fields class.  The ring alone tests the wake
   architecture end-to-end with ZERO FW-cell writes (SET_INT touches
   only the sim's int_req - the A433 precedent): read the waiter's OWN
   mask and ring exactly the lines it named at boot (001=CB4 vec 120,
   002=CB5, 004=CB6, 010=CB7 vec 134 - the KINIT-armed family), gated on
   the mark actually being parked (a ring at an unparked line = the
   A243 spurious-bell class).  FALSIFIABLE (both ways): per START, the
   A462 receipt fires (mark=1, mask=1 -> CB4); the bell consumer family
   (10222/10252) runs per delivery (0 hits in 403); the ask-cycle pass
   runs per delivery; its 116604 read finds the DRR waiter word
   non-zero OR the woken task finds the mark-still-set and re-services
   - the film names which grammar the waiter expects, and the item
   question (if any) gets its answer from the wake's own behavior.
   FAILURE MODE (pre-named by the dig): the ring fires, nobody runs ->
   the CB4 line choice or the FLGS_SVC bookkeeping is the missing half
   (the next probe = the full kg_send call with the item the precision
   pass names). */
{
uint32 waitq = 015004;                                 /* the response lane's parked-waiter queue (head = the mark) */
/* S39f RETIREMENT (gen-466, 2026-11-23): A462 / A464 / A465 / A466 / A467 STAND DOWN -
   print-only.  THE GEN-465 FILM + CORPSE: the firmware's CI receive chain exists and has
   never been used.  The executive registers the CI manager's queue in the K.ci record
   (KH$CIM = CM 0144542: pc 36164 at t=14.71M -> CM 032764; pc 41126 at t=16.52M ->
   006777 = CM 033774, a fresh transmission queue: SRVC 003231 -> CM 015144 -> SRVC
   003201 -> CM 015004, an INTERRUPT queue whose mask cell 015000 = 1 = CB4), and never
   reads that queue's head again - it is a kick-me mailbox.  This block was the hand-made
   imitation of the kick: A462 rang CB4 itself, A464/A470 dropped a BLANK ticket
   (007774) into 015004 - the interrupt queue's HEAD cell, the chain's landing cell - and
   A465/A466/A467/A475 defused the walk that the fake ticket sent down the wrong records.
   All of it stood in for the delivery A201 was denying (the tail below); none of it is
   in the reference build (eb6b4c6: the whole file has no SET_INT and no write to these
   cells); every piece fired on every arriving packet (37x on 465).  With the real chain
   live, the fake ticket would sit at the HEAD of the queue the chain delivers to and the
   consumer would walk the blank instead of the datagram.  The original comments stay as
   history; the witnesses fire on the parent's cadence. */
if (GETW (waitq) == 1) {                               /* the waiter is home (the boot park) */
        /* A462v2 (gen-432): THE CB4 RESTRICTION - the A484v3 cure extended to
           the sibling site, executing THE A484 COMMENT'S OWN PRE-DECLARED CURE
           ("extra CB5/CB6 consumers fault = restrict to CB4", hsc_mem.c:1726).
           THE MECHANISM (the 430 film, count-exact): the SHOW-ALL walk's build
           fork stages the SERVICE-QUEUE POINTER 003207 (-> CM 015034, the
           exit-family lane) into the SRVC cell CM 015000; this site reads it
           as a mask (GETW (015000) & 017 = 7) and fired CB4+CB5+CB6; the CB6
           line's post-re-plant vector = the FW's OWN class-100
           subsystem-exception crash stub (vec-130 -> 025526, corpse E -p
           124120-124140) = the landmine: the ring at DBG 49369655 printed
           "mask 003207" and the dispatch vec=130 pc_was=111754 landed at
           DBG 49369665 (the 430 kill; the same class killed the v2 era at
           pc 13214).  CB4 = the pump's doorbell (vec-120, the designed
           substitute ring, harmless both pre-re-plant (the 01066 bed) and
           post); CB5 = the U-item (the vec-124 K-int processor stands ready,
           never port-rung post-v3); CB6/CB7 = the crash stubs post-re-plant.
           NO hsc_preinit GATE HERE (unlike the A484v3 site): this site's
           trigger = the mark==1 park state, whose boot-era mask-000001 CB4
           ring = the designed per-START receipt, harmless through the legal
           bed - the danger = only the CB5/CB6/CB7 bits, so the restriction
           alone = the full cure with no boot-behavior delta.  THE
           FALSIFIABLE: no post-re-plant dispatch vec=130 + the SHOW ALL
           completes gracefully; if the crash recurs with this site silenced
           = the FW's own notify is a second killer (the CIE-arm model
           falsified).  The witness print stays raw-mask (the v3 precedent:
           the print = the payload's witness, the FIRE = the restriction);
           the "-> CB4 (v2)" suffix = the build reporter (which build ran =
           self-identifying on the film). */
        sim_debug (DBG_TRC, &kh_dev, "A462r: STANDS DOWN - the waiter is home (0015004 = 1); no ring - the wake is the K.ci queue chain's own (kg_send's forward to 0015004 rings CB4)\n");
    /* A463 (gen-405): THE WAITER'S TICKET.  Dig-scs report2 addendum-2
       decoded the consumed exemplar end-to-end: the FW's own enqueue
       (402, DBG 36134671-36134797) wrote the ticket TAIL-FIRST - pc
       12044: WTTL (0015006) <- 007774, then pc 12050: WTHD (0015004) <-
       007774 - and the consumer ran 30 counts later inline (10222 read
       -> 10320 cleared + read the fixed chain cells 037760/037764 ->
       10420 read the sibling queue head -> 10252 re-parked <-1).  THE
       TICKET IS A TICKET, NOT A FOLLOWED POINTER: item 007774 = >>2 of
       CM 037710, a pc-25400-zeroed EMPTY pool record whose only film
       traffic is scrub/walk/zero - nobody ever dereferenced it.  So the
       honest value = the just-delivered DQE itself, hm>>2 (a real
       FW-prepared record holding the datagram, fields untouched).  The
       pickup = the watchdog pollers (pcs 142540/550/560/570, 231 reads
       in 403 - the only steady-state readers of 0015004; vec-64 is NOT
       the pickup: 208 takes in 403 woke nothing).  THE A345 LAW APPLIES
       (the dig's PUTW is the FW's own bus-write idiom; our C-side
       writes come from outside the cache - hsc_WrMemW + hsc_cch_inval
       or the watchdog reads the stale mark forever).  FALSIFIABLE (the
       dig's predicted ladder): per START, the two token writes ->
       within one watchdog burst the family's first "0015004 = 0065xx"
       read -> the FULL consumer cycle (10222/10320/10370/10420/10252)
       per delivery -> the ask-cycle with the DRR head (0144434)
       advancing -> the first-ever 266xx (CIMSTARTCB) -> a fresh Host
       message HMB -> CIHDR-TX PPD type 1 (STACK-class) -> "Opening VC
       with node 2" on the VAX film.  FAILURE MODES (pre-declared):
       the poller is =1-blind -> the direct CB-line SET_INT becomes
       justified anew (A462's ring, already proven to wake the family);
       token cleared without chain work -> variant-C (the chain build);
       the consumer chokes on the DQE class -> the raw wake value
       000002 (the family's own second park-state, head<-2). */
    /* A464 (gen-406): THE BLANK TICKET - A463's correction, taught by the
       405 crash.  The first ticketed delivery in the machine's history
       ran the consumer FURTHER than ever: the ring's vec-120 take fired
       the same count as the ticket (A462's ring composed), pc 10222
       read WTHD = 006500 (the first non-1 read ever), 10310 mapped the
       ticket's record (WADR0 <- 6500 = the DQE), 10320 cleared the
       ticket, 10370 read the record's +4 (the CQ) and 10410 followed it
       (WADR1 <- 31107, the DRR) - then pc 10430 used the record's LOF
       word (R5 = 060077) as a window offset: ODD address, ODD-ABORT,
       vec 4, the NXM crashdump.  THE GRAMMAR: the consumer FOLLOWS the
       ticket record's fields - the 402 exemplar's ticket (007774 = >>2
       of CM 037710) was a pc-25400-zeroed EMPTY pool record (zero
       content ever, both films) - every field 0 = every follow safe
       (WADR1 <- 0, offset 0, even).  Our full DQE put real fields in
       walk slots that want blanks.  THE FIX: the exemplar's own form -
       the ticket points at the verified-blank pool record 037710,
       runtime-checked zero before every use (if the FW ever tenates
       it, the ring alone fires - the 404-proven safe behavior - and
       the receipt says so).  FALSIFIABLE: the A464 receipt + the
       consumer's full cycle (10222/10320/10370/10420/10252) on a blank
       record - all follows land at 0, no abort - then the FW's own
       discovery: does the woken machinery check the DRR and consume
       the 13 STARTs (the ask-cycle per delivery, 266xx CIMSTARTCB,
       first STACK)?  If the blank cycle completes as a no-op and the
       DRR still never advances, the wake must ALSO reach the DRR's own
       waiter entry (0144440) - the descriptor table's untaken park -
       and THAT becomes the next (likely final) cut. */
        /* A465 (gen-407): THE SECONDARY PREFILL.  Dig-scs addendum-3
           decoded the walk's rounds: each round LCK-reads a SECONDARY
           cell (round 1: the envelope terminal 037764; rounds 2+: the
           queue-family waiter cell 015010) - secondary == 0: pc 10402
           parks the mark 1 (the no-waiter branch); secondary != 0:
           10410/10420 FOLLOW it (aim value<<2, read the pointed word,
           store it back - the extraction idiom).  Round 1 followed its
           1 to CM 4 (the KI signature 125252) and SURVIVED; the kill
           was round 3 following the FW's own round-2 park (10402:
           015010 <- 1) - the KI signature became a ticket, the tail
           wrote 177774 into the second queue's head, 10434
           dereferenced it: NXM va 377774, vec 4, the CERF window
           reporter, ROM.  THE CURE: pre-fill 015010 with the blank
           record's own pointer (007774) - every round-2+ follow lands
           on a verified zero and drains instead of reading the KI,
           defusing rounds 2-N exactly the way round 1 survived its own
           KI hop.  PRE-DECLARED RISK (the dig's): 10332's ticket
           restoration may cycle park->drain (the walk's exit condition
           is unfilmed) - if the loop shows, the next lever = zeroing
           the stale terminal marker 037764 at post (NEVER 037760 =
           the FW's live link; NEVER CM 4/6 = the KI).  FALSIFIABLE
           (the prediction chain, receipts in order): the walk returns
           cleanly, the WTHD settles, per-START rings continue, the
           ask-cycle runs on its cadence with the clean status, the DRR
           head advances, the first 266xx (CIMSTARTCB), the first
           STACK, "Opening VC with node 2" on the VAX film. */
        /* A466 (gen-408): THE STALE TERMINAL ZERO - the root poison named
           by addendum-3 and confirmed by the 407 film: round 1's
           secondary cell 037764 (the ELOG walk's envelope-completion
           terminal marker, pc 7604) reads a 3.6M-count-stale 1; the
           round FOLLOWS it to CM 4, reads the KI signature 125252, and
           the extraction idiom STORES THE KI BACK into 037764 - later
           rounds then walk into that 125252 (a ticket that maps
           nowhere legal), the tail writes 177774 into the second
           queue's head, 10434 dereferences it: the recurring vec-4
           window-fault death at 10440.  Round 1 SURVIVES the stale-1
           hop itself; the extracted KI is the poison.  THE CURE: zero
           the stale terminal at ticket post (gated == 1, its marker
           form - a fresh ELOG walk replants it after its own
           completion, and the next ticket zeroes it again), so round 1
           takes the no-waiter branch (10402 parks) and the KI is never
           extracted.  NEVER 037760 (the FW's LIVE registration link -
           the +0o50 next-hop the healthy walk drains); NEVER CM 4/6
           (the KI itself).  With rounds 1-2 defused, the walk's
           remaining path = the legal registration chain (item ->
           registration service -> wake -> terminate, addendum-3's Q3)
           - and beyond it, the DRR consume. */
        /* A467 (gen-409): THE ENQUEUE'S OWN ZERO - the tail decoded (dig-scs
           addendum-4: the handler is STATIC firmware, found at pcs
           0010160-0010546 in the 402-era PM dump).  The fault chain,
           listing-verified: round 2's ticket 3201 aims CM 015004 (3201<<2 -
           the WTHD ITSELF, not a record), the walk's id cell [015014] = the
           boot park's queue#1 head = 000002, treated as a PCB pointer;
           10434: MOV R4,177772(R5) computes EA = R5-6 = 0177774 -> NXM va
           377774 (the same va as the boot NXM #1!).  THE ROOT: the FW's own
           enqueue primitive (pc 11760: CLR @R5) ZEROES the record's next-hop
           (+0o50 = 037760) before posting the ticket, so its walk posts 0
           into the WTHD and terminates after round 1 (10222 reads 0 -> 10244
           parks -> 10252 WTHD<-1 -> RTI); our A464 skipped the CLR, leaving
           the stale 3201 link in [037760] - 10320 self-posted it, and once
           3201 is in the WTHD it CANNOT leave (10332: MOV @#142246,(R1)+
           re-seeds it from the park descriptor [PM 142246] = 3201 forever -
           406's rounds 2->3 were that loop).  THE CURE: complete the FW's own
           idiom - zero [037760] at ticket post.  The registration link is NOT
           destroyed: its persistent copy lives in the park descriptor [PM
           142246], and the walk's restore grammar re-plants it (film-proven:
           [037760] = 3201 in 408 AFTER walks had run).  Predicted gen-409:
           round 1 posts 0 -> the walk parks and EXITS (no round 2, no 10434,
           no NXM) -> the WTHD settles at the re-park 1 -> per-START rings
           continue -> the ask-cycle on its cadence -> the DRR head (0144434)
           advances -> the first 266xx (CIMSTARTCB) -> the first STACK ->
           "Opening VC with node 2" on the VAX film. */
        sim_debug (DBG_TRC, &kh_dev, "A464r: STANDS DOWN - no ticket: 0015004/0015006 = %06o/%06o, 0015010 = %06o, 0037760/0037764 = %06o/%06o (the firmware's cells; untouched)\n",
            GETW (waitq), GETW (waitq + 2), GETW (0015010), GETW (037760), GETW (037764));
    }
else
    sim_debug (DBG_TRC, &kh_dev, "A464r: STANDS DOWN - the waiter is not home (0015004 = %06o); nothing posted, nothing rung\n", GETW (waitq));
}

/* A469 (gen-411): THE CHAIN-HEAD POST - A468's correction, taught by the
   410 diverge.  Addendum-6 verified: A468's diverge FIRED (pc 116604 ran
   0x in 409, 3x in 410, all non-zero) - but our post value was the chain
   TAIL (hm>>2 = the just-delivered DQE), so the FW's walk (aim = value -
   0o10, node = the 0o40-aligned block, status = base+0o42, next = +0o40)
   verified ONE node clean and followed its +0 link to 0: one item per
   pass, the backlog untouched.  ALSO OVERTURNED: my "FW participation"
   read - ALL 51 waiter-word writes were OURS (the A468 print DBGs match
   the CMEM-wr DBGs one-for-one; the varying pcs = the stale-pc artifact);
   the DRR head "boot-zero" was a LANE artifact (the port's head/tail
   writes ride KGWW, invisible to the CMEM grep - the A451 pre-heads
   000000 -> 006500 -> 006524 prove the chain evolved).  MEANWHILE THE
   REAL WORLD MOVED: VMS's SCS WENT LIVE in 410 (the VAX film: the CI
   unit activating @137.6M, the loopback VC opened @140346359, STACK/ACK
   @140346429/140347057, and START dst:2 continuing to the end - 35
   received) - the SCS fabric is up and polling; our answer is the sole
   remaining wall.  THE CURE: post the chain HEAD (the A451 pre-head =
   GETW(0144434) = the oldest unconsumed DQE, the DRR's own stored form):
   the FW's walk then follows +0 links across the ENTIRE backlog per pass
   (every node's status clean, corpse-verified 0-terminated).  Receipts:
   the constant post (the head moves only on consume), the MULTI-NODE
   walk on film, the FW's first head write or 266xx (CIMSTARTCB), the
   HSC's STACK, the VAX's <== STACK.  THE A345 IDIOM; witness line as
   always. */
/* S39 RETIREMENT (gen-463, 2026-11-23): THE POST STANDS DOWN - print-only.
   CM 0144440 is the K.ci's module-inventory record at +0o40 = KG$TLK, the
   link to the NEXT record - which the firmware wrote as 0 = END OF CHAIN
   (pc 12314, t=14725248 on 462): this machine's inventory is the K.sdi (CM
   0o155040) -> the K.ci (CM 0o144400) -> end.  This post spliced the
   datagram backlog into the firmware's MODULE INVENTORY, and the "FW's
   walk" it fed (the original comment's own words: aim = value - 0o10,
   status = base+0o42, next = +0o40) is PRKSI's disk-module service walk
   (engine VA 0o116572: 'mov 40(r1),r4 / sub #10,r4 / cmpb 43(r1),...').
   With the link left at 0 the walk ENDS at the K.ci's record instead of
   dragging DRR buffers through the module list (17 fires on the 462 run).
   Whether the CI dialog can run without the splice = the pre-declared
   outcome (ii) of the S39 experiment; if it cannot, the DRR's true
   consumer is the next decode. */
sim_debug (DBG_TRC, &kh_dev, "A469r: STANDS DOWN - 0144440 = %06o (the K.ci record's KG$TLK = the firmware's inventory link; untouched); DRR head %06o\n",
    GETW (0144440), GETW (0144434));

/* A470 (gen-412): THE ENQUEUE'S MISSING HALF - the queue#0 ticket.  Dig-scs
   addendum-7 mapped the 411 chain traversal end to end: the walk drains the
   DQE chain node by node (the port's +0 links, corpse-verified: 0033240 =
   006674, 0033360 = 006720, 0033500 = 006744, 0033620 = 007000), follows
   THE FW'S OWN TAIL-LINK (the FW itself chained the DQEs onto the queue#0
   family between deliveries - the last DQE's +0 = 03201-class), reaches
   the response-lane node (uniform chain law: cell 03201 -> aim 03171 ->
   status = 0015006 the WTTL, next = 0015004 the WTHD) - and POLLS THE
   TICKET CELL: 0015004 = 000001 read 1,253,910 times (the boot-park mark;
   the hot phase and the watchdog's cold phase = one loop family; the
   release = the clock tick preempting, not a completion).  THE DEADLOCK,
   FULLY NAMED: the walk waits for the ticket (0015004 != 1); the ticket's
   author (the ask-cycle's exit enqueue, pc 12044/12050) runs AFTER the
   walk.  ONE JAM, TWO SYMPTOMS: the 30.5M poll + the SHOW CON hang (the
   console task = the second victim - its output buffer "for node ...
   DEACB ..." hangs mid-print in the corpse's parity-marked PA 0o353340,
   its query waiting on the same SCS layer).  THE CURE: complete the FW's
   own enqueue's missing half - post the SAME head value as the queue#0
   TICKET (the pc 12044/12050 idiom: WTTL first, then WTHD).  The parked
   SCS processor (waiting since boot, woken by our rings but finding only
   the bare mark) finally gets a ticket WITH WORK: the DRR backlog's head.
   Receipts: the A417 lane flips (off=15004 = 0065xx), the SCS processor
   wakes (the 0015004 reads != 1, the walk released), the FIRST 266xx
   CIMSTARTCB, the HSC's STACK, the VMS's <== STACK src: 2, and the SHOW
   CON completing.  FAILURE MODES (pre-declared): the DQE-shape choke (the
   consumer's walk on a DQE-shaped record = the 405 class) -> the
   blank-record fallback; the value-blind poll; the walk-claim re-scrub
   (the corpse's 015000-family = ALL 031463 - the diagnostic re-scrubbed
   the family post-poll); the two-consumer race.  THE A345 IDIOM. */
/* A473 (gen-415): THE TICKET'S SHAPE - the two channels, two grammars.
   The 414 crash = the dig's pre-declared failure mode #1, exactly: the
   ring order swap (A472) let the vec-120 take-path handler run for the
   first time on an A470 head ticket - and the take-path FIELD-WALKS its
   ticket's record (10222 take -> 10310 aim -> 10320 process the +0o50
   next-hop -> 10370 secondary), so the DQE-shaped ticket walked its LOF
   (060077) as a window offset: ODD-ABORT va=260077 pc=10430 r5=060077 -
   THE 405 CLASS, precisely.  In 410/411 the failed ring gate meant the
   take-path never ran on head tickets (the ask-cycle's safe status-read
   path handled everything); the swap exposed it.  THE GRAMMAR: the two
   channels have two grammars - the DRR waiter word (0144440, the A469
   head post) feeds the ask-cycle's CHAIN-STATUS walk (safe on DQEs: the
   411-proven node-by-node drain); the queue#0 ticket (0015004) feeds the
   FIELD-WALKING take-path, whose tickets must be BLANK-SHAPED (the
   402-exemplar form: the 007774 pool record, every walk-field zero).
   THE FIX: the queue#0 ticket carries the BLANK (the A464 form), the
   head stays on the DRR channel.  The SCS processor wakes to a
   well-formed ticket, runs its exemplar cycle (read -> clear -> work ->
   re-park), and the DRR backlog drains through the A469 channel it was
   built for. */
/* A474 (gen-416): THE WTTL IS THE WALK'S STATUS CELL - the 415 hang named.
   The film's tail: pc 116652/116706/116716 (the ask-cycle's diverge family)
   polling CM 0015007 = 007774 — OUR A470 WTTL WRITE — through window 03201:
   the uniform chain law reads the response-lane node's STATUS at aim<<2+
   0o42 = 0015006/7 (the WTTL), and our ticket sat in the status slot: the
   walk saw "work pending at this node" and spun on a cell nothing clears
   (the consume cycle clears the WTHD, never the WTTL; the WTTL was 000000
   before our write — the 412 receipt's pre-values).  THE PC 12044/12050
   IDIOM'S WTTL HALF = THE FW'S OWN APPEND TAIL-UPDATE (its enqueue adds to
   queues with existing items) — our post is a SINGLE ticket; writing the
   tail POLLUTED the status cell the walk reads.  THE FIX: post the WTHD
   only (the A464 blank already covers the gated case; A470 keeps the
   unconditional WTHD write for the non-blank-pool case), the WTTL stays
   000000, the walk's status reads clean and proceeds. */
sim_debug (DBG_TRC, &kh_dev, "A470r: STANDS DOWN - 0015004 = %06o (the interrupt queue's HEAD cell = the chain's landing cell; untouched)\n",
    GETW (015004));

/* A475 (gen-417): THE CONSUME-SIDE TAIL ASSIST - the kg_get grammar ported.
   Dig-scs addendum-10 decoded the 416 loop cycle-exact (~24 counts): 116604
   reads the WTHD = 1 (the consumer's re-park), the seven-pc status chain
   reads the WTTL = 007774, the extraction copies the WTHD's value into the
   status cell (the store-backs at 116640/116716 INTERLEAVED inside the
   chain) and re-reads its own write-back.  THE EXIT = the status cell reads
   0: when the next = 0 (the chain drained), the extraction stores 0 and the
   walk proceeds.  Q2 SEALED THE DIVERGENCE: the FW's consume never touches
   the tail (the 10222-family writes only the WTHD; no FW pc writes 0015006
   except the walk's store-backs) — OUR kg_get ZEROES THE TAIL WHEN THE LAST
   ITEM LEAVES, and the walk's loop exit requires exactly that zero.  THE
   ASSIST: zero the WTTL at our post point (the tail-maintenance the FW's
   consume omits).  THE PRE-DECLARED SHARPEST FAILURE: the store-back race —
   the walk spins in its clock-ISR context re-planting per iteration; the
   assist fires per delivery — if the film shows the WTTL re-planted before
   the walk's next status read, the assist loses the race and the fallback =
   the walk-terminating ticket shape (the dig's next probe).  THE A345
   IDIOM; the witness line carries the pre-value. */
sim_debug (DBG_TRC, &kh_dev, "A475r: STANDS DOWN - 0015006 = %06o (the interrupt queue's TAIL cell; untouched)\n",
    GETW (015006));

/* A477 (gen-419): THE STATUS BYTE - the walk's own request, answered.
   Dig-scs addendum-12: the corpse's own disassembly IS the grammar - the
   free-running walk polls `CMPB 43(R1),#3` (the sim's PC print at park:
   "PC: 116706 (CMPB 43(R1),#3)") - waiting for EXACTLY 3 in EXACTLY the
   byte lane at CM 0144443 (the DRR node's status byte = the WTTL's high
   byte) - and that byte = 000000 since our A461 clear: THE WALK HAS BEEN
   EVALUATING 0 != 3 SINCE GEN-411.  TWO wake machines exist: the walk
   (the free-running poll, condition = 3) and the walker (the one-sweep,
   condition = the +2 byte == 0 - whose wake path is planted elsewhere,
   undecodable from the static).  Machine 1's condition is nameable, so
   machine 1 is the one we answer: the byte = 3, written in the byte lane
   the FW reads.  RECEIPTS: the A477 print -> the CMPB MATCHES -> the
   walk's proceed (the corpse's BEQ path - the film names the shape: the
   dequeue's breath, the fork's dispatch, or the exit path) -> the head
   advance -> "About to send START" -> the first 266xx (CIMSTARTCB) ->
   the STACK -> the VMS's <== STACK src: 2.  FAILURE MODES (pre-declared):
   the byte's FW-semantics could be a different state than "condition met"
   (THE PROCEED'S SHAPE ARBITRATES); the walk-claim re-scrub racing the
   byte write; the stale register input; THE PER-NODE ITERATION (the
   walk's proceed = the next node's poll = the next byte <- 3 - the
   ladder's loop, the film's to close).  THE A345 IDIOM, BYTE LANE. */
/* S39 RETIREMENT (gen-463, 2026-11-23): THE BYTE STANDS DOWN - print-only.
   CM 0144443 is the K.ci's requestor STATUS byte (the record at CM
   0o144400, +0o43) - per service manual 8.3.4 the microdiagnostic result:
   001 = a properly functioning K.ci; any other code = a FAILURE.  The
   'CMPB 43(R1),#3' at engine VA 0o116706 is not a poll waiting for 3: it
   is PRKSI's disk-module service walk testing status 3 - a FAILED
   disk-module class (with 6, 0o15, 0o16: DS = 2, MC >= 0o32, which the A390
   version 001050 satisfies).  The byte = 3 told the firmware its CI port
   was a disk module that had failed its self-test; on the 462 run PRKSI
   answered by filing the class-3 recovery request into the queue at CM
   0o400350 and parking as the waiter on q=015024 for its return - the
   rendezvous wall.  The firmware writes this byte itself (1 at init, from
   our own KSTR answer per A459): the port's place is to BE a healthy K.ci,
   not to say so in the firmware's inventory.  It ran with A469/A478: 17
   fires on the 462 run. */
sim_debug (DBG_TRC, &kh_dev, "A477r: STANDS DOWN - the K.ci status byte 0144443 = %03o (the firmware's own; untouched)\n",
    hsc_RdMemB (CMEMBASE + 0144443) & 0377);

/* A478 (gen-420): THE CLAIMED TEST CELL RESTORED - the walk-claim re-scrub's
   casualty.  Dig-scs addendum-13: the corpse parks at a FILE-SYNCED
   instruction (exec_full.bin[11412] = 101407 = BLOS +7 -> 11432 exactly):
   the consume's test = 11406: CMP @(R1),#1 (the WTHD via the LCK-read),
   11412: BLOS 11432 = the LOCK PROTOCOL's retry (the LCK-clobber's 100000
   = -32768 signed = the retry; the fall-through at 11414 = the consume's
   proceed).  THE CORPSE'S CELLS: 015034 AND 015006 = BOTH 031463 — THE
   WALK-CLAIM RE-SCRUB (the diagnostic's memory pattern) HAS CLAIMED THE
   CONSUME'S OWN TEST CELLS: the consume spins on the claimed value (13043
   signed >= 1 -> the fall-through looping on the CMP forever, reading
   claimed garbage as a response).  THE CURE: restore the claimed cell to
   its rest value (1 = the re-park mark — the state the consume's CMP
   grammar tests for; the kg_get/rest grammar).  RECEIPTS: the A478 print
   -> the consume's fall-through proceeds with a clean cell -> the
   walk/consume pair unjams -> the SCS layer's proceed -> "About to send
   START" -> the first 266xx (CIMSTARTCB) -> the STACK.  FAILURE MODES
   (pre-declared): THE WALK-CLAIM RE-SCRUB RACING THE A478 WRITE (the
   retry = the per-delivery cadence — if the scrub re-claims, the
   claimed-cell WRITER gets its own decode: who scrubs, when, and why the
   diagnostic's pattern re-fills live queue cells); the stale-response
   processing (the queued DQEs = the 410-415-era STARTs — the VMS's PPD
   lane arbitrates); the DEMON's possible second handshake (the PRKSTI
   layer — the port dependency UNNAMED, the isolated-boot falsifiable
   staged).  THE A345 IDIOM; the witness carries the pre-value. */
/* S39 RETIREMENT (gen-463, 2026-11-23): THE RESTORE STANDS DOWN - print-only.
   CM 015034 is the HEAD of queue 1 (token 0o3207 = CMACTIVE's window): a
   real firmware queue - a producer appends its records (CM 0o10xxxx-0o11xxxx;
   seen at pc 2716, ipl 6) and a periodic task takes them (the 11400 advance,
   roughly every 0.6M counts) - and the control-block pool PRKSI asks (emt 46)
   and, at its exit (engine VA 0o116450), RETURNS its two blocks to (emt 60).
   Setting the head to 1 on every datagram delivery discards whatever the
   queue holds: on the 462 run the FIRST fire read 023000 - a real record,
   the head of a live chain - and overwrote it (t=43977060); the periodic
   consumer then parked on the emptied queue (t=44796975).  With PRKSI
   returning blocks on exit, a later fire would orphan every returned block.
   The queue's head is the firmware's to keep. */
sim_debug (DBG_TRC, &kh_dev, "A478r: STANDS DOWN - queue-1 head 015034 = %06o (the firmware's queue; untouched)\n",
    GETW (015034));

/* A482v2 (gen-427): THE REGISTRATION'S THIRD STEP, COMPOSED - the cache
   flush + the insertion + the sentinel.  Dig-scs addendum-20 python-settled
   THREE things: (a) THE PM PA = THE BYTE FORM (the M[pa>>1] array; the
   original A482's pa = 026312 = the scan table's NINETEENTH SLOT =
   CORRECT ALL ALONG - the coordinator's word-form claims = the hand-octal
   errors, owned); (b) THE CACHE GHOST = THE NAMED ROOT: hsc_cache_flush()
   EXISTS at hsc_mem.c:418 (the whole-cache invalid, the CCR<8> form) AND
   THE GREP FOR CALLERS = ZERO - the function defined, never called; the
   cache arrays = static, never reset; THE 425 RUN'S A482 WRITE = the
   cached line, the 426 BOOT'S READ = the stale line served (the gate read
   "already registered" from a previous life) - THE RESET-STATE AUDIT'S
   NEWEST CITIZENS = THE CACHE ARRAYS; (c) THE 425 CLOBBER = MOOT (the
   boundary sentinel's replacement = the only 425 write's casualty).  THE
   RECOVERY NOTE OWNED: the A482/A483 blocks were lost to a truncated
   in-place rewrite (the python wb-open hazard - the file restored from
   15db9f43, the composed form re-applied via the Edit tool).
   THE COMPOSED FORM (all idempotent per delivery):
   (1) hsc_cache_flush() - the cache's boot = the clean (the 425 stale
   flushed; the FW's view = the storage's);
   (2) hsc_WrMemW(026310, 031110) - THE INSERTION: the DRR's descriptor
   = the scan table's LAST SLOT (inside the boundary - the addendum-19's
   honest form);
   (3) hsc_WrMemW(026312, 011771) - the boundary's sentinel RESTORED.
   THE FULL PATH (hsc_WrMemW) = THE CACHE-PROOF FORM (the A441 law: the
   bus write kills/merges the line - the FW's view updated through the
   model).  RECEIPTS: the A482v2 print per delivery -> the idle's
   fork-scan walks the DRR's block INSIDE the boundary (the scan's OWN
   pcs named by the film - not the stale-pc forms) -> THE FORK'S
   DISPATCH = THE SCAN'S VERDICT (the DRR waiter word != 0 = the
   condition met since gen-411) -> the fork's service pcs fire (the
   first execution) -> THE DEQUEUE'S BREATH (0144434 <- the next) -> the
   BMB reads -> "About to send START" -> THE FIRST 266xx -> the STACK ->
   the VMS's <== STACK src: 2.  FAILURE MODES (pre-declared): the cache
   flush's TIMING (the per-delivery flush = the thrash question - the
   film's); the scan's per-entry grammar (the 015xxx-class-only skip);
   the queue#17's exchange (the last slot's prior entry); the insertion
   racing the scan's cursor; the stale STARTs the dequeue processes. */
/* A483 (gen-428): THE ITEM SLOT - the engine's dispatch token, placed.
   Dig-scs addendum-21 (the FRESH dig's decode — the addendum-18 model
   CORRECTED): the 111440-band = RUNTIME-PLANTED code = THE DEMON ITEM-WAIT
   ENGINE (the predecessor's own gen-365/366 decode, the gen-424 pass
   missed it) — NOT the fork-scan.  THE ENGINE'S PARTS (the corpse's live
   EX -M -V sweep): the world-counter windows (the snapshot at 111440, the
   delta vs PM 26026, CMP R1,#74 — THE 412 CORPSE'S TEST = the engine's
   window check!), the wake cell (BITB #100,@#140015 -> PM 24015), THE
   ITEM SLOT (PM 26274), the budget (PM 24014), the timeout report (the
   111652 path = THE PRKSTI "COMPLETION OVERDUE" PRINTS = the engine's
   timeout!).  THE DISPATCHER IS ALIVE: pc 12266 advances the service pc
   122120->122444->122554 (THREE STAGE-ARMS!), the dispatcher cycling the
   run-queue (PM 133742) ~1700x.  THE WALL NAMED: THE ITEM SLOT (PM 26274)
   HOLDS THE BOOT'S STALE MICRODIAGNOSTIC ITEM (03242, posted DBG 2.5M!)
   whose base cell CM 015210 reads 0 = the no-op -> the timeout -> THE
   KMON'S "INSUFFICIENT RESOURCES" = THE ENGINE'S TIMEOUT VERDICT, NOT A
   POOL ALLOCATION (the addendum-21's Q3 — the A481 restored the wrong
   cell, the A480's band keying conflated them).  THE CURE = ONE WRITE:
   PM 026274 <- 031110 (THE DRR'S OWN WAITER-CELL DESCRIPTOR) — whose
   base = CM 0144440 = OUR A469 HEAD-POST != 0 = THE WORK TOKEN — THE
   ENGINE'S NEXT DISPATCH BECOMES THE DRR FORK'S.  THE A482v2's writes =
   RETIRED (the wrong model's cure — the scan table = the park table, not
   the fork-scan's set); THE FLUSH = MOVED TO SYS_RESET (the boundary =
   the honest — the A483's sys_reset form, pdp11_cpumod.c, the #if
   defined(HSC) guard).  THE A478/A481's restores = KEPT (the consume's
   test cells = the standing grammar).  RECEIPTS: the A483 print ->
   THE ENGINE'S NEXT DISPATCH = THE DRR FORK'S (the film: the service
   stage-arms' advance on the DRR's item) -> the dequeue's breath (0144434
   <- the next) -> the BMB reads -> "About to send START" -> THE FIRST
   266xx -> the STACK -> the VMS's <== STACK src: 2.  FAILURE MODES
   (pre-declared): the handler's !=0 path = never filmed (the fallback
   token = 000002, the addendum-21's); the stale STARTs the dequeue
   processes (the VMS's PPD lane arbitrates); the DEMON's microdiagnostic
   item = displaced (the boot's Test 01 = the warning's subject — the
   DEMON's completion = the second handshake's question).  THE A345 IDIOM;
   the witness carries the pre-value. */
/* gen-451 (S35r): THE A482 WRITE = SNIPPED - the fourth Kimi commission's
   sealed verdict: our 031110 in the item slot starts a DRR child that
   never completes initialization; it consumed the launcher's final wait
   (the film: R0=123254 delivered @7652) and the waiter never re-registered
   - every later DCB = unconsumable = the connect-era "Insufficient
   resources".  Print-only now (the A351-retracted pattern); the falsifiable
   = the waiter re-registers + the loads survive the connect. */
sim_debug (KG_DBG_TRC, &kh_dev,
    "A482-SNIPPED (gen-451): the item slot PM 026274 left at %06o (the write retired per S35r)\n",
    GETW (026274));
/* S39f RETIREMENT (gen-466, 2026-11-23): A201 STANDS DOWN FOR DATAGRAMS - the reference's
   delivery restored (eb6b4c6:HSC/hsc_kh.c, kh_receive_int, Burke 2023-06-18: "cq = GETP
   (kh + KH_CIM)" - "send to CI manager" - "kg_send (cq, hm)").  A201 (2026-11-02) returned
   every filled DQE to the queue its +4 names (the DRR = the buffer supply), so a received
   datagram went straight back onto the free list and the CI manager never saw one: 25
   STARTs on the 465 film, all filed in the DRR, zero STACKs, "No connections open" -
   and no film in any era shows a different result.  A201'S TWO PREMISES, BOTH GONE:
   (1) "the CIM pointer cell was NEVER written by anyone: it still held the walk token
   031463" - true in gen 48's world, false since the executive's K.ci init runs: the 465
   film has pc 36164 writing 006575 and pc 41126 writing 006777 into CM 0144542; (2)
   "the kernel is the DRR's consumer" - that consumer was PRKSI's module walk servicing a
   FORGED K.ci record (the A461/A477 era), retired in f2b36ff5; nothing has consumed the
   DRR since.  THE CHAIN THE PORT BYPASSED (the 465 corpse): CM 033774 (flags 040, service
   pointer 003231) -> CM 015144 (flags 040, service pointer 003201) -> CM 015004 (flags
   100 = interrupt queue, mask cell 015000 = 1 = CB4): kg_send's own forward carries the
   datagram down it and the last link rings - the wake this block's scaffolds imitated by
   hand.  THE FIELDS: LOF and BC carry the received datagram's own class and length (the
   reference's 044077/064077 and len) - A201's "sacred fields" were sacred to the disk
   walk, not to the CI manager; +4 (HM_CQ) is LEFT AS THE FIRMWARE POSTED IT (031107, the
   buffer's home): the reference zeroes it with no stated reason, and the firmware wrote
   it on every datagram DQE.  THE MSG PATH KEEPS A201'S RULE (its own gen).  A datagram
   with no registered queue is dropped with the DQE returned to the DRR (a real K.ci
   counts it as discarded).  THE FORK: (i) the chain runs and the CI manager answers - a
   STACK goes out, the VAX logs it, the console shows a connection; (ii) the chain runs
   and the consumer faults on the real item - the dump names the walk's gate; (iii) the
   chain runs, nothing consumes - the consumer's entry condition is the next decode;
   (iv) first-only - the firmware does not re-arm the chain, later datagrams insert
   silently; (v) the DRR runs dry - the firmware does not return DQEs. */
/* S39g RETIREMENT (gen-467, 2026-11-23): A201 JETTISONED WHOLE (Dana: "A201 i think is
   something to jettison") - its last rule, the MSG path's "return to the home queue",
   goes too: EVERY received packet goes to the CI manager's queue, as the reference does.
   THE 466 RUN closed the gen-466 fork: the chain ran 21 of 21 (both forwards and the CB4
   ring per datagram), the kernel's take-path and the CI manager consumed every one (the
   CI manager dequeues at CIMGR VA 24212, allocates the packet's queue entries, sorts the
   buffer and hands it back as the port's command 4), the port recycled all 21 - and no
   crash, no starvation, no "first-only": forks (ii)-(v) refuted.  What did not happen is
   the reply: the firmware never recognized a START (see the receive-layout note above).
   A packet with no registered queue is dropped with its buffer returned to its own pool
   (datagram -> the DRR, message -> the SRR) - never posted into an EMPTY ring: a kg
   queue's q-4 cell is the service pointer only where the firmware built one; on these two
   rings it is a neighbour's cell (the DRR's q-4 is the SRR's head), and the "empty queue"
   branch of kg_send would follow it. */
if (opc != OPC_MSG) {                                   /* a datagram: the reference's own class and length */
    PUTW (hm + HM_LOF, lof);                            /* the received datagram's own class and length */
    PUTW (hm + HM_BC, len);
    }
cq = GETP (kh + KH_CIM);                                /* send to CI manager - every received packet */
if ((cq == 0) || (cq & 1) || (cq > 0177776) || Q_EMPTY (kh + KH_CIM)) {
    sim_debug (DBG_TRC, &kh_dev, "A201r: STANDS DOWN - %s DROPPED: the K.ci's CI-manager queue cell %06o = %06o (no queue registered; the buffer goes back to its pool)\n",
        (opc != OPC_MSG) ? "datagram" : "message", kh + KH_CIM, GETW (kh + KH_CIM));
    if (GETP (kh + ((opc != OPC_MSG) ? KH_DRR : KH_SRR)) != 1)
        kg_send (kh + ((opc != OPC_MSG) ? KH_DRR : KH_SRR), hm);
    return SCPE_OK;
    }
sim_debug (KG_DBG_TRC, &kh_dev, "A201r: STANDS DOWN - %s to the CI manager's queue %06o (HM %06o, LOF %06o, BC %06o) - not back to the pool\n",
    (opc != OPC_MSG) ? "datagram" : "message", cq, hm, GETW (hm + HM_LOF), GETW (hm + HM_BC));
kg_send (cq, hm);

return SCPE_OK;
}

/* New incoming packet received */

t_stat kh_receive (UNIT *uptr, CI_PKT *pkt)
{
uint32 dg_type;

/* LOADER-E K.ci loopback microcode loaded */
if (pkt->node == ci_get_node (uptr))                    /* from local node? */
    return SCPE_OK;                                     /* ignore */
switch (pkt->data[CI_OPC]) {                            /* opcodes handled by port */
    case OPC_CNF:
        return kh_cnfrec (pkt);

    case OPC_RETDAT:
        return kh_receive_data (pkt);

    case OPC_IDREQ:
        kh_identify_ask (pkt);                           /* A513: ask it to identify - before the reply (the order is the point) */
        return kh_request_id (pkt);
        }
return kh_receive_int (pkt);
}

/* Local command to get CI counters */

void kh_counters (uint32 hm, uint8 node)
{
/* A437: THE COUNTERS NO-WRITE (gen-362y; dig K row 1 = the era's bc8ed7c3 ported WITH its quote).
   HM_AKA (+0020) ALIASES HM$BMB: the firmware's resource collector (CIMGR) bounds-checks every
   arrived HM's HM$BMB in [140000,160000) - the M.DAT band - at raise sites 13544/13552 -> 13560
   (SV-002 code 007022 "Invalid BMB address"; the era's disasm citation, re-verified 2026-11-15).
   The zero-fill below wiped the stamp on every get-counters LCMD, and the counters channel was
   the only BMB-band polluter in the era's 600MB capture.  THE WRITE-OUT IS REMOVED: the hm
   returns untouched; the counters stay zero (no real counter source - the SHOW CI readback was
   always all zeros).  The band probe = THE WITNESS, never the gate (the 362q law): an arriving
   HM already out of band = another polluter's receipt, filmed and left alone. */
kg_print_struct (NULL, &kh_unit, hm, hmct_stc);
if ((GETW (hm + HM_AKA) < 0140000) || (GETW (hm + HM_AKA) >= 0160000))
    sim_debug (DBG_WRN, &kh_dev, "A437: COUNTERS hm %o HM$BMB(HM_AKA) %o out of M.DAT band\n",
        hm, GETW (hm + HM_AKA));
}

/* Local command to get/set virtual circuit flags */

void kh_set_vc (uint32 hm)
{
uint32 node, vcf, mask;

kg_print_struct (NULL, &kh_unit, hm, hmvc_stc);
node = GETW (hm + HM_CN);                               /* node */
vcf = GETW (hm + HM_VCF);                               /* new flags */
mask = GETW (hm + HM_MK);                               /* mask */

if (vcf && mask)                                        /* opening VC? */
    ci_open_vc (&kh_unit, node);
else if (mask)                                          /* closing VC? */
    ci_close_vc (&kh_unit, node);
kh_vcf[node] = (kh_vcf[node] & ~mask) | (vcf & mask);   /* update flags */
/* A200: THE PATH-STATUS ANSWER.  The returned word = a VCD (CI Port
   spec 2.3): CST<15>, NR<14>, NS<13>, DQI<12>, PSTS<10:9>.  PSTS =
   0 both paths bad / 1 path 0 good / 2 path 1 good / 3 both paths
   good.  kh_vcf[] has never been written by anything but this query,
   so every answer so far read 0 = "circuit closed, BOTH PATHS BAD" -
   the one answer the FW's path-status check cannot accept (bugcheck
   007005: "K.ci did not respond to a PATH STATUS check within 8
   seconds").  The gen-47 trace shows the completion WAS delivered
   and the exec's dequeue ran (pc 10244 relinked the queue head three
   times) - the K.ci read the answer through its windows and left the
   wait armed because the status bits said dead.  The port's CI
   transport is up and both cable paths carry the same simulated bus,
   so the honest PSTS = 3.  OR it into every returned VCD; the CST
   and sequence fields stay exactly as the table holds them. */
PUTW (hm + HM_VCF, kh_vcf[node] | 003000);              /* return + path status good */
}

/* S39an (gen-489's kit): THE CIRCUIT-DROP TEST INSTRUMENT.  A test command, not a behavior: until it is
   used the firmware cannot tell this build from one without it.  SET KH DROP=<node> closes the port's own
   side of the circuit to that node on the spot, exactly as ci_link_fail does when the host's socket closes
   (DEC/dec_ci.c); the host sees the close at its next read.  SET KH DROPAT=<n> arms a one-shot: the circuit
   to a node closes the moment n of its fragments are on the wire unconfirmed - the 486 film's own moment
   (the 127-block READ's second batch out, the circuit gone 8,000 ticks later), which no hand can time: with
   gen-487 and gen-488 the whole READ takes about 15,000 ticks.  Why an instrument rather than another wait:
   each reconnect film so far (485 twice, 486, 487) lost its circuit to a race between VMB's 5,616,000-tick
   timeout and a port latency; the reconnect path deserves a film in which the drop is the only accident.
   A527 prints each drop (the console and the CONN lane); the fragments' homecoming is A526's.  The arm is
   NOT cleared by kh_reset: "SET KH DROPAT=10" may precede a reset. */

uint32 kh_drop_at = 0;                                     /* 0 = not armed */

void kh_drop_vc (uint32 node, const char *why)
{
if (node >= CI_MAX_NODES)
    return;
if (ci_check_vc (&kh_unit, (uint8) node) != SCPE_OK) {     /* nothing to drop */
    sim_printf ("K.ci: A527: no circuit to node %u is open - nothing dropped (%s)\n", (unsigned) node, why);
    return;
    }
ci_close_vc (&kh_unit, (uint8) node);                      /* the port's side of the circuit closes */
sim_printf ("K.ci: A527: the circuit to node %u is dropped (%s) - %u fragment(s) on the wire\n",
    (unsigned) node, why, (unsigned) kh_out_n[node]);
sim_debug (DBG_CONN, &kh_dev, "A527: the circuit to node %u is dropped (%s) - %u fragment(s) on the wire\n",
    (unsigned) node, why, (unsigned) kh_out_n[node]);
}

t_stat kh_drop_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
int32 r;
uint32 node;

node = (uint32) get_uint (cptr, 10, CI_MAX_NODES, &r);
if (r != SCPE_OK)
    return r;
if (node >= CI_MAX_NODES)
    return SCPE_ARG;
kh_drop_vc (node, "SET KH DROP");
return SCPE_OK;
}

t_stat kh_dropat_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
int32 r;
uint32 n;

n = (uint32) get_uint (cptr, 10, KH_OUT_MAX, &r);
if (r != SCPE_OK)
    return r;
kh_drop_at = n;
sim_printf ("K.ci: the one-shot circuit drop is %s\n", (n != 0) ? "ARMED" : "disarmed");
return SCPE_OK;
}

/* S39bj (gen-496): THE ARMED WITNESS OF THE WAIT.  The collision gen-496 cures is about once in a billion
   ticks (kit 495t2: one in 1.21 billion), so a film of the fix would almost never show the wait being taken.
   SET KH KSFAKELOCK=<n> arms n passes of the disk port's DRAT lane: each of the next n passes that finds a
   DRAT takes the wait path on purpose (A530 "... (the armed witness)"), leaves the DRAT exactly as the
   firmware staged it, and the next pass does the work.  The free-buffer queue itself is never touched - the
   firmware sees nothing.  The falsifiable: exactly n armed A530 rows, every DRAT deferred this way
   completes, and the host's reads are good (a boot reads the system files).  The arm is not cleared by a
   reset, so it may be written in an ini before the boot. */

t_stat kh_ksfakelock_set (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
int32 r;
uint32 n;

if (cptr == NULL)
    return SCPE_ARG;
n = (uint32) get_uint (cptr, 10, 10000000, &r);
if (r != SCPE_OK)
    return r;
kg_fake_lock = (int32) n;
sim_printf ("K.sdi: gen-496's armed witness: %s (%u DRAT pass(es) will wait one breath; A530)\n",
    (n != 0) ? "ARMED" : "disarmed", (unsigned) n);
return SCPE_OK;
}

t_stat kh_ksfakelock_show (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
fprintf (st, "armed lock-waits of the disk port: %d", (int) kg_fake_lock);
return SCPE_OK;
}

/* Local K.ci commands */

void kh_local_cmd (uint32 hm, uint32 *cq)
{
uint32 opc, p1, p2, p3;
uint32 kh = kh_dib.cma;

opc = GETB (hm + HM_MSG);
p1 = GETW (hm + HM_MSG + 002);
p2 = GETW (hm + HM_MSG + 004);
p3 = GETW (hm + HM_MSG + 006);
switch (opc) {
    case 001:                                           /* get/set virtual circuit flags */
        sim_debug (DBG_LCMD, &kh_dev, "opc = %d, node = %d, p2 = %06o, p3 = %06o, cq = %06o\n", opc, p1, p2, p3, *cq);
        kh_set_vc (hm);
        *cq = 015000;                                   /* A181: THE RESPONSE LANE, corrected.
                                                           The exec's queue family at CM 015000
                                                           (stride 0o34): queue #0 = 015000 =
                                                           THE COMMAND/RESPONSE lane (HM_CQ = 0
                                                           means queue LITERAL ZERO - gen 29's
                                                           live dump: Q0 head = 1 = the software
                                                           WAIT MARKER, the FW task parked with
                                                           its 007015 timer armed); queue #1 =
                                                           015034 = the buffer family (the opc-3/
                                                           4 CBs' own HM_CQ).  Our A180 response
                                                           landed on queue 1 where nobody
                                                           waited.  Burke's kg_send qh==1 branch
                                                           = the entire wake ritual - it only
                                                           ever needed the right queue number. */
        break;
    case 002:                                           /* get counters */
        kh_counters (hm, p1);
        *cq = 015000;                                   /* A181: same response contract */
        break;
    case 003:                                           /* enqueue message buffer (SRR) */
    case 004:                                           /* enqueue datagram buffer (DRR) */
        sim_debug (DBG_LCMD, &kh_dev, "opc = %d, type = %06o, dma = %08o, p3 = %06o, cq = %06o\n", opc, p1, (p2 << 6), p3, *cq);
        /* A177: THE CB IS THE BUFFER.  The caller (kh_process_queue) reads the
           CB's own HM_CQ to learn its home pool and enqueues the CB there
           after this call - the CB returns to the SRR/DRR bearing its own
           real LOF/CN/BMB, which the FW set at post time.  Burke's stamp is
           the entire registration: mark it large-class, max length.  Our
           A176 shadow band (0o45xxxx+) was built on top of the FW's live
           envelope pool and smashed it (the stride-0o120 corruption, gen
           25's 154 errors).  No shadow copies.  No re-stamping.  Trust the
           cycle - the loan, the return, the pop, the DM frame: all the
           FW's own work, in its own envelopes. */
        PUTW (hm + HM_LOF, 060077);
        *cq = (opc == 003) ? (kh + KH_SRR) : (kh + KH_DRR);
                                                        /* A178: THE missing line.  Burke's
                                                           own comments were the spec: "enqueue
                                                           message buffer (SRR)" / "datagram
                                                           buffer (DRR)".  The CB's HM_CQ names
                                                           the FW's ULTIMATE return queue (PMEM
                                                           015034 - its own reap, its own
                                                           ceremony), never our completion pool.
                                                           Gen 26's 90 message CBs went to wrong-
                                                           space CM-015034 and the SRR starved
                                                           while the datagrams (cq=144434)
                                                           thrived. */
        break;
    default:
        sim_printf ("unknown local cmd\n");
        break;
    }
}

/* S39aw (gen-492): WHY A SEND FAILED, IN THE HOST MESSAGE ERROR WORD'S OWN BITS.
   The service manual (8-74, "HML$ER set - HM$ERR = nn") defines HM$ERR as a FLAG
   WORD - one bit per error - and lists the bits; the ones a transmit can set:
     002000 HME$CN  Transmission not attempted because connection not valid.
     004000 HME$VC  Transmission not attempted because VC closed or connection invalid.
     010000 HME$TE  Transmission attempted but failed (no ACK).
     100000 HME$IC  Illegal control function Opcode.
   The disk server reads this word by EXACT value on an error completion (MSCP.SYM
   051604: HME$NC = 4 takes the no-credit path; 051614: HME$EC = 10 the credit
   event; anything else non-zero goes to 052212 = bugcheck 4007), and the CI Port
   Architecture (6.3) says a send over a closed circuit fails with "Virtual circuit
   closed (before command executed)" - "all except OK close the virtual circuit".
   Until now a failed send stamped CISE_NOPATH (7 - simh's own code for "no path",
   DEC/dec_ci.h) into this word, where 7 reads as HME$BM | HME$NC | bit 0:
   "insufficient BMBs to receive message" and "sequenced message received over a
   connection with 0 in credit field" - two RECEIVE conditions, stamped on a
   transmit completion.  THE FILM: the 491 install run's tail - the CI manager's
   DISCON_RSP and DISCON_REQ on the dead circuit (HSC ticks 982704283 / 982705403)
   each came home "insufficient buffers / no credits".  A204 keeps its name and
   now prints the flag it stamped.  WHAT THIS CUT DOES NOT CLAIM: the fate of a
   failed control request (a pending request is parked until its response or the
   firmware's own timer - unchanged) and the firmware's 60-second disconnect
   response timer, which the 491 film shows expiring on the line clock
   (HSC 1003918538) before its RESET-mode walk lets the unit change hands. */

#define HME_CN          002000                             /* transmission not attempted: connection not valid */
#define HME_VC          004000                             /* transmission not attempted: VC closed or connection invalid */
#define HME_TE          010000                             /* transmission attempted but failed (no ACK) */
#define HME_IC          100000                             /* illegal control function opcode */

static void kh_send_err (uint32 hm, t_stat r, int32 dead)
{
uint32 err;
const char *why;

if (dead || (r == CISE_VCERR)) {                        /* the circuit is closed: not attempted */
    err = HME_VC;
    why = "HME$VC: transmission not attempted because VC closed or connection invalid";
    }
else if (r == CISE_NOPATH) {                            /* no such node: no connection can be valid */
    err = HME_CN;
    why = "HME$CN: transmission not attempted because connection not valid";
    }
else if (r == CISE_INVOPC) {
    err = HME_IC;
    why = "HME$IC: illegal control function opcode";
    }
else {                                                  /* a queued packet that could not be written: attempted, or unverifiable */
    err = HME_TE;
    why = "HME$TE: transmission attempted but failed";
    }
PUTW (hm + HM_ERR, err);
sim_debug (DBG_TRC, &kh_dev, "A204: send failed, HM$ERR <- %s (%06o) (hm %07o)\n",
    why, (unsigned) err, hm);
}

/* Process a host message block */

void kh_process_hmb (uint32 hm, uint32 *cq)
{
uint32 len, opc, flgs, node, dma, cb, srccon, dstcon, rcc, off, dx, val, dmf;
uint32 kh = kh_dib.cma;
CI_PKT pkt;
t_stat r = SCPE_OK;

opc = GETW (hm + HM_LOF) & 074000;
flgs = GETW (hm + HM_LOF) & 03700;
len = GETW (hm + HM_LOF) & 077;
node = GETB (hm + HM_CB);                               /* destination node */

pkt.node = GETB (hm + HM_CB);

sim_debug (DBG_TRC, &kh_dev, "Host message: %07o\n", hm);

if ((opc == 020000) || (opc == 040000)) {               /* SCS application message */
    cb = GETP (hm + HM_CB);                             /* get connection block */
    pkt.node = GETB (cb + CB_NOD);
    srccon = GETW (cb + CB_CID);
    srccon = srccon | (GETW (cb + CB_CID + 002) << 16);
    dstcon = GETW (cb + CB_VTI) | (GETW (cb + CB_INC) << 16);
    pkt.data[CI_OPC] = OPC_MSG;
    pkt.data[CI_FLAGS] = 0;
    CI_PUTW (pkt.data, PPD_MTYPE, PPD_SCSMSG);
    CI_PUTW (pkt.data, SCS_MTYPE, SCS_APPMSG);
    CI_PUTW (pkt.data, SCS_CREDIT, 1);
    CI_PUTL (pkt.data, SCS_DSTCON, srccon);
    CI_PUTL (pkt.data, SCS_SRCCON, dstcon);
    if (len == 077) {                                   /* packet in data memory */
        len = GETW (hm + HM_BC);                        /* actual packet length */
        dma = GETW (hm + HM_BMB);
        dma = (dma << 6) & DMEMMASK;                    /* data memory address */
        memcpy (&pkt.data[SCS_APPL], &DM[dma >> 1], len);
        kg_print_struct (NULL, &kh_unit, hm, hmd_stc);
        dmf = 1;                                        /* S39y: the firmware's transmit primitive built this one */
        }
    else {
        dmf = 0;
        memcpy (&pkt.data[SCS_APPL], &CM[(hm + HM_MSG) >> 1], len);
        sim_debug (DBG_TRC, &kh_dev, "A515: appmsg <- HM %06o: class %06o, %d bytes of application data from +014 (byte 8 = %o: the endcode if this is MSCP; bytes 10-11 = %06o: its status)\n",
            hm, (unsigned) opc, (int) len, GETB (hm + HM_MSG + 8), GETW (hm + HM_MSG + 012));   /* A515 (gen-474): print-only; S39o: the second field is the word at TEXT bytes 10-11 */
        kg_print_struct (NULL, &kh_unit, hm, hmm_stc);
        }
    len = len + SCS_APPL;

/* S39y (gen-481): THE PORT SPENDS A SEND CREDIT ONCE - and never where the firmware already
   has.  The cell at CB + 0o36 is the connection's credit balance as the MSCP specification
   defines it (2.4.0, section 3.1: "the number of receive buffers that its partner has queued
   less the number of messages that it has sent ... Every time the process sends a message,
   the counter is decremented.  Messages may only be sent when the counter (credit balance)
   is greater than zero, thus guaranteeing that the counter will never be negative").  The
   other side - the add of the host's credit field - is kh_appmsg's, and stays.
   WHO SPENDS: both films pair the firmware's own spend one for one with the APPL messages
   it hands over in the DATA-MEMORY form (LOF 020077, the text behind the BMB): 479 - 45
   spends at MSCX 052150 and 45 such sends, out of 2,903 APPL sends; 477b - 31 and 31, out
   of 4,174.  Those are the end messages its transmit primitive builds (MSCX.SYM 052064-
   052176: a buffer from the well into the ring, window 2 := the record's connection block,
   then under the lock "mov 36(r1),r0 ... dec r0; mov r0,36(r1)", the message counted at
   +0o42); on the 479 film they are the 16 SET CONTROLLER CHARACTERISTICS and the 29 GET
   UNIT STATUS end messages.  EVERY OTHER APPL message - all 2,858 on the 479 film, the
   disk server's I/O end messages of class 040000 among them - reaches the port with no
   firmware spend.  So the port spends for those, and not for these.
   WHAT THE TWO WRONG RULES COST: the reference's "adjust credits" spent on every send, so
   the primitive's messages cost two (477b: the first disk connection's cell 2 -> ... -> -1
   after three of them - and at the idle disconnect the CI manager's audit, CIMGR 027414-
   027726, met a count that no decrement could bring to zero: twelve failed waits, then
   "Resource lost to K.ci -- 243. HMBs").  Gen-479 as filmed spent nowhere: one credit
   banked per command, 2,457 by the end (SHOW CRED's "***"), and an audit at every idle
   disconnect.  A count of zero leaves at once (027434); a POSITIVE count is the designed
   path - the audit takes that many buffers off the message ring into the well, one per
   pass, and exits clean when the count reaches 0 (027722: "dec r5; bne 27436"; on the 479
   film the first of them read 13 and ran exactly 13 passes) - which is what a disk
   connection idles at: its standing credit (MSCP 3.2.1 rule 3: the class driver's
   attention-message buffers; the CI manager's init 2 at connect, CIMGR 21200) plus the
   receive buffers VMS still has queued.  Only a count the ring cannot supply runs away.
   A519 prints if a cell is ever negative, on either path; A521 counts the primitive's
   sends. */
    rcc = GETW (cb + CB_RCC);                           /* the count as the last spender left it */
    if (!dmf) {                                         /* adjust credits - the port's half */
        rcc = rcc - 1;
        PUTW (cb + CB_RCC, rcc);
        }
    else
        sim_debug (DBG_TRC, &kh_dev, "A521: the firmware's transmit primitive built HM %06o (the data-memory form) and spent its credit itself - the port spends nothing (CB %06o: RCC %06o)\n",
            hm, cb, rcc);
    if (rcc & 0100000)
        sim_debug (DBG_TRC, &kh_dev, "A519: the connection's send-credit count is negative (CB %06o: RCC %06o) after HM %06o was sent\n",
            cb, rcc, hm);
    }
else {
    /* S39j (gen-470, 2026-11-23): A203 AND A205 RETIRED - the reference's send else-branch is
       restored (eb6b4c6:HSC/hsc_kh.c: the block copied to CI_OPC, "len = len + CI_OPC").
       THE FILM (gen 469, the first run with the circuit open): the firmware's send commands
       carry their block OPCODE-FIRST, the mirror of its receive layout.  Its SCS accept - a
       CONRSP then an ACCREQ (class 030000, BC 0024 / 000104, in data memory) - begins
       "02 00 | 04 00 | 01 00" = opcode 2, flags 0, PPD type 4, SCS type 1; its datagrams begin
       "01 00 | <PPD type>"; its greeting (class 034012, ten bytes = LEN_IDREQ - LEN_HEADER)
       begins "05 00" = OPC_IDREQ.  A203's two stamped bytes in front of A205's text-first copy
       slid every outgoing packet two bytes: the CONRSP reached VMS reading "PPD type 2, SCS
       type 4" ("%PAA0, Inappropriate SCA Control Message"), the HSC's START read as a STACK (its
       opcode word 01 00 landing in the PPD-type field: OPC_DG = 1 = PPD_STACK) and its
       identification request as an error-log datagram ("HSC Error Logging Datagram Received").
       A203's premise was a misread: gen 50's "10-byte text 05 00 00" was never a datagram with
       a stale opcode - it was an IDREQ, whose opcode byte the reference copies correctly.  No
       stamped opcode, no stamped flags: the block carries both.  As they stood - A203: "THE
       DATAGRAM ENVELOPE ... A real K.ci stamps OPC_DG for datagram classes and OPC_MSG for the
       message class, with clean flags, every time."  A205: "CI_TEXT = 7, not 5 - the text starts
       after the opcode and flags bytes".  Both retracted here. */
    if (len == 077) {                                   /* packet in data memory */
        len = GETW (hm + HM_BC);                        /* actual packet length */
        dma = GETW (hm + HM_BMB);
        dma = (dma << 6) & DMEMMASK;                    /* data memory address */
        memcpy (&pkt.data[CI_OPC], &DM[dma >> 1], len); /* S39j: opcode-first - the block from its first byte */
        kg_print_struct (NULL, &kh_unit, hm, hmd_stc);
        }
    else {
        memcpy (&pkt.data[CI_OPC], &CM[(hm + HM_MSG) >> 1], len);   /* S39j: opcode-first */
        kg_print_struct (NULL, &kh_unit, hm, hmm_stc);
        }

    len = len + CI_OPC;                                 /* S39j: the CI header is CI_OPC bytes; the block follows whole (A205's CI_TEXT retracted) */
    sim_debug (DBG_TRC, &kh_dev, "A514: send whole - class %06o, HM %06o: %d bytes on the wire (opcode %o, flags %o, then %03o %03o)\n",
        (unsigned) opc, hm, (int) len, (unsigned) pkt.data[CI_OPC], (unsigned) pkt.data[CI_FLAGS],
        (unsigned) pkt.data[CI_TEXT], (unsigned) pkt.data[CI_TEXT + 1]);   /* A514 (gen-471): print-only - the send as it goes out */
    }

/* A246: THE SNDLB SELF-LOOPBACK - the path check answered.  Gen 107's
   decode: the FW's periodic CI maintenance = the self-test (the SNDLB,
   the PPD opcode 13, dest = its OWN node - the trace's dest=002
   len=15!) + the 31-node discovery sweep.  The real K.pli's
   transceiver LOOPS the self-addressed LB packet internally (the CI
   spec 7.8: "the local port sending itself a loopback packet on the
   CI and receiving that packet" - the loop never leaves the port
   hardware!) and the port generates the LBREC (OPC=45) on the RSPQ.
   Our port sent it to UDP where nobody - not even a live VAX - would
   echo a node-2-addressed packet: the FW's 8-second path-status
   window expired, the 013400 verdict was stamped into the record,
   and the report EMT'd from the K-scan handler's IPL 7 -> bugcheck
   007005 ("K.ci did not respond to a PATH STATUS check within 8
   seconds").  THE FIX: the local loop - no wire (the transceiver's
   loop = internal by definition!); the LBREC = THIS record completed
   per the spec's response format: the A+12 = RP|OPC=45|STATUS=OK|
   PORT, the A+16 = the LB_LEN (the command's own - already in
   place), the A+18+ = the loopback text (verbatim - already in
   place, the CRC intact!).  The record returns on the response lane
   (the A181/A208h contract) + the bell: the FW's parked task wakes,
   reads the LBREC, and the path check PASSES. */
if (pkt.node == (uint32) ci_get_node (&kh_unit)) {      /* A257: ANY self-addressed
                                                       send loops internally - the
                                                       transceiver does not check
                                                       opcodes!  Gen 123: the soak-era
                                                       path check = the self-STACK
                                                       (PPD opcode 01), the A246 gate
                                                       matched only opcode 13 (SNDLS)
                                                       - the self-op escaped to UDP,
                                                       ONE echo came back, and the
                                                       answer sat behind the CIE gate
                                                       the FW disarmed - 3 minutes of
                                                       soak, then the honest 007005.
                                                       THE SPEC: CI 7.8 - "the local
                                                       port sending itself a loopback
                                                       packet" - the loop = the
                                                       ADDRESS, not the opcode. */
    uint32 a12 = GETW (hm + HM_MSG + 2);              /* the command's high A+12 half */
    uint32 rp = (a12 >> 9) & 3;                       /* the PS field <26:25> = the echo's RP */
    uint32 port = GETB (hm + HM_MSG);                 /* the PORT field <7:0> */
    PUTW (hm + HM_MSG, port);                        /* A+12 low: PORT, STATUS = OK (0) */
    PUTW (hm + HM_MSG + 2, (rp << 9) | 45);          /* A+12 high: RP, OPC = 45 (LBREC) */
    sim_debug (DBG_TRC, &kh_dev,
        "A246: SNDLB self-loopback - the LBREC posted (hm %06o, RP %d, LB_LEN %d)\n",
        hm, rp, GETW (hm + HM_MSG + 4) & 0177777);
    *cq = 015000;                                     /* the response lane */
    return;                                           /* the local loop - no wire */
    }

if (opc == 034000)                                      /* send datagram path A */
    pkt.path = CI_PATH_A;
else if (opc == 054000)                                 /* send datagram path B */
    pkt.path = CI_PATH_B;
else
    pkt.path = CI_PATH_AUTO;                            /* path auto? */
pkt.length = len;
r = ci_send (&kh_unit, &pkt);
/* A244: the send stays PENDING - the completion = the VAX's reply
   arriving via the RX path (the SCS model); the FW's own timeout
   handles the true no-remote case. */

if (r != SCPE_OK) {                                     /* A204: THE ERROR COMPLETION.
                                                           ab83196's companion fix.  The CI
                                                           layer no longer lies about
                                                           unroutable sends (eb6b4c6e), but
                                                           this path threw the result away:
                                                           the FW's CB went back to its pool
                                                           with HM$ERR = 0 = "success" while
                                                           the packet died on the wire.  Real
                                                           port hardware completes a send over
                                                           a dead VC with an error status
                                                           (CISE_NOPATH) so the SCS layer can
                                                           mark the path dead and reroute -
                                                           that is the half of the path check
                                                           the firmware has never been able to
                                                           learn from us.  Stamp the CI error
                                                           into the CB's own HM$ERR and let
                                                           the normal completion flow return
                                                           it - the FW reads what actually
                                                           happened instead of waiting for a
                                                           reply that will never come.
                                                           S39aw (gen-492): the stamp itself was
                                                           wrong - CISE_NOPATH = 7 is simh's
                                                           code, not the hardware's, and in
                                                           HM$ERR (a flag word, service manual
                                                           8-74) it reads as HME$BM|HME$NC, two
                                                           receive-side conditions.  The word
                                                           now carries the manual's flag for
                                                           the cause (kh_send_err, above). */
    kh_send_err (hm, r, FALSE);                          /* S39aw (gen-492): the manual's flag for the cause */
    }



if (opc == 020000) {                                    /* APPMSG */
    /* S39bd (gen-494, 2026-12-03): THE DATA-MEMORY FORM'S COMPLETION GOES HOME - THE 45.
       THE FILM (493, T1/T2/T4): the kernel resource 151426 - the data-memory pool the
       MSCP transmit primitive claims (MSCX.SYM 011670: MOV #151426,R1; EMT 4 = the take,
       EXEC 011002: TST @R1 / BEQ refuse / DEC @R1; the pool is SERVER.SYM 014162's,
       count := @#142424 = 45) - is claimed by every ONLINE-type END built in the
       data-memory form (LOF 020077, the text behind the BMB) and was never returned:
       accepted exactly 45 times on T2 and on T4, the 46th refused (T2 811,763,122 = the
       final boot's ONLINE; T4 303,282,756), the live cell 000035 on T1 (45 - 16 claims)
       and 000000 on T2/T4.
       THE RETURN, IN THE FIRMWARE: the only EMT 52 (the give, EXEC 011042: INC @R1, or
       the hand to a parked waiter) on 151426 in every image is SDI.SYM 007124, the tail
       of the fork routine at SDI 006772 (R1 = the record; R5 := 20(R1) = its data-memory
       block).  That fork is ARMED: the kernel wrote {post-to 007775, flags 020010, HEAD 1,
       +0o12 = 046772} into the queue object at CM 0055760 at T4's tick 18,133,327 (pcs
       11446-11464) and nothing has touched it since; CM 0055760 = GETP (013374) = the +4
       of all 45 of T4's LOF-020077 records - the record names the queue it returns to.
       OUR PORT: the reference's guess below (eb6b4c6 "FIXME: APPMSG always goes to
       SRR?") filed those records on the message ring (144430) instead - T4: 185
       class-020000 completions to 144430, 0 to 0055760 - so the fork never ran: ZERO
       EMT 52 dispatches in T2's 990M ticks (the console log's A366 rows, 1.3M).  The
       record on the ring is never read again (480k ticks on T4); its block is the leak.
       THE CUT: a class-020000 record in the data-memory form whose +4 is non-zero
       completes to GETP (+4) - kg_send's own armed-queue grammar (HEAD == 1: store the
       item, forward the object to its service queue GETP (007775) = 037764, the
       dispatcher's) does the rest, exactly the disk list's forward.  The SRR default
       stays for every other APPMSG: the CI manager's own sends carry 031102 = this
       port's command queue 0144410 (returned there they would be served again) or 0.
       THE FIRST BUILD (23:21, kit 494t1's film) TESTED len == 077 - but len is reassigned
       to HM_BC by the data-memory branch above, so the cut never fired: 0 A528 rows, all
       45 ENDs to 144430, 46 claims with the 46th refused at 1,220,516,886 = another
       control.  The nibble is read from the record's own LOF here.
       A528 prints each homecoming.  NOT CLAIMED: that the fork's tail then releases
       cleanly on our port (its wait on the well, its credit take) - the film decides.
       THE FILM (kit 494t1, the 00:51 build, 12-04 00:59): THE FORK RAN END TO END -
       the kernel took the object off 037764, the SERVER's intake read 0055766 = 046772,
       the fork's pcs 047014 (EMT 60, the block to the well) .. 047126 (EMT 52: the give,
       the kernel camera's row R1=151426 R2=52) - AND THE SECOND STEP KILLED THE CI
       MANAGER: the fork's `007024: EMT 20` (R1 = the record's CB, R2 = 1) is the kernel's
       P on the connection block's semaphore {+0: the post-to queue 013371, +2: the count}:
       CM 0126502 went 1 -> 0 (pc 12440), the kernel posted the CB to its word-0 queue
       (the queue object at CM 0055740, whose continuation is SDI 044166), and that continuation
       - NEGB 10(R1): the CB's event byte is the SIGN of a request/reply between the CI
       manager and the disk server - flipped -10 to +10 and replied the CB to the CI
       manager (HOST), whose dispatcher takes a positive code only in phase 3 (the
       torn-down state; a disk connection LIVES in phase 6): `MOV #7013,-(SP); IOT` at
       CIMGR 000624 - "inconsistent connection state due to a VC closure".  The count is
       armed to 1 once, by the SDI's accept (SDI 003352), and is meant to reach zero ONCE,
       at teardown (CIMGR 026120 / 000366 take it; phase := 3 just there).  A datagram in
       flight must hold one count, and the firmware never raises it (the launch path's
       EMTs: 4, 10, 40, 60, 10, 60; EMT 72 - the kernel's V - exists in MSCP only and was
       never dispatched on any film) - gen-495 (S39be) raises it here. */
    if (((GETW (hm + HM_LOF) & 077) == 077) && (GETW (hm + HM_CQ) != 0)) {   /* the LOF's own nibble: len was reassigned to HM_BC above */
        *cq = GETP (hm + HM_CQ);                         /* the fork queue that releases the pool block */
        /* S39be (gen-495, 2026-12-04): THE PORT RAISES THE CONNECTION'S REFERENCE - the other half
           of the datagram's release.  The fork lowers the connection block's count by one when
           the record comes home (SDI 007024); the count must therefore be one higher for every
           data-memory datagram the port holds, or the fork's take reaches zero mid-connection and
           the firmware's consistency check fires (the 7013 above).
           THE SERVICES HAVE NAMES - the HSC70 service guide's own (EK-HSC70-SV-002):
             UPC$ = the kernel's EMT 72, DWNC$ = its EMT 20; "The UPC$ System Service was called
             with a Queue Head address of 0" (001036 $CUPCV), "The DWNC$ System Service was
             called with a Queue Head address of 0" (001037 $CDWCV): each takes an object whose
             word 0 is a queue head and whose word 2 is a count.  DWNC$ (EXEC 012376): refused
             with carry when the amount exceeds the count, else count -:= amount, and AT ZERO the
             object is posted to that queue head.  UPC$ (EXEC 012324): count +:= amount; a zero
             count is left alone (carry set).
           THE INVARIANT, IN THE MANUAL'S WORDS - DUP, "Bad Down Count" (012024): "DUP initiates
             return of the endpacket to the host by down counting the reference counter in the
             related control block. The down-count action should return 1. If the downcount does
             not decrement the reference counter to 1, DUP crashes the HSC."  DKCOPY (043002,
             043004, 043005): "When an MSCP end message was to be sent over a connection to a
             host, a counter keeping track of the transaction (decrementing by one) failed to
             operate properly."  So an END outstanding on a control block means ONE MORE than its
             resting count, and returning the END gives that one back.
           THE CONNECTION BLOCK IS SUCH AN OBJECT: the SDI's accept makes it one (SDI 003316:
             word 0 := 013371 -> CM 0055744, the connection-completion queue, whose continuation is SDI
             044166; 003352: word 2 := 1).  Its resting
             count is 1, the connection's own; each datagram in flight holds one more (the fork
             DWNC$s it at 007024); the CI manager's teardown releases the last one (CIMGR 000366
             / 026120) - at zero the block is posted, SDI 044166 returns it to the CI manager, and
             phase 3 (just set) accepts it.
           THE CENSUS THAT FORCES THE CUT onto the port's side of the door (the 493 build's T4
             film, 825M ticks, a healthy run): the kernel camera carries DWNC$ x155 and UPC$ x0;
             all 155 stores took a counter from 1 to 0; the connection's counter (CM 0126502)
             never exceeded 1 across 34 connections - its writers are the accept, write-backs of
             1, and the teardown.  UPC$ has six call sites in the whole firmware, all in MSCP;
             none is in the datagram's launch path (SDI's launch: EMT 60 to the port's ring, EMT
             20 on the launcher's own token at CM 0073740, whose fork re-arms it to 1).
           THE RULE IS THE KERNEL'S UPC$: a zero count is left alone (the block was posted: it is
             detached until re-armed), a word at 0100000 (the kernel's interlocked-read sentinel:
             its double NEG overflows there) is not touched, else count + 1.  Raised exactly where
             the homecoming is decided, so a failed send (A204) keeps the balance too - the
             records that do not go to the fork (the port's own, +4 = 031102 or 0) are never
             raised, since no fork will lower them.  A529 prints each raise.
           NOT CLAIMED: WHICH PART of the real K.ci performs the UPC$ - its microcode, or a
             handler behind a port interrupt no film has carried.  Only the bookkeeping is forced;
             the film decides. */
        if (GETW (hm + HM_CB) != 0) {
            val = GETW (cb + CB_REF);                    /* the connection's reference count */
            if ((val != 0) && ((val & 0100000) == 0))
                PUTW (cb + CB_REF, val + 1);
            sim_debug (DBG_TRC, &kh_dev, "A529: data-memory-form APPMSG %06o raises connection %06o's reference %06o -> %06o (the fork's EMT 20 lowers it when the record comes home)\n",
                hm, cb, (unsigned) val, (unsigned) ((val != 0 && (val & 0100000) == 0) ? val + 1 : val));
            }
        sim_debug (DBG_TRC, &kh_dev, "A528: data-memory-form APPMSG %06o (LOF %06o, block %06o) completes to its own queue %06o - the pool release fork's\n",
            hm, (unsigned) GETW (hm + HM_LOF), (unsigned) GETW (hm + HM_BMB), *cq);
        }
    else
        *cq = kh + KH_SRR;                              /* FIXME: APPMSG always goes to SRR? */
    }
if (opc == 040000) {
    dx = GETP (hm + HM_DX);                             /* get deallocation context */
    kg_dec_ctr (&kh_unit, dx + DX_CTR);                 /* another operation complete */
    *cq = kh + KH_SRR;
    }
if (*cq == 0) {
    if (GETW (hm + HM_CTX) == 0) {
        if (pkt.data[CI_OPC] == OPC_MSG)
            *cq = kh + KH_SRR;
        else
            *cq = kh + KH_DRR;
        }
    else {
        kh_req[node] = hm;
        sim_debug (DBG_TRC, &kh_dev, "Start pending request for %07o\n", hm);
        }
    }
}

/* Send block data */

void kh_send_data (uint32 frb)
{
uint32 hm, cb, con, bnm, bct, roff, soff, len, bd, dma;
uint32 inb, got, n;
uint32 kh = kh_dib.cma;
uint8 *dmb = (uint8 *) DM;                                /* data memory, by bytes (DM is an array of 16-bit words) */
CI_PKT pkt;
t_stat r;

sim_debug (DBG_TRC, &kh_dev, "FRB: %07o, send data\n", frb);

hm = GETP (frb + F_PCTR);                               /* get host message */
cb = GETP (hm + HM_CB);                                 /* get connection block */

kg_print_struct (NULL, &kh_unit, hm, hmxf_stc);

pkt.node = GETB (cb + CB_NOD);                          /* dest port */
pkt.path = CI_PATH_AUTO;
pkt.data[CI_OPC] = OPC_SNTDAT;                          /* opcode */
pkt.data[CI_FLAGS] = 0;                                 /* flags */

con = GETL (hm + HM_CON);
bnm = GETL (hm + HM_BNM);

/* S39ai (gen-485): A FRAGMENT'S BYTES ARE THE HOST MESSAGE'S OWN - the short last block belongs to the
   last fragment alone.  The reference build's two lines here were a guess and said so (eb6b4c6:HSC/
   hsc_kh.c:983-984: "slb = GETB (hm + HM_SLB)" with the note "same as HM_BCT?", then "bct = (GETB
   (frb + F_SCNT) * 512) - slb" with the note "use this or HM_SCT?"): the byte at the record's +0o64
   taken off EVERY fragment.
   THE FILM (the 483b run, 2026-11-29 - the first boot of VMS from the HSC's disk over CI: VMB, then
   SYSBOOT, then the executive's banner, then "ACCESS-CONTROL VIOLATION FAULT TAKEN BEFORE EXCEPTION
   HANDLERS LOADED / EXCEPTION PC IS 2F4272FA / HALT instruction, PC: 840ADA48"): VMB reads image
   sections by BYTE COUNT, and 4 of its 138 READs asked for a count that is not a whole number of
   blocks.  The firmware had done its part: the record's HM$BCT holds the command's byte count, each
   fragment its F$OFF within the transfer and its F$SCNT blocks, and the record's +0o64 - the same
   cell as HM_RSB, the reference's "slb" - holds the bytes of the short last block (448 for a 46-block
   read of 23488 bytes, 64 for a 31-block read of 15424).  The port took the low byte of that cell off
   every fragment: 448 read as 192, so #128 put 1856 bytes out of every 2048-byte fragment (21760
   where 23488 were asked - 11 fragments, 2112 bytes never sent); #118 the same (24000 asked, 21760
   sent); 64 came off every fragment of #138 (6 holes of 64 bytes and 384 bytes past the end of the
   buffer); and 256 read as 0, so #123 sent every fragment whole (41472 for 41216).  A whole-block
   transfer never met the line in a visible way: its cell reads 0, which is why 3,098 BACKUP reads
   verified.  THE RULE: a fragment carries the transfer's bytes from its own offset on, and no more
   than its blocks hold - min (HM$BCT - F$OFF, F$SCNT * 512).  For a whole-block transfer that is
   F$SCNT * 512 for every fragment, exactly what went out before; for the last fragment of a short
   one it is the short block's own bytes.  A522 prints each fragment the transfer's byte count
   trims; the packet offsets, the last-packet flag and the failure path are unchanged. */
soff = GETL (frb + F_OFF);                              /* this fragment's offset within the transfer */
bct = GETL (hm + HM_BCT);                               /* the transfer's byte count - the command's own */
if (bct > soff)
    bct = bct - soff;                                   /* the transfer's bytes from this fragment's offset on */
else
    bct = 0;
if (bct < (GETB (frb + F_SCNT) * 512))                  /* fewer than the fragment's blocks hold: the short last block */
    sim_debug (DBG_TRC, &kh_dev, "A522: the short last block - FRB %06o at offset %u of %u: %u of its %u bytes go out (HM$RSB %06o)\n",
        frb, (unsigned) soff, (unsigned) GETL (hm + HM_BCT), (unsigned) bct, (unsigned) (GETB (frb + F_SCNT) * 512), GETW (hm + HM_RSB));
else
    bct = GETB (frb + F_SCNT) * 512;                    /* no more than the fragment's blocks hold */
roff = GETL (hm + HM_OFF) + soff;

CI_PUTL (pkt.data, CI_XCTID + 0, con);                  /* local connection ID */
CI_PUTL (pkt.data, CI_XCTID + 4, frb);                  /* local response ID */
CI_PUTL (pkt.data, CI_RBNAM, bnm);                      /* receive buffer name */

/* S39s (gen-478): THE OTHER HALF OF THE RULE ABOVE (kh_receive_data): a SENT-DATA packet
   is a byte range of the FRB too.  The reference build (and this function until now)
   copied up to CI_MAXDAT = 576 bytes out of EACH buffer - 512 bytes of block and 64
   bytes of what follows it in data memory - and advanced the offset by 576, so the host
   received block 1 and then every later block 64 bytes displaced.  The disk side fills
   one buffer per 512-byte block (hsc_ks.c ks_process_frb, the disk read: "for each
   sector: a free buffer; ks_read_lbn (... dma + B_DATA ...)"), so gather each packet
   from the buffers piece by piece: a packet may end inside a block and continue in the
   next one.  The packet's offset (CI_RBOFF), the last-packet flag (CI_LP) and the
   failure path are the reference's lines, unchanged. */
bd = GETP (frb + F_BFHD);                                 /* the FRB's first buffer */
inb = 0;                                                  /* bytes already sent from the current buffer */
if (bd == 0)
    sim_debug (DBG_TRC, &kh_dev, "A518: send data - FRB %06o has no buffers (%u bytes to send)\n",
        frb, (unsigned) bct);
if (ci_check_vc (&kh_unit, pkt.node) != SCPE_OK) {       /* S39am (gen-489): the circuit is gone before this fragment's data
                                                           could go out - it is released now, not when some later circuit
                                                           to that host happens to answer (the 486 film: the dead READ's
                                                           last fragments went out over the NEXT session's circuit and
                                                           were rejected there).  S39ar (gen-490): down the SUCCESS path */
    kh_send_err (hm, SCPE_OK, TRUE);                     /* S39aw (gen-492): HME$VC - the circuit is gone, nothing was attempted */
    kg_route_frb (&kh_unit, kh, frb, TRUE);
    sim_debug (DBG_TRC, &kh_dev, "A526: FRB %06o (HM %06o) for node %d - the circuit is gone before its data could go out: released down the success route\n",
        frb, hm, (int) pkt.node);
    return;
    }
while ((bct != 0) && (bd != 0)) {
    len = (bct > CI_MAXDAT) ? CI_MAXDAT : bct;
    got = 0;                                             /* bytes gathered into this packet */
    while ((got < len) && (bd != 0)) {
        n = 512 - inb;                                   /* what is left of this block */
        if (n > (len - got))
            n = len - got;
        dma = GETW (bd + 002);
        dma = (dma << 6) & DMEMMASK;                     /* data memory address */
        dma = dma + B_DATA;                              /* point to sector data */
        memcpy (&pkt.data[CI_DATA + got], &dmb[dma + inb], n);
        got += n;
        inb += n;
        if (inb >= 512) {
            bd = GETP (bd);                              /* get next buffer descriptor */
            inb = 0;
            }
        }
    if (got < len) {                                     /* fewer buffers than the FRB claims: this is the last packet */
        sim_debug (DBG_TRC, &kh_dev, "A518: send data - FRB %06o ran out of buffers after %u of %u bytes\n",
            frb, (unsigned) got, (unsigned) len);
        len = got;
        pkt.data[CI_FLAGS] |= CI_LP;                     /* last packet */
        }
    pkt.length = len + CI_DATA;
    CI_PUTL (pkt.data, CI_RBOFF, roff);                  /* receive buffer offset */
    if (bct <= CI_MAXDAT)
        pkt.data[CI_FLAGS] |= CI_LP;                     /* last packet */
    r = ci_send (&kh_unit, &pkt);                        /* send to host */
    if (r != SCPE_OK) {
        kh_send_err (hm, r, FALSE);                      /* S39aw (gen-492): A204 - propagate the failure into the HM the FW will read, in the manual's bits */
        sim_printf ("K.ci stalled during SNDDAT operation\n");
        kg_route_frb (&kh_unit, kh, frb, TRUE);           /* S39am (gen-489) / S39ar (gen-490): the fragment is released down the success path */
        sim_debug (DBG_TRC, &kh_dev, "A526: FRB %06o (HM %06o) for node %d - its data could not be sent (%u of its bytes still to go): released down the success route\n",
            frb, hm, (int) pkt.node, (unsigned) bct);
        break;
        }
    roff += len;
    bct -= len;
    }
if (bct == 0) {                                         /* S39am (gen-489): every packet is on the wire - the fragment is the
                                                           port's until its confirmation (kh_cnfrec); a circuit that dies
                                                           before then routes it home (kh_out_home, each breath) */
    if ((pkt.node < CI_MAX_NODES) && (kh_out_n[pkt.node] < KH_OUT_MAX))
        kh_out[pkt.node][kh_out_n[pkt.node]++] = frb;
    else
        sim_debug (DBG_TRC, &kh_dev, "A526: FRB %06o for node %d - the port's list of fragments on the wire is full (%u); it goes unwatched\n",
            frb, (int) pkt.node, (unsigned) ((pkt.node < CI_MAX_NODES) ? kh_out_n[pkt.node] : 0));
    if ((pkt.node < CI_MAX_NODES) && (kh_drop_at != 0) && (kh_out_n[pkt.node] >= kh_drop_at)) {   /* S39an: the armed test - the circuit closes with this many fragments unconfirmed */
        kh_drop_at = 0;                                   /* one shot */
        kh_drop_vc (pkt.node, "SET KH DROPAT: the armed moment");
        }
    }
}

/* Request block data */

void kh_request_data (uint32 frb)
{
uint32 hm, cb, con, bnm, bct, roff, soff;
uint32 kh = kh_dib.cma;
CI_PKT pkt;
t_stat r;

hm = GETP (frb + F_PCTR);                               /* get host message */
cb = GETP (hm + HM_CB);                                 /* get connection block */

kg_print_struct (NULL, &kh_unit, hm, hmxf_stc);
pkt.length = LEN_DATREQ;
pkt.node = GETB (cb + CB_NOD);                          /* dest port */
pkt.path = CI_PATH_AUTO;
pkt.data[CI_OPC] = OPC_DATREQ0;                         /* opcode */
pkt.data[CI_FLAGS] = 0;                                 /* flags */

con = GETL (hm + HM_CON);
bnm = GETL (hm + HM_BNM);
bct = GETB (frb + F_SCNT) * 512;
if (GETL (hm + HM_BCT) < (GETL (frb + F_OFF) + bct))     /* S39ai (gen-485): PRINT-ONLY - the request side of a short last block (a WRITE whose byte count is not whole blocks): the reference's whole-block size stands here until a film shows what the wire wants; kh_send_data's rule is the proven one */
    sim_debug (DBG_TRC, &kh_dev, "A523: DATREQ for a short last block - FRB %06o at offset %u of %u asks for its %u whole bytes (HM$RSB %06o); the whole-block size stands\n",
        frb, (unsigned) GETL (frb + F_OFF), (unsigned) GETL (hm + HM_BCT), (unsigned) bct, GETW (hm + HM_RSB));
roff = GETL (hm + HM_OFF);
soff = GETL (frb + F_OFF) + roff;

CI_PUTL (pkt.data, CI_XCTID + 0, con);                  /* local connection ID */
CI_PUTL (pkt.data, CI_XCTID + 4, frb);                  /* local response ID */
CI_PUTL (pkt.data, CI_REQ_XFRSZ, bct);                  /* total transfer size */
CI_PUTL (pkt.data, CI_REQ_SBNAM, bnm);                  /* send buffer name */
CI_PUTL (pkt.data, CI_REQ_SBOFF, soff);                 /* send buffer offset */
CI_PUTL (pkt.data, CI_REQ_RBNAM, frb);                  /* receive buffer name */
CI_PUTL (pkt.data, CI_REQ_RBOFF, roff);                 /* receive buffer offset */
r = ci_send (&kh_unit, &pkt);
if (r != SCPE_OK)
    sim_printf ("K.ci stalled during DATREQ operation\n");
}

/* Process a fragment request block */

void kh_process_frb (uint32 frb, uint32 *cq)
{
uint32 rte, opc, bd, scnt, i;
uint32 kh = kh_dib.cma;

*cq = 0;
rte = GETP (frb + F_RTE);                               /* get route */
opc = GETB (rte + V_OPCD);                              /* get opcode */
kg_print_struct (NULL, &kh_unit, frb, frb_stc);
if (opc == V_SD)                                        /* send data */
    kh_send_data (frb);
else if (opc == V_RD)                                   /* request data */
    kh_request_data (frb);
else if (opc == 3)                                      /* send data? */
    kh_send_data (frb);
else if (opc == 4) {                                    /* just allocate buffers */
    scnt = GETB (frb + F_SCNT);                         /* sector count */
    for (int i = 0; i < scnt; i++) {
        bd = GETP (kh + KG_FBU);                        /* get a free data memory buffer */
        bd = kg_receive (bd);
        kg_send (frb + F_BFHD, bd);
        kg_route_frb (&kh_unit, kh, frb, TRUE);
        }
    }
else if (opc == 015) {                                  /* A479: THE RESPONSE CLASS - the KMON's
                                                           SHOW ALL query's response (gen-421, dig-scs
                                                           addendum-14).  The A214 dump caught the
                                                           FW's FIRST-EVER response to a console
                                                           query: the frb = all zeros (no forward
                                                           data), the rte = the FW's state tokens
                                                           (rte+0 = 006577 a DQE descriptor, rte+2 =
                                                           100000 the arm token, rte+4/6 = the
                                                           self-test patterns, rte+10 = 144570 a DRR-
                                                           family CM address, rte+12 = 033207 = THE
                                                           COMPLETION DESCRIPTOR -> GETP = the fork-
                                                           block region, rte+16 = 152104).  THE
                                                           CLASS = LEGITIMATE FW MAIL (the query's
                                                           response - the FW answered the KMON and
                                                           our route table predates it).
                                                           A479v2 (gen-433): THE DESCRIPTOR = NOT
                                                           ALWAYS THERE.  The 432 film's sole class-015
                                                           response carried rte = 000000, so
                                                           GETP (rte + 012) read the CM 012 control-
                                                           area cell and delivered to the 155034
                                                           stub - a well nobody waits on.  THE CHAIN
                                                           (count-exact, the 432 film + the corpse):
                                                           the walk staged SRVC = 003207 into CM
                                                           015000 (pc 13200, DBG 52321470 - the sole
                                                           003207 staging; the SRVC = the pointer to
                                                           QUEUE 1 = 015034 = the buffer family, the
                                                           SETSHO data-collection CBs' own pool per
                                                           the A181 queue-family decode), inserted the
                                                           mark 034012, the vec-120 pump took it,
                                                           read the request cell CM 160050 EMPTY
                                                           (DBG 52321498, the cell's whole-film
                                                           biography = 3 events), re-parked
                                                           (15004 = 1), and the waiter slept forever:
                                                           the corpse = 15000 = 003207 + 15004 =
                                                           000001, every later SHOW ALL failed at the
                                                           door, and SETSHO.UTL printed its own
                                                           "Insufficient resources" (0xb7f8, not the
                                                           exec's string) with zero sections.  THE
                                                           FIX = the A181 contract, the code's OWN
                                                           proven form (the wake-pair grammar =
                                                           film-sealed; "the FW's parked task wakes",
                                                           hsc_kh.c's A181/A208h receipt): the
                                                           completion queue = 015000 = THE COMMAND/
                                                           RESPONSE lane = the RSPQ the SERVER-module
                                                           watchdog polls (head 015000 / wthd 015004,
                                                           the attention line = the RSPQ-nonempty
                                                           LEVEL per CI PA 8.2.2).  The descriptor
                                                           class stays for a real rte (the A214-era
                                                           form).  THE FALSIFIABLE (pre-declared both
                                                           ways): POSITIVE = the walk wakes, the
                                                           sections print, the second SHOW ALL stages
                                                           again (a second 003207 write), ILMEMY
                                                           either completes or shows test writes;
                                                           NEGATIVE = the response lands in 015000
                                                           but the walk never wakes = the waiter is
                                                           NOT on queue 0 (the A181 mapping wrong for
                                                           the KMON query - dig the fork-bell phase
                                                           at KMON VA 013242); or the RSPQ insert
                                                           crashes the pump (the mid-EMT class) = the
                                                           insert rides the A255 deferred-breath
                                                           idiom; or the sections print but a LATER
                                                           section starves = the walk = multi-service
                                                           (the SRVC chain 003206 -> 003207) = extend
                                                           the A479 grammar per-route. */
    if (rte != 0) {                                     /* the A214-era descriptor class: the FW's own
                                                           completion descriptor (the gen-421 form, kept) */
        *cq = GETP (rte + 012);                         /* the completion queue = the rte's descriptor */
        sim_debug (DBG_TRC, &kh_dev,
            "A479: response class 015 routed - frb=%06o rte=%06o *cq=%06o\n",
            frb, rte, *cq);
        }
    else {                                              /* the descriptor = absent: the A181 response
                                                           lane = the well the walk's waiter watches */
        *cq = 015000;
        sim_debug (DBG_TRC, &kh_dev,
            "A479v2: response class 015 -> A181 response lane 015000 - frb=%06o rte=%06o\n",
            frb, rte);
        }
    }
else {
    /* A214 RETIRED (sweep): the gen-80 anatomy dump - spent; the
       evidence lives in the ledger and the gen-80 log. */
    for (i = 0; i < 8; i++)
        sim_debug (DBG_TRC, &kh_dev, "  frb+%o = %06o\n", i*2, GETW (frb + i*2));
    for (i = 0; i < 8; i++)
        sim_debug (DBG_TRC, &kh_dev, "  rte+%o = %06o\n", i*2, GETW (rte + i*2));
    sim_printf ("Unknown route opcode for K.ci: %o\n", opc);
    }
}

/* Process resources from a work queue */

t_stat kh_process_queue (uint32 kh, uint32 wq)
{
uint32 cq, rsc, opc, i;

for (i = 0; i < 20; i++) {                              /* process maximum of 20 items */
    if (Q_LOCKED (wq + Q_HEAD))                         /* source queue locked */
        break;
    if (Q_EMPTY (wq + Q_HEAD))                          /* source queue empty */
        break;
    rsc = GETP (wq + Q_HEAD);                           /* get the resource pointer */
    cq = 0;                                             /* A178: never prefill from the CB's
                                                           HM_CQ - it names the FW's own PMEM
                                                           return queue (015034: wrong space,
                                                           wrong owner), and the prefill also
                                                           defeated kh_process_hmb's own
                                                           *cq == 0 defaults for every TX class.
                                                           The callees decide the completion. */

    rsc = kg_receive (wq);                              /* get resource from work queue */
    /* A217: THE RSC SANITY GATE.  Gen 82's SEGFAULT (core dumped):
       with the port mis-homed at cma=2 (inside the KI), the heartbeat
       pulled "work items" from the FW's KI/pattern zone - the last
       pull got rsc=525250, which is the KI SIGNATURE WORD 125252
       GETP-decoded as a pointer (GETP: head value << 2), then decoded
       as a "send message" (opc=030000), and kh_process_hmb deref'd
       the fake HMB's fields -> wild address -> core dump.  Real work
       items live in the FW's data areas (records like 036740, queues
       at 144xxx, the credit blocks); NOTHING valid ever sits in the
       KI/pattern zone (CM < 0o400).  Gate every pull: a resource
       pointer must be nonzero, word-aligned, inside control memory
       (CMEMSIZE = 0o1000000 words), and above the KI/pattern floor.
       A corrupt queue breaks the drain (break, not continue - one
       poisoned head must not spam twenty gated pulls).  This kills
       the wild-deref class at the pull; deeper field derefs of REAL
       CM items stay protected by the dispatcher's known-class switch
       and the A208g dump. */
    if ((rsc == 0) || (rsc & 1) ||
        (rsc < 0400) || (rsc >= CMEMSIZE)) {
        sim_debug (DBG_TRC, &kh_dev,
            "A217: GATED pull q=%06o rsc=%06o (corrupt queue item)\n", wq, rsc);
        break;                                          /* stop draining a poisoned queue */
        }
    /* A211: THE CLASS MASK MUST SEE BIT 15.  The old mask (074000)
       reduced the FW's class-1 work items (LOF = 100000 - bit 15 set,
       the port-command class) to 000000, and they fell into the FRB
       case: kh_process_frb read their route pointer as garbage (the
       gen-77 "Unknown route opcode for K.ci: 0" - the route byte read
       0 from an item that is not an FRB at all), the item was butchered,
       and the FW's vec-134 walk then found the wreckage -> bugcheck
       005301.  The greens never showed this because the FW's class-1
       commands only surface in the re-init era (gens 73+).  The mask
       is now 0174000 so class 100000 decodes as its own case: the
       port-command class.  For this pass it completes through the same
       A181 ceremony as the class-10000 commands (the response lane at
       CM 015000, the done-flag, the splice, the CSR pulse, the wake
       bit) so the FW's parked task wakes and tells us what it does
       with a completed-but-unexecuted command - the next wall names
       the REAL execution (REQID/SNDDG/SNDMSG per the CI Port
       Architecture, OPC at A+12<23:16>). */
    opc = GETW (rsc + HM_LOF) & 0174000;

    switch (opc) {
        case 060000:                                    /* local command */
            cq = GETP (rsc + HM_CQ);                   /* A438: THE ERA'S CQ PREFILL,
                                                           restored for the COMMAND class
                                                           only (gen-363, dig-12).  The era
                                                           (eb6b4c6 kh_process_queue:1088/1095)
                                                           prefilled cq = GETP (rsc + HM_CQ)
                                                           for every record and completed
                                                           every serve with kg_send (cq, rsc).
                                                           The A178 below removed the prefill
                                                           for the RIGHT reason on the TX path
                                                           (the CB's HM_CQ names the FW's PMEM
                                                           return queue 015034 - wrong space,
                                                           wrong owner) but it also beheaded
                                                           the FW's OWN command asks: dig-12
                                                           proved the staging byte-identical
                                                           in both eras (the FW's write
                                                           `0032144 = 006575 at 10232` in BOTH
                                                           films; both corpses hold
                                                           16032144 = 006575; 006575<<2 =
                                                           032764 = the ask's own completion
                                                           queue), and the modern's sole ask
                                                           (DBG 60694010) completed nowhere -
                                                           the asker (the K.ci task, PCB
                                                           031344) parked on 032764 with a
                                                           hard 8s timer (the manual: "did not
                                                           respond within 8 seconds"), read
                                                           it empty, and delivered the 007005
                                                           IOT @010364-010372.  The TX classes
                                                           keep the A178 (their callees set
                                                           *cq); only the command class reads
                                                           the record's own field. */
            kh_local_cmd (rsc, &cq);
            break;
        case 034000:                                    /* send datagram (path A) */
        case 054000:                                    /* send datagram (path B) */
        case 074000:                                    /* send datagram (path auto?) */
        case 030000:                                    /* send message */
        case 020000:                                    /* send SCS message? */
        case 040000:                                    /* send SCS message? */
            cq = GETP (rsc + HM_CQ);                   /* S39l (gen-472, 2026-11-23): THE SEND CLASSES READ THE RECORD'S
                                                           OWN FIELD AGAIN - the reference's rule (eb6b4c6
                                                           kh_process_queue:1088: "cq = GETP (rsc + HM_CQ)" for every
                                                           record, "if (cq) kg_send (cq, rsc)" at the end), which
                                                           A178 removed for the TX classes ("it names the FW's own
                                                           return queue 015034: wrong space, wrong owner") and
                                                           A438 restored for the command class only.  A178's
                                                           premise was an era misread: the field names the queue
                                                           the buffer was LENT FROM.  THE FILM (gen 471, the first
                                                           run with the circuit open and no crash): every send
                                                           completion went to the wrong home or to none -
                                                             the sweep's identification requests (+4 = 003207 =
                                                             CMACTIVE, the K.ci record's own +0o46 cell): sent,
                                                             then filed in the DATAGRAM ring instead of returned
                                                             to the well they were borrowed from;
                                                             the CI manager's CONRSP (HM 037620, +4 = 031106 = the
                                                             K.ci record's event queue): its completion dropped by
                                                             the A471 filter - never posted to the queue the
                                                             firmware's idle loop polls (CIMGR-family pc 111466
                                                             reads every cell of the record, 144404..144426);
                                                             (the ACCEPT_REQ's buffer 040360 carries +4 = 0 and
                                                             HM$CTX = 073513: it stays the port's pending request,
                                                             its response received into it - the reference's rule,
                                                             unchanged here);
                                                             SCSDIR's reply (class 020000, HM 112000): its
                                                             completion dropped outright by the A471 filter - the
                                                             buffer never went home, no small receive buffer was
                                                             reposted, and the VAX's next application message found
                                                             "no suitable buffer" ("No buffer for incoming packet").
                                                           kh_process_hmb's own defaults now apply only where the
                                                           reference meant them: a buffer whose +4 is 0. */
            kh_process_hmb (rsc, &cq);
            break;
        case 000000:                                    /* fragment request block */
        case 004000:
            kh_process_frb (rsc, &cq);
            break;
        case 010000:                                    /* A208h: THE CLASS-10000 COMMAND.
                                                           Gen 65/66: the FW's K.ci driver,
                                                           fully initialized against us
                                                           (KG$VRS=001511, live DRR/FCB/FBU),
                                                           posts EXACTLY ONE work item to the
                                                           3WK (pcs 12246/12254, link 007570 =
                                                           036740>>2): a class-10000 command
                                                           with HM_CQ (+4) = 0 and the MSG
                                                           field (+14) = 13400 (the FW's own
                                                           status stamp from its L7 report
                                                           path).  Our dispatcher shrugged ->
                                                           the FW's 12-second "K.ci did not
                                                           respond" watchdog -> BUGCHECK 40
                                                           ("Software inconsistency!").
                                                           HM_CQ = 0 = QUEUE LITERAL ZERO = the
                                                           command/RESPONSE lane at CM 015000
                                                           (A181's discovery: the FW task parks
                                                           on Q0 there, head = 1 = the wait
                                                           marker).  Complete it with the full
                                                           A181 ceremony: the caller's
                                                           if (cq) block does the done-flag
                                                           (BIS #100 at +4), the kg_send splice,
                                                           the A185 CSR done-pulse, and the
                                                           A186 wake-bit - the parked task wakes,
                                                           reads its completed record, and the
                                                           FW proceeds.  If the command expects
                                                           reply DATA, gen 67's next wall will
                                                           name it (the same method: read the
                                                           consumer, answer the cell). */
            if (GETW (rsc + HM_LOF) == 013400) {
                /* A416: THE HONEST K.ci ANSWER (gen-362, the dig-3 contract).
                   This block is the SHOW CI metrics request: the exec's
                   fulfillment (EXEC 036146-036240) wrote the command word
                   013400 at block+10 (= HM_LOF), posted the token pair
                   007570 = rsc>>2 to the home registry's KG$+4/+6 (CM
                   0144404/0144406, EMT-66), and delivered the block through
                   the inbound queue - which is THIS pull.  THE CONTRACT
                   (dig #3, film-sealed three ways; CM byte = WADR x 4):
                   (1) the exec NEVER reads KG$+4 again after the post - the
                   module consumes; (2) the answer = a 0o240-byte record in
                   the KI answer region (CM 0105000+, 0o50-DW stride) whose
                   FIRST WORD = the next record's DW (0 = a single record),
                   posted as a DW into THE RESPONSE-LANE TOKEN CELL CM 015004
                   (overwriting the exec's parked 0/1 marker); (3) the EMT-40
                   chase copies the record's first word into the lane cell and
                   the wake service writes the answer token into each parked
                   TCB's saved-r0 slot - the sleeper wakes holding the answer;
                   (4) NEVER write CM 015000/015002/015010-015017, never
                   modify the request block.  The old path below (the A225
                   cleanses + the A258 echo posting the REQUEST dw to the
                   lane) is exactly the misroute that starved SETSHO's
                   poller in gen-361: the answer never existed, six retries
                   ran out, K.ci was disabled, and the box bugchecked 24.
                   The A179/A254 bell machinery after the switch rings on our
                   insertion honestly (a real pointer in 015004 satisfies the
                   RQA raise gate).  Payloads: the port's real state per the
                   item-name table; the interior layout per dig #5 (this
                   build = the contract skeleton, film-corrected). */
                static int32 a416_build_gate = 1;       /* A416b/c: RE-ARMED (gen-362k, dig
                                                           #10's spec): the answer build = the
                                                           dig-3 contract (the 0o240-byte records
                                                           in the answer region, first word = the
                                                           next DW, the lane post) + the dig-10
                                                           ordering (the posts = post-enable via
                                                           the A424 gate).  The gen-362e/f
                                                           bulldozer's crime = the PRE-assignment
                                                           era's zero-fill (the A424 gate now
                                                           prevents that era's posts entirely). */
                int tok = rsc >> 2;
                int kg4 = GETW (0144404);
                sim_debug (DBG_TRC, &kh_dev,
                    "A416: request block %06o (token %06o) LOF %06o KG$+4 %06o\n",
                    rsc, tok, GETW (rsc + HM_LOF), kg4);
                if (a416_build_gate) {                  /* A416b/c: THE BUILD + POST - GATED
                                                           (the staging-grammar gate, gen-362b).
                                                           Gen-362's film convicted this block:
                                                           the five-slot zero-fill bulldozed
                                                           THE FW'S OWN LIVE STAGING ARENA
                                                           (CM 0106000+ = the region the FW
                                                           stages its request/answer chain in;
                                                           the dump's window state = the FW
                                                           following ITS OWN pointers through
                                                           our zeros; the exec's pool reads =
                                                           ITS staging values, not test
                                                           patterns).  OWNERSHIP IS DECODED,
                                                           NOT ASSUMED: the staging-grammar dig
                                                           (who builds the chain, the slot
                                                           layout, what the module fills, where
                                                           the item values land) re-arms this.
                                                           The KG$+4 consume = kg_receive's
                                                           dequeue relink itself (the dequeue's
                                                           own housekeeping - the filmed
                                                           "KGWW: 144404 = 000000" triple). */
                    int i;
                    int rec[5];
                    int v0, v1;
                    rec[0] = 021400; rec[1] = 021450; rec[2] = 021520;
                    rec[3] = 021570; rec[4] = 021640;
                    v0 = GETW (kh_dib.cma + KH_NAD);    /* Node Number - our real node */
                    if ((v0 == 0) || (v0 == 0031463) || (v0 == 0146314)) {
                                                            /* A416d: THE IDENTITY GUARD (dig-11
                                                               fix 4): the item value ships as the
                                                               node number - a zero/sentinel KH_NAD
                                                               = the KG structure not staged;
                                                               answer nothing rather than ship
                                                               garbage (the raw node number 2 was
                                                               dig-11's candidate source for the
                                                               open r5=2 question). */
                        sim_debug (DBG_TRC, &kh_dev,
                            "A416d: KH_NAD = %06o not staged - no answer built\n", v0);
                        cq = 0;
                        break;
                        }
                    v1 = 0;
                    for (i = 0; i < 5; i++) {
                        int b = rec[i] * 4;             /* the slot's CM byte base */
                        int w;
                        for (w = 0; w < 0240; w += 2)   /* clear the slot */
                            PUTW (b + w, 0);
                        PUTW (b + 010, v0);            /* the item's 2-word value */
                        PUTW (b + 012, v1);
                        if (i < 4)
                            PUTW (b, rec[i + 1]);       /* the chain link */
                        /* else +0 stays 0 = the last record */
                        PUTW (b + 004, rec[i] + 030); /* C1 = slot+0o140, in DW form */
                        PUTW (b + 0140, 0);            /* C1 link = 0 */
                        PUTW (b + 0142, 0177777);      /* C1 count = never exhausts */
                        PUTW (b + 0102, rec[i] + 031);/* C2 = slot+0o144, in DW form */
                        PUTW (b + 0144, 0);            /* C2 link = 0 */
                        PUTW (b + 0146, 0177777);      /* C2 count */
                        sim_debug (DBG_TRC, &kh_dev,
                            "A416b: record %d at DW %06o: item %06o,%06o C1=%06o C2=%06o\n",
                            i, rec[i], v0, v1, rec[i] + 030, rec[i] + 031);
                        }
                    PUTW (015004, 021400);              /* A416c: the head DW into the lane */
                    sim_debug (DBG_TRC, &kh_dev,
                        "A416c: answer chain posted (head DW 021400 -> cell 015004)\n");
                    /* A430: THE DRR DOOR PUBLISH (gen-362p, dig #12's spec).  The
                       completion protocol's missing step (dig #6 film-sealed:
                       "dequeue, thread, publish the lane, publish KG$+36, set
                       the wake flag" - the FW's own completions do all four).
                       KG$+34/+36 (0144434/0144436) = the DRR response door
                       {head DW, count}: the exec's door-walk polls the pair
                       (film pcs 34264-34272) and the K.ci driver clears it AS
                       A PAIR on consumption (film: 144452/144454 <- 0 at DBG
                       14702829-30).  The Muntz-retired phantom stamped this
                       cell with WRONG values (the staging-arena splices) - the
                       CELL is honest protocol, the values were not; this is
                       the honest restore.  The FW's clear of OUR publish = the
                       success proof.  NEVER touch KG$+0/+2 or 015000/015002
                       (the standing contract). */
                    PUTW (0144434, rec[0]);             /* the door's head DW = the chain head */
                    PUTW (0144436, 000001);             /* the door's count = one response pending */
                    sim_debug (DBG_TRC, &kh_dev,
                        "A430: DRR door publish (head DW %06o, count 1 -> 0144434/0144436)\n",
                        rec[0]);
                    }
                else
                    sim_debug (DBG_TRC, &kh_dev,
                        "A416b: GATED - the staging grammar pending (the arena is the FW's)\n");
                cq = 0;                                 /* the honest path is complete in
                                                           itself: no A258 echo, no A225
                                                           cleanses, no fabricated success */
                break;
                }
            sim_debug (DBG_TRC, &kh_dev,
                "A208h: class-10000 command %06o completed to response lane 015000\n", rsc);
            /* A225 v2: CLEANSE BOTH STAMPS.  Gen 85: v1 cleansed only
               HM_MSG (+0o14 = 036754) but the record's HM_LOF (+0o10 =
               036750) ALSO holds the report's stamp: the birth value
               was LOF=010000 (class 10000) and the report overwrote it
               to 013400 (the class bits + the stamp's low-bit payload
               3400).  Our dispatcher's mask reads the class fine, but
               the woken task reads the FULL word - 13400 != its own
               10000 - and the 40 watchdog fires.  The generic cleanse:
               strip the LOF word to its class bits (074000) = the
               birth value for ANY class, and write the success code
               into the MSG field.  The driver re-tags +10 itself
               (BIC #74000,10(R5); BIS #20200,10(R5)) after the wake. */
            if (!a420_arena (rsc)) {                    /* A420: the cleanse gate - the FW's
                                                           staging-arena records are NEVER
                                                           cleansed (the gen-362b phantom: the
                                                           ceremony's stamps reached the FW's
                                                           registry through the records' own
                                                           field pointers).  The K-Init-era
                                                           records (outside the arena) keep
                                                           the ceremony (the boot path). */
                PUTW (rsc + HM_LOF, GETW (rsc + HM_LOF) & 074000);
                PUTW (rsc + HM_MSG, 1);                     /* the success status, not the stamp */
                /* A225e: LAUNDER THE RECORD'S TAIL.  The A225d dump (gen 87)
                   caught the poison: the record's +24 through +36 held
                   031463 x7 = the CIMGR's INIT PATTERN - the FW zeroed only
                   the record's head (+0..+16) and filled its own fields
                   (+10 LOF, +20/22 the payload ptr/len), leaving the tail
                   cells as pattern leftovers.  The woken task reads them
                   (the +30 = the correlation-id cell per the CB map) and
                   the 40 fires.  Zero the pattern tail at completion. */
                {                                           /* A225e: the tail wash */
                    int w;
                    for (w = 024; w < 040; w += 2)
                        PUTW (rsc + w, 0);                  /* the pattern cells -> 0 */
                    }
                }
            {                                           /* A225d: THE COMPLETION-TIME RECORD
                                                           DUMP - the task still 40s with a
                                                           clean LOF (the gen-86 wake showed
                                                           flg 010000!) and MSG=1, so it reads
                                                           ANOTHER field of the record.  Dump
                                                           all 16 words at the moment the task
                                                           is woken: the exact view the task
                                                           gets, and the next check's target
                                                           names itself. */
                int w;
                for (w = 0; w < 16; w++)
                    sim_debug (DBG_TRC, &kh_dev,
                        "A225d: rec %06o +%02o = %06o\n", rsc, w*2, GETW (rsc + w*2));
                }
            cq = 015000;                                /* the HM_CQ=0 response lane */
            break;
        case 0100000:                                   /* A211: THE CLASS-1 PORT COMMAND.
                                                           The FW's re-init-era work item
                                                           (LOF = 100000): a CI Port
                                                           Architecture CMDQ entry.  Same
                                                           ceremony as class 10000 for now:
                                                           complete to the response lane and
                                                           wake the parked task - its reaction
                                                           names the real execution. */
            sim_debug (DBG_TRC, &kh_dev,
                "A211: class-100000 port command %06o completed to response lane 015000\n", rsc);
            cq = 015000;
            break;
        default:
            {                                          /* A208g: THE UNKNOWN-CLASS HMB DUMP.
                                                           Gen 65: the FW posted a real port
                                                           work item, class 10000 (LOF & 074000)
                                                           - the furthest it has EVER reached:
                                                           its K.ci driver fully initialized
                                                           against us (live control area:
                                                           KG$VRS=001511, DRR 006500/007720,
                                                           FCB/FBU/TMR/DMP all live) - and our
                                                           fake-era dispatcher knew nothing of
                                                           the class, so it shrugged with no
                                                           completion: the FW's 12-second
                                                           "K.ci did not respond" watchdog fired
                                                           BUGCHECK 40 ("Software inconsistency!"
                                                           per CERF's catalogue) -> OCP dump ->
                                                           ROM reboot.  Dump the full HMB on the
                                                           unknown path so the next gen shows
                                                           the FW's exact command (its +4 names
                                                           the operation, its queue words carry
                                                           the arguments) - then implement it. */
            int i;
            sim_printf ("K.ci unknown opcode: %o - HMB %06o dump:\n", opc, rsc);
            for (i = 0; i < 16; i += 4)
                sim_printf ("  %06o+%02o: %06o %06o %06o %06o\n", rsc, i,
                    GETW (rsc + i), GETW (rsc + i + 2),
                    GETW (rsc + i + 4), GETW (rsc + i + 6));
            }
            break;
        }

    extern int32 hsc_preinit;                           /* hsc70_pio.c: 1 until the A415 enable */
    /* A471v2 (gen-436): THE FRB EXEMPTION - the filter's scope = the door's
       MAIL classes; the FRB classes (000000/004000) = the dispatcher's own
       cases (kh_process_frb) = legitimate mail BY CONSTRUCTION.  THE 435
       FILM'S RECEIPT (count-exact, one DBG): the KMON SHOW's response = the
       class-015 fragment at CM 777774 - kh_process_frb routed it (A479v2:
       *cq = 015000, the RSPQ the walk's waiter polls) at DBG 62868370, and
       THIS FILTER ate the same record ONE BREATH LATER ("A471: non-mail
       record 777774, LOF 000000" - a FRAGMENT carries no mail LOF!) =
       dump-and-continue: the A423 ECB publish = 0 fires, the watchdog
       pollers (pcs 142540-570) read 0015004 = 000001 (the park mark) for
       the window's whole tail, the KMON timed out ("Insufficient
       resources"), and the VAX's START stream (==> START dst:2 every ~8s,
       ReproCI_435, 16 PPD sends, ZERO <== answers) went unanswered all run.
       Dana's cache-door hypothesis led the audit here: the door the
       response never reached - and the filter = gen-413 = cut the day the
       jam's shape changed (Dana's "we did something yesterday" = exact).
       THE FALSIFIABLE: the A423 publish fires (its print), the waiter wakes
       (0015004 != 1 in the pollers' reads), the SHOW prints sections. */
    if ((opc != 060000) && (opc != 000000) && (opc != 004000) &&
        ((GETW (rsc + 010) & 000017) != 0012)) {
        /* A471: THE FILTER'S FINAL FORM - CLASS GRAMMAR; THE SCAFFOLD ENDS
           (gen-413, dig-scs addendum-8).  THE THIRD STRIKE DECODED: the 412
           hang = the FW's check (pc 11352, file-synced TAS-locked retry,
           exec_full.bin[11352] = MOV (R1),R0) spinning 5,364,759x on the
           armed cell 015034 = 100000 (pc 12060's lock-class token), waiting
           for the processing of record 0112360 - WHICH THE BAND FILTER
           DROPPED.  THE RECORD'S IDENTITY (the frozen corpse, both examine
           forms): HM$LNK = 0 (the enqueue's zero, the pc 11760 idiom),
           HM$CQ(+4) = 003207 = the response lane's descriptor, HM$LOF(+0o10)
           = 034012 = SEND-DATAGRAM PATH A, LENGTH 10 - THE EXACT FIELD SET
           OF THE FW'S OWN HM BUILDER (the 402-era ELOG walk's builder).  THE
           FW WAS ASKING THE PORT TO SEND A DATAGRAM - the port's core mail,
           eaten by an address-band filter.  THREE STRIKES: gen-362l's
           075100 origin, dig-12's 0321xx asks, this.  THE FINAL FORM: the
           pass test = the record's CLASS (HM$LOF & 074000 == 034000, the
           send class) or the command class (opc 060000, dig-12) - the
           staging-band clause RETIRED.  THE STRIKE-1 HAZARD (pointer-
           following of unknown records -> the 075100 test-region DW
           published as a window ID -> bugcheck 7013) STAYS DEAD without any
           address clause: the else path = THE A208G DUMP-AND-CONTINUE -
           print the full HMB, never follow, never drop into the void (a
           dropped record's completion never comes; the asker spins - THE
           412 LESSON).  Bonus find banked: the two examine forms' divergence
           on 0112360 (E -p = 000000 the CPU/cache path; EX -P = 100000 raw
           storage) = A LIVE LCK-CLASS CLOBBER - the hsc_mem.c:1221 invisible
           write without cache invalidation, the exact hazard that comment
           names - the pre-existing divergence, now witnessed on a corpse. */
        int i;
        sim_debug (DBG_TRC, &kh_dev,
            "A471r: STANDS DOWN - a non-mail record %06o (LOF %06o, len %06o): the dump stays, the completion goes on:\n",
            rsc, GETW (rsc + 010), GETW (rsc + 010) & 000017);
        for (i = 0; i < 16; i += 4)
            sim_debug (DBG_TRC, &kh_dev, "  %06o+%02o: %06o %06o %06o %06o\n", rsc, i,
                GETW (rsc + i), GETW (rsc + i + 2),
                GETW (rsc + i + 4), GETW (rsc + i + 6));
        /* S39l (gen-472, 2026-11-23): A471 STANDS DOWN - the "continue" that stood here
           dropped the record's completion.  The filter (gen-413) was written when the only
           sends in evidence were the sweep's ten-byte identification requests (LOF 034012):
           pass length nibble 12, dump the rest.  Its own note knew the cost - "a dropped
           record's completion never comes; the asker spins - THE 412 LESSON" - and on the
           gen-471 film it struck exactly there: the three SCS sends of the machine's first
           conversation (LOF 030277 x2, 020244) were dumped and never completed, the
           directory task's reply buffer never went home, and the dialog starved after one
           exchange.  The dump stays as a witness; the record flows on to the completion
           its +4 names (the send classes) or its handler's own queue. */
        }
    if (opc == 060000 && cq && !hsc_preinit) {
        /* A438: THE ERA'S COMPLETION for the command class (gen-363) - the
           era's kh_process_queue tail verbatim (`if (cq) kg_send (cq, rsc)`,
           eb6b4c6:1130-1131): every served command record returns to its own
           completion queue.  THE AIM: re-read the record's OWN CQ field here,
           never trust *cq for this class - kh_local_cmd's A181 (*cq = 015000)
           misaimed the first hunch film's completion (rsc 032140 -> 015000 =
           the response lane, the OTHER waiter's food; the asker died at its
           8s park timer exactly - dig-12 T4).  This print = the build
           reporter (its presence in the film proves the build ran; a zero
           with asks present = the wrong binary, per the build-reporter law).
           VERIFIED ON FILM (the v2 worktree run): the asks complete to
           032764, the 32-node stream re-arms (48 asks), the machine idles
           past 7 minutes (ladder 000650, zero SDR-2230), and SETSHO exits
           gracefully ("SETSHO-I Program Exit") - the circle-breaker: the
           completions now speak the consumer's dialect. */
        cq = GETP (rsc + HM_CQ);
        kg_send (cq, rsc);
        sim_debug (DBG_TRC, &kh_dev,
            "A438: era-grammar LCMD completion (rsc %06o -> cq %06o)\n", rsc, cq);
        continue;
        }
    if (cq && !hsc_preinit) {                           /* A424: THE ORDERING GATE (dig #10's
                                                           spec, gen-362k): the module's posts =
                                                           only POST-ENABLE.  The gen-362j
                                                           crash = the ECB/lane publications in
                                                           the PRE-assignment era (the 1.5M-era
                                                           posts hit the CIMGR's connection CB
                                                           in state 0 = the K-INIT's initial
                                                           value; the manager's dispatch asserts
                                                           state 3 = open, else bugcheck 7013
                                                           "inconsistent connection state due to
                                                           a VC closure").  The honest ordering:
                                                           the KI consume -> our identity writes
                                                           -> the FW's validation reads of KG+44
                                                           -> THEN the dialog's posts.  The
                                                           pre-init completions (the loader-era
                                                           records) = logged and dropped. */
        /* A420 FINAL (gen-362i): the completion
                                                           = the protocol for ALL records (dig #6
                                                           film-sealed: dequeue, thread, publish
                                                           the lane, publish KG$+36, set the wake
                                                           flag).  ONLY THE CLEANSES stay gated
                                                           (the record mutations = the
                                                           FW's consumer's job, pcs 14512-14600). */
        /* A438v2 (gen-438): THE ERA'S TAIL, GENERALIZED - the A438's film-verified
           form (the circle-breaker, gen-363: the command class's completions speak
           the consumer's dialect) extended to EVERY cq'd class: the era's
           kh_process_queue tail verbatim (`if (cq) kg_send (cq, rsc)`,
           eb6b4c6:1130-1131).  THE 437 FILM'S RECEIPT (count-exact): the response
           = routed (A479v2, DBG 63622045) + published (A423v2, the SAME DBG) and
           the walk NEVER WOKE - the pollers (pcs 142540-142600, the exec's
           dequeue) read 0015004 = 000001 (the park mark) for EVERY read in the
           whole run (1125+343, zero tickets, the only non-park values = the
           boot-era residue), and the A254's bell = "withheld - RSPQ empty/marked"
           = the A232's removal of the kg_send starved the bell's own
           precondition: the CI PA 8.2.2 = "the attention line is the RSPQ-nonempty
           LEVEL" - no insert = no level = no machinery = no wake = Dana's "show
           ceasing to function after the vax connects" (the response was published
           to OUR ECB invention while the lane's food = the insert).  The A423's
           ECB publish = retired WITH this (the era = the tail; the publish's 69
           fires = the FW's machinery never consumed them - the pollers = the
           lane's real consumer = starved).  KEPT: the A185 pulse, the A254's bell
           (now FED - the lane carries an entry = the level = the attention), the
           A420 stand-down, the A424 ordering gate.  THE FALSIFIABLE: the A254 =
           "bell raised" (the count = the deliveries), the pollers = see tickets
           (0015004 != 000001), the walk wakes, the post-connect SHOW = the
           sections print (the PANE = the arbiter). */
        /* A439 (gen-439): THE FW'S OWN DELIVERY = FILM-SEALED — THE PORT STANDS
           DOWN FOR THE RESPONSE CLASS.  The 438 film's cycle (DBG 47690561-
           47690700, every line raw-verified): the FW's walk staged the delivery
           record's pointer ([015034] ← 177777 = our response record's DW, at pc
           12050 - 015034 = 003207<<2 = the walk's own SRVC-staged destination),
           posted its own ticket pair ([015006] ← 003206 at 12044, [015004] ←
           003206 at 12050), rang its OWN bell (the (INT)-class write [015004] ←
           000001 at 12130 = the CIE ring = the payload under CIE), and the pump
           took the ticket (10222), cleared (10320), relinked (10332), and woke
           the requester's PCB (015040 = 031344) - THE COMPLETE FW-SIDE DELIVERY.
           Our kg_send then ran the item-chain grammar on cq = 015000 = THE
           SRVC/MASK/TICKET STAGING BLOCK (not an item-queue header): head =
           003207 (the walk's SRVC pointer) → the non-empty branch → the tail
           (000000) dereferenced as an item → PUTP(0, itm) = THE KERNEL'S CELL 0
           BULLDOZED ("KGWW: 000000 = 177777", the A451 receipt) and the woken
           POLLER crashed on our empty record (the corpse: "Software
           inconsistency / Process POLLER / Stack 007003 142630 177777").
           The era's route = cq = GETP (rsc + HM_CQ) = 003207 → 015034 = queue 1
           - but the FW ALREADY head-inserted there (the same pc 12050): a
           port-side insert = the duplicate + the tail-deref of the walk's
           staging data = the second bulldozer.  cq == 015000 = the staging
           block = the port stands down: no insert, no ring (the FW = the bell,
           the film-sealed (INT) write).  KEPT: the A185 pulse, the A254's bell
           gate (the diagnostic), the A420 stand-down, the A424 ordering gate.
           THE FALSIFIABLE: the film = NO bulldoze (no KGWW 000000/015002 =
           177777 - guaranteed, zero port writes for the response), the FW's
           cycle = the same raw lines, the walks = alive (the 015036 staging),
           and the corpse's 015002 != 077777.  NEGATIVE (pre-declared): the
           POLLER = the "Software inconsistency" crash = the response's PAYLOAD
           (the frb = EMPTY, rte = 000000) = THE 440-CLASS WALL: the port must
           populate the response's descriptor (the A479 rte form) - the sections
           live behind the payload, not the lane. */
        if (cq != 015000)
            kg_send (cq, rsc);
        /* A232: RECORD + BELL ONLY.  Scout-2's verdict (the exec's trap
           machinery, EXEC.INI 6742-7546/11114-11274/5414/12174-12262):
           the machinery NEVER runs the dispatcher inline by design - it
           defers whenever the fork bookkeeping is honest (the PCB+2
           state 0, or the PCB+4 bit 100 already set, or the fork-cell
           waiter list empty -> the RTI/reschedule paths).  Our
           A183/A184/A186 writes polluted exactly that bookkeeping: the
           wake-bit set on a RUNNING task (the gen-93 A230 trace: +4
           0100 -> 0100!), the phantom splices into queues the machinery
           reads as park state.  EMT 66 = the CM queue-post directive
           (12174-12262) whose bookkeeping assumes a task TCB context -
           the EMT-at-IPL-7 breaks that assumption = bugcheck 40 (the
           MOV #40,R0 family at 33316/33456/33610/33724 = the
           inconsistency-verify sites).  THE MINIMAL PORT: deliver
           completions as RECORD + BELL ONLY - the record's fields are
           ours to fill (the A225 cleanses!); the wake/park/done-flag
           cells belong to the machinery (BIS #100 at 7054, the BIC
           #100 consume at 7526, EMT-2's own post clearing the bit).
           The A184 done-flag write and the kg_send splice are REMOVED;
           so is the A185 CSR pulse that stood after them - it cleared the
           CSR's NMA bit between two firmware instructions and bugchecked
           the HSC (002004): the access clears that bit itself, the port
           never touches it (gen-497, 05795d68).  The bell (A179) rings. */
        sim_debug (DBG_TRC, &kh_dev,
            "A231: NO WAKE-WRITES - the trap machinery owns the wake.  Gen 93: "
            "the A230 trace showed the pcb's +4 wake-bit ALREADY SET (0100 -> "
            "0100 = our repeated A183/A186 wake-writes pollute a RUNNING "
            "task's pcb); the machinery, seeing the bit set but the task not "
            "parked, fell back to running the dispatcher INLINE at IPL 7 "
            "(the report's EMT 66 = the fork-discipline 40).  The exec's "
            "sanctioned flow: the trap machinery itself wakes the parked "
            "task (BIS #100,4(task)) when the bell arrives; our job = the "
            "event delivery (the bell + the attention), NOT the task "
            "management.  The wake-writes are silenced; the FW's own "
            "wake/fork path runs the show.");
        }                                               /* A231: closes the old if (cq == 015000) */
    else if (cq && a420_arena (rsc))
        sim_debug (DBG_TRC, &kh_dev,
            "A420: arena record %06o - the completion ceremony STANDS DOWN (the Muntz cut)\n",
            rsc);
    }                                                   /* the drain loop's close */

if (i > 0) {                                            /* A179: THE COMPLETION BELL.  The K.ci
                                                           is a device: the FW posts CBs, the
                                                           device processes and RAISES ITS
                                                           ATTENTION LINE - that is the entire
                                                           "response" for HM_CQ = 0 commands
                                                           like the VC-closure notification
                                                           (gen 27's bugcheck 007015: "K.ci did
                                                           not respond... within 12 seconds").
                                                           A160's ringback covered received
                                                           frames only; local-command
                                                           completions have been silent since
                                                           Burke wrote them. */
    /* A254: THE BELL FOLLOWS THE RESPONSE QUEUE, NEVER LEADS IT.
       Gen 119/120 (deterministic, twice): ungated by A252, the first
       service breath after the enable completed the ~150-record
       SNDLB mass en masse and rang the attention line at time zero -
       the FW's Kint handler took vector 134 with NO parked waiter
       ("User Pc: 016266 caused by (134) Kint, NULL active"), deref'd
       the NULL task context -> IOT -> SUBSYSTEM EXCEPTION.  The A237
       one-per-wait latch (retired in this cut) had accidentally
       SYNCHRONIZED the bell to the FW's parked-waiter state; the
       manual's own semantics make the synchronization explicit: CI
       Port Architecture 8.2.2, PSR bit <0> RQA - "Response Queue
       Available.  When set, indicates port has inserted an entry on
       an empty Response Queue."  The attention line is the RSPQ-
       nonempty LEVEL, nothing else.  The FW's response lane is queue
       0 of the exec's queue family at CM 015000 (the A181 discovery):
       head cell 015000, wthd/tail cell 015004 - the SERVER-module
       watchdog (pcs 142540-142600) polls 015004 in 5-read bursts
       waiting for it to leave the 000001 armed marker, and the
       exec's dequeue relinks the head (pc 10244, the gen-47 trace).
       Raise the line ONLY while a real entry sits there (non-zero,
       non-marker, non-poison).  THE STALE PREMISES FIXED (gen-362u):
       the A160c drop = RETIRED gen-362d (the wedge fix - the line now
       lives until the take; the FW's dequeue never dropped it), and
       the CIE arm = RETIRED gen-362q (the A243 misread - the phase
       gate replaced it).  Dig C's census (the gen-362t film): 3
       raises / 126 withholds, all 3 = our own wake writes re-read -
       see the A434 gate below. */
    {
    extern int32 hsc_preinit;                           /* hsc70_pio.c: 1 until the A415 enable - the A434 gate's phase */
    uint32 rq_head = GETW (015000);                     /* A181: the RSPQ head cell */
    uint32 rq_wthd = GETW (015004);                     /* A181: the RSPQ wthd cell (1 = the parked-wait marker) */
    if (hsc_preinit &&                                  /* A434 REINSTATED (gen-362w, dig F): the raise = pre-enable
                                                           only - post-enable the port's bell = SILENT.  THE ARC:
                                                           born gen-362u (the hollow-ring silence) -> retired
                                                           gen-362v ("the payload makes the rings honest") ->
                                                           REINSTATED on dig F's decode: the payload was never
                                                           the problem - THE DELIVERY IS.  All four K vectors
                                                           (120/124/130/134) = the 001066 bed = console
                                                           case-folding code (the A208b dump, count-exact);
                                                           the exec = ZERO writers of the vector cells (only
                                                           the crash classifiers CMP @#CRASHCODE,#134 at
                                                           36416/36622); the shipped K-int handler at 010510 =
                                                           NEVER ENTERED in any filmed era.  Every post-enable
                                                           take = the bed executing with the FW's register
                                                           values = the crash class; the fatal = THE MID-EMT
                                                           LOTTERY: the BR7 take and the EMT dispatch share
                                                           ONE DBG count (362v: vec=30 pc_was=36224 + vec=134
                                                           pc_was=10720, both DBG 24848975) - the take wins
                                                           the race at the EMT-dispatch boundary (10720 = the
                                                           dispatcher entry, JMP @7522(R2), not the handler).
                                                           The 362t "long spin" = ABSENT on film (the door
                                                           head CM 144404 read 000000 at every serve; the
                                                           EMT-66 = self-completing whenever the head !=
                                                           0100000).  The honest attention channel = the
                                                           INTVECTAB flag cells (the pass's polls at 27040/
                                                           27054 = the 362x gen's work); the wakes = the
                                                           mirror-write path and LIVE (the 362u proof: the
                                                           mirror carried the boot).  The 362u film = the
                                                           silence livable: the machine ran to the dialog era.
                                                           The A433 stale-latch clear = KEPT (the boot's
                                                           residue = real). */
        (((rq_head != 0) && (rq_head != 1) &&
          (rq_head != 0031463) && (rq_head != 0146314)) ||
         ((rq_wthd != 0) && (rq_wthd != 1) &&
          (rq_wthd != 0031463) && (rq_wthd != 0146314)))) {
        /* A255: THE LOOP LATENCY - the ringback DEFERRED one service breath.
         Gen 120's time-zero crash (the A254 proved the COMPLETION bell
         innocent - zero raised!): the ASSASSIN = THIS ringback: our own
         self-STACK, echoed by the UDP multicast IN THE SAME DEBUG TICK
         (CIHDR-TX 18024435 -> CIHDR-RX 18024435!), the A244 raised
         INT_KCI while the FW = fresh off its enable handshake with NO
         TASK CONTEXT ("User Pc: 016266 caused by (134) Kint, NULL
         active, up 00:00:00.00") -> the handler derefs the NULL
         context -> IOT -> the deterministic death.  A REAL CI loop
         takes real TIME - the 8-second path check EXISTS because the
         turnaround is physical - our UDP echo returns the same tick
         it is sent, landing the response BEFORE the FW can even park
         its waiter.  THE FIX = the honest hardware latency: a frame
         arriving this breath is NOT delivered until the NEXT service
         breath - one heartbeat of loop time - so the FW's park (its
         own instruction stream, orders faster than our 25000-instr
         tick) ALWAYS beats the echo, the handler ALWAYS has its
         parked context, and the whole time-zero class dies by
         construction.  The packet PROCESSES inline (the delivery
         machinery runs NOW); only the INTERRUPT waits (pre-enable
         only now - the A434 gate; the CIE gate = the retired A243
         misread, gen-362q; the A160c drop = retired gen-362d, the
         line lives until the take). */
      kh_rbdelay = 1;                           /* A255: the deferred ring - next breath */
        sim_debug (DBG_TRC, &kh_dev,
            "A254: bell raised - RSPQ carries an entry (head %06o, wthd %06o), %d completion(s), queue %06o\n",
            rq_head, rq_wthd, i, wq);
        }
    else
        sim_debug (DBG_TRC, &kh_dev,
            "A254: bell withheld - RSPQ empty/marked (head %06o, wthd %06o), %d completion(s), queue %06o\n",
            rq_head, rq_wthd, i, wq);
    }
    {                                                  /* A208c: THE IPL PROBE.  Gen 56's
                                                         verdict: the K vectors ARE
                                                         installed (120-134 all ->
                                                         001066/PSW 340, the exec's
                                                         Control-Bus dispatcher), but
                                                         the FW takes NO interrupt at
                                                         runtime - not ours (the BR7
                                                         bell, 216x), not even the
                                                         clock handler (pc 16276 = 0
                                                         hits in the whole gen-55/56
                                                         trace).  The notes: the FW's
                                                         port-event poll loop (the hot
                                                         34264/34270 family) runs at
                                                         MOVB #340 = PRIORITY 7 -
                                                         at ipl 7 NOTHING can preempt.
                                                         Print the CPU's current
                                                         priority (the global ipl,
                                                         pdp11_cpu.c) at every
                                                         completion bell: ipl=7 =>
                                                         the FW is deaf BY STATE
                                                         (find who leaves it at 340);
                                                         ipl<7 => the bells are being
                                                         lost elsewhere and the take
                                                         trace (hsc_io.c get_vector)
                                                         will say where. */
    extern int32 ipl;
    sim_debug (DBG_TRC, &kh_dev, "A208c: bell at ipl=%d\n", ipl);
    }
    {                                                  /* A208b: ONE-SHOT K-VECTOR DUMP.
                                                         The gen-55 census: our kh rang
                                                         int_req[7] (vector 134) 216 times;
                                                         the FW showed ZERO runtime K
                                                         status reads (its Control-Bus
                                                         dispatcher's first move) - the
                                                         134s are either never taken or
                                                         land on an uninstalled vector.
                                                         Dump the four Control-Bus vector
                                                         cells (PM 120-137, PC/PSW pairs)
                                                         once, at the first completion
                                                         bell: a real handler PC at 134
                                                         vs zero/garbage settles it.
                                                         PReadW = the physical word read
                                                         (pdp11_cpu.c). */
    static int a208b_dumped = 0;
    extern int32 PReadW (int32 addr);
    if (!a208b_dumped) {
        a208b_dumped = 1;
        sim_debug (DBG_TRC, &kh_dev,
            "A208b: K vectors: 120:%06o/%06o 124:%06o/%06o 130:%06o/%06o 134:%06o/%06o\n",
            PReadW (0120), PReadW (0122), PReadW (0124), PReadW (0126),
            PReadW (0130), PReadW (0132), PReadW (0134), PReadW (0136));
        }
    }
    }
return SCPE_OK;
}

t_stat kh_svc (UNIT *uptr)
{
uint32 kh = kh_dib.cma;
CI_PKT pkt;
t_stat r;

/* A384 v3 (gen-328): RE-ARM FIRST - THE HOOK OF THE WHOLE ARC.  The
   gen-324/327 films: "heart armed" at ~DBG 3.7M and then ZERO census
   lines ever (1-in-1000 prints; a sustained 300-heart reaches the
   fork with ~45 prints) - THE SERVICE DIED AFTER ITS FIRST BREATH.
   Cause: BOTH self re-arms (the A209 v2 25000 at the tail, and the
   A384 heart after it) are unreachable on kh_svc's early-return
   paths (the kh_process_queue error returns mid-body) - breath #1
   hit one and the service never rescheduled itself again.  In the
   camera era this was INVISIBLE: every side-effectful camera read
   pulsed kg_poll -> kh_poll -> sim_activate_abs, an EXTERNAL
   pacemaker reviving the corpse hundreds of times a second - the
   de-Heisenberg (A383) unplugged it and the port flatlined at boot.
   THE REACTIVE-PORT DIAGNOSIS, CORRECT AT THE CODE LEVEL: the sim's
   port service only ran when read.  The fix is the SIMH idiom: arm
   the next breath at ENTRY, before any work can fail.  During
   pre-init (hsc_preinit, homed) the cadence = the WCS poll loop's
   (KH_HEART_TICK); after the enable = the card-proper KH_SVC_TICK.
   Census: 1-in-1000 prints so the tick count is ALWAYS on film. */
{
extern int32 hsc_preinit;                            /* hsc70_pio.c: 1 until the enable */
static uint32 heart_n = 0;
heart_n++;
sim_debug ((hsc_preinit || ((heart_n % (25000 / KH_SVC_TICK)) == 0)) ? DBG_TRC : 0, &kh_dev,    /* S39aj (gen-486): the census keeps its density - one post-enable row per 25,000 ticks, whatever the breath */
                                                          /* A384 v3c (gen-331): THE PHASE-BLIND
                                                          CENSUS.  The 330 gate audit (Dana's
                                                          steer): the v3b print lived INSIDE
                                                          the preinit branch - the enable
                                                          boundary (the A361 consume, DBG
                                                          14,683,745 in 330) BLINDED the
                                                          instrument 150 counts after the last
                                                          breath it ever printed (n=451 at
                                                          14,683,595), and the whole
                                                          ceremony/death era had ZERO breath
                                                          proofs (every kh print there is
                                                          synchronous-with-FW-writes: the
                                                          KGWW/A235/A385-at-37130 lines).  The
                                                          instrument-must-fire law: the census
                                                          must observe the phase it watches -
                                                          print EVERY breath with its phase;
                                                          ~450 post-boundary lines at the
                                                          25000 cadence is fine. */
    "A384v3: heart n=%u preinit=%d\n", heart_n, hsc_preinit);
if (hsc_preinit && (kh_dib.cma != 0))
    sim_activate_abs (uptr, KH_HEART_TICK);          /* RE-ARM FIRST - the honest heart */
else
    sim_activate_abs (uptr, KH_SVC_TICK);            /* the card-proper cadence */
}

/* S39bj (gen-496): THE FIRMWARE'S LOCK ON THE FREE-BUFFER QUEUE IS A WAIT - see kg_q_locked (hsc_kg.c).
   Two lanes of this breath take from that queue: the work queues' records (the opc-4 'allocate
   buffers' station chains what kg_receive hands it, a null included) and the receive loop (a WRITE's
   data lands in one free buffer per block: 'A518: data in - no free buffer for block N (bytes
   dropped)').  A take that meets the firmware's lock marker returns 0, and both lanes took 0 for an
   answer - kit 495t2 filmed the disk port's twin of it losing a READ whole.  Now: post-enable, with a
   home, a locked free-buffer queue ends this breath here - the breath is already armed above (the A384
   law), so the next one (KH_SVC_TICK) finds the firmware long out of the queue and does all the work:
   the records stay on the work queues, the packets stay on the CI layer's receive queue.  The always-
   run zones below (kh_out_home, the identify cycle, the window contracts) lose one breath, and only
   ever while the firmware is in the free queue - which it touches only inside disk transfers, never
   during the boot rituals those zones serve. */
{
extern int32 hsc_preinit;                            /* hsc70_pio.c: 1 until the enable */
uint32 fbq = GETP (kh + KG_FBU);                     /* the free data-memory-buffer queue */
if (!hsc_preinit && (kh_dib.cma != 0) && kg_q_locked (fbq)) {
    sim_debug (DBG_TRC, &kh_dev,
        "A530: the free-buffer queue %06o is locked - the firmware is in it; the K.ci leaves this breath's records and packets queued and looks again in %d\n",
        fbq, (int) KH_SVC_TICK);
    return SCPE_OK;
    }
}

/* S39am (gen-489): THE DEAD CIRCUIT'S FRAGMENTS COME HOME - each breath, before any work: a node whose circuit
   is gone (ci_check_vc; the CI layer closes the port's side when the host's socket closes, when the host
   resets its port) gets every fragment of its own still on the wire routed home by the route's error
   destination.  Post re-arm (the A384 lesson), pre-init exempt (no circuits then). */
extern int32 hsc_preinit;                            /* hsc70_pio.c: 1 until the enable */
if (!hsc_preinit && (kh_dib.cma != 0)) {
    for (uint32 n = 0; n < CI_MAX_NODES; n++) {
        if ((kh_out_n[n] != 0) && (ci_check_vc (&kh_unit, (uint8) n) != SCPE_OK))
            kh_out_home (n, "the CI layer closed it");
        }
    }

kh_announce_check ();                                /* A460: the port's identify cycle - post re-arm, the always-run zone (the A384 lesson) */

/* A389 (gen-331): THE PATH-STATUS MAIL DELIVERY - the window contract,
   written by the patient.  The gen-330 film + the CIMGR static (VA
   037104-037312, hand-decoded from the image): after the loopback
   completes, the FW binds window reg 3 <- 031100 (the pair3 base),
   runs the ritual (lock / NEG-BVS spin / restore / CLR-unlock - THE
   SPIN THAT GEN-317 GROUND IN FOREVER FELL THROUGH IN 330: 1,329
   lock rounds vs 22M, because A358-raw un-doubled the FW's own
   locked reads; the "write-through fix" wall was our camera's
   artifact all along), chains the 1424xx next-pointers, waits
   12 x SOB(010740) NOP pairs ~51.5K counts (THE GEN-321 DEADLINE,
   NAMED), then checks ONE cell: CMP #177777,000164(R4) = CM 0144564
   (window va 163564).  Still -1 ("no mail", planted by the FW
   itself at 037056 during the completed emit; the old NOTES:731 saw
   this cell = 177777 in the diagnostic era) -> R0=1, EMT 74 ->
   PIOCSR 100010 -> KINI 0 -> ROM ERRDISP -> blink (the gen-330
   death, filmed at DBG 26.01M).  The manual's 8-second PATH-STATUS
   timeout shape = the deadline.  THE PORT OWES THE MAIL: the real
   K.ci's DMA engine delivers completions THROUGH the windows
   (hsc70_pio.c's own confession), and our port side has never done
   it.  THE DELIVERY: on each service breath, post-enable, once the
   loopback answer has reached its completed value, if the FW's bus
   cycle is not armed (no LCK/CIE/NMA) and the mail slot still holds
   the no-mail marker, write the status through hsc_WrMemW = A REAL
   CONTROL-BUS WRITE CYCLE (the CADR diary the FW's WBUSR barrier
   reads - NOT a raw PUTW; the port works ON STAGE now).  Idempotent
   + self-disarming (fires only while the cell holds 177777). */
{
extern int32 hsc_preinit;                            /* hsc70_pio.c (the arm block above
                                                        scopes its own copy; this block
                                                        needs its own) */
extern int32 hsc_ki_answer;                          /* hsc70_pio.c: 0111 -> 1 at the
                                                        completed (2nd) KSEL consume */
extern int32 PCSR;                                   /* hsc_mem.c: the PIO CSR */
if (!hsc_preinit && (kh_dib.cma != 0) && (hsc_ki_answer == 1)) {
    uint32 mailpa = 016000000 + kh_dib.cma + 0164;   /* CM 0144564 = pair3 + 0164 */
    if (!(PCSR & (PCSR_LCK | PCSR_CIE | PCSR_NMA)) &&
        (hsc_rawwin_rd (mailpa) == 0177777)) {
        hsc_WrMemW (mailpa, hsc_ki_answer);          /* the bus-visible delivery */
        hsc_cch_inval (mailpa);                      /* A385v2-sweep (gen-434): the A345 idiom completed
                                                        (the sweep's rank 4 one-shot, dormant in 433) */
        sim_debug (DBG_TRC, &kh_dev,
            "A389: path-status mail delivered pa=%o = %o\n",
            mailpa, hsc_ki_answer);
        }
    }
}

/* A390 (gen-332): THE VERSION DELIVERY - KG$VRS, the second ask.  The
   gen-331 film: the FW's check-time sequence = read the mail (= 1,
   A389's delivery - PASSED) then IMMEDIATELY read the version bytes
   at pair3+0o44/0o45 (CM 0144444/5) = 0/0, then JSR the CIMGR
   validator at VA 041650 (hand-decoded): CMPB #2 against the HIGH
   byte (BNE fail) + the LOW byte range-checked [0o45,0o54) - fail =
   C-set -> the caller's BCS 037304 -> MOV #1,R0 / EMT 74 -> CSR
   100000 (the PLAIN shutdown - a different, later path than 330's
   100010) -> KINI 0 -> ROM ERRDISP -> blink at ~24.92M.  WHY 0/0:
   our homing's identity PUTW fired ONCE at DBG 2.59M (KGWW: 144444 =
   001511 = DS3/MC73, the fallback-era value) and the FW's structure
   build ZEROED the block at 14.69M (CWIN wr pa=16144440-46 = 0, on
   film); homings #2/#3 never re-wrote it (the identity block runs
   only at the first homing) - the cells sat 0, waiting for the port.
   THE VALUE: the validator = (node<<8) | MC with the node byte == 2
   (our ci_get_node() = 2 - the DS the FW demands, and the same 2 the
   homing writes to KH$NAD) and MC in [0o45,0o54) = the K.ci
   microcode revision family; the true KCIFC2 revision is uncarved
   (the .WCS = raw microwords, no version string), so MC = 0o50
   mid-range, FALSIFIABLE (a downstream cross-check would name the
   true demand).  THE DELIVERY: the A389 class - on each post-enable
   breath, bus-not-armed, if the version word still reads 0 (the FW's
   fresh structure), write (2<<8)|0o50 via hsc_WrMemW = on-stage,
   bank-aware, diary-visible - the port filling in its own identity
   form the moment the FW hands it over.  Idempotent + self-disarming
   (fires only while the word is 0). */

/* A410: THE TERMINATOR/IDENTITY CELL (gen-354, Dana's call - the A402
   spike reborn in the working era: "maybe we now need to do *that*").
   ONE VALUE, THREE PROTOCOLS: CM 0o144750 = KH+0o350 = (1) the
   loader's expected CI-microcode CHECKSUM constant (0o74017), (2) the
   cell SUBLBI planted at 26.995M in the old boots and the FW polled
   3x - never answered by our port (the A403 audit's rank-2 mirror
   protocol), (3) THE POOL WALK'S ODD TERMINATOR - the arena's
   end-stop.  The gen-353 verdict made it load-bearing: with the A303
   shadow retired, the FW's own mem-test fills the arena with 0o31463
   markers; the boot runs deeper than any generation (61M+, new
   display phases 2040/377, no crash) and LIVES the pool walk into a
   livelock - the walk's six reads of 0o144750 all got the marker
   (0o31463 points to the self-referential desert), because SUBLBI's
   plant never happened in the diverged boot.  THE PORT PRESENTS ITS
   OWN CELL: post-enable, on the A390 breath, self-disarming (fires
   only while the cell = 0 or the residue markers - never over a
   FW-written value), on-stage and diary-visible.  The walk gets its
   terminator; the checksum question gets its answer; the mirror
   protocol completes - one write, in the grammar the FW itself
   defined.  The A402-era "harder fall" context is gone: the A392
   spurious force-int is retired (A400) and the system now works
   through its middle era. */
{
extern int32 hsc_preinit;                            /* hsc70_pio.c: 1 until the enable */
extern int32 PCSR;                                   /* hsc_mem.c: the PIO CSR */
if (!hsc_preinit && (kh_dib.cma != 0)) {
    uint32 terpa = 016000000 + kh_dib.cma + 0350;    /* CM 0144750 = KH + 0350 */
    uint32 cur = hsc_rawwin_rd (terpa);
    if (!(PCSR & (PCSR_LCK | PCSR_CIE | PCSR_NMA)) &&
        ((cur == 0) || (cur == 031463) || (cur == 0146314))) {
        hsc_WrMemW (terpa, 074017);                  /* the checksum/identity/terminator */
        hsc_cch_inval (terpa);                       /* A385v2-sweep (gen-434): the A345 idiom completed
                                                        (the sweep's rank 2 one-shot, latent) */
        sim_debug (DBG_TRC, &kh_dev,
            "A410: terminator/identity presented pa=%o = 74017 (was %o)\n",
            terpa, cur);
        }
    }
}

/* A485 RETIRED (gen-437): THE SEED = THE MISREAD - REVERTED ENTIRELY (the
   adapter-honesty law: revert wrong-target cuts, never leave them parked).
   THE 436 FILM'S VERDICT (count-exact): the seed fired ONCE (DBG 14719607,
   "CBPOOL pa=26246 was 3201 -> 54020") and the port's whole delivery
   machinery DIED POST-SEED - the pump's vec-120 takes = 1 (the lone take at
   11432869 = PRE-seed), the A462 rings / A469 / A470 / A475 / A483 item
   posts = ALL ZERO (435: 18/18/21), the pollers = read 000001 forever, and
   the idle machine hung "SETSHO-I Waiting on Disk processing..." BEFORE the
   VAX was even online.  THE PREMISE WAS THE MISREAD: the "+3 token table"
   (003201/003204/003207/003212 at 026246+) = x4 = 015004/015010/015014/
   015020 = THE QUEUE REGISTRY - each entry = a queue's own WTHD-cell
   pointer, stride 4, starting AT THE DOOR (003201 = the door's own token,
   this comment's own words) - NOT a free-list, NOT a dry well.  CBPOOL =
   the queue-walk's STARTING POINTER; "the refill = 003201 19x/22x" = the
   walk beginning at the door every breath = THE NORMAL SHAPE, not "no
   buffer".  The seed redirected the walk onto synthetic all-zero records =
   every CB allocation consumed garbage = the staging guards never
   satisfied = the posts = 0 = the pump never rung.  Dana's "we've
   re-introduced the Waiting-on-Disk bug" = the seed (yesterday's cut, the
   scaffold law's newest graduate: born of an interpretation, the
   falsifiable's pre-declared negative branch = "the CBPOOL = the wrong
   cell" = CONFIRMED, with pollution attached).  KEPT: the A471v2 frb
   exemption + the A423v2 A345 idiom (the 50 ECB publishes at 23.3M-46.1M =
   the deliveries WORKING, now actually visible to the FW's cached reads).
   THE 437 = the restored world = the real test of the delivery ladder. */

/* A255: THE DEFERRED RING - the previous breath's arrived frame(s)
   raise the line NOW (one heartbeat of loop latency).  This fires
   BEFORE this breath's own RX processing, so a frame's delivery-to-
   interrupt path = exactly one full service tick - the FW's park
   (its own fast stream) runs inside that window.  CIE-gated
   (A243); dropped by the FW's service read (A160c). */
if (kh_rbdelay) {
    int_req[7] |= INT_KCI;                     /* A160b: the K.ci's own level-7 line */
    sim_debug (DBG_TRC, &kh_dev, "A255: deferred ring - the loop latency elapsed\n");
    kh_rbdelay = 0;
    }

/* A252: THE A241 GATE DEMOLISHED - the heartbeat's FW-side work runs
   EVERY service breath.  The A241 invitation gate (the FW-side work
   only after the A182 WADR7 165xxx "I've posted" latch) was an
   over-correction of the gen-99/100 race era: the gen-118 fresh-eyes
   verdict - the FW posts its path-status query + the SNDLB series
   into the 2WK (the TAIL advances while the HEAD stays frozen!) and
   parks on the response lane; our port's service turns never came
   because the maintenance-era FW writes its request pointers to
   WADR0-6, not WADR7 - the invitation NEVER latches - the port
   idles for ~45M ticks - the 8-second timer expires - the honest
   007005.  The CI Port Architecture's own state machine: the
   ENABLED port's standing job = processing its command queues (the
   WCS poll loop IS that).  The wake/park bookkeeping = the FW's
   (A232); the queue service = the port's (A250's enable = the only
   gate).  The bell follows the response queue state (the A254
   raise gate); the CIE stays the bell's delivery gate (A243/A244). */
{                                                       /* A209 v2: THE PERSISTENT KI CONSUME -
                                                           the heartbeat watches for FRESH KIs.
                                                           Gen 74 locked the FW's re-init
                                                           protocol: the KI handshake is NOT
                                                           one-shot - the FW REBUILDS the KI
                                                           (sig 125252/052525, KIA=2, CHK=1,
                                                           +0o70=100000) ~9 times across its
                                                           init cascade, and after EACH rebuild
                                                           it polls KI+4 (pc 40430: ~5 reads per
                                                           pass, ~35 total) waiting for the K's
                                                           consume (the KIA negated).  Our
                                                           kh_init consume fired once, mid-
                                                           cascade (FW pc 40376), and the FW's
                                                           NEXT rebuild pass ERASED it (+4 = 2
                                                           rewritten) - the FW then starved:
                                                           poll, rebuild, poll... retry budget
                                                           exhausted -> bugcheck 005301 (the
                                                           25734/25742 dump path).  Real
                                                           K-microcode watches CM for the KI
                                                           signature as part of its own loop;
                                                           so does the heartbeat now: any KI
                                                           slot (ki 0..0o22 step 2) with the
                                                           signature, a POSITIVE KIA (uncon-
                                                           sumed), and CHK == KIA-1 gets
                                                           consumed on the spot.  The consume
                                                           write itself is the handshake; the
                                                           full bring-up (head-init, NAD, VRS,
                                                           heartbeat, rx) re-runs only when the
                                                           KG base CHANGES (a true reassignment)
                                                           or on the very first consume - a
                                                           same-base re-consume leaves the
                                                           queues alone (the FW may have posted
                                                           into them since).  A consumed KI
                                                           (negative KIA) is skipped, so the
                                                           diagnostic-era KI at ki=4 self-guards
                                                           and the FW's own rebuild passes (which
                                                           write a positive KIA) always find us
                                                           ready within one tick (25000
                                                           instructions - well inside the FW's
                                                           poll window). */
    uint32 ki, kia;
    for (ki = 0; ki < 024; ki += 2) {                   /* the KI slots the FW uses */
        if ((GETW (ki) == 0125252) && (GETW (ki + 2) == 052525)) {
            kia = GETW (ki + KI_KIA);                   /* the KG offset - positive = unconsumed */
            /* A218: CONSUME ANY VALID FRESH KI; REHOME ONLY SANE BASES.
               A216's edit folded the >= 020000 test into the consume
               gate, which STOPPED the heartbeat from consuming the
               ki=0 token KI (KIA=2) entirely - but gens 74-76 proved
               the FW POLLS the token KI's KIA waiting for our -2 (the
               35-read starvation = the handshake's retry budget).  The
               handshake and the rehome are SEPARATE decisions:
               (1) the consume fires for any KI with a positive KIA
               and a consistent CHK - token or real; (2) the rehome
               (the full bring-up) fires only when the KI names a KG
               base big enough to be one (KIA >= 020000 -> base >=
               0100000).  Consumed KIs (negative KIA) skip both. */
            if ((kia > 0) && (kia < 0200000) &&         /* any fresh, unconsumed KI
                                                           (negative = consumed; the
                                                           < 0200000 guard keeps a
                                                           bogus high KIA from the
                                                           rehome arithmetic below) */
                ((GETW (ki + KI_CHK) == (kia - 1)) ||   /* the check value guards the pair */
                 /* A275: THE REBUILT-FORM HANDSHAKE.  The FW's later rebuilds
                    change the CHK convention: the frozen KI@4 carries
                    (KIA=144570, CHK=033207) - the KIA names a K-region
                    pointer, the CHK names the descriptor-arena (the same
                    033xxx the FW's window table targets) - CHK != KIA-1 BY
                    DESIGN, and the FW still polls the KIA cell for the
                    negation (its handshake contract, unchanged).  Our old
                    guard rejected the rebuilt form forever: the handshake
                    starved, and the FW's SDI-era dispatch degraded to
                    handing the UN-ACKED TOKEN (KIA=2) to the task (the
                    A271 ledger's r4=2 at the fatal RTI!), whose walk then
                    probed from R4=2, wrapped into the I/O-page top, and
                    hit the arbiter's repeat-violation on the boot-seeded
                    record (PA 26726 = 177774) - THE CRASH WALL.  The
                    rebuilt form: a KIA in the K-region range with a CHK
                    naming a real low-CM structure.  The consume = the ack
                    ONLY - no rehome (A269 stands: the KG base never moves). */
                 ((kia >= 0140000) && (kia < 0170000) &&
                  (GETW (ki + KI_CHK) >= 010000) && (GETW (ki + KI_CHK) < 040000)))) {
                if (kh_ki_ack)                         /* A276: THE ACK TOGGLE - the
                                                          "should we touch the pool at
                                                          all" A/B.  Gen 150: 1334 acks
                                                          into CM 010, t=17.6M to 50.8M
                                                          (the crash tail), never converging.
                                                          OFF = the FW starves (the
                                                          005301-class = keep it) or the
                                                          wall shifts (the touch = a live
                                                          variable) or nothing (the token-
                                                          gift = the FW's own bookkeeping). */
                    PUTW (ki + KI_KIA, -kia);          /* THE CONSUME - what the FW polls for */
                /* A210: ONLY A SANE KG BASE REASSIGNS THE PORT.  Gen 76:
                   the FW's re-init KI carries KIA=2 -> 2<<2 = CM 8, which
                   is NOT a KG base (a KG spans thousands of bytes; CM 8
                   sits inside the KI/pattern zone).  The greens prove the
                   real geometry: the diagnostic-era KG stayed at 144xxx
                   while the FW ran its whole init cascade, and the FW's
                   builder (pc 144414) writes its 0o26-strided descriptor
                   table across the LOW CM (targets 0/704/1670/2670/3670
                   in the greens) - our A209 v2 reassignment moved the
                   port's cma to 8 and put KH$NAD (0o164) and KG$VRS (0o44)
                   straight INTO that table's stride (3+26n passes both!),
                   corrupting it: the builder stalled at entry 4 (CM 0 =
                   105 via collapsed targets) and the FW's validator (pc
                   27074) read the wreckage -> bugcheck 005301 again.
                   The consume is the handshake; the KG base moves only
                   when the KI names a base big enough to be one.  A218:
                   the rehome gate now carries the >= 020000 KIA floor
                   itself (a token KIA=2 lands here and is rejected
                   BEFORE the base test - the consume already fired). */
                /* A269: THE REHOME IS JETTISONED (Kyle's call - "another
                   scaffold causing a pressure point").  The greens proved
                   the KG base NEVER moves (the diagnostic-era KG stayed
                   at 144xxx through the FW's whole init cascade), so a
                   legitimate reassignment has never been observed - the
                   rehome is a standing corruption risk (A209 v2's cma=8
                   moved KH$NAD/KG$VRS into the FW builder's stride and
                   bugchecked 005301; only the A210/A218 gates kept it
                   leashed).  The heartbeat keeps ONLY the consume (the
                   handshake the FW polls for).  If the FW ever genuinely
                   reassigns the KG base, the logs will show an unconsumed
                   KI polling loop and we revisit with evidence. */
                }
            }
        }
    }

extern int32 hsc_preinit;                               /* A384: the phase flag (hsc70_pio.c) */

sim_activate_abs (uptr, KH_SVC_TICK);                   /* A209 v2: the heartbeat re-arms
                                                           UNCONDITIONALLY now - the KI watch
                                                           above must keep running even while
                                                           the K.ci is parked (cma == 0), or a
                                                           later FW re-init rebuild would never
                                                           be consumed and the heartbeat could
                                                           never revive itself.  The port-side
                                                           service work below stays gated on
                                                           kh_dib.cma. */

/* A384 v1/v2 heart block RETIRED (superseded by the re-arm-first v3 at
   kh_svc's entry): the tail re-arm was unreachable on early returns -
   the service died after breath #1 (the gen-324/327 films' zero
   census lines).  The heart now beats at ENTRY. */
if (!kh_dib.cma)
    return SCPE_OK;                                     /* parked - the KI watch ran; nothing
                                                           else to service this tick */

{                                                       /* A189: THE TRANSMIT-SIDE HANDSHAKE.
                                                           The FW queues TX records on its queue at
                                                           0142400; the K.ci's flush block (L36146)
                                                           stamps each with failure status 013400
                                                           (HME$TE|CN|PL|FP) and reports via EMT 66
                                                           when the port has not completed them.
                                                           Our ci_send has put the packets on the
                                                           wire - the port's half = the ready mark,
                                                           same grammar as the reception side. */
    uint32 tq = GETW (0142400);
    if ((tq != 0) && (tq != 0146314) && (tq != 0177777)) {
        uint32 rec = (tq < 0100000) ? (tq << 2) : tq;
        sim_debug (DBG_TRC, &kh_dev, "A189: TX-queue head %06o (rec %06o)\n", tq, rec);
        if ((rec >= 020000) && (rec <= 0170000)) {
            if ((GETW (rec + 016) & 0100000) == 0) {
                PUTW (rec + 016, GETW (rec + 016) | 0100000);
                sim_debug (DBG_TRC, &kh_dev, "A189: TX-ready mark %06o\n", rec);
                }
            }
        }
    }

/* A190 RETIRED (sweep): 0127714 = OUR map's cell - the straddle proved
   the FW reads its gate cells through ITS map; restoring sentinels
   here touched nothing the FW sees. */


{                                                       /* A192 RETIRED (sweep): the old-gate
                                                           answer ran on the straddle-wrong
                                                           cells (0142400/0142356 = OUR map's
                                                           view; the FW's gate reads ITS map
                                                           -> the KG's cells).  A235 = the
                                                           honest successor. */
    {                                                   /* A235: THE TX-STATUS ANSWER, ON THE
                                                           HONEST ADDRESSES.  The A192 answered
                                                           the FW's TX-status requests via the
                                                           OLD gate cells (0142400/0142356) -
                                                           which the MMU STRADDLE proved wrong:
                                                           the exec's report (36146) translates
                                                           VA 142400 to the KG's OWN cells (the
                                                           log-verified reads at 0144400/4402/
                                                           4460/44542), and the FW's tick writes
                                                           its sentinels to CM 0142400 via ITS
                                                           map - two different cells.  Gen 95's
                                                           record dump completed the picture:
                                                           the KG's request head (cma+0, the
                                                           report's gate!) held 007175 ->
                                                           034764 = A POOL CELL holding the
                                                           sentinel 146314 - the FW's driver
                                                           enqueued an UNFILLED record because
                                                           OUR PORT NEVER COMPLETES ITS TX
                                                           RECORDS (the ci_send has no
                                                           link-level completion; the FW's TX
                                                           records sit "never completed" and
                                                           the driver's next enqueue = garbage).
                                                           The report then reads the record's
                                                           +0o10 = the sentinel = "never
                                                           completed" -> stamps 013400 -> EMT
                                                           66 -> the fork-discipline 40.  The
                                                           answer: watch the KG's head EVERY
                                                           heartbeat; whatever real record the
                                                           driver enqueues, set its +0o10
                                                           status bit 0100000 (the completed
                                                           bit, the A192 grammar the FW's own
                                                           verify used) BEFORE the report reads
                                                           it.  The record's fill = ours; the
                                                           report's gate logic = the FW's. */
        uint32 hd = GETW (kh);                          /* the KG's request head = the report's gate cell */
        if ((hd != 0) && (hd != 0031463) && (hd != 0146314)) {
            uint32 rec = (hd < 0100000) ? (hd << 2) : hd;
            if ((rec >= 01000) && (rec < CMEMSIZE) && ((rec & 1) == 0)) {
                if ((GETW (rec + 010) & 0100000) == 0) {
                    PUTW (rec + 010, GETW (rec + 010) | 0100000);
                    sim_debug (DBG_TRC, &kh_dev,
                        "A235: TX-status answered (head %06o -> rec %06o +010 <- %06o)\n",
                        hd, rec, GETW (rec + 010));
                    }
                }
            }
        }
    }                                                   /* the A192-era outer close (the A235's
                                                           wrapper - restored after the A239
                                                           retirement ate it) */
    /* A239 RETIRED (the A246 era): the heartbeat inbox drain - the
       fake-era eating, same as the A240.  The FW's real requests =
       executed (the SNDLB -> the LBREC!), not drained. */



/* A193 RETIRED (sweep): the blind 036750 reassertion - redundant with
   the A235 head-driven answer and a send-time instant-completion. */


/* A194 RETIRED (sweep): 033770 = the FW's own bit-test mask cell -
   leave it alone. */


/* A195/A196 RETIRED (sweep): zeroing CM 0142400 = writing OUR map's
   cell; the FW's gate reads ITS map -> the KG's cells.  The war with
   the FW's tick over this cell touched nothing the FW sees. */



r = kh_process_queue (kh, kh + KH_0WK);                 /* process work queues */
if (r != SCPE_OK)
    return r;
r = kh_process_queue (kh, kh + KH_1WK);
if (r != SCPE_OK)
    return r;
r = kh_process_queue (kh, kh + KH_2WK);
if (r != SCPE_OK)
    return r;
r = kh_process_queue (kh, kh + KH_3WK);
if (r != SCPE_OK)
    return r;

for (int i = 0; i < 20; i++) {                          /* avoid endless loop */
    r = ci_receive (uptr, &pkt);                        /* get next packet */
    // TODO: handle errors from ci_receive
    if (r != SCPE_OK)
        break;
    r = kh_receive (uptr, &pkt);                        /* process packet */
    if (r != SCPE_OK)
        return r;
    /* A244: THE RINGBACK'S GATE = THE CIE, NOT THE RETIRED WAIT LATCH.
       Gen 104's 007005 (Kyle booted the VAX - the ORIGINAL wall back
       for the RIGHT reasons!): the FW idled, saw the VAX, ran its
       path-check, and timed out - because the RX ringback was gated
       on the A237 explicit-wait latch (the FW's "posted and slept"
       heuristic), and an IDLE firmware never sets it: the VAX's START
       arrived, sat in the queues, and no bell rang - the FW never
       noticed - the path-check timeout.  The network events = the
       GENUINE external clock: their gate = the FW's own CIE arm (the
       A243's one-shot model!) - the bell latches in int_req until
       the FW arms the CIE, delivers ONCE, self-clears.  The
       idle-state FW = parked tasks with real waiters = the legal
       wake targets.  (A254 retired the latch wholesale - the sweep
       tombstones at the declaration; the ringback = CIE-gated only,
       untouched by the queue-following semantics - a network arrival
       is not a completion and the RSPQ gate below it belongs to the
       FW's own dequeue.) */
    if (hsc_preinit)                            /* A434 (gen-362u): the bell = the loader's voice - post-enable
                                                   a frame arrival wakes the POLLS only (the INTVECTAB
                                                   dispatcher path; the exec never planted the real handler,
                                                   dig C: 3/3 raises = ours, the fatal = the mid-trap
                                                   delivery).  The A244's "CIE-gated" premise = the retired
                                                   A243 misread (gen-362q) - the A255 below raises the line
                                                   one breath later, now phase-gated like its sibling at the
                                                   A254 gate (the one behavior, both doors). */
        kh_rbdelay = 1;                         /* A255: the deferred ring - the frame
                                                       processed inline; the INTERRUPT
                                                       waits one heartbeat of CI loop
                                                       latency (the A255 at kh_svc's head
                                                       raises it; the CIE gate = retired,
                                                       the phase = the gate).  The old
                                                       same-tick raise = the gen-120
                                                       time-zero assassin (see the A255
                                                       block above for the full history). */
    sim_debug (DBG_TRC, &kh_dev, "A244: ringback - type %o path %o len %d first %03o (CIE-gated)\n",
        pkt.type, pkt.path, (int)pkt.length, pkt.length ? pkt.data[0] : 0);
    }                                                   /* A237-fix: the receive-for's close
                                                           (consumed by the A237 edit - the
                                                           missing brace left kh_svc unclosed
                                                           and every subsequent build broken) */

kg_svc (uptr);
return ci_port_svc (uptr);
}

/* Show the K.ci control area */

t_stat kh_show_ctrl (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
kg_print_struct (st, uptr, kh_dib.cma, kh_stc);
return SCPE_OK;
}

/* Show system block for a specific node */

t_stat kh_show_sb (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
const char *cptr = (const char *) desc;
uint32 kh = kh_dib.cma;
uint32 sb, node;
t_stat r;

if (cptr == NULL)
    return SCPE_ARG;

node = (uint32) get_uint (cptr, 10, CI_MAX_NODES, &r);
if (r != SCPE_OK)
    return r;

sb = GETP (kh - (32 * 2) + (node * 2));                 /* get system block for node */

if (sb == 0) {
    fprintf (st, "No system block for node %d\n", node);
    return SCPE_OK;
    }

kg_print_struct (st, uptr, sb, sb_stc);

return SCPE_OK;
}

/* Show connection block for a specific node */

t_stat kh_show_cb (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
const char *cptr = (const char *) desc;
uint32 kh = kh_dib.cma;
uint32 sb, cb, node;
int32 n;
t_stat r;

if (cptr == NULL)
    return SCPE_ARG;

node = (uint32) get_uint (cptr, 10, CI_MAX_NODES, &r);
if (r != SCPE_OK)
    return r;

sb = GETP (kh - (32 * 2) + (node * 2));                 /* get system block for node */

if (sb == 0) {
    fprintf (st, "No system block for node %d\n", node);
    return SCPE_OK;
    }

cb = GETP (sb + SB_NCB);                                /* get connection block */

if (cb == 0) {
    fprintf (st, "No connections from node %d\n", node);
    return SCPE_OK;
    }

for (n = 0; (cb != 0) && KH_CB_LINK_OK (cb) && (n < KH_MAX_CB_WALK); n++) {
                                                        /* S39br (gen-498): bounded, and never off the list */
    cb = cb - CB_TLK;                                   /* offset to start of CB$ */
    kg_print_struct (st, uptr, cb, cb_stc);
    fprintf (st, "---\n");

    cb = GETP (cb + CB_TLK);                            /* get next connection */
    }

return SCPE_OK;
}

/* Show controller type */

t_stat kh_show_ctype (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
DEVICE *dptr = find_dev_from_unit (uptr);
HDIB *dibp = (HDIB *) dptr->ctxt;

switch (dibp->sts) {
    case K_CI:
        fprintf (st, "K.ci host interface");
        break;

    case K_CI2:
    case K_CI2_MICRO:
        fprintf (st, "K.ci2 host interface");
        break;
    }
return SCPE_OK;
}

t_stat kh_reset (DEVICE *dptr)
{
int_vec[7][INT_V_KCI] = 0000134;                      /* A160b: the port's voice = level 7 bit 12 (INT_KCI), vector 134.
                                                           The FW rings us via EMT 60; we ring it back
                                                           here when CI work arrives */
kh_rstnode = 0;
kh_ann_on = 0;                                        /* A460: reset stops the announcer */
kh_dmb_next = 0143375;                                /* A492: the pool re-seeds at the virgin frontier */
for (int i = 0; i < CI_MAX_NODES; i++) {
    kh_req[i] = 0;
    kh_vcf[i] = 0;
    kh_ask_stamp[i] = 0;                                /* A513 */
    kh_out_n[i] = 0;                                    /* S39am (gen-489): nothing of ours on the wire */
    }
return ci_port_reset (dptr);
}
