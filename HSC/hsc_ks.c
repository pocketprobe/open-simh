/* hsc_ks.c: HSC K.sdi simulation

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
#include "dec_disk.h"
#include "sim_disk.h"

/* K.sdi control area */

#define KS_SVC_TICK     25000                           /* A447: the ks's own service timer -
                                                           instructions between services (the
                                                           KH_SVC_TICK precedent, hsc_kh.c:86;
                                                           the card-proper cadence) */
#define KS_7SM          0040
#define KS_7SC          0040
#define KS_7FL          0036
#define KS_7BW          0036
#define KS_6SM          0034
#define KS_6SC          0034
#define KS_6FL          0032
#define KS_6BW          0032
#define KS_5SM          0030
#define KS_5SC          0030
#define KS_5FL          0026
#define KS_5BW          0026
#define KS_4SM          0024
#define KS_4SC          0024
#define KS_4FL          0022
#define KS_4BW          0022
#define KS_3SM          0020
#define KS_3SC          0020
#define KS_3FL          0016
#define KS_3BW          0016
#define KS_2SM          0014
#define KS_2SC          0014
#define KS_2FL          0012
#define KS_2BW          0012
#define KS_1SM          0010
#define KS_1SC          0010
#define KS_1FL          0006
#define KS_1BW          0006
#define KS_0SM          0004
#define KS_0SC          0004                            /* sector count? */
#define KS_0FL          0002                            /* flags (port 0) */
#define KS_0BW          0002
#define KS_BAS          0000
#define KS_0HD          0000                            /* DRAT queue (port 0) */
#define KS_0TD          0002
#define KS_1HD          0004
#define KS_1TD          0006
#define KS_2HD          0010
#define KS_2TD          0012
#define KS_3HD          0014
#define KS_3TD          0016
#define KS_4HD          0020
#define KS_4TD          0022
#define KS_5HD          0024
#define KS_5TD          0026
#define KS_6HD          0030
#define KS_6TD          0032
#define KS_7HD          0034
#define KS_7TD          0036
#define KS_TLK          0040
#define KS_KSA          0140                            /* drive state area */
#define KS_S0           0140                            /* drive state area (port 0) */
#define KS_S1           0160                            /* drive state area (port 1) */
#define KS_S2           0200                            /* drive state area (port 2) */
#define KS_S3           0220                            /* drive state area (port 3) */
#define KS_S4           0240
#define KS_S5           0260
#define KS_S6           0300
#define KS_S7           0320
#define KS_DMP          0340
#define KS_BW           0442
#define KS_TM1          0444
#define KS_TM2          0446
#define KS_TM3          0450
#define KS_0LH          0452
#define KS_0HH          0454
#define KS_1LH          0456
#define KS_1HH          0460
#define KS_2LH          0462
#define KS_2HH          0464
#define KS_3LH          0466
#define KS_3HH          0470
#define KS_4LH          0472
#define KS_4HH          0474
#define KS_5LH          0476
#define KS_5HH          0500
#define KS_6LH          0502
#define KS_6HH          0504
#define KS_7LH          0506
#define KS_7HH          0510

static STDEF ks_stc[] = {
    { "KS$7SM", -KS_7SM, 0, ST_INT },
    { "KS$7SC", -KS_7SC, 2, ST_INT },
    { "KS$7FL", -KS_7FL, 0, ST_INT },
    { "KS$7BW", -KS_7BW, 2, ST_INT },
    { "KS$6SM", -KS_6SM, 0, ST_INT },
    { "KS$6SC", -KS_6SC, 2, ST_INT },
    { "KS$6FL", -KS_6FL, 0, ST_INT },
    { "KS$6BW", -KS_6BW, 2, ST_INT },
    { "KS$5SM", -KS_5SM, 0, ST_INT },
    { "KS$5SC", -KS_5SC, 2, ST_INT },
    { "KS$5FL", -KS_5FL, 0, ST_INT },
    { "KS$5BW", -KS_5BW, 2, ST_INT },
    { "KS$4SM", -KS_4SM, 0, ST_INT },
    { "KS$4SC", -KS_4SC, 2, ST_INT },
    { "KS$4FL", -KS_4FL, 0, ST_INT },
    { "KS$4BW", -KS_4BW, 2, ST_INT },
    { "KS$3SM", -KS_3SM, 0, ST_INT },
    { "KS$3SC", -KS_3SC, 2, ST_INT },
    { "KS$3FL", -KS_3FL, 0, ST_INT },
    { "KS$3BW", -KS_3BW, 2, ST_INT },
    { "KS$2SM", -KS_2SM, 0, ST_INT },
    { "KS$2SC", -KS_2SC, 2, ST_INT },
    { "KS$2FL", -KS_2FL, 0, ST_INT },
    { "KS$2BW", -KS_2BW, 2, ST_INT },
    { "KS$1SM", -KS_1SM, 0, ST_INT },
    { "KS$1SC", -KS_1SC, 2, ST_INT },
    { "KS$1FL", -KS_1FL, 0, ST_INT },
    { "KS$1BW", -KS_1BW, 2, ST_INT },
    { "KS$0SM", -KS_0SM, 0, ST_INT },
    { "KS$0SC", -KS_0SC, 2, ST_INT },
    { "KS$0FL", -KS_0FL, 0, ST_INT },
    { "KS$0BW", -KS_0BW, 2, ST_INT },
    { "KS$BAS", KS_BAS, 0, ST_INT },
    { "KS$0HD", KS_0HD, 2, ST_INT },
    { "KS$0TD", KS_0TD, 2, ST_INT },
    { "KS$1HD", KS_1HD, 2, ST_INT },
    { "KS$1TD", KS_1TD, 2, ST_INT },
    { "KS$2HD", KS_2HD, 2, ST_INT },
    { "KS$2TD", KS_2TD, 2, ST_INT },
    { "KS$3HD", KS_3HD, 2, ST_INT },
    { "KS$3TD", KS_3TD, 2, ST_INT },
    { "KS$4HD", KS_4HD, 2, ST_INT },
    { "KS$4TD", KS_4TD, 2, ST_INT },
    { "KS$5HD", KS_5HD, 2, ST_INT },
    { "KS$5TD", KS_5TD, 2, ST_INT },
    { "KS$6HD", KS_6HD, 2, ST_INT },
    { "KS$6TD", KS_6TD, 2, ST_INT },
    { "KS$7HD", KS_1HD, 2, ST_INT },
    { "KS$7TD", KS_7TD, 2, ST_INT },
    { "KS$TLK", KS_TLK, 0, ST_LNK, kg_stc },
    { "KS$KSA", KS_KSA, 0, ST_INT },
    { "KS$S0 ", KS_S0, 16, ST_INT },
    { "KS$S1 ", KS_S1, 16, ST_INT },
    { "KS$S2 ", KS_S2, 16, ST_INT },
    { "KS$S3 ", KS_S3, 16, ST_INT },
    { "KS$S4 ", KS_S4, 16, ST_INT },
    { "KS$S5 ", KS_S5, 16, ST_INT },
    { "KS$S6 ", KS_S6, 16, ST_INT },
    { "KS$S7 ", KS_S7, 16, ST_INT },
    { "KS$DMP", KS_DMP, 66, ST_INT },
    { "KS$BW ", KS_BW, 2, ST_INT },
    { "KS$TM1", KS_TM1, 2, ST_INT },
    { "KS$TM2", KS_TM2, 2, ST_INT },
    { "KS$TM3", KS_TM3, 2, ST_INT },
    { "KS$0LH", KS_0LH, 2, ST_INT },
    { "KS$0HH", KS_0HH, 2, ST_INT },
    { "KS$1LH", KS_1LH, 2, ST_INT },
    { "KS$1HH", KS_1HH, 2, ST_INT },
    { "KS$2LH", KS_2LH, 2, ST_INT },
    { "KS$2HH", KS_2HH, 2, ST_INT },
    { "KS$3LH", KS_3LH, 2, ST_INT },
    { "KS$3HH", KS_3HH, 2, ST_INT },
    { "KS$4LH", KS_4LH, 2, ST_INT },
    { "KS$4HH", KS_4HH, 2, ST_INT },
    { "KS$5LH", KS_5LH, 2, ST_INT },
    { "KS$5HH", KS_5HH, 2, ST_INT },
    { "KS$6LH", KS_6LH, 2, ST_INT },
    { "KS$6HH", KS_6HH, 2, ST_INT },
    { "KS$7LH", KS_7LH, 2, ST_INT },
    { "KS$7HH", KS_7HH, 2, ST_INT },
    { NULL }
    };

/* device control block */

#define DC_LNK          0000                            /* link to next */
#define DC_CMD          0002                            /* command buffer pointer */
#define DC_RSB          0004                            /* response buffer pointer */
#define DC_FCT          0006                            /* function? */
#define DC_STA          0010
#define DC_DUC          0012                            /* pointer to DU$ structure */
#define DC_0CQ          0014                            /* success completion queue */
#define DC_STC          0016
#define DC_1CQ          0016                            /* error completion queue */
#define DC_ICT          0020                            /* inline command buffer */
#define DC_RTY          0036
#define DC_RBS          0037
#define DC_IRT          0040                            /* inline response buffer */
#define DC_THP          0100
#define DC_LRB          0102
#define DC_RSV          0104
#define DC_PAD          0110

static STDEF dc_stc[] = {
    { "DC$LNK", DC_LNK, 2, ST_INT },
    { "DC$CMD", DC_CMD, 2, ST_INT },
    { "DC$RSB", DC_RSB, 2, ST_INT },
    { "DC$FCT", DC_FCT, 2, ST_INT },
    { "DC$STA", DC_STA, 2, ST_INT },
    { "DC$DUC", DC_DUC, 2, ST_INT },
    { "DC$0CQ", DC_0CQ, 2, ST_INT },
    { "DC$STC", DC_STC, 0, ST_INT },
    { "DC$1CQ", DC_1CQ, 2, ST_INT },
    { "DC$ICT", DC_ICT, 14, ST_INT },
    { "DC$RTY", DC_RTY, 1, ST_INT },
    { "DC$RBS", DC_RBS, 1, ST_INT },
    { "DC$IRT", DC_IRT, 32, ST_INT },
    { "DC$THP", DC_THP, 2, ST_INT },
    { "DC$LRB", DC_LRB, 2, ST_INT },
    { "DC$RSV", DC_RSV, 4, ST_INT },
    { "DC$PAD", DC_PAD, 16, ST_INT },
    { NULL }
    };

/* Realtime drive status */

#define RTDS_RWR        0001                            /* read/write ready */
#define RTDS_RR         0002                            /* receiver ready */
#define RTDS_ATN        0010                            /* attention */
#define RTDS_AVL        0020                            /* available */

/* Drive status - Unit mask */

#define UMSK_U1         0020                            /* subunit 1 present */
#define UMSK_U2         0040                            /* subunit 2 present */
#define UMSK_U3         0100                            /* subunit 3 present */
#define UMSK_U4         0200                            /* subunit 4 present */

/* Drive status - Request byte */

#define REQ_RU          0001                            /* run/stop switch in */
#define REQ_PS          0002                            /* port switch in */
#define REQ_EL          0010                            /* send log packet */
#define REQ_SR          0020                            /* spindle at speed */
#define REQ_DR          0040                            /* diagnostic load required */
#define REQ_RR          0100                            /* readjustment required */
#define REQ_OA          0200                            /* online to other port */

/* Drive status - Mode byte */

#define MODE_S7         0001                            /* 0 = 512 bytes/sector, 1 = 576 bytes/sector */
#define MODE_OB         0002                            /* diag cylinder access */
#define MODE_FO         0004                            /* formatting enabled */
#define MODE_DD         0010                            /* drive disabled for diagnostics */
#define MODE_W1         0020                            /* write protect subunit 1 */
#define MODE_W2         0040                            /* write protect subunit 2 */
#define MODE_W3         0100                            /* write protect subunit 3 */
#define MODE_W4         0200                            /* write protect subunit 4 */

/* Drive status - Error byte */

#define ERR_WE          0010                            /* write lock error */
#define ERR_DF          0020                            /* init diag failure */
#define ERR_PE          0040                            /* protocol error */
#define ERR_RE          0100                            /* retryable error */
#define ERR_DE          0200                            /* drive error */

/* Format code for FCT */

#define FMT_512         0126736                         /* 512 bytes/sector */
#define FMT_576         0074161                         /* 576 bytes/sector */

/* Disk Rotational Access Table */

#define DT_LNK          0000
#define DT_L1C          0002
#define DT_ERQ          0004
#define DT_OFF          0006                            /* offset to transfer queues */
#define DT_STA          0010                            /* low byte is SDI port number? */
#define DT_DPS          0012                            /* data preamble size */
#define DT_HPS          0013                            /* header preamble size */
#define DT_CQ           0014                            /* completion queue */
#define DT_HST          0014
#define DT_CNT          0024                            /* remaining operation count */
#define DT_MSC          0024                            /* MSCP? */
#define DT_SCT          0034
#define DT_XXX          0036
#define DT_HLD          0040
#define DT_CYL          0044                            /* cylinder */
#define DT_BFC          0044
#define DT_LFL          0046
#define DT_TFC          0050
#define DT_DU           0052                            /* pointer to DU$ structure in program memory? */
#define DT_RCC          0054
#define DT_DTC          0056
#define DT_PBC          0060
#define DT_DCB          0062
#define DT_FLG          0064

static STDEF dt_stc[] = {
    { "DT$LNK", DT_LNK, 2, ST_INT },
    { "DT$L1C", DT_L1C, 2, ST_INT },
    { "DT$ERQ", DT_ERQ, 2, ST_INT },
    { "DT$OFF", DT_OFF, 2, ST_INT },
    { "DT$STA", DT_STA, 2, ST_INT },
    { "DT$DPS", DT_DPS, 1, ST_INT },
    { "DT$HPS", DT_HPS, 1, ST_INT },
    { "DT$CQ ", DT_CQ , 0, ST_INT },
    { "DT$HST", DT_HST, 8, ST_INT },
    { "DT$CNT", DT_CNT, 0, ST_INT },
    { "DT$MSC", DT_MSC, 8, ST_INT },
    { "DT$SCT", DT_SCT, 2, ST_INT },
    { "DT$XXX", DT_XXX, 2, ST_INT },
    { "DT$HLD", DT_HLD, 4, ST_INT },
    { "DT$CYL", DT_CYL, 0, ST_INT },
    { "DT$BFC", DT_BFC, 2, ST_INT },
    { "DT$LFL", DT_LFL, 2, ST_INT },
    { "DT$TFC", DT_TFC, 2, ST_INT },
    { "DT$DU ", DT_DU , 2, ST_INT },
    { "DT$RCC", DT_RCC, 2, ST_INT },
    { "DT$DTC", DT_DTC, 2, ST_INT },
    { "DT$PBC", DT_PBC, 2, ST_INT },
    { "DT$DCB", DT_DCB, 2, ST_INT },
    { "DT$FLG", DT_FLG, 2, ST_INT },
    { "UNUSED", 066, 2, ST_INT },
    { NULL }
    };

#define DT_LNK          0000
#define DT_L1C          0002
#define DT_ERQ          0004
#define DT_OFF          0006                            /* offset to transfer queues */
#define DT_STA          0010                            /* low byte is SDI port number? */
#define DT_DPS          0012                            /* data preamble size */
#define DT_HPS          0013                            /* header preamble size */
#define DT_CQ           0014                            /* completion queue */
#define DT_HST          0014
#define DT_CNT          0024                            /* remaining operation count */
#define DT_MSC          0024                            /* MSCP? */
#define DT_SCT          0034
#define DT_XXX          0036
#define DT_HLD          0040
#define DT_CYL          0044                            /* cylinder */
#define DT_BFC          0044
#define DT_LFL          0046
#define DT_TFC          0050
#define DT_DU           0052                            /* pointer to DU$ structure in program memory? */
#define DT_RCC          0054
#define DT_DTC          0056
#define DT_PBC          0060
#define DT_DCB          0062
#define DT_FLG          0064

/* Fragment request block - K.sdi */

#define F_CYL           0046                            /* cylinder */
#define F_SBFH          0054                            /* saved buffer head */
#define F_SSCT          0056                            /* saved sector count */
#define F_REMN          0057
#define F_PRMY          0060
#define F_SLRB          0062
#define F_TGDT          0064
#define F_SNUM          0066
#define F_SCR           0070
#define F_TCNT          0070
#define F_DRAT          0072                            /* disk rotational access table */
#define F_DUCB          0100
#define F_BPTR          0102
#define F_SQL           0104
#define F_FLGS          0106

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
    { "UNUSED", 027, 1, ST_INT },
    { "F$GRP ", F_GRP , 0, ST_INT },
    { "F$RT3 ", F_RT3 , 2, ST_INT },
    { "F$RSB ", F_RSB , 2, ST_INT },
    { "F$SCNT", F_SCNT, 1, ST_INT },
    { "UNUSED", 035, 1, ST_INT },
    { "F$SRTE", F_SRTE, 2, ST_INT },
    { "F$BFHD", F_BFHD, 2, ST_INT },
    { "F$BFTL", F_BFTL, 2, ST_INT },
    { "F$RT4 ", F_RT4 , 2, ST_INT },
    { "F$CYL ", F_CYL , 2, ST_INT },
    { "F$SLLB", F_SLLB, 2, ST_INT },
    { "F$SHLB", F_SHLB, 2, ST_INT },
    { "F$SBFH", F_SBFH, 2, ST_INT },
    { "F$SSCT", F_SSCT, 1, ST_INT },
    { "F$REMN", F_REMN, 1, ST_INT },
    { "F$PRMY", F_PRMY, 2, ST_INT },
    { "F$SLRB", F_SLRB, 2, ST_INT },
    { "F$TGDT", F_TGDT, 2, ST_INT },
    { "F$SNUM", F_SNUM, 2, ST_INT },
    { "F$SCR ", F_SCR , 0, ST_INT },
    { "F$TCNT", F_TCNT, 2, ST_INT },
    { "F$DRAT", F_DRAT, 2, ST_INT },
    { "F$DSTR", F_DSTR, 2, ST_INT },
    { "F$ESUM", F_ESUM, 2, ST_INT },
    { "F$DUCB", F_DUCB, 2, ST_INT },
    { "F$BPTR", F_BPTR, 2, ST_INT },
    { "F$SQL ", F_SQL , 2, ST_INT },
    { "F$FLGS", F_FLGS, 2, ST_INT },
    { "F$CRUN", F_CRUN, 1, ST_INT },
    { "F$CFLG", F_CFLG, 1, ST_INT },
    { "UNUSED", 0112, 6, ST_INT },
    { NULL }
    };

#define KS_MAXDR        8                               /* max # drives */

#define KS_NUMBY        512                             /* bytes per block */
#define KS_MAXFR        (1 << 16)                       /* max xfer */

#define OT_LBN          0000                            /* LBN offset type */
#define OT_RBN          0001                            /* RBN offset type */
#define OT_XBN          0002                            /* XBN offset type */
#define OT_DBN          0003                            /* DBN offset type */

#define UNIT_V_ONL      (DKUF_V_UF + 0)                 /* online */
#define UNIT_V_ATP      (DKUF_V_UF + 1)                 /* attn pending */
#define UNIT_V_DTYPE    (DKUF_V_UF + 2)                 /* drive type */
#define UNIT_M_DTYPE    0x1F
#define UNIT_V_NOAUTO   (DKUF_V_UF + 7)                 /* noautosize */
#define UNIT_V_FMT      (DKUF_V_UF + 8)                 /* drive format */
#define UNIT_ONL        (1 << UNIT_V_ONL)
#define UNIT_ATP        (1 << UNIT_V_ATP)
#define UNIT_NOAUTO     (1 << UNIT_V_NOAUTO)
#define UNIT_FMT        (1 << UNIT_V_FMT)
#define UNIT_DTYPE      (UNIT_M_DTYPE << UNIT_V_DTYPE)
#define GET_DTYPE(x)    (((x) >> UNIT_V_DTYPE) & UNIT_M_DTYPE)
#define GET_FMT(x)      (((x) >> UNIT_V_FMT) & 0x1)
#define unit_plug       u4                              /* drive unit plug value */
#define dbn_size        u5
#define dbn             up7
#define ksxb            filebuf                         /* xfer buffer */

#define FMT_16          0                               /* 16-bit format */
#define FMT_18          1                               /* 18-bit format */

#define RA60_DTYPE      0
#define RA70_DTYPE      1
#define RA80_DTYPE      2
#define RA81_DTYPE      3
#define RA82_DTYPE      4

struct drvfmt {
    uint16      sect;                                   /* sectors (16-bit) */
    uint16      gof;                                    /* group offset (16-bit) */
    uint32      lbn;                                    /* LBN size (16-bit) */
    uint16      rcts;                                   /* RCT size (16-bit) */
    };

struct drvtyp {
    uint8       sdiv;                                   /* SDI version */
    uint8       sto;                                    /* short timeout */
    uint8       lto;                                    /* long timeout */
    uint8       retry;                                  /* retry # */
    uint16      xfrt;                                   /* xfer rate */
    uint16      erl;                                    /* error recovery levels */
    uint16      eet;                                    /* ECC error threshold */
    uint16      swr;                                    /* software revision */
    uint16      hwr;                                    /* hardware revision */
    uint16      hps;                                    /* header pre-amble size */
    uint16      dps;                                    /* data pre-amble size */
    int32       surf;                                   /* surfaces */
    uint32      lcyl;                                   /* LBN cylinders */
    uint32      xcyl;                                   /* XBN cylinders */
    uint32      dcyl;                                   /* DBN cylinders */
    uint16      tpg;                                    /* trk/grp */
    uint16      gpc;                                    /* grp/cyl */
    uint16      drg;                                    /* DBN readonly groups */
    uint16      fcts;                                   /* FCT copy size */
    uint8       rctc;                                   /* RCT copies */
    uint8       rbn;                                    /* RBNs/track */
    uint16      revs;                                   /* drive revs/second */
    uint16      mod;                                    /* MSCP model */
    uint32      media;                                  /* MSCP media */
    uint32      flgs;                                   /* flags */
    struct drvfmt fmt[2];
    const char  *name;                                  /* name */
    };

#define KS_DRV(d) \
  { d##_SDIV, d##_STO,  d##_LTO,  d##_RETRY, \
    d##_XFRT, d##_ERL,  d##_EET,  d##_SWR, \
    d##_HWR,  d##_HPS,  d##_DPS,  d##_SURF, \
    d##_LCYL, d##_XCYL, d##_DCYL, d##_TPG, \
    d##_GPC,  d##_DRG,  d##_FCTS, d##_RCTC, \
    d##_RBN,  d##_REVS, d##_MOD,  d##_MED, \
    d##_FLGS, \
    { { d##_SECT_16, d##_GOF_16, d##_LBN_16, d##_RCTS_16 }, \
      { d##_SECT_18, d##_GOF_18, d##_LBN_18, d##_RCTS_18 } }, \
    #d }
#define KS_SIZE(d)      d##_LBN_16                      /* FIXME: support 18-bit mode */

static struct drvtyp drv_tab[] = {
    KS_DRV (RA60),
    KS_DRV (RA70),
    KS_DRV (RA80),
    KS_DRV (RA81),
    KS_DRV (RA82),
    { 0 }
    };


extern int32 tmxr_poll;                                 /* calibrated delay */

uint8 ks_mode = 0;

t_stat ks_svc (UNIT *uptr);
t_stat ks_reset (DEVICE *dptr);
t_stat ks_init (uint16 req, uint16 act);
t_stat ks_poll (DEVICE *dptr, uint32 addr, int32 interval);
t_stat ks_attach (UNIT *uptr, CONST char *cptr);
t_stat ks_detach (UNIT *uptr);
t_stat ks_set_wlk (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat ks_set_fmt (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat ks_set_type (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat ks_set_ctype (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat ks_set_plug (UNIT *uptr, int32 val, CONST char *cptr, void *desc);
t_stat ks_show_plug (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat ks_show_type (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat ks_show_ctype (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat ks_show_wlk (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat ks_show_fmt (FILE *st, UNIT *uptr, int32 val, CONST void *desc);
t_stat ks_show_ctrl (FILE *st, UNIT *uptr, int32 val, CONST void *desc);

/* debugging bitmaps */

#define DBG_TRC         KG_DBG_TRC                      /* trace routine calls */
#define DBG_STRUCT      KG_DBG_STRUCT                   /* dump structures */
#define DBG_DSK         0x100000                        /* display sim_disk activities */
#define DBG_SDI         0x200000                        /* SDI commands */
#define DBG_FRB         0x400000                        /* FRB operations */
#define DBG_DRAT        0x800000                        /* DRAT operations */

DEBTAB ks_debug[] = {
    { "TRACE",  DBG_TRC,    "trace routine calls" },
    { "STRUCT", DBG_STRUCT, "dump structures" },
    { "DISK",   DBG_DSK,    "display sim_disk activities" },
    { "SDI",    DBG_SDI,    "SDI commands" },
    { "FRB",    DBG_FRB,    "FRB operations" },
    { "DRAT",   DBG_DRAT,   "DRAT operations" },
    { 0 }
};

HDIB ks_dib = {
    { 0, 0, NULL, NULL,
      0, 0, 0, { NULL } },
    NULL, K_SDI, 0, &ks_init, &ks_poll
    };

UNIT ks_unit[KS_MAXDR] = {
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    { UDATA (&ks_svc, UNIT_FIX+UNIT_ATTABLE+UNIT_DISABLE+UNIT_ROABLE+
            (RA80_DTYPE << UNIT_V_DTYPE), KS_SIZE (RA80)) },
    };

REG ks_reg[] = {
    { NULL }
    };

MTAB ks_mod[] = {
    { MTAB_XTD|MTAB_VDV, 0, "SLOT", "SLOT",
      NULL, &kg_show_req, NULL, "Backplane slot number" },
    { MTAB_XTD|MTAB_VDV, 0, "ADDRESS", "ADDRESS",
      NULL, &kg_show_addr, NULL, "Control memory address" },
    { MTAB_XTD|MTAB_VDV|MTAB_NMO, 0, "CONTROL", NULL,
      NULL, &ks_show_ctrl, NULL, "Display K.sdi control memory area" },
    { UNIT_WLK, 0, NULL, "WRITEENABLED",
      &ks_set_wlk, NULL, NULL, "Write enable disk drive" },
    { UNIT_WLK, UNIT_WLK, NULL, "LOCKED",
      &ks_set_wlk, NULL, NULL, "Write lock disk drive" },
    { MTAB_XTD|MTAB_VUN, 0, "WRITE", NULL,
      NULL, &ks_show_wlk, NULL, "Display drive writelock status" },
    { MTAB_XTD|MTAB_VUN, FMT_16, NULL, "16BIT",
      &ks_set_fmt, NULL, NULL, "Set drive format to 16-bit" },
    { MTAB_XTD|MTAB_VUN, FMT_18, NULL, "18BIT",
      &ks_set_fmt, NULL, NULL, "Set drive format to 18-bit" },
    { MTAB_XTD|MTAB_VUN, 0, "FORMAT", NULL,
      NULL, &ks_show_fmt, NULL, "Display drive format" },
    { MTAB_XTD|MTAB_VUN, RA60_DTYPE, NULL, "RA60",
      &ks_set_type, NULL, NULL, "Set RA60 Disk Type" },
    { MTAB_XTD|MTAB_VUN, RA70_DTYPE, NULL, "RA70",
      &ks_set_type, NULL, NULL, "Set RA70 Disk Type" },
    { MTAB_XTD|MTAB_VUN, RA80_DTYPE, NULL, "RA80",
      &ks_set_type, NULL, NULL, "Set RA80 Disk Type" },
    { MTAB_XTD|MTAB_VUN, RA81_DTYPE, NULL, "RA81",
      &ks_set_type, NULL, NULL, "Set RA81 Disk Type" },
    { MTAB_XTD|MTAB_VUN, RA82_DTYPE, NULL, "RA82",
      &ks_set_type, NULL, NULL, "Set RA82 Disk Type" },
    { MTAB_XTD|MTAB_VUN, 0, "TYPE", NULL,
      NULL, &ks_show_type, NULL, "Display device type" },
    { MTAB_XTD|MTAB_VUN|MTAB_VALR, 0, "UNIT", "UNIT=val (0-4095)",
      &ks_set_plug, &ks_show_plug, NULL, "Set/Display Unit plug value" },
    { MTAB_XTD|MTAB_VDV, K_SDI, NULL, "KSDI",
      &ks_set_ctype, NULL, NULL, "Set K.sdi Controller Type" },
    { MTAB_XTD|MTAB_VDV, K_SI4_DISK, NULL, "KSI4",
      &ks_set_ctype, NULL, NULL, "Set K.si 4-port Controller Type" },
    { MTAB_XTD|MTAB_VDV, K_SI8_MICRO, NULL, "KSI8",
      &ks_set_ctype, NULL, NULL, "Set K.si 8-port Controller Type" },
    { MTAB_XTD|MTAB_VDV, K_SCSI, NULL, "KSCSI",
      &ks_set_ctype, NULL, NULL, "Set K.scsi Controller Type" },
    { MTAB_XTD | MTAB_VDV, 0, "TYPE", NULL,
      NULL, &ks_show_ctype, NULL, "Display controller type" },
    { 0 }
    };

DEVICE ks_dev = {
    "KS", ks_unit, ks_reg, ks_mod,
    KS_MAXDR, DEV_RDX, T_ADDR_W, 2, DEV_RDX, 16,
    NULL, NULL, &ks_reset,
    NULL, &ks_attach, &ks_detach,
    &ks_dib, DEV_DEBUG | DEV_HSC | DEV_DISABLE | DEV_DISK | DEV_SECTORS,
    0, ks_debug
    };


/* The version must be at least DS = 3, MC = 00 */

t_stat ks_init (uint16 req, uint16 act)
{
t_bool run;
if (act == K_RUN) {
    uint32 kg_new = kg_init (&run);
    /* A458 (gen-399, the INIT DIT dig's verdict, /tmp/dig-dit/report.md):
       THE DIT RESULT WRITE - the module's own type code, HOME-INDEPENDENT.
       THE CONTRACT (V6.5 INIPIO's DIT walk decoded instruction-level, PM
       0o34230-0o34622, /tmp/dig-dit/ipio65.lst): on the K_RUN BIS (pc
       34440) the walk has already staged the K-Init template through the
       window (C1 125252 -> CM word 0, C2 052525 -> word 2, KIA/CHK ->
       words 4/6, config -> word 0o74, pc 34406) and CLEARED THE RESULT
       CELL (CLR 74(R3) -> CM 0o104, pc 34414); a real module then runs
       its internal diagnostics and writes its TYPE CODE into 0o104 - no
       home, no K-Init assignment needed (TM 4.4/8.3.4 + App D: 001 =
       healthy K.ci, 002 = healthy K.sdi).  The walk polls TST 74(R3) (pc
       34464) 19 times ~12,740 counts apart, then CMP #1 / CMP #2 (pcs
       34506/34516); zero after 19 polls = the verdict MOV #375,R1 (pc
       34500 - the console line's literal 'status = 375') -> slot halt
       (34576) -> CERF 0o42 'Requestor 2 failed INIT DIT'.  THE FILM
       (ReproKH_fwold.txt, V6.50 'System MAX'): 19 reads of
       'CMEM rd (STD): 0000104 = 000000 at 34464' DBG 11764780-11994085,
       all zero - our A295 silence (no home -> write nothing) failed a
       PRE-HOME demand; V8.3 never polls 0o104 as a result cell (its only
       touches = IPVFY's poison-scan of CM 0/2), so the SAME write is
       invisible to the V8.3 boot - Dana's scope receipt: 'this machine
       is one to run arbitrary versions like a vax would', and the WCS
       microcode is byte-identical V6.5/V8.3 - the module always did
       this; only the firmware's dependence changed.  THE IDIOM: the A345
       foreign-write law - the FW reads the cell through the cached
       window path, so hsc_WrMemW + hsc_cch_inval (never a bare PUTW).
       FALSIFIABLE (the dig's, pre-declared): the FIRST poll reads
       000002 (total polls < 19), no 375/halt/CERF, the walk reaches the
       KSTR read (34534), the SUBLBI slot-2 posting + a 'K.sdi startup:
       KH =' line, then the full grammar (forks, asks opc 207, SHOW DISK)
       on V6.5; THE REVERSE-CONTROL: the V8.3 boot indistinguishable
       from the 398 baseline (the write fires there too - same template,
       same run - but nothing reads it). */
    if ((GETW (0000000) == 0125252) && (GETW (0000002) == 0052525)) {
        hsc_WrMemW (CMEMBASE + 0000104, 2);            /* the K.sdi's type code (002 = healthy) */
        hsc_cch_inval (CMEMBASE + 0000104);
        sim_debug (DBG_TRC, &ks_dev,
            "A458: DIT result write - template armed, CM 0104 <- 2 (the K.sdi type code) at %o\n",
            (uint16) inst_pc);
        }
    /* A295: ONLY HOME/ARM ON A VALID KG.  A K_RUN that finds no consumable
       KI (kg_init < 0o100000) must leave the port DEAD - the same rule as
       the K.ci side (hsc_kh.c kh_init).  Before this, ks_dib.cma = 0 on a
       failed scan and the KG_RSL/KG_VRS PUTWs landed at CM 0-relative
       addresses (poison in the exec's low-CM table), AND all four units
       were coscheduled (a disk armed with no home).  Gen 170: the premature
       floppy vec-230 start at t=14.6M gave "K.sdi 2 startup: KH = 000000"
       and wrote CM 74/44; the real home (155040) only came at t=41.6M. */
    if (kg_new >= 0100000) {
        ks_dib.cma = kg_new;
        sim_debug (DBG_TRC, &ks_dev, "K.sdi %d startup: KH = %06o at %o\n", req, ks_dib.cma, (uint16)inst_pc);
        PUTW (ks_dib.cma + KG_RSL, 1);                  /* KG$RSL - result of self test */
        PUTW (ks_dib.cma + KG_VRS, 01452);              /* KG$VRS - version (DS = 3, MC = 42) - A248 ROLLED BACK per Kyle: the original ran every healthy gen since Burke; the fault-2 decode = possibly a fluke */       /* KG$VRS - A248: the versioned format (45=2, 44=52) */
        }
    else
        sim_debug (DBG_TRC, &ks_dev,
            "K.sdi %d startup: no KG (%06o) - port stays DEAD (A295) at %o\n",
            req, kg_new, (uint16) inst_pc);
    /* A414 (gen-359) RETIRED (gen-360): the KI registry presentation -
       NEVER FIRED, and its guard was RIGHT TO REFUSE FOREVER: the KI land
       (CM bytes 4-14) is LIVE FW WORKING CELLS (the gen-359 film: CIMGR's
       heartbeat token entry {KIA=2, CHK=1, the consume negation}, the
       staging TAS at byte 8), AND the entry it wanted to plant ALREADY
       EXISTS - INIPIO plants the ritual entry's C1/C2 at bytes 4/6 (era
       13.59M) and SUBLBI posts the real KIA/CHK at bytes 8/10 every
       ritual.  THE FAULT-02 WALL WAS NEVER A MISSING REGISTRY: the
       gen-359 film sealed it - the A344/A361 presentation layer has been
       EATING the FW's real K-Init packets since gens 267/291 (the
       negate BEFORE the module's own scan -> "no KG" -> SUBLBI's poll
       reads our negate -> the FW believes the module ran -> the Disk
       Server reads a never-delivered version cell -> fault 02).  The
       un-poisoning = the A415 gates (hsc70_pio.c: A344 gated on walk-
       entry liveness, A361 gated on assignment verifiability) + the
       kg_init enable boundary (hsc_kg.c) + the corrected KH$VRS
       (hsc_kh.c).  The old era's proof this scan once ran honestly:
       gens 157/158/185 filmed "KH = 155040" + the 001452 delivery
       reaching HSC> SHOW SYS. */
    if (!run)
        return SCPE_OK;
    if (kg_new < 0100000)                              /* A295: no home -> do not arm */
        return SCPE_OK;
    /* A447: THE KS'S OWN TIMER (gen-374, Dana's ks-tick steer - the
       root-dig's centerpiece, receipted).  The coschedule-with-tmxr_poll
       NEVER FIRED: the 377 film's KS lane = four startup lines, ZERO
       service after the resurrection - the door-nobody-knocks shape
       (the service's tail re-arm never ran because the initial event
       never elapsed).  THE ERA'S KS = EVENT-DRIVEN ABSOLUTE ACTIVATIONS
       (the eb6b4c6 source: the A306-era sim_activate_abs triggers);
       ours swapped those for the mux-poll coschedule and then A306
       lawfully removed the wake - leaving NOTHING.  THE KH PRECEDENT:
       hsc_kh.c's sim_activate_abs(kh_unit, KH_SVC_TICK) - its own
       instruction-count timer, re-armed first every service (the
       A202/A209/A250 lineage, the card-proper cadence, 25000).  The
       ks gets the same treatment; the BODY is A306-safe by
       construction (the DRAT no-op path + the gated A443 ask lane +
       the A446 breath check - nothing consumes uninvited). */
    sim_activate_abs (&ks_unit[0], KS_SVC_TICK);        /* the card-proper cadence */
    sim_activate_abs (&ks_unit[1], KS_SVC_TICK);        /* activate */
    sim_activate_abs (&ks_unit[2], KS_SVC_TICK);        /* activate */
    sim_activate_abs (&ks_unit[3], KS_SVC_TICK);        /* activate */
    }
else {
    sim_debug (DBG_TRC, &ks_dev, "K.sdi %d halt at %o\n", req, (uint16)inst_pc);
    sim_cancel (&ks_unit[0]);
    sim_cancel (&ks_unit[1]);
    sim_cancel (&ks_unit[2]);
    sim_cancel (&ks_unit[3]);
    ks_dib.cma = 0;
    }
return SCPE_OK;
}

t_stat ks_poll (DEVICE *dptr, uint32 addr, int32 interval)
{
HDIB *dibp = (HDIB *)dptr->ctxt;
uint32 ksh, ksa, dt, i;

for (i = 0; i < dptr->numunits; i++) {
    ksh = dibp->cma + KS_0HD + (i * 4);
    if (addr == ksh) {                                  /* addr = DRAT queue? */
        sim_activate_abs (&dptr->units[i], interval);   /* yes, activate unit */
        break;
        }
    dt = GETP (ksh);                                    /* get DRAT pointer */
    if ((addr < dt) && (addr > (dt - 0400))) {          /* addr within DRAT? */
        sim_activate_abs (&dptr->units[i], interval);   /* yes, activate unit */
        break;
        }
    /* A306 v2 (gen-394): THE KSA WRITE TRIGGER RESTORED, era-verbatim
       (eb6b4c6e hsc_ks.c:696-701).  The A306 retirement (gen-184)
       removed this block as "the first half of the anchor-eat" - but
       the anchor-eat's ROOT was kg_receive misconsuming the fork
       blocks as drive-state DCBs, cured generations ago (the A306
       fork-block law itself + the A303 dequeue law + the A443 ask
       lane: the 393 film's service processes the anchor queue
       LEGALLY - A305 RCV/DEQ q=155204 itm=045620, the ks_cmd answer,
       the completion onto the DCB's own 0CQ).  What the retirement
       left behind: THE ANSWER LATENCY.  THE ERA'S ROUND CADENCE (the
       394 decode, both films): the task stages its ask (the anchor
       write at pc 53012 completes the DHD cell = cma+KS_S0+KSA_DHD
       = THIS trigger) -> hsc_mem's write-side notify (A208i v3,
       kg_poll(pa,300), the era's own hsc_mem.c:98 grammar) -> THIS
       block activates the unit at interval 300 -> the answer lands
       ~300 counts later, INSIDE the round breath (era film: park at
       7604 -> wake at 10222 THREE LINES later, 8 rounds at 300-500
       lines each; the era's port ladder 155036->155032->155026->
       155022 advances every pass).  Ours answered on the A447 timer
       (25,000 counts = 80x the era's latency): the task staged,
       found no answer at its 11352 check, fell into the walk
       (server.lst's unit-wait handler at 5216) and the world froze
       - the round grammar needs the answer within the breath.  The
       A447 absolute timer STAYS as the service's life (the
       dead-service law); this trigger is the era's event-driven
       front door, restored.  Falsifiable: the ks_cmd receipt's DBG
       within ~300 counts of the anchors; the 11352 check runs
       post-staging; the parks recur (era: 10); the port ladder
       reaches 155022; the command ladder passes opc 207. */
    ksa = dibp->cma + KS_S0 + KSA_DHD + (i * 16);       /* drive state area */
    if (addr == ksa) {
        sim_activate_abs (&dptr->units[i], interval);   /* yes, activate unit */
        break;
        }
    }
return SCPE_OK;
}

t_stat ks_notify (UNIT *uptr, uint32 ks, uint32 port)
{
uint32 ksa = ks + KS_S0 + (port * 16);                  /* drive state area */
uint32 sq, fl;

fl = GETB (ksa + KSA_STA);                              /* get drive flags */
if ((fl & FLGS_SVC) == 0) {                             /* drive not known to system? */
    sq = GETP (ksa);                                    /* get service queue pointer */
    if (sq == 0) {
//        sim_printf ("Drive service queue is NULL!\n");
        return SCPE_OK;
        }
    if (Q_LOCKED (sq)) {
        sim_printf ("Service queue currently locked\n");
        return SCPE_OK;
        }
    PUTW (ksa, 0);                                      /* clear service queue pointer */
    fl |= FLGS_SVC;
    PUTB (ksa + KSA_STA, fl);                           /* now on service queue */
    kg_send (sq, ksa);                                  /* send drive state area to service queue */
//    sim_printf ("Drive state area sent to service queue\n");
    }
return SCPE_OK;
}

/* Online */

uint16 ks_online (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "ONLINE\n");
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
uptr->flags = uptr->flags | UNIT_ONL;
return 002;
}

/* Disconnect */

uint16 ks_disc (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "DISCONNECT\n");
ks_mode = 0;
uptr->flags = uptr->flags & ~UNIT_ONL;
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
return 002;
}

/* Diagnose */

uint16 ks_diag (UNIT *uptr, uint32 cmd, uint32 rsp)
{
uint8 test = GETW (cmd + 002);                          /* drive resident test to run */
sim_debug_unit (DBG_SDI, uptr, "DIAGNOSE, test = %02X\n", test);
PUTW (rsp, 0xFC);                                       /* response opcode */
return 004;
}

/* Drive clear */

uint16 ks_clear (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "DRIVE CLEAR\n");
ks_mode = 0;
uptr->flags = uptr->flags & ~UNIT_ONL;
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
return 002;
}

/* Get common characteristics */

uint16 ks_getchar (UNIT *uptr, uint32 cmd, uint32 rsp)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
uint32 fmt = GET_FMT (uptr->flags);                     /* get drive format */
struct drvtyp *dtab = &drv_tab[dtyp];

sim_debug_unit (DBG_SDI, uptr, "GET COMMON CHARACTERISTICS\n");
PUTW (rsp + 000, 0x78);                                 /* response opcode */
PUTW (rsp + 002, (dtab->sdiv << 4) | dtab->sto);        /* short TO / SDI version */
PUTW (rsp + 004, dtab->xfrt);                           /* transfer rate */
PUTW (rsp + 006, (dtab->retry << 4) | dtab->lto);       /* long TO / retry # */
if (fmt == FMT_18)
    PUTW (rsp + 010, 0x80 | dtab->rctc);                /* RCT copies / reserved, 0x80 = 576 byte mode allowed */
else
    PUTW (rsp + 010, dtab->rctc);                       /* RCT copies / reserved */
PUTW (rsp + 012, dtab->erl);                            /* error recovery levels */
PUTW (rsp + 014, dtab->eet);                            /* ECC error threshold */
PUTW (rsp + 016, dtab->swr);                            /* software revision */
PUTW (rsp + 020, dtab->hwr);                            /* hardware revision, 0x80 = limited diag support */
PUTW (rsp + 022, 0x7A);                                 /* unique drive ID #1 */
PUTW (rsp + 024, 0x0A);
PUTW (rsp + 026, 0x00);                                 /* unique drive ID #2 */
PUTW (rsp + 030, 0x00);
PUTW (rsp + 032, 0x00);                                 /* unique drive ID #3 */
PUTW (rsp + 034, 0x00);
PUTW (rsp + 036, dtab->mod);                            /* drive type identifier */
PUTW (rsp + 040, dtab->revs);                           /* drive revs/s */
PUTW (rsp + 042, 0x00);
PUTW (rsp + 044, 0x00);
PUTW (rsp + 046, 0x00);
PUTW (rsp + 050, 0x00);
PUTW (rsp + 052, 0x00);
PUTW (rsp + 054, 0x00);
PUTW (rsp + 056, 0x00);
return 030;
}

/* Get subunit characteristics */

uint16 ks_getsubchar (UNIT *uptr, uint32 cmd, uint32 rsp)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
struct drvtyp *dtab = &drv_tab[dtyp];

sim_debug_unit (DBG_SDI, uptr, "GET SUBUNIT CHARACTERISTICS\n");
PUTW (rsp + 0000, 0x77);                                /* response opcode */
PUTW (rsp + 0002, dtab->lcyl & 0xFF);                   /* low order LBN space in cylinders */
PUTW (rsp + 0004, (dtab->lcyl >> 8) & 0xFF);
PUTW (rsp + 0006, (dtab->lcyl >> 16) & 0xFF);           /* high order LBN space in cylinders */
PUTW (rsp + 0010, (dtab->lcyl >> 24) & 0xFF);
PUTW (rsp + 0012, dtab->gpc);                           /* groups/cylinder */
PUTW (rsp + 0014, 0x00);                                /* start LBN / start XBN? */
PUTW (rsp + 0016, dtab->tpg);                           /* tracks/group */
PUTW (rsp + 0020, 0x00);                                /* start RBN / start DBN? */
PUTW (rsp + 0022, dtab->rbn);                           /* RBNs/track */
PUTW (rsp + 0024, 0x00);                                /* reserved */
PUTW (rsp + 0026, dtab->dps);                           /* data preamble size */
PUTW (rsp + 0030, dtab->hps);                           /* header preamble size */
PUTW (rsp + 0032, dtab->media & 0xFF);                  /* media type low */
PUTW (rsp + 0034, (dtab->media >> 8) & 0xFF);
PUTW (rsp + 0036, (dtab->media >> 16) & 0xFF);          /* media type high */
PUTW (rsp + 0040, (dtab->media >> 24) & 0xFF);
PUTW (rsp + 0042, dtab->fcts & 0xFF);                   /* FCT copy size in XBNs */
PUTW (rsp + 0044, (dtab->fcts >> 8) & 0xFF);
PUTW (rsp + 0046, dtab->fmt[FMT_16].sect);              /* LBNs/track (16-bit) */
PUTW (rsp + 0050, dtab->fmt[FMT_16].gof);               /* group offset (16-bit) */
PUTW (rsp + 0052, dtab->fmt[FMT_16].lbn & 0xFF);        /* LBNs in host area low (16-bit) */
PUTW (rsp + 0054, (dtab->fmt[FMT_16].lbn >> 8) & 0xFF);
PUTW (rsp + 0056, (dtab->fmt[FMT_16].lbn >> 16) & 0xFF); /* LBNs in host area high (16-bit) */
PUTW (rsp + 0060, (dtab->fmt[FMT_16].lbn >> 24) & 0xFF);
PUTW (rsp + 0062, dtab->fmt[FMT_16].rcts & 0xFF);       /* RCT size in LBNs (16-bit) */
PUTW (rsp + 0064, (dtab->fmt[FMT_16].rcts >> 8) & 0xFF);
PUTW (rsp + 0066, dtab->fmt[FMT_18].sect);              /* LBNs/track (18-bit) */
PUTW (rsp + 0070, dtab->fmt[FMT_18].gof);               /* group offset (18-bit) */
PUTW (rsp + 0072, dtab->fmt[FMT_18].lbn & 0xFF);        /* LBNs in host area low (18-bit) */
PUTW (rsp + 0074, (dtab->fmt[FMT_18].lbn >> 8) & 0xFF);
PUTW (rsp + 0076, (dtab->fmt[FMT_18].lbn >> 16) & 0xFF); /* LBNs in host area high (18-bit) */
PUTW (rsp + 0100, (dtab->fmt[FMT_18].lbn >> 24) & 0xFF);
PUTW (rsp + 0102, dtab->fmt[FMT_18].rcts & 0xFF);       /* RCT size in LBNs (18-bit) */
PUTW (rsp + 0104, (dtab->fmt[FMT_18].rcts >> 8) & 0xFF);
PUTW (rsp + 0106, dtab->xcyl & 0xFF);                   /* XBN space in cylinders */
PUTW (rsp + 0110, (dtab->xcyl >> 8) & 0xFF);
PUTW (rsp + 0112, dtab->drg);                           /* DBN readonly groups */
PUTW (rsp + 0114, dtab->dcyl & 0xFF);                   /* DBN space in cylinders */
PUTW (rsp + 0116, (dtab->dcyl >> 8) & 0xFF);
return 050;
}

/* Get status */

uint16 ks_getsts (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "GET STATUS\n");
PUTW (rsp + 000, 0xF6);                                 /* response opcode */
PUTW (rsp + 002, uptr->unit_plug);                      /* unit number (low) */
PUTW (rsp + 004, UMSK_U1 | ((uptr->unit_plug >> 8) & 0xF)); /* unit number (high) / subunit mask */
if (uptr->flags & UNIT_ATT)                             /* attached? */
    PUTW (rsp + 006, REQ_SR | REQ_PS | REQ_RU);         /* request byte - drive ready */
else
    PUTW (rsp + 006, REQ_PS);                           /* request byte - drive not ready */
PUTW (rsp + 010, ks_mode);                              /* mode byte */
PUTW (rsp + 012, 0x00);                                 /* error byte */
PUTW (rsp + 014, 0x00);                                 /* controller byte */
PUTW (rsp + 016, 0x00);                                 /* retry-fail code */
PUTW (rsp + 020, 0x00);                                 /* extended drive status */
PUTW (rsp + 022, 0x00);                                 /* extended drive status */
PUTW (rsp + 024, 0x00);                                 /* extended drive status */
PUTW (rsp + 026, 0x00);                                 /* extended drive status */
PUTW (rsp + 030, 0x00);                                 /* extended drive status */
PUTW (rsp + 032, 0x00);                                 /* extended drive status */
PUTW (rsp + 034, 0x00);                                 /* extended drive status */
PUTW (rsp + 036, 0x00);                                 /* end of frame */
return 020;
}

/* Read memory */

uint16 ks_rdmem (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "READ MEMORY\n");
PUTW (rsp, 0x72);                                       /* response opcode */
return 030;
}

/* Recalibrate */

uint16 ks_recal (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "RECALIBRATE\n");
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
return 002;
}

/* Seek */

uint16 ks_seek (UNIT *uptr, uint32 cmd, uint32 rsp)
{
uint32 cyl, grp;
cyl = GETB (cmd + 004);
cyl = cyl << 8;
cyl = cyl | GETB (cmd + 002);
grp = GETB (cmd + 006);
sim_debug_unit (DBG_SDI, uptr, "SEEK, cyl = %d, grp = %d\n", cyl, grp);
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
return 002;
}

uint16 ks_chmode (UNIT *uptr, uint32 cmd, uint32 rsp)
{
uint8 msk, val;
val = GETB (cmd + 002);                                 /* new mode value */
msk = GETB (cmd + 004);                                 /* mask */
ks_mode = (ks_mode & ~msk) | (val & msk);
sim_debug_unit (DBG_SDI, uptr, "CHANGE MODE\n");
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
return 002;
}

uint16 ks_chflag (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "CHANGE CONTROLLER FLAGS\n");
PUTW (rsp, 0x7E);                                       /* response opcode - COMPLETED */
return 002;
}

uint16 ks_topology (UNIT *uptr, uint32 cmd, uint32 rsp)
{
sim_debug_unit (DBG_SDI, uptr, "TOPOLOGY\n");
PUTW (rsp, 0x6F);                                       /* TOPOLOGY RESPONSE */
return 020;
}

/* SDI level 2 command */

uint16 ks_cmd (UNIT *uptr, uint32 cmd, uint32 rsp)
{
uint8 opc = GETB (cmd);                                 /* get SDI opcode */
uint16 rsz = 0;
/* A451: THE RESPONSE WITNESS (gen-378).  The 385 ask cycle ran complete
   (the KS STRUCT + KGWW receipts) but left an anomaly: the DCB's RSB
   field = 000003 -> rsp = 3<<2 = CM 0o14 (the FW's ATTENTION-MAILBOX
   block - the CIE ring's own cells, hsc_mem's rd+wr arms!), rsz came
   back 0o30, and NO response writes appeared in the KGWW burst - the
   response's content/destination question rides the next film.  This
   prints the ask's shape (opcode, buffer words, response target) at
   entry and the rsz at exit; ks_cmd is rare (one per ask) - no valve. */
sim_debug_unit (DBG_SDI, uptr,
    "A451: ks_cmd opc=%o cmd=%06o rsp=%06o (w0=%06o w1=%06o)\n",
    opc, cmd, rsp, GETW (cmd), GETW (cmd + 2));

switch (opc) {
    case 0x81:                                          /* CHANGE MODE */
        rsz = ks_chmode (uptr, cmd, rsp);
        break;

    case 0x82:                                          /* CHANGE CONTROLLER FLAGS */
        rsz = ks_chflag (uptr, cmd, rsp);
        break;

    case 0x03:                                          /* DIAGNOSE */
        rsz = ks_diag (uptr, cmd, rsp);
        break;

    case 0x84:                                          /* DISCONNECT */
        rsz = ks_disc (uptr, cmd, rsp);
        break;

    case 0x05:                                          /* DRIVE CLEAR */
        rsz = ks_clear (uptr, cmd, rsp);
        break;

    case 0x87:                                          /* GET COMMON CHARACTERISTICS */
        rsz = ks_getchar (uptr, cmd, rsp);
        break;

    case 0x88:                                          /* GET SUBUNIT CHARACTERISTICS */
        rsz = ks_getsubchar (uptr, cmd, rsp);
        break;

    case 0x09:                                          /* GET STATUS */
        rsz = ks_getsts (uptr, cmd, rsp);
        break;

    case 0x0A:                                          /* SEEK */
        rsz = ks_seek (uptr, cmd, rsp);
        break;

    case 0x8B:                                          /* ONLINE drive */
        rsz = ks_online (uptr, cmd, rsp);
        break;

    case 0x8D:                                          /* READ MEMORY */
        rsz = ks_rdmem (uptr, cmd, rsp);
        break;

    case 0x8E:                                          /* RECALIBRATE */
        rsz = ks_recal (uptr, cmd, rsp);
        break;

    case 0x90:                                          /* TOPOLOGY */
        rsz = ks_topology (uptr, cmd, rsp);
        break;

    default:
        /* A247: THE MISROUTE DUMP.  Gen 108: 80x "0x33" during the
           early SDI scan - 0x33 = half of 0x3333 = the FW's free-pool
           POISON (the notebook: the 0o31463/146314 patterns), and the
           CI's DGREC opcode is ALSO 0x33 - two candidates: (a) the
           DC_CMD pointer = poison-decoded -> reading a poison cell as
           the opcode (the A217 wild-deref class!), or (b) real CI
           DGREC traffic routed into the SDI command path (Kyle's
           wrong-packet read).  Dump the evidence: the cmd buffer's
           address + its first bytes + the DC's own address - the next
           run names the source. */
        sim_printf ("Unknown SDI level 2 command: 0x%02X\n", opc);
        sim_debug_unit (DBG_SDI, uptr,
            "A247: misroute - dc %o cmd %o first %o %o\n",
            cmd, cmd, GETW (cmd), GETW (cmd + 002));
        PUTW (rsp, 0x7E);                               /* response opcode */
        rsz = 2;
        break;
        }

PUTB (rsp + 1, 0x71);                                   /* start of frame */
for (int i = 3; i < (rsz << 1); i = i + 2)
    PUTB (rsp + i, 0xD4);                               /* continue frame */
/* A266: THE EOF MARKER MUST NOT CLOBBER THE LAST DATA BYTE.  The old
   PUTW wrote the whole word rsz-1: data byte <- 0x00, tag <- 0xB2.  For
   GET SUBUNIT CHARACTERISTICS (rsz=050=40) the builder's LAST field is
   PUTW(rsp+0116, dcyl>>8) = the SAME offset (39*2=78=0o116) - the DBN
   space-in-cylinders HIGH BYTE was being zeroed by our own frame
   marker.  The SDI task builds drive geometry from that response; a
   truncated cylinder count poisons every bounds-checked walk that
   follows (the gen-141 CMP -(R4) scan that ran off into 177777x).
   GET STATUS's last field is already 0, so its EOF write LOOKED
   harmless - which is why the crash tracked the SUBUNIT-response era.
   Write ONLY the tag byte; the data byte stays what the builder wrote. */
PUTB (rsp + ((rsz - 1) << 1) + 1, 0xB2);                /* end of frame tag only */
sim_debug_unit (DBG_SDI, uptr,                          /* A451: the exit half (see the entry note) */
    "A451: ks_cmd done opc=%o rsz=%o rsp0=%06o\n", opc, rsz, GETW (rsp));
return rsz;
}

/* Get realtime drive status */

void ks_rtds (UNIT *uptr, uint32 rsp)
{
uint16 sts = 0;
sim_debug_unit (DBG_SDI, uptr, "LINE STATUS\n");
if (uptr->flags & UNIT_ONL)
    sts = RTDS_RWR;                                     /* READ/WRITE READY */
else
    sts = RTDS_AVL | RTDS_ATN | RTDS_RR;                /* AVAILABLE, RECEIVER READY */
PUTW (rsp, sts);
}

void ks_process_dcb (UNIT *uptr, uint32 ks, uint32 port)
{
uint32 ksa = ks + KS_S0 + (port * 16);                  /* drive state area */
uint32 dc, cq, rsp, opc, rsz, cmd, fct;

for (int j = 0; j < 20; j++) {
    dc = GETP (ksa + KSA_DHD);                          /* get DCB */
    if (dc == 0)
        break;

    cq = GETP (dc + DC_0CQ);                            /* get success queue */
    if (cq == 0)
        break;

    if (Q_LOCKED (cq))                                  /* success queue locked? */
        break;

    dc = kg_receive (ksa + KSA_DHD);                    /* dequeue from drive state area */
    /* A249 RETIRED (the A250 era): the per-lane gate = dead code -
       gen 116's zero-fire boot proved the enabled port never races
       the staging.  The A249d choke-point gate in kg_receive (the
       segfault fence) stays as the honest insurance. */
    if (dc == 0)
        break;

    kg_print_struct (NULL, uptr, dc, dc_stc);

    rsp = GETP (dc + DC_RSB);                           /* get response buffer */
    /* A281 RETIRED (gen-367, with the ask lane's restoration): the DU$
       rsp-route was born of the anchor-eat era - when kg_receive
       misconsumed the fork blocks, the DCBs it "answered" carried small
       RSBs that GETP<<2 sprayed over the FW's low-CM pointer table.  The
       root-dig's era decode: the REAL DCBs (staged by the MSCP at the
       DHD/DTL anchors) carry genuine PUTP-encoded RSBs - the era's plain
       form (era hsc_ks.c:1060, rsp = GETP(dc+DC_RSB), no route) is the
       contract.  The misroute is dead code while the lane sleeps; with
       the lane awake it would be a lie. */
    opc = GETW (dc + DC_STA);
    rsz = 0;
    switch (opc & 0177400) {
        case 014400:                                    /* ECHO DATA */
            sim_debug_unit (DBG_SDI, uptr, "ECHO DATA\n");
            cmd = GETW (dc + DC_CMD);                   /* get immediate */
            PUTW (rsp, cmd);                            /* copy to response */
            break;
        case 010400:                                    /* LINE STATUS */
            ks_rtds (uptr, rsp);
            break;
        default:
            cmd = GETP (dc + DC_CMD);                   /* get command buffer */
            if (cmd)
                rsz = ks_cmd (uptr, cmd, rsp);
            else {
                sim_printf ("No command pointer\n");
                PUTW (rsp, 0x7E);                       /* write response word */
                }
            break;
        }
    fct = GETW (dc + DC_FCT);
    fct = fct - rsz;
    PUTW (dc + DC_FCT, fct);                            /* set response length */
    /* A444v2: THE BANK-AWARE HEAD REPAIR (gen-369).  v1 never fired - the
       mid-hang park's live receipts: the 0CQ target (CM 111524) reads
       000000 (not either poison literal - guard 1's honest refusal; the
       builder's sweep zeroed it), and the ECB block (015032-015036) reads
       ALL POISON while the film shows the handler writing 020600 to 15034
       x2062 - THE WRITES AND THE CELL DISAGREE.  THE LAYER (the A308b
       law, hsc_mem.c:1190-1195): hsc_RdMemW/hsc_WrMemW apply the PCSR
       bank swaps INSIDE (CM: pa += CMEMSIZE>>1 on PCSR_CBK) - the FW's
       ECB accesses ride the window -> the pa accessors -> the SWAPPED
       array view; the camera prints the bank-NORMALIZED pa (so the film
       cannot tell the banks apart); and the raw C-side GETW/PUTP read
       the UNSWAPPED view.  If the handler's context carries CBK, its ECB
       lives at +0o200000 words and v1 (and its repair write!) touched
       the empty twin.  v2: the witness prints the whole guard world
       every ask round (cbk/bank/cqval/head/link - the instrument AND the
       build reporter); the never-live class widens to ZERO-or-poison
       (the live truth); the head read, the link check, and the repair
       write all go through the bank-adjusted address - the same view the
       FW's own accesses answer.  The A259/A409 tradition and the A303
       no-duplicate law carry over unchanged. */
    {
    extern int32 PCSR;                                  /* the per-file extern law (hsc_io.c:132's idiom) */
    uint32 bank = (PCSR & PCSR_CBK) ? (CMEMSIZE >> 1) : 0;
    uint32 cqval = GETW (cq);
    uint32 ecb_head = GETW (015034 + bank);
    uint32 head_lnk = (ecb_head > 1) ? GETW ((ecb_head << 2) + bank) : 1;
    sim_debug_unit (DBG_SDI, uptr,
        "A444v2: ask round - cbk=%o bank=%o cq=%o cqval=%o head=%o lnk=%o dc=%o\n",
        (PCSR & PCSR_CBK) != 0, bank, cq, cqval, ecb_head, head_lnk, dc);
    if (((cqval == 0) || (cqval == 0146314) || (cqval == 0031463)) &&
        (ecb_head > 1) && (head_lnk == 0)) {
        PUTP (015034 + bank, dc);                       /* the era's token, the FW's bank */
        sim_debug_unit (DBG_SDI, uptr,
            "A444v2: HEAD REPAIR - bank=%o ECB015034 <- %o (was %o)\n",
            bank, GETP (dc), ecb_head);
        }
    else
        kg_send (cq, dc);                               /* the normal path */
    }
    }
}

/* A281 v2: the small-RSB DU$ router.  A decoded RSB >= 040000 is a
   real buffer (the GET STATUS inline buffers) - used as-is.  A small
   decoded RSB is a PUTP-encoded offset RELATIVE to the DC's DU$
   pointer (DC$DUC, a RAW CM pointer): the drive characteristics
   belong in the drive-unit structure - the task's world is the DU$.
   The FW's handler and the task both read the DU$; the low-CM
   (the old spray target) is the FW's builder table.  If the DUC is
   not a sane raw pointer, fall back to the old decoded address. */

uint32 ks_rsp_route (uint32 rsp, uint32 dc)
{
uint32 duc;

if (rsp >= 040000)                                      /* a real buffer? */
    return rsp;
duc = GETW (dc + DC_DUC);                              /* the DU$ pointer (raw) */
if ((duc < 0400) || (duc >= CMEMSIZE) || (duc & 1))     /* A253-style sanity gate */
    return rsp;                                         /* not sane - fall back */
return duc + rsp;                                       /* DU$ + the decoded offset */
}

void ks_read_fct (UNIT *uptr, uint32 dma)
{
uint32 fmt = GET_FMT (uptr->flags);

if (fmt == FMT_18)
    PUTDW (dma + 0000, FMT_576);                        /* bytes/sector */
else
    PUTDW (dma + 0000, FMT_512);                        /* bytes/sector */
PUTDW (dma + 0002, 6);                                  /* format instance */
PUTDW (dma + 0004, 0xCD15);                             /* volume serial (low) */
PUTDW (dma + 0006, 0x075B);                             /* volume serial (high) */
PUTDW (dma + 0010, 0x00);
PUTDW (dma + 0012, 0x00);
PUTDW (dma + 0014, 0x00);                               /* first formatted */
PUTDW (dma + 0016, 0x00);
PUTDW (dma + 0020, 0xFF);
PUTDW (dma + 0022, 0xFF);
PUTDW (dma + 0024, 0x00);                               /* date formatted */
PUTDW (dma + 0026, 0x00);
PUTDW (dma + 0030, 0xFF);
PUTDW (dma + 0032, 0xFF);
PUTDW (dma + 0034, 0x00);                               /* bad PBNs in FCT (512 - low) */
PUTDW (dma + 0036, 0x00);                               /* bad PBNs in FCT (512 - high) */
PUTDW (dma + 0040, 0x00);                               /* bad PBNs in FCT (576 - low) */
PUTDW (dma + 0042, 0x00);                               /* bad PBNs in FCT (576 - high) */
PUTDW (dma + 0044, 63);                                 /* scratch area offset */
PUTDW (dma + 0046, 417);                                /* size (not last) */
PUTDW (dma + 0050, 289);                                /* size (last) */
PUTDW (dma + 0052, 0);                                  /* flags */
PUTDW (dma + 0054, 0);                                  /* format version */
}

void ks_read_rct (uint32 dma)
{
PUTDW (dma + 0000, 0xCD15);                             /* serial number (low) */
PUTDW (dma + 0002, 0x075B);                             /* serial number (high) */
PUTDW (dma + 0004, 0);
PUTDW (dma + 0006, 0);
PUTDW (dma + 0010, 0);                                  /* flags */
PUTDW (dma + 0012, 0);
PUTDW (dma + 0014, 1000);                               /* LBN being replaced (low) */
PUTDW (dma + 0016, 0);                                  /* LBN being replaced (high) */
PUTDW (dma + 0020, 33)                                  /* replacement RBN (low) */;
PUTDW (dma + 0022, 0);                                  /* replacement RBN (high) */
PUTDW (dma + 0024, 32);                                 /* bad RBN (low) */
PUTDW (dma + 0026, 0);                                  /* bad RBN (high) */
PUTDW (dma + 0030, 0);                                  /* cache ID */
PUTDW (dma + 0032, 0);
PUTDW (dma + 0034, 0);
PUTDW (dma + 0036, 0);
PUTDW (dma + 0040, 0);                                  /* cache incarnation (low) */
PUTDW (dma + 0042, 0);                                  /* cache incarnation (high) */
PUTDW (dma + 0044, 0);                                  /* incarnation date */
PUTDW (dma + 0046, 0);
PUTDW (dma + 0050, 0);
PUTDW (dma + 0052, 0);
}

/* Diagnostic block pattern */

const uint16 ks_dbn[3] = {
    0155555,
    0133333,
    0066666
    };

/* See ILDISK:51440 for alogrithm */

uint16 ks_edc (uint32 dma)
{
uint16 edc = 0105;
for (int i = 0; i < 256; i++) {
    edc = edc ^ GETDW (dma + (i << 1));
    if (edc & 0100000) {
        edc = edc << 1;
        edc++;
        }
    else
        edc = edc << 1;
    }
return edc;
}

t_stat ks_read_lbn (UNIT *uptr, uint32 dma, uint32 lbn)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
uint32 fmt = GET_FMT (uptr->flags);                     /* get drive format */
struct drvtyp *dtab = &drv_tab[dtyp];
struct drvfmt *ftab = &dtab->fmt[fmt];
t_seccnt sects, sectsread;
uint16 *xbuf = (uint16 *)uptr->ksxb;
t_stat r;

if (lbn >= ftab->lbn) {                                 /* outside host area? */
    lbn = lbn - ftab->lbn;
    if ((lbn % ftab->rcts) == 0)                        /* first block of RCT? */
        ks_read_rct (dma);                              /* read RCT */
    }
else {
    sects = 1;
    r = sim_disk_rdsect (uptr, lbn, (uint8 *)xbuf, &sectsread, sects);
    if (r != SCPE_OK)
        return r;
    for (int i = 0; i < 256; i++) {
        PUTDW (dma + (i << 1), xbuf[i]);
        }
    }
PUTDW (dma + 01000, ks_edc (dma));
return SCPE_OK;
}

t_stat ks_write_lbn (UNIT *uptr, uint32 dma, uint32 lbn)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
uint32 fmt = GET_FMT (uptr->flags);                     /* get drive format */
struct drvtyp *dtab = &drv_tab[dtyp];
struct drvfmt *ftab = &dtab->fmt[fmt];
t_seccnt sects, sectswritten;
uint16 *xbuf = (uint16 *)uptr->ksxb;
t_stat r;

if (lbn < ftab->lbn) {                                  /* host area? */
    for (int i = 0; i < 256; i++) {
        xbuf[i] = GETDW (dma + (i << 1));
        }
    sects = 1;
    r = sim_disk_wrsect (uptr, lbn, (uint8 *)xbuf, &sectswritten, sects);
    if (r != SCPE_OK)
        return r;
    }
return SCPE_OK;
}

void ks_read_rbn (UNIT *uptr, uint32 dma, uint32 lbn)
{
}

void ks_read_xbn (UNIT *uptr, uint32 dma, uint32 lbn)
{
if (lbn == 0)
    ks_read_fct (uptr, dma);                            /* read FCT */
}

void ks_read_dbn (UNIT *uptr, uint32 dma, uint32 lbn)
{
uint16 *dbn = (uint16 *) uptr->dbn;
uint32 ptn = 0;

if (lbn > uptr->dbn_size) {                             /* read only group? */
    PUTDW (dma + 0000, 0177777);
    for (int i = 0; i < 256; i++) {
        PUTDW (dma + 0002 + (i << 1), ks_dbn[ptn++]);
        if (ptn == 3)
            ptn = 0;
        }
    }
else {
    dbn = &dbn[lbn * 256];
    for (int i = 0; i < 256; i++) {
        PUTDW (dma + (i << 1), dbn[i]);
        }
    }
PUTDW (dma + 01000, ks_edc (dma));
}

void ks_write_dbn (UNIT *uptr, uint32 dma, uint32 lbn)
{
uint16 *dbn = (uint16 *) uptr->dbn;
if (lbn > uptr->dbn_size)                               /* read only group? */
    return;                                             /* yes, ignore write */
dbn = &dbn[lbn * 256];
for (int i = 0; i < 256; i++) {
    dbn[i] = GETDW (dma + (i << 1));
    }
}

const char *ot_names[] = {
    "LBN",
    "RBN",
    "XBN",
    "DBN"
    };

void ks_process_frb (UNIT *uptr, uint32 frb, uint32 cyl, uint32 sct)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
uint32 fmt = GET_FMT (uptr->flags);                     /* get drive format */
struct drvtyp *dtab = &drv_tab[dtyp];
struct drvfmt *ftab = &dtab->fmt[fmt];
uint32 bd, scnt, dma, lbn, trk, rte, opc, ot;
uint32 ks = ks_dib.cma;

lbn = GETB (frb + F_HLBN);                              /* high LBN */
lbn = lbn << 16;
lbn = lbn | GETW (frb + F_LLBN);                        /* low LBN */
ot = GETB (frb + F_HLBN + 1) >> 6;                      /* offset type */
trk = GETW (frb + F_TRK);                               /* track */
scnt = GETB (frb + F_SCNT);                             /* sector count */
rte = GETP (frb + F_RTE);                               /* get route */
opc = GETB (rte + V_OPCD);                              /* get opcode from route */
/* A249b RETIRED (the A250 era): dead code, same verdict as the lanes -
   the enabled port never reads mid-staging routes. */
kg_print_struct (NULL, uptr, frb, frb_stc);
sim_debug_unit (DBG_FRB, uptr, "%07o, %s: %d, CYL: %d, TRK: %d, SCT: %d, SCNT: %d, OPC: %o\n", frb, ot_names[ot], lbn, cyl, trk, sct, scnt, opc);
if (opc == V_DR) {                                     /* disk read */
    for (int i = 0; i < scnt; i++) {
        bd = GETP (ks_dib.cma + KG_FBU);               /* get a free data memory buffer */
        bd = kg_receive (bd);
        dma = GETW (bd + 002);
        dma = (dma << 6) & DMEMMASK;

        for (int j = 0; j < 288; j++) {                 /* clear buffer */
            PUTDW (dma + (j << 1), 0);
            }

        PUTDW (dma + B_HDRS + 000, lbn & 0177777);      /* header */
        PUTDW (dma + B_HDRS + 002, lbn >> 16);
        PUTDW (dma + B_HDRS + 004, lbn & 0177777);
        PUTDW (dma + B_HDRS + 006, lbn >> 16);
        PUTDW (dma + B_HDRS + 010, lbn & 0177777);
        PUTDW (dma + B_HDRS + 012, lbn >> 16);
        PUTDW (dma + B_HDRS + 014, lbn & 0177777);
        PUTDW (dma + B_HDRS + 016, lbn >> 16);

        switch (ot) {
            case OT_LBN:
                ks_read_lbn (uptr, dma + B_DATA, lbn);
                break;
            case OT_RBN:
                ks_read_rbn (uptr, dma + B_DATA, lbn);
                break;
            case OT_XBN:
                ks_read_xbn (uptr, dma + B_DATA, lbn);
                break;
            case OT_DBN:
                ks_read_dbn (uptr, dma + B_DATA, lbn);
                break;
            }

        kg_send (frb + F_BFHD, bd);                     /* queue buffer to the FRB */
        sct++;
        lbn++;
        }
    }
else if (opc == V_DW) {                                 /* disk write */
    bd = GETP (frb + F_BFHD);
    for (int k = 0; k < scnt; k++) {
        if (bd == 0)
            break;
        dma = GETW (bd + 002);
        dma = (dma << 6) & DMEMMASK;

        switch (ot) {
            case OT_LBN:
                ks_write_lbn (uptr, dma + B_DATA, lbn);
                break;
            case OT_DBN:
                ks_write_dbn (uptr, dma + B_DATA, lbn);
                break;
            }

        bd = GETP (bd);
        sct++;
        lbn++;
        }
    }
else if ((opc == V_FI) || (opc == V_FS)) {              /* format */
    /* no operation */
    }
else
    sim_printf ("Unknown route opcode for K.sdi: %o\n", opc);

if ((ot == OT_LBN) && (lbn >= ftab->lbn) && ((ks_mode & MODE_OB) == 0)) /* outside host area? */
    PUTW (frb + F_ESUM, 1);
//    kg_route_frb (uptr, ks, frb, FALSE);
//else
    kg_route_frb (uptr, ks, frb, TRUE);
}

void ks_process_drat (UNIT *uptr, uint32 ks, uint32 port)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
uint32 fmt = GET_FMT (uptr->flags);                     /* get drive format */
struct drvtyp *dtab = &drv_tab[dtyp];
struct drvfmt *ftab = &dtab->fmt[fmt];
uint32 ksh = ks + KS_0HD + (port * 4);                  /* DRAT queue */
uint32 kfl = ks - KS_0FL - (port * 4);                  /* port flags */
uint32 dt, cyl, fq, cnt, cq, frb, fc, flg, rte;
uint32 sect = ftab->sect + dtab->rbn;

dt = GETP (ksh + Q_HEAD);                               /* get DRAT */
if (dt == 0)
    return;

//kg_print_struct (NULL, uptr, dt, dt_stc);
sim_debug_unit (DBG_DRAT, uptr, "DRAT: %07o\n", dt);

cyl = GETW (dt + DT_CYL);                               /* get current cylinder */
fq = dt - (sect * 4);                                   /* 4 bytes for queue head/tail */
cnt = GETW (dt + DT_CNT);

fc = 0;
for (int j = 0; j < 50; j++) {                          /* prevent endless loop */
    frb = kg_receive (dt + DT_HST + 004);               /* get next FRB */
    if (frb == 0)
        break;
    fc++;
    cq = GETP (dt + DT_HST + 002);
    kg_send (cq, frb);
    }
if (fc > 0)
    sim_debug_unit (DBG_DRAT, uptr, "%d FRBs pre-processed\n", fc);

fc = 0;
for (int k = 0; k < sect; k++) {                        /* for each sector */
    for (int j = 0; j < 50; j++) {                      /* prevent endless loop */
        frb = kg_receive (fq + (k << 2));               /* get next FRB */
        if (frb == 0)
            break;
        PUTP (frb + F_DRAT, dt);
        rte = GETP (frb + F_RTE);                       /* get route */
        flg = GETB (rte + V_FLGS);                      /* get flags from route */
        ks_process_frb (uptr, frb, cyl, k);
        fc++;
        if (((flg & V_NC) == 0) && (cnt > 0))
            cnt = cnt - 1;
        }
    }
if (fc > 0)
    sim_debug_unit (DBG_DRAT, uptr, "%d FRBs processed\n", fc);

PUTW (dt + DT_CNT, cnt);                                /* update counter */

if (cnt == 0) {                                         /* all operation complete? */
    dt = kg_receive (ksh + Q_HEAD);                     /* dequeue DRAT */
    cq = GETP (dt + DT_CQ);                             /* get DRAT completion queue */
    kg_send (cq, dt);                                   /* send DRAT to completion queue */
    flg = GETW (kfl);
    flg = flg | 0100000;                                /* FIXME: This is expected by ILDISK */
    PUTW (kfl, flg);
    sim_debug_unit (DBG_DRAT, uptr, "DRAT completed\n");
    }
}

t_stat ks_svc (UNIT *uptr)
{
DEVICE *dptr = find_dev_from_unit (uptr);
uint32 port = (uint32) (uptr - dptr->units);
HDIB *dib = (HDIB *) dptr->ctxt;
uint32 ks = dib->cma;                                   /* K.sdi control area */
uint32 ksa, cq, dc;

/* A446 v6: RETIRED - THE SECOND POST (gen-397, the ordering-audit
   dig's verdict, cross-checked on raw lines in the main lane).  THE
   CASE: the dig's first-inversion diff (era cmemwr_eb6d.log vs
   ReproKH_396) found the era's 037764 FILM-SILENT from its registering
   consume (era 4466930) to its boundary park (era 4467124 - the
   boundary check at 4467120 read 000000 EMPTY with all four +300
   answers still in flight: THE ERA HOLDS IN-FLIGHT ANSWERS UNTIL THE
   ASKER PARKS), while OUR film holds TWO posts onto 037764 before any
   check could run: the MEAL (DBG 15595351, kg_send q=037764 itm=054754
   via ks_notify's own chain-forward - the A453-FWD receipt 'FWD
   q=054760 -> sq=037764' names the former mystery sender; the era's
   invisible equivalent) and THIS BLOCK's SECOND POST at DBG 22262833
   (its gates went green only AFTER the FW's registering consume #1
   emptied the queue at 22262142 and the A455 chain completed) - AN
   EVENT CLASS WITH NO ERA COUNTERPART (the era's queue: zero posts,
   194 lines of silence).  The second post re-staged the consumed item,
   so answer 1's chain-forward (kg_send q=037764 itm=053740
   pre-head=013173, same count) took the NON-EMPTY branch = THE
   LINK-APPEND (KGWW 054754 <- 012770) - the one event class the era's
   boundary round cannot produce; the consume at 11400 (MOV @(SP)+,@R1,
   exec_full.lst:1733) then planted 012770 as the head (the poison
   re-formed via a NEW author), the follow-consume advanced the round
   mid-load, the user-road dispatch fired 0o600 bytes short of the jump
   cell, TRAP_ILOP at DBG 22264064.  THE SCAFFOLD LAW: A446 was born
   (gen-373) as THE poster when nothing else posted; A455 (gen-395)
   restored the real builder (ks_notify, era hsc_ks.c:711-734, the core
   :726-731, the FLGS_SVC once-per-arming grammar re-armed only by the
   FW's own retire/ritual pass - era 4466932-39/4467281-88); the v5
   gates then made A446 a DUPLICATE poster.  v6 = the retirement: NO
   post, ever - the notify chain owns the disk list.  The old gates
   stay as a one-shot would-have-fired receipt (the A409-RETIRED
   idiom); the A451 pre-head cameras catch any residual poster on
   q=037764 - if the boundary check still reads non-empty, the culprit
   lane names itself.  THE FALSIFIABLE, pre-declared both ways: (A) THE
   PARK BRANCH - check #2 reads 0037764 = 000000 at 11352, the FW parks
   (wr 0037764 = 000001 at 7604, our first ever on 037764), the
   chain-forward meets pre-head=000001 (head-REPLACE, no link), the
   wake family fires (10222/10252/10320/10370/10420), the post-boundary
   dispatch lands at pc 51532 (kernel road) AFTER the last DARK1 write,
   no trapnum=6; (B) THE POLL BRANCH - check #2 still finds an item
   (the residual poster = answer 1's chain-forward plain-appending onto
   empty-unparked 037764 at ~DBG 22262833, ~1180 counts before the
   check): the consume is CLEAN (053740's word0 tithed 000000 -> the
   head returns to 0, no 012770 poison), the round advances via the
   poll branch, and the next gate is named: the poll-vs-park divergence
   (the era's check ran ~150 counts after anchor 1, INSIDE the +300
   window; ours ~1480 - stretched by the load writes interleaving the
   ask burst) + the road fork (why the user road at all - the era
   stayed kernel at 51532). */
{
static int a446_done = 0;
static uint32 a447_breaths = 0;
uint32 rec, sq;
a447_breaths++;                                        /* A447: THE BREATH WITNESS - the
                                                          service-alive receipt (the 377/378
                                                          films' lesson: a silent service is
                                                          indistinguishable from a dead one;
                                                          one line per breath, the guard world
                                                          rides along) */
if (!(a447_breaths & 0xFF))                            /* every 256th breath - the volume valve */
    sim_debug (DBG_SDI, dptr,
        "A447: breath %u unit %d: ks=%06o q37764=%06o rec=%06o done=%d\n",
        a447_breaths, (int) port, ks, GETW (037764), GETW (ks + 040), a446_done);
if (!a446_done && ks && (GETW (037764) == 0) &&        /* the retired v5 gates, evaluated */
    (GETW (054762) == ((ks + 0220) >> 2))) {           /* for the receipt only - no post */
    rec = GETW (ks + 040);
    if ((rec != 0) && (rec != 0146314) && (rec != 0031463)) {
        sq = GETP (054754);                            /* word0 still the tithed 000000 - the
                                                           meal's chain already took the
                                                           descriptor out (DBG 15595351) */
        if (sq == 037764) {
            a446_done = 1;
            sim_debug (DBG_SDI, dptr,                  /* A446 RETIRED: the refusal receipt -
                                                           fires exactly once, in the same world
                                                           the second post used to (the A409
                                                           idiom: the retirement names itself) */
                "A446 RETIRED: second post refused - the notify chain owns the disk list (q=%06o tail=%06o; era: one post per arming)\n",
                GETW (037764), GETW (054762));
            }
        }
    }
}

ksa = ks + KS_S0 + (port * 16);                         /* drive state area */
if (GETW (ks + KG_RSL) == 0) {                          /* test started? */
    PUTW (ks + KG_RSL, 1);                              /* KG$RSL - result of self test */
    dc = kg_receive (ksa + KSA_DHD);                    /* get DCB from drive state area */
    if (dc) {
        cq = GETP (dc + DC_0CQ);                        /* get completion queue */
        kg_send (cq, dc);                               /* put DCB to completion queue */
        }
    }
else {
    /* A306: THE KSA REGION IS THE FW'S FORK BLOCKS - HANDS OFF.
       Gen 184's A305 census nailed it: KG+0140+020*n is the exec's
       per-port fork block, not Burke's drive state area.  The kernel
       stages {+0 = fork link 013174 (an EXEC CODE ADDRESS), +2 =
       020000 flags, +0o12 = the dispatch-gift DUC (043000, the value
       A281 met as R2!), +0o16 = the IND lock} at t=19.475M; MSCP
       (base 040000) stages the DHD/DTL anchors (011344-family =
       PUTP-encoded pointers to the per-port blocks 045620/046000/
       046120/046220, chained via +000) at t=26.12M; the fork scanner
       (pcs 35754/36002/36106) then reads fork-tag 0120000 from the
       flags cells.  Our old path here was pure cannibalism:
       ks_notify read the fork LINK as a service-queue pointer
       (GETP(013174) = 054760 = the exec's own internal queue!),
       sent the fork block there, zeroed the link and stamped the
       priority byte; kg_receive then dequeued the MSCP anchor as a
       "DCB" and answered GET COMMON into the live DU$ - and the
       scheduler's later context restore (the cont131-133 "wrong
       frame") resumed from registers WE had corrupted.  Every
       KSA-region write and dequeue is GONE; the KS keeps only the
       DRAT path (KG+0000-0037, the documented K-chip interface). */
    /* A443: THE ASK LANE RESTORED (gen-367, the root-dig's verdict).  The
       A306 amputation cut the ONLY lane that ever carried disk asks: the
       era's ks_process_dcb, consuming the MSCP's DHD/DTL anchors
       (KSA+4/+6) - the era's SHOW DISK items answered on it
       synchronously.  The dig's exoneration: kg_receive(ksa+KSA_DHD) was
       the DESIGNED consumption (era hsc_ks.c:1056-1085 - dequeue, rsp =
       GETP(dc+DC_RSB) PLAIN, the builders, kg_send(GETP(dc+DC_0CQ), dc) -
       the A438 grammar); the A306 crimes were ks_notify reading the fork
       LINK (+0) as a pointer (era :711-734 - STAYS DEAD), the KSA write
       trigger racing the FW's staging (era :702-706 - STAYS CUT), and the
       A281 DU$ rsp-route (STAYS RETIRED below).  The cell law: +0/+2/+12
       = the exec's fork grammar (NEVER touch - the A306 law holds); +4/+6
       = the asks (consume, self-gating: the era's exec leaves them 0
       until the MSCP stages them); +0o16 = the IND lock (READ-ONLY gate,
       the era's own :1449).  Film receipts: the era staged the anchors at
       pcs 53006/53012 (0155206/0155204 = 011344, the 3-round retry) +
       IND unlock at 53040 (cmemwr_eb6d.log); the modern films stage the
       fork blocks ONLY (108 writes, 7.98-16.50M, ZERO anchors) while the
       MSCP server parks in its EMT-60 watch (pc 11466 x7278, 19.01M to
       the film's end) - the asks never come because nothing answers the
       boot round.  This lane is the boot round's answerer. */
    /* A455: THE DISK-LIST FORK POST - ks_notify RESTORED (gen-395, the
       registering-pass dig's verdict, 2026-11-17).  THE DECODE (both
       films, machine-verified): the era's disk list = a FOUR-FORK CHAIN
       (the KSAs at ks+0140/0160/0200/0220 = CM 0155200/220/240/260)
       linked by their word-0s: fork0 <- 033244 (= 0155220>>2 = fork1),
       fork1 <- 033250 (fork2), fork2 <- 033254 (fork3), fork3 <- 0 =
       THE TERMINATOR - and the pump (server.lst 304-312: R0 = record's
       link; BEQ SRV$ENTRY) exits the chain at fork3's null link, never
       via the 5216 walk (the era's walk census: ZERO executions of
       5136/5160/5216 in 8.95M lines; our walk = the malformed-record
       pathology).  THE BUILDER = ks_notify ITSELF, era-verbatim and
       UNCALLED in our tree since A306: each call reads the fork's own
       word0 (013174 = 054760>>2 = the SCAN CELL - the disk list's
       service-queue head, item1+4; NOT "the exec's internal queue" as
       the A306 framing had it), CLEARS it (the tithe - the last fork's
       cleared word0 BECOMES the terminator), and kg_send APPENDS the
       fork - and the appends write the chain: each append links the
       previous tail's word0 to the new fork and moves the tail cell
       (054762) - fork0(head/tail) then +fork1 then +fork2 then +fork3:
       054760 <- 033240, links 033244/033250/033254, tail <- 033254,
       exactly the era's invisible install (era 4466938-4467080).  The
       A306 crimes were the misconsume downstream (kg_receive eating
       the MSCP anchor - long cured by the fork-block law + A303 + the
       A443 lane), not these posts; the A443 note's "ks_notify reading
       the fork LINK (+0) as a pointer - STAYS DEAD" = the misread this
       generation corrects (+0 = the DECLARED QUEUE, the era's own
       grammar, era hsc_ks.c:711-734 + the call site :1449-1451).
       Placement + gates = era-verbatim: the else-branch, gated by the
       IND lock and the FLGS_SVC latch (self-limiting: one post per
       fork; the FW's own pc-1770 retire pass re-arms the flags for
       later cycles).  THE FALSIFIABLE (the dig's R3/R4/R6): four
       'A451: kg_send q=054760' appends with the pre-head progression
       0 -> 033240; the four-port ladder (4x 100000 at 41460; 4x ks_cmd
       opc=207; the anchor families 011344/011400/011424/011450); the
       274 chain reads (0155220=033250 ... 0155260=000000); and ZERO
       walk entries (no 5136/5160/5216, no A450 polls) ever again. */
    /* A457 (gen-398, Dana's chaos pass): THE PRESENCE GATE - ks_notify's
       own contract, era-verbatim in the reference build's own comment at
       the call site (eb6b4c6e hsc_ks.c:1451, whose own in-code comment
       there reads: notify drive present) - is PRESENCE NOTIFICATION: on real
       hardware an SDI port with no drive on the wire has nothing to
       notify.  The A455 restoration posted every port's fork
       unconditionally, so a disabled/unattached unit (Dana's chaos kit:
       ks3 disabled, no type, no attach) notified a drive PRESENT that
       wasn't - and the FW honestly listed its default-dtype descriptor
       (every unit defaults RA80_DTYPE, the MC-10 class; the pane's
       phantom: 'Unit 3 / Port 3 / RA80 / MC-10' beside ks2's real RA80)
       - the adapter-honesty law's newest member: the machine listed
       what we told it, and we told it a lie.  THE SHORTER CHAIN IS
       ALREADY WELL-FORMED BY THE PUMP'S OWN GRAMMAR: the last posted
       fork's tithe-cleared word0 (000000) IS the terminator
       (server.lst 304-312, the gen-395 dig: 'the last cleared word0
       BECOMES the terminator') - three drives post forks 0-2, fork2's
       cleared link ends the walk, fork3's armed-but-unvisited area is
       never reached, and the FW's ask lane never stages a DCB for a
       port it was never told about.  FALSIFIABLE: 3 A455 posts (tail
       054762 = 033250, fork2.word0 = 000000 the terminator on KGWW);
       3 asks (opc 207 x3, no 011450 family); SHOW DISK = THREE units
       (RA82/RA81/RA80, ports 0-2, no Unit 3); zero walk, zero traps,
       the machine idling. */
    if ((uptr->flags & UNIT_ATT) && !(uptr->flags & UNIT_DIS) &&
        !Q_LOCKED (ksa + KSA_IND) &&
        ((GETB (ksa + KSA_STA) & FLGS_SVC) == 0)) {
        ks_notify (uptr, ks, port);                     /* the disk-list fork post */
        sim_debug (DBG_SDI, dptr,                       /* the receipt (4/run - the build reporter) */
            "A455: FORK POST - port %d ksa %06o: q054760=%06o tail054762=%06o\n",
            (int) port, ksa, GETW (054760), GETW (054762));
        }
    if ((GETW (ksa + KSA_DHD) != 0) && !Q_LOCKED (ksa + KSA_IND))
        ks_process_dcb (uptr, ks, port);                /* the era's ask lane */
    ks_process_drat (uptr, ks, port);                   /* process DRAT queue */
    }
kg_svc (uptr);
sim_activate_abs (uptr, KS_SVC_TICK);                   /* A447: the card-proper cadence
                                                           re-arms first every service (the
                                                           kh idiom; the coschedule never
                                                           fired - see the init-site note) */
return SCPE_OK;
}

/* Set/clear hardware write lock */

t_stat ks_set_wlk (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
return SCPE_OK;
}

/* Show write lock status */

t_stat ks_show_wlk (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */

if (uptr->flags & UNIT_WLK)
    fprintf (st, "write locked");
else fprintf (st, "write enabled");
return SCPE_OK;
}

/* Set drive format */

t_stat ks_set_fmt (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
struct drvtyp *dtab = &drv_tab[dtyp];

if (dtab->fmt[FMT_18].lbn == 0)                         /* 18-bit not supported? */
    return SCPE_NOFNC;
if (uptr->flags & UNIT_ATT)
    return SCPE_ALATT;
if (val == FMT_18)
    uptr->flags = uptr->flags | UNIT_FMT;
else
    uptr->flags = uptr->flags & ~UNIT_FMT;
uptr->capac = (t_addr)dtab->fmt[val].lbn;
return SCPE_OK;
}

/* Show drive format */

t_stat ks_show_fmt (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
uint32 fmt = GET_FMT (uptr->flags);

if (fmt == FMT_18)
    fprintf (st, "18-bit format");
else fprintf (st, "16-bit format");
return SCPE_OK;
}

/* Set unit type */

t_stat ks_set_type (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
uint32 fmt = GET_FMT (uptr->flags);                     /* get drive format */

if (val < 0)
    return SCPE_ARG;
if (uptr->flags & UNIT_ATT)
    return SCPE_ALATT;
uptr->flags = (uptr->flags & ~UNIT_DTYPE) | (val << UNIT_V_DTYPE);
uptr->flags = uptr->flags & ~UNIT_FMT;
uptr->capac = (t_addr)drv_tab[val].fmt[fmt].lbn;
return SCPE_OK;
}

/* Show unit type */

t_stat ks_show_type (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
fprintf (st, "%s", drv_tab[GET_DTYPE (uptr->flags)].name);
return SCPE_OK;
}

/* Set unit plug */

t_stat ks_set_plug (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
int32 plug;
uint32 i;
t_stat r;
DEVICE *dptr = find_dev_from_unit (uptr);

if (cptr == NULL)
    return sim_messagef (SCPE_ARG, "Must specify UNIT=value\n");
plug = (int32) get_uint (cptr, 10, 0xFFFFFFFF, &r);
if ((r != SCPE_OK) || (plug > 4095))
    return sim_messagef (SCPE_ARG, "Invalid Unit Plug Number: %s\n", cptr);
if (uptr->unit_plug == plug)
    return SCPE_OK;
for (i = 0; i < dptr->numunits; i++)
    if (dptr->units[i].unit_plug == plug)
        return sim_messagef (SCPE_ARG, "Unit Plug %d Already In Use on %s\n", plug, sim_uname (&dptr->units[i]));
uptr->unit_plug = plug;
return SCPE_OK;
}

/* Show unit plug */

t_stat ks_show_plug (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
fprintf (st, "UNIT=%d", uptr->unit_plug);
return SCPE_OK;
}

/* Set controller type */

t_stat ks_set_ctype (UNIT *uptr, int32 val, CONST char *cptr, void *desc)
{
DEVICE *dptr = find_dev_from_unit (uptr);
HDIB *dibp = (HDIB *) dptr->ctxt;
uint32 i;

for (i = 0; i < KS_MAXDR; i++) {
    if (dptr->units[i].flags & UNIT_ATT)
        return sim_messagef (SCPE_ALATT, "Can't change controller type on %s with %s attached to %s.\n",
                                         dptr->name, sim_uname (&dptr->units[i]), dptr->units[i].filename);
    }
dibp->sts = val;
if (dibp->sts == K_SI8) {
    for (i = 4; i < KS_MAXDR; i++) {
        dptr->units[i].flags &= ~UNIT_DIS;
        dptr->units[i].flags |= UNIT_DISABLE;
        }
    }
else {
    for (i = 4; i < KS_MAXDR; i++) {
        dptr->units[i].flags |= UNIT_DIS;
        dptr->units[i].flags &= ~UNIT_DISABLE;
        }
    }
return SCPE_OK;
}

/* Show controller type */

t_stat ks_show_ctype (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
DEVICE *dptr = find_dev_from_unit (uptr);
HDIB *dibp = (HDIB *) dptr->ctxt;

switch (dibp->sts) {
    case K_SDI:
        fprintf (st, "K.sdi disk data channel");
        break;

    case K_SI4:
    case K_SI4_DISK:
        fprintf (st, "K.si 4-port data channel");
        break;

    case K_SI8:
    case K_SI8_MICRO:
        fprintf (st, "K.si 8-port data channel");
        break;
    }
return SCPE_OK;
}

/* Show the K.sdi control area */

t_stat ks_show_ctrl (FILE *st, UNIT *uptr, int32 val, CONST void *desc)
{
DEVICE *dptr = find_dev_from_unit (uptr);
HDIB *dibp = (HDIB *) dptr->ctxt;

kg_print_struct (st, uptr, dibp->cma, ks_stc);
return SCPE_OK;
}

/* Device attach */

t_stat ks_attach (UNIT *uptr, CONST char *cptr)
{
uint32 dtyp = GET_DTYPE (uptr->flags);                  /* get drive type */
struct drvtyp *dtab = &drv_tab[dtyp];
t_stat r;

r = sim_disk_attach (uptr, cptr, KS_NUMBY, sizeof (uint16), (uptr->flags & UNIT_NOAUTO), DBG_DSK, drv_tab[GET_DTYPE (uptr->flags)].name, 0, 0);
if (r != SCPE_OK)
    return r;
uptr->dbn_size = ((dtab->dcyl * dtab->gpc) - dtab->drg) *
    dtab->tpg * (dtab->fmt[FMT_16].sect + dtab->rbn);
uptr->dbn = (uint16 *) calloc (uptr->dbn_size * 256, sizeof (uint16));
return SCPE_OK;
}

/* Device detach */

t_stat ks_detach (UNIT *uptr)
{
t_stat r;

r = sim_disk_detach (uptr);                             /* detach unit */
if (r != SCPE_OK)
    return r;
free (uptr->dbn);
return SCPE_OK;
}

/* Device reset */

t_stat ks_reset (DEVICE *dptr)
{
uint32 i;
UNIT *uptr;
static t_bool plugs_inited = FALSE;

sim_debug (DBG_TRC, dptr, "ks_reset\n");

if (!plugs_inited ) {
    uint32 d, u = 0;

    plugs_inited  = TRUE;
    for (d = 0; d < dptr->numunits; d++) {
        dptr->units[d].unit_plug = u++;                 /* unique unit numbers */
        if (d >= 4) {
            dptr->units[d] = dptr->units[0];
            dptr->units[d].flags |= UNIT_DIS;
            dptr->units[d].flags &= ~UNIT_DISABLE;
            }
        }
    }
for (i = 0; i < dptr->numunits; i++) {                  /* init units */
    uptr = &dptr->units[i];
    sim_cancel (uptr);                                  /* clr activity */
    sim_disk_reset (uptr);
    uptr->flags = uptr->flags & ~(UNIT_ONL | UNIT_ATP);
    uptr->ksxb = (uint16 *) realloc (uptr->ksxb, (KS_MAXFR >> 1) * sizeof (uint16));
    if (uptr->ksxb == NULL)
        return SCPE_MEM;
    }
return SCPE_OK;
}
