/*
 * CreekOtgDxe - USB OTG VBUS (5 V boost) for Redmi 15 4G (creek, SM6225).
 *
 * Creek's charger / Type-C sub-PMIC is a Southchip SC6601A on QUP0 SE1 (0x04A84000, GPIO4/5):
 * I2C 0x61 = housekeeping + buck charger + boost, 0x62 = PD controller, 0x63 = UFCS.
 * (Confirmed with the bus scan: 28 36 42 55 61 62 63 75 ACK.)
 * Register map and the OTG sequence follow the Xiaomi kernel driver (creek-v-oss:
 * subpmic_sc6601a/subpmic.h, subpmic_sc6601.c). Values from the creek DTB:
 * boost-voltage 5000 mV, boost-max-current 1500 mA.
 *
 * The chip ID is read first; if it is not an SC6601 the charger is left alone.
 * The I2C engine code is the polled GENI FIFO driver from topaz-woa's TopazOtgDxe.
 */
#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/IoLib.h>
#include <Library/TimerLib.h>
#include <Library/PrintLib.h>

#define TAG "CreekOtg: "
#define LOG(...)  DEBUG ((DEBUG_ERROR, TAG __VA_ARGS__))

/* Set to TRUE to leave the boost running (final USB host build); FALSE = probe, switch off again. */
#define KEEP_BOOST_ON        FALSE
/* How long to wait for the PC / phone cable to be unplugged (VBUS present blocks OTG). */
#define VBUS_WAIT_SECONDS    30

/* TLMM / GCC (same SoC as topaz) */
#define TLMM_WEST            0x00500000UL
#define TLMM_PIN(pin)        (TLMM_WEST + (pin) * 0x1000UL)
#define QUP1_FUNC            1
#define GCC_BASE             0x01400000UL
#define GCC_QUP_VOTE         (GCC_BASE + 0x7900C)
#define GCC_QUP_VOTE_COMMON  ((1u << 6) | (1u << 7) | (1u << 8) | (1u << 9))
#define SE1_BASE             0x04A84000UL
#define SE1_CBCR_OFF         0x1F274
#define SE1_RCG_OFF          0x1F278
#define SE1_VOTE_BIT         11
#define RCG_CMD_DFSR         0x14
#define RCG_PERF_DFSR(l)     (0x1C + 4 * (l))

/* GENI serial engine */
#define GENI_FORCE_DEFAULT_REG   0x20
#define GENI_OUTPUT_CTRL         0x24
#define GENI_CGC_CTRL            0x28
#define SE_GENI_STATUS           0x40
#define GENI_SER_M_CLK_CFG       0x48
#define GENI_FW_REVISION_RO      0x68
#define SE_GENI_CLK_SEL          0x7C
#define SE_GENI_BYTE_GRAN        0x254
#define SE_GENI_DMA_MODE_EN      0x258
#define SE_GENI_TX_PACKING_CFG0  0x260
#define SE_GENI_TX_PACKING_CFG1  0x264
#define SE_I2C_TX_TRANS_LEN      0x26C
#define SE_I2C_RX_TRANS_LEN      0x270
#define SE_I2C_SCL_COUNTERS      0x278
#define SE_GENI_RX_PACKING_CFG0  0x284
#define SE_GENI_RX_PACKING_CFG1  0x288
#define SE_GENI_M_CMD0           0x600
#define SE_GENI_M_CMD_CTRL_REG   0x604
#define SE_GENI_M_IRQ_STATUS     0x610
#define SE_GENI_M_IRQ_EN         0x614
#define SE_GENI_M_IRQ_CLEAR      0x618
#define SE_GENI_S_IRQ_CLEAR      0x648
#define SE_GENI_TX_FIFOn         0x700
#define SE_GENI_RX_FIFOn         0x780
#define SE_GENI_TX_FIFO_STATUS   0x800
#define SE_GENI_RX_FIFO_STATUS   0x804
#define SE_GENI_RX_WATERMARK_REG 0x810
#define SE_GENI_RX_RFR_WATERMARK_REG 0x814
#define SE_DMA_TX_IRQ_CLR        0xC44
#define SE_DMA_RX_IRQ_CLR        0xD44
#define SE_GSI_EVENT_EN          0xE18
#define SE_IRQ_EN                0xE1C
#define SE_HW_PARAM_0            0xE24

#define M_CMD_DONE_EN            (1u << 0)
#define M_CMD_CANCEL_EN          (1u << 4)
#define M_I2C_ERR_MASK           ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | \
                                  (1u << 10) | (1u << 12) | (1u << 13))
#define M_I2C_NACK               (1u << 10)

/* SC6601A (I2C 7-bit addresses) */
#define SC_MAIN              0x61
#define SC_PD                0x62
#define SC_UFCS              0x63

/* registers of the main bank (subpmic.h) */
#define REG_DEVICE_ID        0x00    /* 0x66 SC6601, 0x61 SC6601 1.1, 0x62 SC6601A */
#define REG_HK_CTRL          0x07    /* [2:0] WD_TIMER (0 = off), bit3 WD reset */
#define REG_VBOOST_CTRL      0x39    /* [7:3] VBOOST = (mV - 3900) / 100, [2:0] IBOOST index */
#define REG_PROTECTION_DIS   0x3A
#define REG_CHG_CTRL         0x3C    /* bit7 HIZ, bit1 BOOST_EN, bit0 CHG_EN */
#define REG_CHG_INT_STAT     0x41    /* bit0 VBUS_GOOD (state bit 0) */
#define REG_CHG_INT_STAT_H   0x42    /* bit4 BOOST_GOOD (state bit 12) */

#define VBOOST_5000MV_1500MA ((((5000 - 3900) / 100) << 3) | 3)    /* boost_curr[3] = 1500 mA */

STATIC UINT32 mTxDepth = 16;
STATIC UINT32 mLastIrq;

#define SE_R(o)      MmioRead32 (SE1_BASE + (o))
#define SE_W(o, v)   MmioWrite32 (SE1_BASE + (o), (v))

STATIC VOID GeniCancel (VOID)
{
  UINTN i;

  SE_W (SE_GENI_M_CMD_CTRL_REG, 1u << 2);
  for (i = 0; i < 1000 && (SE_R (SE_GENI_M_IRQ_STATUS) & M_CMD_CANCEL_EN) == 0; i++) {
    MicroSecondDelay (1);
  }
  if (SE_R (SE_GENI_STATUS) & 1u) {
    SE_W (SE_GENI_M_CMD_CTRL_REG, 1u << 1);
    MicroSecondDelay (100);
  }
  SE_W (SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
}

STATIC EFI_STATUS GeniWaitDone (VOID)
{
  UINTN  i;
  UINT32 st = 0;

  for (i = 0; i < 20000; i++) {
    st = SE_R (SE_GENI_M_IRQ_STATUS);
    if (st & (M_CMD_DONE_EN | M_I2C_ERR_MASK)) {
      break;
    }
    MicroSecondDelay (1);
  }
  mLastIrq = st;
  SE_W (SE_GENI_M_IRQ_CLEAR, st);
  if (st & M_I2C_ERR_MASK) {
    GeniCancel ();
    return (st & M_I2C_NACK) ? EFI_NOT_FOUND : EFI_DEVICE_ERROR;
  }
  if ((st & M_CMD_DONE_EN) == 0) {
    GeniCancel ();
    return EFI_TIMEOUT;
  }
  return EFI_SUCCESS;
}

STATIC EFI_STATUS I2cWrite (UINT8 Addr, CONST UINT8 *Buf, UINT32 Len, BOOLEAN Stop)
{
  UINT32 done = 0, word, n;
  UINTN  i;

  SE_W (SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W (SE_I2C_TX_TRANS_LEN, Len);
  SE_W (SE_GENI_M_CMD0, (1u << 27) | ((UINT32)Addr << 9) | (Stop ? 0 : (1u << 2)));
  while (done < Len) {
    for (i = 0; i < 20000 && (SE_R (SE_GENI_TX_FIFO_STATUS) & 0x0FFFFFFF) >= mTxDepth; i++) {
      MicroSecondDelay (1);
    }
    word = 0;
    n = MIN (4, Len - done);
    CopyMem (&word, Buf + done, n);
    SE_W (SE_GENI_TX_FIFOn, word);
    done += n;
  }
  return GeniWaitDone ();
}

STATIC EFI_STATUS I2cRead (UINT8 Addr, UINT8 *Buf, UINT32 Len)
{
  UINT32 got = 0, words, word, n;
  UINTN  spins = 0;

  SE_W (SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W (SE_I2C_RX_TRANS_LEN, Len);
  SE_W (SE_GENI_M_CMD0, (2u << 27) | ((UINT32)Addr << 9));
  while (got < Len && spins < 20000) {
    if (SE_R (SE_GENI_M_IRQ_STATUS) & M_I2C_ERR_MASK) {
      break;
    }
    words = SE_R (SE_GENI_RX_FIFO_STATUS) & 0x01FFFFFF;
    if (words == 0) {
      MicroSecondDelay (1);
      spins++;
      continue;
    }
    while (words-- && got < Len) {
      word = SE_R (SE_GENI_RX_FIFOn);
      n = MIN (4, Len - got);
      CopyMem (Buf + got, &word, n);
      got += n;
    }
  }
  if (got != Len) {
    GeniWaitDone ();
    return (mLastIrq & M_I2C_NACK) ? EFI_NOT_FOUND : EFI_TIMEOUT;
  }
  return GeniWaitDone ();
}

STATIC EFI_STATUS RegRead (UINT8 Addr, UINT8 Reg, UINT8 *Val)
{
  EFI_STATUS s = I2cWrite (Addr, &Reg, 1, FALSE);

  if (EFI_ERROR (s)) {
    return s;
  }
  return I2cRead (Addr, Val, 1);
}

STATIC EFI_STATUS RegWrite (UINT8 Addr, UINT8 Reg, UINT8 Val)
{
  UINT8 b[2];

  b[0] = Reg;
  b[1] = Val;
  return I2cWrite (Addr, b, 2, TRUE);
}

STATIC EFI_STATUS RegUpdate (UINT8 Addr, UINT8 Reg, UINT8 Mask, UINT8 Val)
{
  UINT8      v = 0;
  EFI_STATUS s = RegRead (Addr, Reg, &v);

  if (EFI_ERROR (s)) {
    return s;
  }
  v = (UINT8)((v & ~Mask) | (Val & Mask));
  return RegWrite (Addr, Reg, v);
}

STATIC VOID ClocksOn (VOID)
{
  UINT32 cbcr = 0, perf, lvl, sel = 0;
  UINTN  i;

  MmioOr32 (GCC_QUP_VOTE, GCC_QUP_VOTE_COMMON | (1u << SE1_VOTE_BIT));
  for (i = 0; i < 1000; i++) {
    cbcr = MmioRead32 (GCC_BASE + SE1_CBCR_OFF);
    if ((cbcr & (1u << 31)) == 0) {
      break;
    }
    MicroSecondDelay (1);
  }
  /* QUP RCGs run in DFS mode: pick the perf level that is XO (19.2 MHz) undivided. */
  for (lvl = 0; lvl < 8; lvl++) {
    perf = MmioRead32 (GCC_BASE + SE1_RCG_OFF + RCG_PERF_DFSR (lvl));
    if (((perf >> 8) & 7) == 0 && ((perf >> 12) & 3) == 0 && (perf & 0x1F) <= 1) {
      sel = lvl;
      break;
    }
  }
  SE_W (SE_GENI_CLK_SEL, sel);
  LOG ("vote=%08x cbcr=%08x clk_sel=%u\n", MmioRead32 (GCC_QUP_VOTE), cbcr, sel);
}

STATIC EFI_STATUS GeniInit (VOID)
{
  UINT32 fw = SE_R (GENI_FW_REVISION_RO), cfg0, cfg1, cfg[4] = { 0 }, i, idx = 7;

  mTxDepth = (SE_R (SE_HW_PARAM_0) >> 16) & 0x3F;
  LOG ("se1 fw_rev=%08x proto=%u tx_depth=%u\n", fw, (fw >> 8) & 0xFF, mTxDepth);
  if (((fw >> 8) & 0xFF) != 3) {
    return EFI_UNSUPPORTED;
  }
  if (mTxDepth == 0) {
    mTxDepth = 16;
  }

  SE_W (SE_GSI_EVENT_EN, 0);
  SE_W (SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W (SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W (SE_DMA_TX_IRQ_CLR, 0xFFFFFFFF);
  SE_W (SE_DMA_RX_IRQ_CLR, 0xFFFFFFFF);
  SE_W (GENI_CGC_CTRL, SE_R (GENI_CGC_CTRL) | 0x7F);
  SE_W (GENI_OUTPUT_CTRL, 0x7F);
  SE_W (GENI_FORCE_DEFAULT_REG, 1);
  SE_W (SE_IRQ_EN, SE_R (SE_IRQ_EN) | (1u << 2) | (1u << 3));
  SE_W (SE_GENI_DMA_MODE_EN, SE_R (SE_GENI_DMA_MODE_EN) & ~1u);
  SE_W (SE_GENI_RX_WATERMARK_REG, mTxDepth - 1);
  SE_W (SE_GENI_RX_RFR_WATERMARK_REG, mTxDepth);
  SE_W (SE_GENI_M_IRQ_EN, SE_R (SE_GENI_M_IRQ_EN) | M_CMD_DONE_EN | M_I2C_ERR_MASK |
        (1u << 26) | (1u << 27));

  for (i = 0; i < 4; i++) {
    cfg[i] = (idx << 5) | (1u << 4) | (7u << 1);
    idx = (i + 1) * 8 + 7;
  }
  cfg[3] |= 1u;
  cfg0 = cfg[0] | (cfg[1] << 10);
  cfg1 = cfg[2] | (cfg[3] << 10);
  SE_W (SE_GENI_TX_PACKING_CFG0, cfg0);
  SE_W (SE_GENI_TX_PACKING_CFG1, cfg1);
  SE_W (SE_GENI_RX_PACKING_CFG0, cfg0);
  SE_W (SE_GENI_RX_PACKING_CFG1, cfg1);
  SE_W (SE_GENI_BYTE_GRAN, 0);

  /* 100 kHz from 19.2 MHz: slow and safe */
  SE_W (GENI_SER_M_CLK_CFG, (7u << 4) | 1u);
  SE_W (SE_I2C_SCL_COUNTERS, (10u << 20) | (11u << 10) | 26u);
  return EFI_SUCCESS;
}


/* Plain "receive byte" probe (what i2cdetect does): an address that ACKs is listed. */
STATIC VOID BusScan (VOID)
{
  UINT8      a, b;
  UINT32     count = 0;
  CHAR8      line[256];
  UINTN      n = 0;

  line[0] = 0;
  for (a = 0x08; a <= 0x77; a++) {
    if (!EFI_ERROR (I2cRead (a, &b, 1))) {
      if (n < sizeof (line) - 8) {
        n += AsciiSPrint (line + n, sizeof (line) - n, " %02x", a);
      }
      count++;
    }
  }
  LOG ("bus scan: %u device(s) ACK:%a\n", count, line);
}

/* ---- SC6601A ----------------------------------------------------------------------------- */

STATIC VOID ScDump (CONST CHAR8 *Tag)
{
  UINT8 hk = 0, vb = 0, ctrl = 0, st0 = 0, st1 = 0, prot = 0;

  RegRead (SC_MAIN, REG_HK_CTRL, &hk);
  RegRead (SC_MAIN, REG_VBOOST_CTRL, &vb);
  RegRead (SC_MAIN, REG_PROTECTION_DIS, &prot);
  RegRead (SC_MAIN, REG_CHG_CTRL, &ctrl);
  RegRead (SC_MAIN, REG_CHG_INT_STAT, &st0);
  RegRead (SC_MAIN, REG_CHG_INT_STAT_H, &st1);
  LOG ("%a: hk07=%02x boost39=%02x prot3a=%02x chgctrl3c=%02x stat41=%02x stat42=%02x\n",
       Tag, hk, vb, prot, ctrl, st0, st1);
}

STATIC BOOLEAN ScVbusPresent (VOID)
{
  UINT8 v = 0;

  if (EFI_ERROR (RegRead (SC_MAIN, REG_CHG_INT_STAT, &v))) {
    return TRUE;                       /* unknown: treat as present, do not touch the boost */
  }
  return (v & 0x01) != 0;
}

STATIC BOOLEAN ScBoostGood (VOID)
{
  UINT8 v = 0;

  RegRead (SC_MAIN, REG_CHG_INT_STAT_H, &v);
  return (v & 0x10) != 0;
}

/* Same order as subpmic_chg_set_otg() in the Xiaomi driver: stop charging, BOOST_EN, wait, check. */
STATIC EFI_STATUS ScBoostOn (VOID)
{
  EFI_STATUS s;
  UINTN      tries;

  RegUpdate (SC_MAIN, REG_HK_CTRL, 0x07, 0x00);                 /* watchdog off */
  s = RegWrite (SC_MAIN, REG_VBOOST_CTRL, VBOOST_5000MV_1500MA);
  if (EFI_ERROR (s)) {
    return s;
  }
  s = RegUpdate (SC_MAIN, REG_CHG_CTRL, 0x01, 0x00);            /* CHG_EN = 0 */
  if (EFI_ERROR (s)) {
    return s;
  }
  for (tries = 0; tries < 4; tries++) {
    s = RegUpdate (SC_MAIN, REG_CHG_CTRL, 0x02, 0x02);          /* BOOST_EN = 1 */
    if (EFI_ERROR (s)) {
      break;
    }
    MicroSecondDelay (30 * 1000);
    if (ScBoostGood ()) {
      return EFI_SUCCESS;
    }
    LOG ("boost try %u: not good yet\n", (UINT32)tries);
  }
  RegUpdate (SC_MAIN, REG_CHG_CTRL, 0x02, 0x00);                /* back off */
  RegUpdate (SC_MAIN, REG_CHG_CTRL, 0x01, 0x01);                /* CHG_EN = 1 */
  return EFI_ABORTED;
}

STATIC VOID ScBoostOff (VOID)
{
  UINTN i;

  RegUpdate (SC_MAIN, REG_CHG_CTRL, 0x02, 0x00);                /* BOOST_EN = 0 */
  for (i = 0; i < 10 && ScBoostGood (); i++) {
    MicroSecondDelay (30 * 1000);
  }
  RegUpdate (SC_MAIN, REG_CHG_CTRL, 0x01, 0x01);                /* CHG_EN = 1 */
}

EFI_STATUS
EFIAPI
CreekOtgEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS s;
  UINT8      id = 0;
  UINT32     ctl;
  UINTN      i;
  UINT8      tmp = 0;

  LOG ("start (SC6601A build)\n");

  /* qupv3_se1_i2c_active: GPIO4/5, function qup1, 2 mA, no bias (creek DTB) */
  ctl = (QUP1_FUNC << 2);
  MmioWrite32 (TLMM_PIN (4), ctl);
  MmioWrite32 (TLMM_PIN (5), ctl);

  ClocksOn ();
  s = GeniInit ();
  if (EFI_ERROR (s)) {
    LOG ("GENI init failed: %r\n", s);
    return EFI_SUCCESS;
  }

  BusScan ();
  s = RegRead (SC_MAIN, REG_DEVICE_ID, &id);
  LOG ("sc6601 0x61: dev_id=%02x (%r), pd 0x62 %r, ufcs 0x63 %r\n", id, s,
       RegRead (SC_PD, 0x00, &tmp), RegRead (SC_UFCS, 0x00, &tmp));
  if (EFI_ERROR (s) || (id != 0x66 && id != 0x61 && id != 0x62)) {
    LOG ("not an SC6601 (expected id 66/61/62): leaving the charger alone\n");
    return EFI_SUCCESS;
  }
  ScDump ("before");

  if (ScVbusPresent ()) {
    LOG (">>> VBUS present: UNPLUG THE CABLE, PLUG THE OTG DEVICE (%u s) <<<\n", (UINT32)VBUS_WAIT_SECONDS);
    for (i = 0; i < VBUS_WAIT_SECONDS * 10 && ScVbusPresent (); i++) {
      MicroSecondDelay (100 * 1000);
      if ((i % 50) == 49) {
        LOG ("still waiting: %u s left\n", (UINT32)(VBUS_WAIT_SECONDS - (i + 1) / 10));
      }
    }
    if (ScVbusPresent ()) {
      LOG ("VBUS still present: boost NOT enabled\n");
      return EFI_SUCCESS;
    }
  }

  s = ScBoostOn ();
  ScDump ("after");
  LOG ("OTG boost: %r\n", s);
  if (!KEEP_BOOST_ON) {
    MicroSecondDelay (5 * 1000 * 1000);
    ScBoostOff ();
    ScDump ("off");
  }
  return EFI_SUCCESS;
}
