/*
 * CreekOtgDxe - USB OTG VBUS (5 V boost) for Redmi 15 4G (creek, SM6225).
 *
 * Creek's charger / Type-C sub-PMIC is a Nuvolta NU6601 on QUP0 SE1 (0x04A84000, GPIO4/5),
 * the same I2C bus topaz uses for its bq2589x. Register map and the OTG sequence follow the
 * Xiaomi kernel driver (creek-v-oss: subpmic_nu6601.c / nu6601_reg.h / xm_subpmic.c).
 *
 * NU6601 I2C banks (xm_subpmic.c): ADC/HK = 0x30, CHARGER = 0x31, DPDM = 0x32 (PD/TCPC = 0x33).
 *
 * This build is a PROBE: it reads the chip ID first and does nothing if it is not a NU6601.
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
#define KEEP_BOOST_ON        TRUE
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

/* NU6601 banks (I2C 7-bit addresses) */
#define NU_ADC               0x30
#define NU_CHG               0x31
#define NU_DPDM              0x32
#define NU_TCPC              0x33

/* NU6601 registers (nu6601_reg.h) */
#define REG_DEV_ID           0x04    /* ADC bank, expect 0x61 */
#define REG_REV_ID           0x05    /* ADC bank: 0 = A0, 1 = A1, 2 = A2 */
#define NU_DEV_ID            0x61
#define NU_REV_A2            0x02
#define REG_I2C_RST          0x22    /* ADC bank: WD_TIMEOUT[3:0], 0 = watchdog off */
#define REG_KEY              0xBA    /* ADC bank: unlock sequence */
#define REG_VBUS_DET_STATUS  0x45    /* CHG bank: bit7 VBUS_GD */
#define REG_IINDPM           0x49    /* CHG bank: bit6 USB_SUSPEND (HiZ) */
#define REG_BOOST_CTRL       0x54    /* CHG bank: bit7 EN, bit6 STOP_CLR, [3:0] VOUT (3900 + 100*n mV) */
#define REG_BOOST_ILIM       0x55    /* CHG bank: [6:4] IOUT_LIM (n+1)*500 mA, [3:0] LS_IPEAK (500 + 500*n mA) */
#define REG_BOOST_OP_STAT    0x57    /* CHG bank: bit4 = BOOST_GOOD */
#define REG_BUBO_DRV_CFG     0x5E    /* CHG bank: [3:2] HS_DRV, [1:0] LS_DRV */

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

/* ---- NU6601 ------------------------------------------------------------------------------ */

STATIC UINT8 mRev;

STATIC VOID NuKey (BOOLEAN Unlock)
{
  if (Unlock) {
    RegWrite (NU_ADC, REG_KEY, 0xFF);
    RegWrite (NU_ADC, REG_KEY, 0x78);
    RegWrite (NU_ADC, REG_KEY, 0x87);
    RegWrite (NU_ADC, REG_KEY, 0xAA);
    RegWrite (NU_ADC, REG_KEY, 0x55);
  } else {
    RegWrite (NU_ADC, REG_KEY, 0xFF);
  }
}

STATIC VOID NuDump (CONST CHAR8 *Tag)
{
  UINT8 a = 0, b = 0, c = 0, d = 0, e = 0, f = 0;

  RegRead (NU_CHG, REG_VBUS_DET_STATUS, &a);
  RegRead (NU_CHG, REG_IINDPM, &b);
  RegRead (NU_CHG, REG_BOOST_CTRL, &c);
  RegRead (NU_CHG, REG_BOOST_ILIM, &d);
  RegRead (NU_CHG, REG_BOOST_OP_STAT, &e);
  RegRead (NU_CHG, REG_BUBO_DRV_CFG, &f);
  LOG ("%a: vbus45=%02x iindpm49=%02x boost54=%02x ilim55=%02x opstat57=%02x drv5e=%02x\n",
       Tag, a, b, c, d, e, f);
}

STATIC BOOLEAN NuVbusPresent (VOID)
{
  UINT8 v = 0;

  if (EFI_ERROR (RegRead (NU_CHG, REG_VBUS_DET_STATUS, &v))) {
    return TRUE;                       /* unknown: treat as present, do not touch the boost */
  }
  return (v & 0x80) != 0;
}

/* Same order as nu6601_set_otg (hiz) + nu6601_enable_boost in the Xiaomi driver. */
STATIC EFI_STATUS NuBoostOff (VOID)
{
  EFI_STATUS s;

  s = RegUpdate (NU_CHG, REG_BOOST_CTRL, 0x80, 0x00);
  if (mRev == NU_REV_A2) {
    NuKey (TRUE);
    RegWrite (NU_ADC, 0xB4, 0x15);
    RegWrite (NU_ADC, 0xB5, 0x00);
    RegUpdate (NU_CHG, REG_BUBO_DRV_CFG, 0x0F, (0 << 2) | 3);   /* HS 25 %, LS 100 % */
    NuKey (FALSE);
  }
  RegUpdate (NU_CHG, REG_IINDPM, 0x40, 0x00);                    /* leave HiZ */
  RegUpdate (NU_CHG, REG_BOOST_CTRL, 0x40, 0x40);                /* clear stop status */
  return s;
}

STATIC EFI_STATUS NuBoostOn (VOID)
{
  EFI_STATUS s;
  UINT8      st = 0;
  UINTN      tries;

  /* watchdog off (otherwise the chip may reset its registers) */
  RegUpdate (NU_ADC, REG_I2C_RST, 0x0F, 0x00);

  /* boost parameters from the DTB (otg-vol 5200 mV, otg-current 1500 mA) and the Linux init */
  RegUpdate (NU_CHG, REG_BOOST_CTRL, 0x0F, (5200 - 3900) / 100);
  RegUpdate (NU_CHG, REG_BOOST_ILIM, 0x70, 2 << 4);              /* 1500 mA */
  RegUpdate (NU_CHG, REG_BOOST_ILIM, 0x0F, (8000 - 500) / 500);  /* low-side peak 8 A */
  RegUpdate (NU_CHG, REG_BOOST_CTRL, 0x40, 0x40);                /* clear stop status */

  s = RegUpdate (NU_CHG, REG_IINDPM, 0x40, 0x40);                /* USB suspend = HiZ */
  if (EFI_ERROR (s)) {
    return s;
  }

  for (tries = 0; tries < 4; tries++) {
    NuKey (TRUE);
    if (mRev == NU_REV_A2) {
      RegUpdate (NU_CHG, REG_BUBO_DRV_CFG, 0x0F, (3 << 2) | 1);  /* HS 100 %, LS 25 % */
    }
    s = RegUpdate (NU_CHG, REG_BOOST_CTRL, 0x80, 0x80);          /* BOOST_EN */
    if (mRev == NU_REV_A2) {
      RegWrite (NU_ADC, 0xB4, 0x15);
      RegWrite (NU_ADC, 0xB5, 0x30);
    }
    NuKey (FALSE);
    if (EFI_ERROR (s)) {
      break;
    }
    MicroSecondDelay (30 * 1000);
    RegRead (NU_CHG, REG_BOOST_OP_STAT, &st);
    LOG ("boost try %u: opstat57=%02x\n", (UINT32)tries, st);
    if (st & 0x10) {                                             /* BOOST_GOOD */
      RegWrite (NU_CHG, 0x58, 0x00);                             /* as the Xiaomi driver does */
      return EFI_SUCCESS;
    }
  }
  NuBoostOff ();
  return EFI_ABORTED;
}

EFI_STATUS
EFIAPI
CreekOtgEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS s;
  UINT8      id = 0, rev = 0, tmp = 0;
  UINT32     ctl;
  UINTN      i;

  LOG ("start\n");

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

  LOG ("tlmm gpio4=%08x gpio5=%08x geni_status=%08x\n",
       MmioRead32 (TLMM_PIN (4)), MmioRead32 (TLMM_PIN (5)), SE_R (SE_GENI_STATUS));
  BusScan ();

  s = RegRead (NU_ADC, REG_DEV_ID, &id);
  RegRead (NU_ADC, REG_REV_ID, &rev);
  LOG ("ADC bank 0x30: dev_id=%02x rev=%02x (%r)\n", id, rev, s);
  LOG ("probe: chg 0x31 %r, dpdm 0x32 %r, tcpc 0x33 %r\n",
       RegRead (NU_CHG, 0x00, &tmp), RegRead (NU_DPDM, 0x00, &tmp), RegRead (NU_TCPC, 0x00, &tmp));
  if (EFI_ERROR (s) || id != NU_DEV_ID) {
    LOG ("not a NU6601 (expected id %02x): leaving the charger alone\n", NU_DEV_ID);
    return EFI_SUCCESS;
  }
  mRev = rev;
  NuDump ("before");

  if (NuVbusPresent ()) {
    LOG (">>> VBUS present: UNPLUG THE CABLE, PLUG THE OTG DEVICE (%u s) <<<\n", (UINT32)VBUS_WAIT_SECONDS);
    for (i = 0; i < VBUS_WAIT_SECONDS * 10 && NuVbusPresent (); i++) {
      MicroSecondDelay (100 * 1000);
      if ((i % 50) == 49) {
        LOG ("still waiting: %u s left\n", (UINT32)(VBUS_WAIT_SECONDS - (i + 1) / 10));
      }
    }
    if (NuVbusPresent ()) {
      LOG ("VBUS still present: boost NOT enabled\n");
      return EFI_SUCCESS;
    }
  }

  s = NuBoostOn ();
  NuDump ("after");
  LOG ("OTG boost: %r\n", s);
  if (!KEEP_BOOST_ON) {
    MicroSecondDelay (5 * 1000 * 1000);
    NuBoostOff ();
    NuDump ("off");
  }
  return EFI_SUCCESS;
}
