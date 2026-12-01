#pragma once

/* BE-generation register plane (RTL8922A family), ported from the rtw89
 * kernel driver — drivers/net/wireless/realtek/rtw89/reg.h ("R_BE_*" /
 * "B_BE_*") and mac.h (the XTAL_SI indirect offsets).
 *
 * Only what the bring-up path touches is here: the SYS power sequence
 * (rtw8922a.c: rtw8922a_pwr_on_func), the HCI/HAXI handshake, the
 * DMAC/CMAC function enables at the end of that sequence, the HCI function
 * enable (mac_be.c: rtw89_mac_hci_func_en_be) and the DMAC pre-enable
 * (mac_be.c: rtw89_mac_dmac_func_pre_en_be) that precede FWDL, plus the
 * efuse-state switch and the MAC address window (rtw8922a.c:
 * rtw8922a_read_efuse_mac_addr reads 16-bit halves at 0x3104).
 *
 * Names are kept identical to the kernel's so a line here can be checked
 * against reg.h one-for-one; the XTAL_SI indirect register shares the AX
 * encoding (addr[7:0], data[15:8], mask[23:16], mode[25:24], poll[31]). */

#include <cstdint>

namespace be {
namespace reg {

constexpr uint32_t bit(unsigned n) { return 1u << n; }

/* ---- SYS block (0x0000-0x02FF) ---- */
constexpr uint32_t kSysIsoCtrl = 0x0000;      /* R_BE_SYS_ISO_CTRL */
constexpr uint32_t kSysPwCtrl = 0x0004;       /* R_BE_SYS_PW_CTRL */
constexpr uint32_t kAnaparPowMac = 0x0016;    /* R_BE_ANAPAR_POW_MAC (8-bit) */
constexpr uint32_t kSysAdiePadPwrCtrl = 0x0018;
constexpr uint32_t kWlBtPwrCtrl = 0x0068;     /* R_BE_WL_BT_PWR_CTRL */
constexpr uint32_t kSysSdioCtrl = 0x0070;
constexpr uint32_t kHciOptCtrl = 0x0074;      /* R_BE_HCI_OPT_CTRL */
constexpr uint32_t kFenRstEnable = 0x0084;
constexpr uint32_t kPlatformEnable = 0x0088;
constexpr uint32_t kWllpsCtrl = 0x0090;
constexpr uint32_t kWlresumeCtrl = 0x0094;
constexpr uint32_t kPmcDbgCtrl2 = 0x00CC;
constexpr uint32_t kSysChipInfo = 0x00FC;     /* R_BE_SYS_CHIPINFO */
constexpr uint32_t kIcPwrState = 0x03F0;      /* R_BE_IC_PWR_STATE */
constexpr uint32_t kAfeOnCtrl1 = 0x0244;      /* R_BE_AFE_ON_CTRL1 */
constexpr uint32_t kWlanXtalSiCtrl = 0x0270;  /* R_BE_WLAN_XTAL_SI_CTRL */

/* R_BE_SYS_PW_CTRL bits */
constexpr uint32_t kAfsmWlsusEn = bit(11);            /* B_BE_AFSM_WLSUS_EN */
constexpr uint32_t kAfsmPcieSusEn = bit(12);          /* B_BE_AFSM_PCIE_SUS_EN */
constexpr uint32_t kDisWlbtPdnsusenSopc = bit(18);    /* B_BE_DIS_WLBT_PDNSUSEN_SOPC */
constexpr uint32_t kApdmHpdn = bit(15);               /* B_BE_APDM_HPDN */
constexpr uint32_t kApfmSwlps = bit(10);              /* B_BE_APFM_SWLPS */
constexpr uint32_t kRdySyspwr = bit(17);              /* B_BE_RDY_SYSPWR */
constexpr uint32_t kEnWlon = bit(16);                 /* B_BE_EN_WLON */
constexpr uint32_t kApfnOnmac = bit(8);               /* B_BE_APFN_ONMAC */

/* R_BE_WLLPS_CTRL / R_BE_WLRESUME_CTRL bits */
constexpr uint32_t kDisWlbtLpsenLopc = bit(1);        /* B_BE_DIS_WLBT_LPSEN_LOPC */
constexpr uint32_t kLpsropCmac0 = bit(12);            /* B_BE_LPSROP_CMAC0 */
constexpr uint32_t kLpsropCmac1 = bit(13);            /* B_BE_LPSROP_CMAC1 */

/* R_BE_AFE_ON_CTRL1 / R_BE_ANAPAR_POW_MAC bits */
constexpr uint32_t kRegCkMonCk960mEn = bit(28);       /* B_BE_REG_CK_MON_CK960M_EN */
constexpr uint8_t kPowPcLdoPort0 = 0x04;              /* B_BE_POW_PC_LDO_PORT0 */
constexpr uint8_t kPowPcLdoPort1 = 0x08;              /* B_BE_POW_PC_LDO_PORT1 */

/* R_BE_FEN_RST_ENABLE bits */
constexpr uint32_t kIsoAddaP02pp = bit(20);           /* B_BE_R_SYM_ISO_ADDA_P02PP */
constexpr uint32_t kIsoAddaP12pp = bit(21);           /* B_BE_R_SYM_ISO_ADDA_P12PP */
constexpr uint32_t kFenBbIpRstn = bit(1);             /* B_BE_FEN_BB_IP_RSTN */
constexpr uint32_t kFenBbplatRstb = bit(0);           /* B_BE_FEN_BBPLAT_RSTB */

constexpr uint32_t kPlatformEn = bit(0);              /* B_BE_PLATFORM_EN */

/* R_BE_HCI_OPT_CTRL bits */
constexpr uint32_t kHaxidmaIoEn = bit(24);             /* B_BE_HAXIDMA_IO_EN */
constexpr uint32_t kHaxidmaIoSt = bit(27);             /* B_BE_HAXIDMA_IO_ST */
constexpr uint32_t kHaxidmaBackupRestoreSt = bit(26);  /* B_BE_HAXIDMA_BACKUP_RESTORE_ST */
constexpr uint32_t kHciWlanIoEn = bit(28);             /* B_BE_HCI_WLAN_IO_EN */
constexpr uint32_t kHciWlanIoSt = bit(31);             /* B_BE_HCI_WLAN_IO_ST */

constexpr uint32_t kPcieForceIbxEn = bit(12);          /* B_BE_PCIE_FORCE_IBX_EN */

/* R_BE_SYS_ADIE_PAD_PWR_CTRL bits */
constexpr uint32_t kSymPadpdnWlRfc0_1p3 = bit(5);      /* B_BE_SYM_PADPDN_WL_RFC0_1P3 */
constexpr uint32_t kSymPadpdnWlRfc1_1p3 = bit(6);      /* B_BE_SYM_PADPDN_WL_RFC1_1P3 */

/* R_BE_PMC_DBG_CTRL2 / R_BE_SYS_ISO_CTRL bits (the non-CAV tail) */
constexpr uint32_t kSysonDisPmcrBeWrmsk = bit(2);      /* B_BE_SYSON_DIS_PMCR_BE_WRMSK */
constexpr uint32_t kIsoEb2core = bit(8);               /* B_BE_ISO_EB2CORE */
constexpr uint32_t kPwcEv2efB = bit(15);               /* B_BE_PWC_EV2EF_B */
constexpr uint32_t kPwcEv2efS = bit(14);               /* B_BE_PWC_EV2EF_S */

/* ---- WLAN_XTAL_SI_CTRL field layout (same encoding as the AX parts) ---- */
constexpr uint32_t kXtalSiAddrShift = 0;    /* B_BE_WL_XTAL_SI_ADDR_MASK [7:0] */
constexpr uint32_t kXtalSiDataShift = 8;    /* [15:8] */
constexpr uint32_t kXtalSiMaskShift = 16;   /* [23:16] */
constexpr uint32_t kXtalSiModeShift = 24;   /* [25:24] */
constexpr uint32_t kXtalSiChipIdShift = 28; /* [30:28] */
constexpr uint32_t kXtalSiCmdPoll = bit(31);/* B_BE_WL_XTAL_SI_CMD_POLL */
constexpr uint32_t kXtalSiNormalWrite = 0x00;
constexpr uint32_t kXtalSiNormalRead = 0x01;

/* XTAL_SI indirect offsets (mac.h enum, shared with the AX parts) */
constexpr uint8_t kXtalSiXrefRf1 = 0x2D;
constexpr uint8_t kXtalSiXrefRf2 = 0x2E;
constexpr uint8_t kXtalSiWlRfcS0 = 0x80;
constexpr uint8_t kXtalSiWlRfcS1 = 0x81;
constexpr uint8_t kXtalSiAnaparWl = 0x90;
constexpr uint8_t kXtalSiSramCtrl = 0xA1;
constexpr uint8_t kXtalSiPll = 0xE0;
constexpr uint8_t kXtalSiPll1 = 0xE1;
constexpr uint8_t kXtalSiSramDis = 0x02;    /* XTAL_SI_SRAM_DIS (bit 1 of that byte) */

/* ---- HCI / HAXI (the DMA pre-enable and the function enables) ---- */
constexpr uint32_t kHciFuncEn = 0x7880;       /* R_BE_HCI_FUNC_EN */
constexpr uint32_t kHciTxdmaEn = bit(0);      /* B_BE_HCI_TXDMA_EN */
constexpr uint32_t kHciRxdmaEn = bit(1);      /* B_BE_HCI_RXDMA_EN */

constexpr uint32_t kHaxiInitCfg1 = 0xB000;    /* R_BE_HAXI_INIT_CFG1 */
constexpr uint32_t kDmaModeMask = 0x700;      /* B_BE_DMA_MODE_MASK (GENMASK(10,8)) */
constexpr uint32_t kDmaModePcieNoDataCpu = 0x0; /* S_BE_DMA_MOD_PCIE_NO_DATA_CPU */
constexpr uint32_t kStopAxiMst = bit(7);      /* B_BE_STOP_AXI_MST */
constexpr uint32_t kHaxiDmaStop1 = 0xB010;    /* R_BE_HAXI_DMA_STOP1 */
/* B_BE_TX_STOP1_MASK covers the TX DMA channels this part has; the value
 * below is the 8922A mask (channels 0-14, B_BE_STOP_CH0..CH14). */
constexpr uint32_t kTxStop1Mask = 0x7FFF;

/* ---- DMAC / CMAC function enables (tail of rtw8922a_pwr_on_func) ---- */
constexpr uint32_t kDmacFuncEn = 0x8400;      /* R_BE_DMAC_FUNC_EN */
constexpr uint32_t kDmacTableCtrl = 0x8420;
constexpr uint32_t kDmacAddrMode = bit(12);
constexpr uint32_t kMacFuncEn = bit(30);
constexpr uint32_t kDmacFuncEnBit = bit(29);
constexpr uint32_t kMpduProcEn = bit(28);
constexpr uint32_t kWdRlsEn = bit(27);
constexpr uint32_t kDleWdeEn = bit(26);
constexpr uint32_t kTxPktCtrlEn = bit(25);
constexpr uint32_t kStaSchEn = bit(24);
constexpr uint32_t kDlePleEn = bit(23);
constexpr uint32_t kPktBufEn = bit(22);
constexpr uint32_t kDmacTblEn = bit(21);
constexpr uint32_t kPktInEn = bit(20);
constexpr uint32_t kDleCpuioEn = bit(19);
constexpr uint32_t kDispatcherEn = bit(18);
constexpr uint32_t kBbrptEn = bit(17);
constexpr uint32_t kMacSecEn = bit(16);
constexpr uint32_t kHAxidmaEn = bit(14);      /* B_BE_H_AXIDMA_EN */
constexpr uint32_t kDmacMloEn = bit(11);      /* B_BE_DMAC_MLO_EN */
constexpr uint32_t kPlrlsEn = bit(10);
constexpr uint32_t kPAxidmaEn = bit(9);       /* B_BE_P_AXIDMA_EN */
constexpr uint32_t kDleDatacpuioEn = bit(8);
constexpr uint32_t kLtrCtlEn = bit(7);

constexpr uint32_t kCmacShareFuncEn = 0x0E000; /* R_BE_CMAC_SHARE_FUNC_EN */
constexpr uint32_t kCmacShareEn = bit(30);
constexpr uint32_t kRespbaEn = bit(2);
constexpr uint32_t kAddrsrchEn = bit(1);
constexpr uint32_t kBtcoexEn = bit(0);

constexpr uint32_t kCmacFuncEn = 0x10000;      /* R_BE_CMAC_FUNC_EN */
constexpr uint32_t kCmacEn = bit(30);
constexpr uint32_t kCmacTxen = bit(29);
constexpr uint32_t kCmacRxen = bit(28);
constexpr uint32_t kSigbEn = bit(6);
constexpr uint32_t kPhyintfEn = bit(5);
constexpr uint32_t kCmacDmaEn = bit(4);
constexpr uint32_t kPtcltopEn = bit(3);
constexpr uint32_t kSchedulerEn = bit(2);
constexpr uint32_t kTmacEn = bit(1);
constexpr uint32_t kRmacEn = bit(0);
constexpr uint32_t kTxtimeEn = bit(8);
constexpr uint32_t kRespPktctlEn = bit(7);

/* ---- efuse ---- */
/* R_BE_WL_BT_PWR_CTRL: clearing BT_DISN_EN converts the chip into the efuse
 * state (the physical map becomes addressable at 0x3000-0x3FFF); setting it
 * returns to idle (rtw89_cnv_efuse_state_be). */
constexpr uint32_t kBtDisnEn = bit(16);
constexpr uint32_t kWholeSysPwrSteMask = 0x03FF0000u; /* GENMASK(25,16) */
constexpr uint32_t kMacAxSysAct = 0x220;              /* MAC_AX_SYS_ACT */
/* MAC address window: 16-bit halves at 0x3104 (rtw8922a_read_efuse_mac_addr). */
constexpr uint32_t kEfuseMacAddr = 0x3104;

/* R_BE_EFUSE_CTRL / R_BE_EFUSE_CTRL_1_V1: the physical-map read protocol.
 * Write the 4-byte-aligned physical address with RDY clear, wait for RDY,
 * then read the four data bytes (rtw89_dump_physical_efuse_map_ddv_be). */
constexpr uint32_t kEfuseCtrl = 0x0030;
constexpr uint32_t kEfRdy = bit(29);
constexpr uint32_t kEfAddrMask = 0xFFFFu; /* GENMASK(15,0) */
constexpr uint32_t kEfuseCtrl1V1 = 0x0034;
/* R_BE_EFUSE_CTRL_2_V1 / B_BE_EF_BURST: the kernel sets burst mode for the
 * whole dump and clears it afterwards (rtw89_enable_efuse_pwr_cut_ddv_be).
 * Without it the DDV read cycle returns 0xff even though RDY rises. */
constexpr uint32_t kEfuseCtrl2V1 = 0x00A4;
constexpr uint32_t kEfBurst = bit(19);
/* The PMCR write-mask guard (kPmcDbgCtrl2 / kSysonDisPmcrBeWrmsk) is held
 * down while the efuse block is powered for a dump
 * (rtw89_enable_efuse_pwr_cut_ddv_be); those two are defined with the PMC
 * block above. */

/* Cut version (ECV): one nibble inside the physical map at 0x17CA; 0xF means
 * unprogrammed (EF_FV_OFSET_BE_V1 / EF_CV_MASK / EF_CV_INV in efuse.h). */
constexpr uint32_t kEfFvOffsetBeV1 = 0x17CA;
constexpr uint32_t kEfFvAlignMask = ~3u;
constexpr uint8_t kEfCvShift = 4;
constexpr uint8_t kEfCvInv = 0xF;

} /* namespace reg */
} /* namespace be */
