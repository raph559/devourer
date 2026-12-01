#include "HalBe.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include "BeRegGen.h"
#include "BeRegs.h"
#include "BeVifConst.h"
#include "FwImage.h"
#include "PcieTransport.h"

namespace be {

/* The generated register header lives in devourer::be::r (this file's `be`
 * is the upstream probe's top-level namespace, so alias instead of rename). */
namespace r = devourer::be::r;

namespace {

/* rtw89 pci.h ring-bank registers (not in reg.h, hence not in BeRegGen.h). */
constexpr uint32_t kHaxiExpCtrlV1 = 0xB020;
constexpr uint32_t kHaxiDmaBusy1 = 0xB01C;
constexpr uint32_t kTxbdRwptrClr1 = 0xB014;
constexpr uint32_t kRxbdRwptrClr1V1 = 0xB018;
constexpr uint32_t kHaxiMstWdtSelV1 = 0xB02C;

constexpr uint32_t kPollIntervalMs = 1;
constexpr uint32_t kPollTimeoutMs = 3000;

bool mac_looks_programmed(const uint8_t mac[6]) {
  const bool all_ff = mac[0] == 0xFF && mac[1] == 0xFF && mac[2] == 0xFF &&
                      mac[3] == 0xFF && mac[4] == 0xFF && mac[5] == 0xFF;
  const bool all_00 = mac[0] == 0x00 && mac[1] == 0x00 && mac[2] == 0x00 &&
                      mac[3] == 0x00 && mac[4] == 0x00 && mac[5] == 0x00;
  const bool multicast = (mac[0] & 0x01) != 0;
  return !all_ff && !all_00 && !multicast;
}

} /* namespace */

HalBe::HalBe(RtlAdapter &device, Logger_t logger, BeVariant variant)
    : _device(device), _logger(std::move(logger)), _variant(variant) {}

uint32_t HalBe::rd32(uint32_t addr) { return _device.rtw_read32_wide(addr); }
void HalBe::wr32(uint32_t addr, uint32_t v) {
  _device.rtw_write32_wide(addr, v);
}
void HalBe::set32(uint32_t addr, uint32_t bits) { wr32(addr, rd32(addr) | bits); }
void HalBe::clr32(uint32_t addr, uint32_t bits) {
  wr32(addr, rd32(addr) & ~bits);
}
void HalBe::wr_field(uint32_t addr, uint32_t mask, uint32_t value) {
  uint32_t sh = 0;
  while (sh < 32 && !((mask >> sh) & 1u)) ++sh;
  wr32(addr, (rd32(addr) & ~mask) | ((value << sh) & mask));
}
uint8_t HalBe::rd8(uint32_t addr) {
  return static_cast<uint8_t>(rd32(addr) & 0xFF);
}
void HalBe::wr8(uint32_t addr, uint8_t v) { wr32(addr, v); }

void HalBe::step(const std::string &s) { _steps.push_back(s); }

bool HalBe::poll32(uint32_t addr, uint32_t mask, bool want_set,
                   const char *what, uint32_t timeout_ms) {
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(timeout_ms ? timeout_ms : kPollTimeoutMs);
  while (true) {
    const uint32_t v = rd32(addr);
    const bool hit = want_set ? (v & mask) == mask : (v & mask) == 0;
    if (hit)
      return true;
    if (std::chrono::steady_clock::now() >= deadline) {
      _logger->error("HalBe: {} timed out (0x{:04x}=0x{:08x}, mask 0x{:08x}, "
                     "want {})",
                     what, addr, v, mask, want_set ? "set" : "clear");
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kPollIntervalMs));
  }
}

bool HalBe::poll32_field(uint32_t addr, uint32_t mask, uint32_t want,
                         const char *what) {
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(kPollTimeoutMs);
  while (true) {
    const uint32_t v = rd32(addr);
    if ((v & mask) == want)
      return true;
    if (std::chrono::steady_clock::now() >= deadline) {
      _logger->error("HalBe: {} timed out (0x{:04x}=0x{:08x}, field 0x{:08x} "
                     "of 0x{:08x}, want 0x{:08x})",
                     what, addr, v, (v & mask), mask, want);
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kPollIntervalMs));
  }
}

uint8_t HalBe::read_chipinfo() {
  return static_cast<uint8_t>(rd32(reg::kSysChipInfo) & 0xFF);
}

bool HalBe::xtal_si_write(uint8_t offset, uint8_t val, uint8_t mask) {
  const uint32_t payload =
      (static_cast<uint32_t>(offset) << reg::kXtalSiAddrShift) |
      (static_cast<uint32_t>(val) << reg::kXtalSiDataShift) |
      (static_cast<uint32_t>(mask) << reg::kXtalSiMaskShift) |
      (reg::kXtalSiNormalWrite << reg::kXtalSiModeShift) | reg::kXtalSiCmdPoll;
  wr32(reg::kWlanXtalSiCtrl, payload);
  return poll32(reg::kWlanXtalSiCtrl, reg::kXtalSiCmdPoll, false,
                "xtal_si command");
}

bool HalBe::enter_efuse_state(bool idle) {
  if (idle) {
    set32(reg::kWlBtPwrCtrl, reg::kBtDisnEn);
    return true;
  }
  clr32(reg::kWlBtPwrCtrl, reg::kBtDisnEn);
  return poll32_field(reg::kIcPwrState, reg::kWholeSysPwrSteMask,
                      reg::kMacAxSysAct << 16,
                      "efuse state (MAC_AX_SYS_ACT)");
}

bool HalBe::dmac_func_pre_en() {
  uint32_t v = rd32(reg::kHaxiInitCfg1);
  if (v == 0xFFFFFFFFu || v == 0xEAEAEAEAu) {
    /* rtw89 calls these "bus error" reads (RTW89_R32_EA, pci.h is_bus_error):
     * the HAXI block is not answering, so a read-modify-write would only
     * write the error pattern back. */
    _logger->error("HalBe: HAXI_INIT_CFG1 reads 0x{:08x} (bus error) 鈥?the "
                   "HAXI block is not up; not touching it", v);
    return false;
  }
  v = (v & ~reg::kDmaModeMask) |
      (reg::kDmaModePcieNoDataCpu << 8); /* S_BE_DMA_MOD_PCIE_NO_DATA_CPU */
  wr32(reg::kHaxiInitCfg1, v);
  wr32(reg::kHaxiDmaStop1, rd32(reg::kHaxiDmaStop1) & ~reg::kTxStop1Mask);
  set32(reg::kDmacTableCtrl, reg::kDmacAddrMode);
  step("dmac_func_pre_en");
  return true;
}

bool HalBe::hci_func_en() {
  set32(reg::kHciFuncEn, reg::kHciTxdmaEn | reg::kHciRxdmaEn);
  step("hci_func_en");
  return true;
}

bool HalBe::power_on() {
  using reg::bit;

  /* rtw89 tracks this with hal->power_on and returns early when it is set.
   * A fresh probe process cannot see that flag, so the state bits stand in
   * for it: a chip that reports RDY_SYSPWR, the DMAC engine enabled AND both
   * HCI IO handshakes still up has been through this sequence and would only
   * re-trip the HAXI edge-triggered handshake. A PnP restart clears the HAXI
   * side (HAXIDMA_IO_ST) while leaving the rest set 鈥?that is the case the
   * re-arm below exists for, so it must NOT take this early exit. */
  const uint32_t pw0 = rd32(reg::kSysPwCtrl);
  const uint32_t dmac0 = rd32(reg::kDmacFuncEn);
  const uint32_t hci0 = rd32(reg::kHciOptCtrl);
  if (std::getenv("BE_FORCE_PWR_SEQ") == nullptr &&
      (pw0 & reg::kRdySyspwr) && (dmac0 & reg::kDmacFuncEnBit) &&
      (hci0 & reg::kHaxidmaIoSt) && (hci0 & reg::kHciWlanIoSt)) {
    _logger->info("HalBe: chip already powered (SYS_PW_CTRL=0x{:08x} "
                  "DMAC_FUNC_EN=0x{:08x} HCI_OPT=0x{:08x}); sequence skipped",
                  pw0, dmac0, hci0);
    step("already powered: sequence skipped");
    return true;
  }

  /* The HAXI handshake is edge-triggered: an enable bit left set across a PnP
   * restart holds the block in reset, and writing 1 to a bit already 1 asks
   * for nothing. Drop the stale enable and wait for the state bit to fall
   * before arming it again (the mirror of the disable half of pwr_off_func). */
  if (hci0 & reg::kHaxidmaIoEn) {
    clr32(reg::kHciOptCtrl, reg::kHaxidmaIoEn);
    if (!poll32(reg::kHciOptCtrl, reg::kHaxidmaIoSt, false,
                "HAXIDMA_IO_ST release"))
      return false;
    step("hci_opt_ctrl: stale HAXIDMA enable released");
  }

  /* rtw8922a_pwr_on_func, in its order. */
  clr32(reg::kSysPwCtrl, reg::kAfsmWlsusEn | reg::kAfsmPcieSusEn);
  set32(reg::kSysPwCtrl, reg::kDisWlbtPdnsusenSopc);
  set32(reg::kWllpsCtrl, reg::kDisWlbtLpsenLopc);
  clr32(reg::kSysPwCtrl, reg::kApdmHpdn);
  clr32(reg::kSysPwCtrl, reg::kApfmSwlps);
  step("sys_pw_ctrl: suspend/lps gates cleared");
  if (!poll32(reg::kSysPwCtrl, reg::kRdySyspwr, true, "RDY_SYSPWR"))
    return false;
  step("sys_pw_ctrl: RDY_SYSPWR");

  set32(reg::kSysPwCtrl, reg::kEnWlon);
  set32(reg::kWlresumeCtrl, reg::kLpsropCmac0 | reg::kLpsropCmac1);
  set32(reg::kSysPwCtrl, reg::kApfnOnmac);
  if (!poll32(reg::kSysPwCtrl, reg::kApfnOnmac, false, "APFN_ONMAC"))
    return false;
  step("sys_pw_ctrl: EN_WLON + APFN_ONMAC");

  clr32(reg::kAfeOnCtrl1, reg::kRegCkMonCk960mEn);
  wr8(reg::kAnaparPowMac, static_cast<uint8_t>(
                              rd8(reg::kAnaparPowMac) |
                              reg::kPowPcLdoPort0 | reg::kPowPcLdoPort1));
  clr32(reg::kFenRstEnable, reg::kIsoAddaP02pp | reg::kIsoAddaP12pp);
  set32(reg::kPlatformEnable, reg::kPlatformEn);
  step("afe/ldo/platform powered");

  /* PCIe host handshake: HAXIDMA IO first, then the WLAN IO. */
  set32(reg::kHciOptCtrl, reg::kHaxidmaIoEn);
  if (!poll32(reg::kHciOptCtrl, reg::kHaxidmaIoSt, true, "HAXIDMA_IO_ST"))
    return false;
  if (!poll32(reg::kHciOptCtrl, reg::kHaxidmaBackupRestoreSt, false,
              "HAXIDMA_BACKUP_RESTORE_ST"))
    return false;
  set32(reg::kHciOptCtrl, reg::kHciWlanIoEn);
  if (!poll32(reg::kHciOptCtrl, reg::kHciWlanIoSt, true, "HCI_WLAN_IO_ST"))
    return false;
  clr32(reg::kSysSdioCtrl, reg::kPcieForceIbxEn);
  /* _patch_pcie_power_wake_be(power_up=true): BIT_WAKE_CTRL_V1 is BIT(23) of
   * R_BE_HCI_OPT_CTRL.  Without it the link is allowed to go to L1 and the
   * BAR2 window starts returning the bus-error pattern after the CPU boots. */
  set32(reg::kHciOptCtrl, 1u << 23);
  step("hci_opt_ctrl: HAXIDMA + WLAN IO up");

  /* XTAL_SI: PLL, ADIE pad rails, the analog-parameter riffle, the RF switch
   * and the SRAM gate. Exact values as in the kernel's pwr_on_func. */
  if (!xtal_si_write(reg::kXtalSiPll, 0x02, 0x02))
    return false;
  if (!xtal_si_write(reg::kXtalSiPll, 0x01, 0x01))
    return false;
  set32(reg::kSysAdiePadPwrCtrl, reg::kSymPadpdnWlRfc1_1p3);
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x40, 0x40))
    return false;
  set32(reg::kSysAdiePadPwrCtrl, reg::kSymPadpdnWlRfc0_1p3);
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x20, 0x20))
    return false;
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x04, 0x04))
    return false;
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x08, 0x08))
    return false;
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x00, 0x10))
    return false;
  if (!xtal_si_write(reg::kXtalSiWlRfcS0, 0xEB, 0xFF))
    return false;
  if (!xtal_si_write(reg::kXtalSiWlRfcS1, 0xEB, 0xFF))
    return false;
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x01, 0x01))
    return false;
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x02, 0x02))
    return false;
  if (!xtal_si_write(reg::kXtalSiAnaparWl, 0x00, 0x80))
    return false;
  if (!xtal_si_write(reg::kXtalSiXrefRf1, 0x00, 0x40))
    return false;
  if (!xtal_si_write(reg::kXtalSiXrefRf2, 0x00, 0x40))
    return false;
  if (!xtal_si_write(reg::kXtalSiPll1, 0x40, 0x60))
    return false;
  if (!xtal_si_write(reg::kXtalSiSramCtrl, 0x00, reg::kXtalSiSramDis))
    return false;
  step("xtal_si: pll/adie/rf/sram programmed");

  /* The non-CAV tail. The cut version comes from the efuse (ECV) and is not
   * known before the first power-on, where rtw89 leaves hal.cv at its zero
   * value = CHIP_CAV and therefore skips this block. Same here, unless a
   * caller has already set a known non-CAV cut. */
  if (_cut_known && _cut != 0) {
    set32(reg::kPmcDbgCtrl2, reg::kSysonDisPmcrBeWrmsk);
    set32(reg::kSysIsoCtrl, reg::kIsoEb2core);
    clr32(reg::kSysIsoCtrl, reg::kPwcEv2efB);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    clr32(reg::kSysIsoCtrl, reg::kPwcEv2efS);
    clr32(reg::kPmcDbgCtrl2, reg::kSysonDisPmcrBeWrmsk);
    step("sys_iso: non-CAV tail");
  }

  const uint32_t dmac =
      reg::kMacFuncEn | reg::kDmacFuncEnBit | reg::kMpduProcEn | reg::kWdRlsEn |
      reg::kDleWdeEn | reg::kTxPktCtrlEn | reg::kStaSchEn | reg::kDlePleEn |
      reg::kPktBufEn | reg::kDmacTblEn | reg::kPktInEn | reg::kDleCpuioEn |
      reg::kDispatcherEn | reg::kBbrptEn | reg::kMacSecEn | reg::kHAxidmaEn |
      reg::kDmacMloEn | reg::kPlrlsEn | reg::kPAxidmaEn |
      reg::kDleDatacpuioEn | reg::kLtrCtlEn; /* PCIe: LTR control on */
  set32(reg::kDmacFuncEn, dmac);
  step("dmac_func_en");

  set32(reg::kCmacShareFuncEn,
        reg::kCmacShareEn | reg::kRespbaEn | reg::kAddrsrchEn | reg::kBtcoexEn);
  set32(reg::kCmacFuncEn,
        reg::kCmacEn | reg::kCmacTxen | reg::kCmacRxen | reg::kSigbEn |
            reg::kPhyintfEn | reg::kCmacDmaEn | reg::kPtcltopEn |
            reg::kSchedulerEn | reg::kTmacEn | reg::kRmacEn | reg::kTxtimeEn |
            reg::kRespPktctlEn);
  step("cmac_share_func_en + cmac_func_en");

  set32(reg::kFenRstEnable, reg::kFenBbIpRstn | reg::kFenBbplatRstb);
  step("fen_rst_enable: BB reset released");
  return true;
}

bool HalBe::read_efuse_mac_raw(bool in_efuse_state, uint8_t out[6]) {
  if (in_efuse_state && !enter_efuse_state(false))
    return false;
  for (int i = 0; i < 3; ++i) {
    const uint16_t v = _device.rtw_read16(static_cast<uint16_t>(
        reg::kEfuseMacAddr + static_cast<uint32_t>(i) * 2));
    out[i * 2] = static_cast<uint8_t>(v & 0xFF);
    out[i * 2 + 1] = static_cast<uint8_t>(v >> 8);
  }
  if (in_efuse_state)
    enter_efuse_state(true);
  return true;
}

bool HalBe::read_efuse_mac(uint8_t out[6], bool *chosen_efuse_state) {
  uint8_t idle_mac[6] = {};
  uint8_t efuse_mac[6] = {};
  const bool idle_ok = read_efuse_mac_raw(false, idle_mac);
  const bool efuse_ok = read_efuse_mac_raw(true, efuse_mac);

  /* Prefer the read that looks programmed; the efuse-state read wins a tie
   * because 0x3104 lies inside the efuse map window on this part. */
  const bool idle_plausible = idle_ok && mac_looks_programmed(idle_mac);
  const bool efuse_plausible = efuse_ok && mac_looks_programmed(efuse_mac);
  const bool use_efuse = efuse_plausible || !idle_plausible;

  _logger->info("HalBe: efuse MAC candidates: idle={:02x}:{:02x}:{:02x}:"
                "{:02x}:{:02x}:{:02x} efuse={:02x}:{:02x}:{:02x}:{:02x}:"
                "{:02x}:{:02x} -> {}",
                idle_mac[0], idle_mac[1], idle_mac[2], idle_mac[3], idle_mac[4],
                idle_mac[5], efuse_mac[0], efuse_mac[1], efuse_mac[2],
                efuse_mac[3], efuse_mac[4], efuse_mac[5],
                use_efuse ? "efuse-state" : "idle");
  for (int i = 0; i < 6; ++i)
    out[i] = use_efuse ? efuse_mac[i] : idle_mac[i];
  if (chosen_efuse_state)
    *chosen_efuse_state = use_efuse;
  return use_efuse ? efuse_ok : idle_ok;
}

bool HalBe::dump_efuse(uint32_t addr, uint32_t len, uint8_t *out,
                       bool non_cav) {
  if (!out || (addr & ~reg::kEfFvAlignMask) || (len & ~reg::kEfFvAlignMask)) {
    _logger->error("HalBe: efuse dump 0x{:x}+{} must be 4-byte aligned", addr,
                   len);
    return false;
  }
  if (len == 0)
    return true;

  /* rtw89_enable_efuse_pwr_cut_ddv_be: on RTL8922A at CHIP_CAV only the PMCR
   * write guard is touched; the ISO toggles belong to the non-CAV path, which
   * the first ECV read cannot know yet 鈥?hence the `non_cav` retry. */
  const auto set16 = [this](uint16_t a, uint16_t bits) {
    _device.rtw_write16(a, static_cast<uint16_t>(_device.rtw_read16(a) | bits));
  };
  const auto clr16 = [this](uint16_t a, uint16_t bits) {
    _device.rtw_write16(
        a, static_cast<uint16_t>(_device.rtw_read16(a) & ~bits));
  };
  if (non_cav) {
    set16(static_cast<uint16_t>(reg::kSysIsoCtrl),
          static_cast<uint16_t>(reg::kPwcEv2efS));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    set16(static_cast<uint16_t>(reg::kSysIsoCtrl),
          static_cast<uint16_t>(reg::kPwcEv2efB));
    clr16(static_cast<uint16_t>(reg::kSysIsoCtrl),
          static_cast<uint16_t>(reg::kIsoEb2core));
  }
  set32(reg::kPmcDbgCtrl2, reg::kSysonDisPmcrBeWrmsk);
  /* Burst mode is what makes the DDV read cycle actually fetch data; the
   * kernel holds it for the whole dump (rtw89_enable_efuse_pwr_cut_ddv_be). */
  set32(reg::kEfuseCtrl2V1, reg::kEfBurst);

  bool ok = true;
  for (uint32_t a = addr; a < addr + len; a += 4) {
    wr32(reg::kEfuseCtrl, (a & reg::kEfAddrMask) & ~reg::kEfRdy);
    if (!poll32(reg::kEfuseCtrl, reg::kEfRdy, true, "EF_RDY")) {
      ok = false;
      break;
    }
    const uint32_t d = rd32(reg::kEfuseCtrl1V1);
    out[a - addr] = static_cast<uint8_t>(d & 0xFF);
    out[a - addr + 1] = static_cast<uint8_t>((d >> 8) & 0xFF);
    out[a - addr + 2] = static_cast<uint8_t>((d >> 16) & 0xFF);
    out[a - addr + 3] = static_cast<uint8_t>((d >> 24) & 0xFF);
  }

  clr32(reg::kEfuseCtrl2V1, reg::kEfBurst);
  clr32(reg::kPmcDbgCtrl2, reg::kSysonDisPmcrBeWrmsk);
  if (non_cav) {
    set16(static_cast<uint16_t>(reg::kSysIsoCtrl),
          static_cast<uint16_t>(reg::kIsoEb2core));
    clr16(static_cast<uint16_t>(reg::kSysIsoCtrl),
          static_cast<uint16_t>(reg::kPwcEv2efB));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    clr16(static_cast<uint16_t>(reg::kSysIsoCtrl),
          static_cast<uint16_t>(reg::kPwcEv2efS));
  }
  return ok;
}

bool HalBe::read_cut(uint8_t &cut) {
  if (_cut_known) {
    cut = _cut;
    return true;
  }
  if (!enter_efuse_state(false))
    return false;

  const uint32_t base = reg::kEfFvOffsetBeV1 & reg::kEfFvAlignMask;
  uint8_t raw[2][4] = {};
  /* First attempt: the CAV default, exactly what the kernel does on a chip
   * whose cut is still unknown. */
  bool ok = dump_efuse(base, 4, raw[0], false);
  uint8_t ecv = ok ? static_cast<uint8_t>((raw[0][reg::kEfFvOffsetBeV1 & 3] >>
                                           reg::kEfCvShift) &
                                          0xF)
                   : 0xFF;
  bool non_cav = false;
  if (ok && ecv == reg::kEfCvInv) {
    /* Unprogrammed nibble: on a cut-1 die the efuse block is only powered
     * through the ISO toggles, so retry that way before giving up. */
    ok = dump_efuse(base, 4, raw[1], true);
    non_cav = ok;
    ecv = ok ? static_cast<uint8_t>((raw[1][reg::kEfFvOffsetBeV1 & 3] >>
                                     reg::kEfCvShift) &
                                    0xF)
             : 0xFF;
  }
  enter_efuse_state(true);

  _logger->info("HalBe: efuse ECV raw cav=0x{:02x}{:02x}{:02x}{:02x} "
                "non-cav={}",
                raw[0][0], raw[0][1], raw[0][2], raw[0][3],
                non_cav ? "0x" + std::to_string(raw[1][0]) +
                              std::to_string(raw[1][1]) +
                              std::to_string(raw[1][2]) +
                              std::to_string(raw[1][3])
                        : std::string("not tried"));
  if (!ok) {
    _logger->error("HalBe: efuse ECV read failed");
    return false;
  }
  if (ecv == reg::kEfCvInv) {
    _logger->error("HalBe: efuse ECV is 0xF (unprogrammed) on both paths");
    return false;
  }
  _cut = ecv;
  _cut_known = true;
  cut = ecv;
  _logger->info("HalBe: efuse ECV = {} (via {} path)", ecv,
                non_cav ? "non-cav" : "cav-default");
  step("efuse_ecv");
  return true;
}

/* ---------------------------------------------------------------- FWDL ---- */

bool HalBe::dle_init_dlfw() {
  /* rtw89_mac_dle_init(QTA_DLFW) with rtw8922a_dle_mem_pcie[DLFW]:
   *   wde_size3_v1 = {PG_64, lnk 0, unlnk 3328, srt 0}
   *   ple_size3_v1 = {PG_128, lnk 2928, unlnk 0, srt 212992}
   *   wde_qt4  = all zero, but the SCC extension pulls WCPU min to 6
   *   ple_qt9  = {0,0,32,256,0,0,0,0,0,0,1,0,0}
   * and the packet-buffer / quota registers follow mac_be.c. */
  clr32(r::R_BE_DMAC_FUNC_EN, r::B_BE_DLE_WDE_EN | r::B_BE_DLE_PLE_EN);
  set32(r::R_BE_DMAC_CLK_EN, r::B_BE_DLE_WDE_CLK_EN |
                                 r::B_BE_DLE_PLE_CLK_EN);

  /* WDE: 64-byte pages, start bound 0/8K, free pages 0. */
  {
    uint32_t v = rd32(r::R_BE_WDE_PKTBUF_CFG);
    v = (v & ~(r::B_BE_WDE_PAGE_SEL_MASK | r::B_BE_WDE_START_BOUND_MASK |
               r::B_BE_WDE_FREE_PAGE_NUM_MASK)) |
        0u /* S_AX_WDE_PAGE_SEL_64 */ |
        (0u << 8) /* bound 0 */ | (0u << 16);
    wr32(r::R_BE_WDE_PKTBUF_CFG, v);
  }

  /* PLE: 128-byte pages, start bound 212992/8192 = 26, free pages 2928. */
  {
    uint32_t v = rd32(r::R_BE_PLE_PKTBUF_CFG);
    v = (v & ~(r::B_BE_PLE_PAGE_SEL_MASK | r::B_BE_PLE_START_BOUND_MASK |
               r::B_BE_PLE_FREE_PAGE_NUM_MASK)) |
        1u /* S_AX_PLE_PAGE_SEL_128 */ | (26u << 8) | (2928u << 16);
    wr32(r::R_BE_PLE_PKTBUF_CFG, v);
  }

  constexpr uint32_t kMinSh = 0, kMaxSh = 16;
  /* WDE quotas: zeros except Q1 WCPU = 6. */
  const uint32_t wdeQ[5] = {0, 6, 0, 0, 0};
  for (int q = 0; q < 5; ++q)
    wr32(r::R_BE_WDE_QTA0_CFG + 4u * static_cast<uint32_t>(q),
         (wdeQ[q] << kMinSh) | (wdeQ[q] << kMaxSh));

  /* PLE quotas: only C2H(32), H2C(256) and CPU_IO(1) are non-zero. */
  const uint32_t pleQ[13] = {0, 0, 32, 256, 0, 0, 0, 0, 0, 0, 1, 0, 0};
  for (int q = 0; q < 13; ++q)
    wr32(r::R_BE_PLE_QTA0_CFG + 4u * static_cast<uint32_t>(q),
         (pleQ[q] << kMinSh) | (pleQ[q] << kMaxSh));

  set32(r::R_BE_DMAC_FUNC_EN, r::B_BE_DLE_WDE_EN | r::B_BE_DLE_PLE_EN);

  if (!poll32(0x8D00u, 0x3u, true, "dle wde ready"))
    return false;
  if (!poll32(0x9100u, 0x3u, true, "dle ple ready"))
    return false;
  return true;
}

bool HalBe::dle_init_scc() {
  if (const char *d = std::getenv("BE_POST_FW_DELAY_MS")) {
    const int ms = std::atoi(d);
    if (ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
      _logger->info("HalBe: post-fwdl settle {} ms ic=0x{:08x} 0x8d00=0x{:08x}",
                    ms, rd32(0x03F0u), rd32(0x8d00u));
    }
  }
  /* The WLAN firmware is allowed to park the WLMAC domain in LPS right after
   * boot; every MAC register in the window then reads the 0xeaeaea bus-error
   * pattern while the always-on HCI block (port PC, IC_PWR_STATE) still
   * answers.  rtw89_mac_pwr_on_be() leaves LPS by setting FORCE_LEAVE_LPS, so
   * do the same before touching MAC registers when asked to. */
  if (std::getenv("BE_FORCE_LEAVE_LPS") != nullptr) {
    set32(0x0090u /* R_BE_WLLPS_CTRL */, 1u << 3 /* B_BE_FORCE_LEAVE_LPS */);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    _logger->info("HalBe: force leave LPS wllps=0x{:08x} icpwr=0x{:08x}",
                   rd32(0x0090u), rd32(0x03F0u));
  }
  const uint32_t pc_a = rd32(0x03FCu);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  _logger->info("HalBe: wlpc a=0x{:08x} b=0x{:08x} (same => CPU stopped)",
                pc_a, rd32(0x03FCu));
  _logger->info("HalBe: post-fwdl pwr ic=0x{:08x} syspw=0x{:08x} hci=0x{:08x} c0=0x{:08x} c1=0x{:08x} ck0=0x{:08x} ck1=0x{:08x}",
                rd32(0x03F0u), rd32(r::R_BE_SYS_PW_CTRL), rd32(reg::kHciOptCtrl),
                rd32(0x10000u), rd32(0x14000u), rd32(0x10004u), rd32(0x14004u));
  if (std::getenv("BE_PWR_ON_MAC") != nullptr) {
    set32(r::R_BE_SYS_PW_CTRL, reg::kEnWlon);
    set32(r::R_BE_SYS_PW_CTRL, reg::kApfnOnmac);
    poll32(r::R_BE_SYS_PW_CTRL, reg::kApfnOnmac, false, "APFN_ONMAC(2)");
    _logger->info("HalBe: mac domain re-powered syspw=0x{:08x} ic=0x{:08x}",
                  rd32(r::R_BE_SYS_PW_CTRL), rd32(0x03F0u));
  }
  /* rtw89_mac_dle_init(QTA_SCC) with rtw8922a_dle_mem_pcie[SCC]:
   *   wde_size0_v1 = {PG_64, lnk 3328, unlnk 0, srt 0}
   *   ple_size0_v1 = {PG_128, lnk 2688, unlnk 240, srt 212992}
   *   wde_qt0_v1 = {3302, 6, 0, 20} (min == max)
   *   ple_qt0    = {320,320,32,16,13,13,292,292,64,18,1,4,0}
   *   ple_qt1    = {320,320,32,16,1316,1316,1595,1595,1367,1321,1,1307,0}
   * During DLFW the extension already pinned WDE Q1 (WCPU) to 6. */
  clr32(r::R_BE_DMAC_FUNC_EN, r::B_BE_DLE_WDE_EN | r::B_BE_DLE_PLE_EN);
  set32(r::R_BE_DMAC_CLK_EN, r::B_BE_DLE_WDE_CLK_EN |
                                 r::B_BE_DLE_PLE_CLK_EN);
  {
    uint32_t v = rd32(r::R_BE_WDE_PKTBUF_CFG);
    v = (v & ~(r::B_BE_WDE_PAGE_SEL_MASK | r::B_BE_WDE_START_BOUND_MASK |
               r::B_BE_WDE_FREE_PAGE_NUM_MASK)) |
        0u /* PG_64 */ | (0u << 8) | (3328u << 16);
    wr32(r::R_BE_WDE_PKTBUF_CFG, v);
  }
  {
    uint32_t v = rd32(r::R_BE_PLE_PKTBUF_CFG);
    v = (v & ~(r::B_BE_PLE_PAGE_SEL_MASK | r::B_BE_PLE_START_BOUND_MASK |
               r::B_BE_PLE_FREE_PAGE_NUM_MASK)) |
        1u /* PG_128 */ | (26u << 8) | (2688u << 16);
    wr32(r::R_BE_PLE_PKTBUF_CFG, v);
  }
  const uint32_t wdeQ[5] = {3302, 6, 0, 0, 20};
  for (int q = 0; q < 5; ++q)
    wr32(r::R_BE_WDE_QTA0_CFG + 4u * static_cast<uint32_t>(q),
         wdeQ[q] | (wdeQ[q] << 16));
  const uint32_t pleMin[13] = {320, 320, 32, 16, 13, 13, 292, 292, 64, 18, 1, 4, 0};
  const uint32_t pleMax[13] = {320, 320, 32, 16, 1316, 1316, 1595, 1595, 1367, 1321, 1, 1307, 0};
  for (int q = 0; q < 13; ++q)
    wr32(r::R_BE_PLE_QTA0_CFG + 4u * static_cast<uint32_t>(q),
         pleMin[q] | (pleMax[q] << 16));
  set32(r::R_BE_DMAC_FUNC_EN, r::B_BE_DLE_WDE_EN | r::B_BE_DLE_PLE_EN);
  if (!poll32(0x8D00u, 0x3u, true, "scc dle wde ready"))
    return false;
  if (!poll32(0x9100u, 0x3u, true, "scc dle ple ready"))
    return false;
  _logger->info("HalBe: scc dle wde=0x{:08x} ple=0x{:08x} dmac=0x{:08x}",
                rd32(r::R_BE_WDE_PKTBUF_CFG), rd32(r::R_BE_PLE_PKTBUF_CFG),
                rd32(r::R_BE_DMAC_FUNC_EN));
  step("dle_init_scc");
  return true;
}

bool HalBe::preload_init() {
  /* preload_init_be() for MAC0 / POH: 10 entries x 52 B = 520 B window,
   * next-window reserve 255, ACQ group 8 entries, misc group 2 entries. */
  uint32_t max_sz = 10u * 52u;
  uint32_t v = rd32(r::R_BE_TXPKTCTL_B0_PRELD_CFG1);
  v = (v & ~r::B_BE_B0_PRELD_NXT_TXENDWIN_MASK) |
      (1u << 8); /* PRELD_NEXT_WND */
  v = (v & ~r::B_BE_B0_PRELD_NXT_RSVMINSZ_MASK) |
      (255u & r::B_BE_B0_PRELD_NXT_RSVMINSZ_MASK);
  wr32(r::R_BE_TXPKTCTL_B0_PRELD_CFG1, v);

  v = rd32(r::R_BE_TXPKTCTL_B0_PRELD_CFG0);
  v = (v & ~r::B_BE_B0_PRELD_CAM_G0ENTNUM_MASK) |
      (8u & r::B_BE_B0_PRELD_CAM_G0ENTNUM_MASK);
  v = (v & ~r::B_BE_B0_PRELD_CAM_G1ENTNUM_MASK) |
      ((2u << 8) & r::B_BE_B0_PRELD_CAM_G1ENTNUM_MASK);
  v = (v & ~r::B_BE_B0_PRELD_USEMAXSZ_MASK) |
      ((max_sz << 16) & r::B_BE_B0_PRELD_USEMAXSZ_MASK);
  v |= r::B_BE_B0_PRELD_FEN;
  wr32(r::R_BE_TXPKTCTL_B0_PRELD_CFG0, v);
  _logger->info("HalBe: preload cfg0=0x{:08x} cfg1=0x{:08x}",
                rd32(r::R_BE_TXPKTCTL_B0_PRELD_CFG0),
                rd32(r::R_BE_TXPKTCTL_B0_PRELD_CFG1));
  step("preload_init");
  return true;
}

bool HalBe::hfc_init_scc() {
  /* hfc_func_en(false,false): the page allocator only takes new min/max
   * while flow control is off, exactly as rtw89_mac_hfc_init does. */
  clr32(r::R_BE_HCI_FC_CTRL, r::B_BE_HCI_FC_EN | r::B_BE_HCI_FC_CH12_EN);
  /* rtw8922a_hfc_chcfg_pcie: {min 2, max 1641, grp} per data channel. */
  static const uint8_t kGrp[12] = {0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 1, 1};
  for (uint32_t ch = 0; ch < 12; ++ch)
    wr32(r::R_BE_CH0_PAGE_CTRL + ch * 4u,
         2u | (1641u << 16) | (static_cast<uint32_t>(kGrp[ch]) << 31));
  /* rtw8922a_hfc_pubcfg_pcie: g0=1651, g1=1651, pub_max=3302, wp_thrd=0. */
  wr32(r::R_BE_PUB_PAGE_CTRL1, 1651u | (1651u << 16));
  wr32(r::R_BE_WP_PAGE_CTRL2, 0u);
  wr32(r::R_BE_PUB_PAGE_CTRL2, 3302u & r::B_BE_PUBPG_ALL_MASK);
  /* hfc_prec_cfg_c0 = {ch011_prec 2, h2c_prec 32}. */
  wr32(r::R_BE_CH_PAGE_CTRL, 2u | (32u << 16));
  /* hfc_mix_cfg: keep the firmware's mode (3 = WD-page mode on this part)
   * and full-condition fields; only re-assert the FC enables below. */
  {
    uint32_t v = rd32(r::R_BE_HCI_FC_CTRL);
    v &= ~r::B_BE_HCI_FC_MODE_MASK;
    v |= (3u << 16); /* WD_PAGE_MODE */
    wr32(r::R_BE_HCI_FC_CTRL, v);
  }
  set32(r::R_BE_HCI_FC_CTRL, r::B_BE_HCI_FC_EN | r::B_BE_HCI_FC_CH12_EN);
  std::this_thread::sleep_for(std::chrono::microseconds(10));
  _logger->info("HalBe: scc hfc ctrl=0x{:08x} chpage=0x{:08x} pub1=0x{:08x} "
                "pub2=0x{:08x} ch0=0x{:08x} ch4=0x{:08x}",
                rd32(r::R_BE_HCI_FC_CTRL), rd32(r::R_BE_CH_PAGE_CTRL),
                rd32(r::R_BE_PUB_PAGE_CTRL1), rd32(r::R_BE_PUB_PAGE_CTRL2),
                rd32(r::R_BE_CH0_PAGE_CTRL),
                rd32(r::R_BE_CH0_PAGE_CTRL + 16u));
  step("hfc_init_scc");
  return true;
}

bool HalBe::sta_sch_init() {
  /* sta_sch_init_be(): only MAC0/DMAC is enabled on this path. */
  set32(r::R_BE_SS_CTRL, r::B_BE_SS_EN);
  if (!poll32(r::R_BE_SS_CTRL, r::B_BE_SS_INIT_DONE, true, "sta sch init"))
    return false;
  set32(r::R_BE_SS_CTRL, r::B_BE_WARM_INIT);
  clr32(r::R_BE_SS_CTRL, r::B_BE_BAND_TRIG_EN | r::B_BE_BAND1_TRIG_EN);
  _logger->info("HalBe: sta_sch ss_ctrl=0x{:08x}", rd32(r::R_BE_SS_CTRL));
  step("sta_sch_init");
  return true;
}

bool HalBe::mpdu_proc_init() {
  /* mpdu_proc_init_be() */
  set32(r::R_BE_MPDU_PROC, r::B_BE_APPEND_FCS);
  wr32(r::R_BE_CUT_AMSDU_CTRL, 0x010E05F0u /* TRXCFG_MPDU_PROC_CUT_CTRL */ |
                                   r::B_BE_CA_CHK_ADDRCAM_EN);
  {
    uint32_t v = rd32(r::R_BE_HDR_SHCUT_SETTING);
    v |= r::B_BE_TX_HW_SEQ_EN | r::B_BE_TX_HW_ACK_POLICY_EN |
         r::B_BE_TX_MAC_MPDU_PROC_EN;
    v &= ~r::B_BE_TX_ADDR_MLD_TO_LIK;
    wr32(r::R_BE_HDR_SHCUT_SETTING, v);
  }
  wr32(r::R_BE_RX_HDRTRNS,
       0u /* TRXCFG_MPDU_PROC_RX_HDR_CONV */ | r::B_BE_HC_ADDR_HIT_EN);
  {
    uint32_t v = rd32(r::R_BE_DISP_FWD_WLAN_0);
    auto put1 = [&v](uint32_t mask) {
      uint32_t shift = 0;
      while (!((mask >> shift) & 1u)) ++shift;
      v = (v & ~mask) | (1u << shift);
    };
    put1(r::B_BE_FWD_WLAN_CPU_TYPE_0_DATA_MASK);
    put1(r::B_BE_FWD_WLAN_CPU_TYPE_0_MNG_MASK);
    put1(r::B_BE_FWD_WLAN_CPU_TYPE_0_CTL_MASK);
    put1(r::B_BE_FWD_WLAN_CPU_TYPE_1_MASK);
    wr32(r::R_BE_DISP_FWD_WLAN_0, v);
  }
  _logger->info("HalBe: mpdu_proc=0x{:08x} cut=0x{:08x} shcut=0x{:08x} "
                "hdrtrns=0x{:08x} fwd=0x{:08x}",
                rd32(r::R_BE_MPDU_PROC), rd32(r::R_BE_CUT_AMSDU_CTRL),
                rd32(r::R_BE_HDR_SHCUT_SETTING), rd32(r::R_BE_RX_HDRTRNS),
                rd32(r::R_BE_DISP_FWD_WLAN_0));
  step("mpdu_proc_init");
  return true;
}

bool HalBe::sec_eng_init() {
  /* sec_eng_init_be(): clocks + TX/RX en/dec + management decrypt. */
  set32(r::R_BE_SEC_ENG_CTRL,
        r::B_BE_CLK_EN_CGCMP | r::B_BE_CLK_EN_WAPI | r::B_BE_CLK_EN_WEP_TKIP |
        r::B_BE_SEC_TX_ENC | r::B_BE_SEC_RX_DEC | r::B_BE_MC_DEC |
        r::B_BE_BC_DEC | r::B_BE_BMC_MGNT_DEC | r::B_BE_UC_MGNT_DEC |
        r::B_BE_SEC_PRE_ENQUE_TX);
  set32(r::R_BE_SEC_MPDU_PROC, r::B_BE_APPEND_ICV | r::B_BE_APPEND_MIC);
  _logger->info("HalBe: sec_eng ctrl=0x{:08x} mpdu=0x{:08x}",
                rd32(r::R_BE_SEC_ENG_CTRL), rd32(r::R_BE_SEC_MPDU_PROC));
  step("sec_eng_init");
  return true;
}

bool HalBe::txpktctrl_init() {
  /* txpktctrl_init_be(): DLE_RSVD_QT_MPDU_INFO lives at PLE lnk_pge_num
   * (2688 for the SCC layout) with 2 pages; B1 offset defaults to 18. */
  uint32_t pktid = 2688u;
  uint32_t b1_ofst = 18u; /* MPDU_INFO_B1_OFST */
  uint32_t v = rd32(r::R_BE_TXPKTCTL_MPDUINFO_CFG);
  v = (v & ~r::B_BE_MPDUINFO_PKTID_MASK) |
      ((pktid << 16) & r::B_BE_MPDUINFO_PKTID_MASK);
  v = (v & ~r::B_BE_MPDUINFO_B1_BADDR_MASK) |
      (b1_ofst & r::B_BE_MPDUINFO_B1_BADDR_MASK);
  v |= r::B_BE_MPDUINFO_FEN;
  wr32(r::R_BE_TXPKTCTL_MPDUINFO_CFG, v);
  _logger->info("HalBe: txpktctrl mpduinfo=0x{:08x}",
                rd32(r::R_BE_TXPKTCTL_MPDUINFO_CFG));
  step("txpktctrl_init");
  return true;
}

bool HalBe::mlo_init() {
  /* mlo_init_be(): pulse MLO_TABLE_REINIT, wait INIT_DONE, then enable
   * hardware change-link and MACID acquisition check. */
  bool ok = true;
  set32(r::R_BE_MLO_INIT_CTL, r::B_BE_MLO_TABLE_REINIT);
  clr32(r::R_BE_MLO_INIT_CTL, r::B_BE_MLO_TABLE_REINIT);
  if (!poll32(r::R_BE_MLO_INIT_CTL, r::B_BE_MLO_TABLE_INIT_DONE, true,
              "mlo table init")) {
    _logger->warn("HalBe: mlo table init timeout ctl=0x{:08x}",
                  rd32(r::R_BE_MLO_INIT_CTL));
    ok = false;
  }
  set32(r::R_BE_SS_CTRL, r::B_BE_MLO_HW_CHGLINK_EN);
  set32(r::R_BE_CMAC_SHARE_ACQCHK_CFG_0, r::B_BE_R_MACID_ACQ_CHK_EN);
  _logger->info("HalBe: mlo ctl=0x{:08x} ss=0x{:08x} acqchk=0x{:08x}",
                rd32(r::R_BE_MLO_INIT_CTL), rd32(r::R_BE_SS_CTRL),
                rd32(r::R_BE_CMAC_SHARE_ACQCHK_CFG_0));
  step("mlo_init");
  return ok;
}

bool HalBe::scheduler_init() {
  /* scheduler_init_be() for MAC0, POH. */
  set32(r::R_BE_MISC_1, r::B_BE_EN_TX_FINISH_PRD_RESP);
  wr32(r::R_BE_HE_CTN_CHK_CCA_NAV,
       r::B_BE_HE_CTN_CHK_CCA_P20 | r::B_BE_HE_CTN_CHK_EDCCA_P20 |
       r::B_BE_HE_CTN_CHK_CCA_BITMAP | r::B_BE_HE_CTN_CHK_EDCCA_BITMAP |
       r::B_BE_HE_CTN_CHK_NO_GNT_WL | r::B_BE_HE_CTN_CHK_BASIC_NAV |
       r::B_BE_HE_CTN_CHK_INTRA_NAV | r::B_BE_HE_CTN_CHK_TX_NAV);
  wr32(r::R_BE_HE_SIFS_CHK_CCA_NAV,
       r::B_BE_HE_SIFS_CHK_EDCCA_P20 | r::B_BE_HE_SIFS_CHK_EDCCA_BITMAP |
       r::B_BE_HE_SIFS_CHK_NO_GNT_WL);
  wr32(r::R_BE_TB_CHK_CCA_NAV,
       r::B_BE_TB_CHK_EDCCA_BITMAP | r::B_BE_TB_CHK_NO_GNT_WL |
       r::B_BE_TB_CHK_BASIC_NAV);
  clr32(r::R_BE_CCA_CFG_0, r::B_BE_NO_GNT_WL_EN);
  /* POH: pre-backoff 24 us on both normal and non-AC paths. */
  {
    uint32_t v = rd32(r::R_BE_PREBKF_CFG_0);
    v = (v & ~r::B_BE_PREBKF_TIME_MASK) |
        ((0x18u << 0) & r::B_BE_PREBKF_TIME_MASK);
    wr32(r::R_BE_PREBKF_CFG_0, v);
    v = rd32(r::R_BE_CTN_CFG_0);
    v = (v & ~r::B_BE_PREBKF_TIME_NONAC_MASK) |
        ((0x18u << 8) & r::B_BE_PREBKF_TIME_NONAC_MASK);
    wr32(r::R_BE_CTN_CFG_0, v);
  }
  {
    uint32_t v = rd32(r::R_BE_EDCA_BCNQ_PARAM);
    v = (v & ~r::B_BE_BCNQ_CW_MASK) | ((0x32u << 24) & r::B_BE_BCNQ_CW_MASK);
    v = (v & ~r::B_BE_BCNQ_AIFS_MASK) |
        ((0x19u << 16) & r::B_BE_BCNQ_AIFS_MASK);
    wr32(r::R_BE_EDCA_BCNQ_PARAM, v);
  }
  /* rtw89_mac_stop_sch_tx_v2/resume_sch_tx_v2: BE gates every queue with
   * R_BE_CTN_DRV_TXEN (MAC0 0x10398, 18 bits).  rtw89_mac_reg_by_idx is
   * not R_AX_CTN_TXEN on this generation; 0xC348 reads 0xdeadbeef. */
  wr32(0x10398u, (rd32(0x10398u) & 0xFFFC0000u) | 0x3FFFFu);
  _logger->info("HalBe: ctn drv txen=0x{:08x}", rd32(0x10398u));
  _logger->info("HalBe: scheduler misc1=0x{:08x} ctn=0x{:08x} sifs=0x{:08x} "
                "tb=0x{:08x} bcnq=0x{:08x}",
                rd32(r::R_BE_MISC_1), rd32(r::R_BE_HE_CTN_CHK_CCA_NAV),
                rd32(r::R_BE_HE_SIFS_CHK_CCA_NAV),
                rd32(r::R_BE_TB_CHK_CCA_NAV), rd32(r::R_BE_EDCA_BCNQ_PARAM));
  step("scheduler_init");
  return true;
}

bool HalBe::addr_cam_init() {
  /* addr_cam_init_be(): CAM range 0x7f, enable, and clear on MAC0. */
  uint32_t v = rd32(r::R_BE_ADDR_CAM_CTRL);
  v = (v & ~r::B_BE_ADDR_CAM_RANGE_MASK) |
      ((0x7Fu << 16) & r::B_BE_ADDR_CAM_RANGE_MASK);
  v |= r::B_BE_ADDR_CAM_EN | r::B_BE_ADDR_CAM_CLR;
  wr32(r::R_BE_ADDR_CAM_CTRL, v);
  if (!poll32(r::R_BE_ADDR_CAM_CTRL, r::B_BE_ADDR_CAM_CLR, false,
              "addr cam reset"))
    return false;
  _logger->info("HalBe: addr_cam ctrl=0x{:08x}", rd32(r::R_BE_ADDR_CAM_CTRL));
  step("addr_cam_init");
  return true;
}

bool HalBe::rx_fltr_init() {
  /* rx_fltr_init_be(): MGNT/CTRL/DATA to host. R_BE_RX_FLTR_OPT is an
   * accept mask; 0 drops every frame.  Use DEFAULT_BE_RX_FLTR:
   * UID_FILTER=15 | FTM_REQ | BCN_CHK_EN | BC/UC CAM | MC/BC | A1. */
  wr32(r::R_BE_MGNT_FLTR, 0xFFFFu);
  wr32(r::R_BE_CTRL_FLTR, 0xFFFFu);
  wr32(r::R_BE_DATA_FLTR, 0xFFFFu);
  wr32(r::R_BE_RX_FLTR_OPT, 0x0F1740BEu);
  wr32(r::R_BE_PLCP_HDR_FLTR,
       r::B_BE_HE_SIGB_CRC_CHK | r::B_BE_VHT_MU_SIGB_CRC_CHK |
       r::B_BE_VHT_SU_SIGB_CRC_CHK | r::B_BE_SIGA_CRC_CHK |
       r::B_BE_LSIG_PARITY_CHK_EN | r::B_BE_CCK_SIG_CHK |
       r::B_BE_CCK_CRC_CHK);
  _logger->info("HalBe: rx_fltr mgnt=0x{:08x} ctrl=0x{:08x} data=0x{:08x} "
                "plcp=0x{:08x}",
                rd32(r::R_BE_MGNT_FLTR), rd32(r::R_BE_CTRL_FLTR),
                rd32(r::R_BE_DATA_FLTR), rd32(r::R_BE_PLCP_HDR_FLTR));
  step("rx_fltr_init");
  return true;
}

bool HalBe::nav_ctrl_init() {
  /* nav_ctrl_init_be(): 25 ms NAV upper bound, TF-up NAV on, PLCP-up NAV off. */
  uint32_t v = rd32(r::R_BE_WMAC_NAV_CTL);
  v &= ~r::B_BE_WMAC_PLCP_UP_NAV_EN;
  v |= r::B_BE_WMAC_TF_UP_NAV_EN | r::B_BE_WMAC_NAV_UPPER_EN;
  v = (v & ~r::B_BE_WMAC_NAV_UPPER_MASK) |
      ((0xC4u << 8) & r::B_BE_WMAC_NAV_UPPER_MASK);
  wr32(r::R_BE_WMAC_NAV_CTL, v);
  clr32(r::R_BE_SPECIAL_TX_SETTING, r::B_BE_BMC_NAV_PROTECT);
  set32(r::R_BE_TRXPTCL_RESP_0, r::B_BE_WMAC_MBA_DUR_FORCE);
  _logger->info("HalBe: nav ctl=0x{:08x} special=0x{:08x} resp0=0x{:08x}",
                rd32(r::R_BE_WMAC_NAV_CTL), rd32(r::R_BE_SPECIAL_TX_SETTING),
                rd32(r::R_BE_TRXPTCL_RESP_0));
  step("nav_ctrl_init");
  return true;
}

bool HalBe::spatial_reuse_init() {
  /* spatial_reuse_init_be(): SR off, PLCP source on. */
  clr32(r::R_BE_RX_SR_CTRL, r::B_BE_SR_EN | r::B_BE_SR_CTRL_PLCP_EN);
  set32(r::R_BE_BSSID_SRC_CTRL, r::B_BE_PLCP_SRC_EN);
  _logger->info("HalBe: sr ctrl=0x{:08x} bssid_src=0x{:08x}",
                rd32(r::R_BE_RX_SR_CTRL), rd32(r::R_BE_BSSID_SRC_CTRL));
  step("spatial_reuse_init");
  return true;
}

bool HalBe::tmac_init() {
  clr32(r::R_BE_TB_PPDU_CTRL, r::B_BE_QOSNULL_UPD_MUEDCA_EN);
  wr_field(r::R_BE_WMTX_TCR_BE_4, r::B_BE_EHT_HE_PPDU_4XLTF_ZLD_USTIMER_MASK,
           0x12u);
  wr_field(r::R_BE_WMTX_TCR_BE_4, r::B_BE_EHT_HE_PPDU_2XLTF_ZLD_USTIMER_MASK,
           0x0Eu);
  _logger->info("HalBe: tmac tb_ppdu=0x{:08x} wmtx4=0x{:08x}",
                rd32(r::R_BE_TB_PPDU_CTRL), rd32(r::R_BE_WMTX_TCR_BE_4));
  step("tmac_init");
  return true;
}

bool HalBe::trxptcl_init() {
  wr_field(r::R_BE_MAC_LOOPBACK, r::B_BE_MACLBK_PLCP_DLY_MASK, 0x28u);
  clr32(r::R_BE_MAC_LOOPBACK, r::B_BE_MACLBK_EN);
  set32(r::R_BE_CMAC_FUNC_EN, r::B_BE_PHYINTF_EN);
  wr_field(r::R_BE_TRXPTCL_RESP_0, r::B_BE_WMAC_SPEC_SIFS_CCK_MASK, 0x0Au);
  wr_field(r::R_BE_TRXPTCL_RESP_0, r::B_BE_WMAC_SPEC_SIFS_OFDM_MASK, 0x11u);
  clr32(r::R_BE_WMAC_ACK_BA_RESP_LEGACY,
        r::B_BE_ACK_BA_RESP_LEGACY_CHK_EDCCA);
  clr32(r::R_BE_WMAC_ACK_BA_RESP_HE, r::B_BE_ACK_BA_RESP_HE_CHK_EDCCA);
  clr32(r::R_BE_WMAC_ACK_BA_RESP_EHT_LEG_PUNC,
        r::B_BE_ACK_BA_EHT_LEG_PUNC_CHK_EDCCA);
  set32(r::R_BE_RXTRIG_TEST_USER_2, r::B_BE_RXTRIG_FCSCHK_EN);
  /* RRSR/ref-rate tables are left at chip defaults for this bring-up pass. */
  _logger->info("HalBe: trxptcl loopback=0x{:08x} resp0=0x{:08x}",
                rd32(r::R_BE_MAC_LOOPBACK), rd32(r::R_BE_TRXPTCL_RESP_0));
  step("trxptcl_init");
  return true;
}

bool HalBe::rmac_init() {
  /* rst_bacam_be(): reset all BA CAM entries on MAC0. */
  wr_field(r::R_BE_RESPBA_CAM_CTRL, r::B_BE_BACAM_RST_MASK, 2u);
  if (!poll32(r::R_BE_RESPBA_CAM_CTRL, r::B_BE_BACAM_RST_MASK, false,
              "bacam reset"))
    return false;
  /* DLK timeouts: data 15, CCA 32, reset enable. */
  wr_field(r::R_BE_DLK_PROTECT_CTL, r::B_BE_RX_DLK_DATA_TIME_MASK, 15u);
  wr_field(r::R_BE_DLK_PROTECT_CTL, r::B_BE_RX_DLK_CCA_TIME_MASK, 32u);
  set32(r::R_BE_DLK_PROTECT_CTL, r::B_BE_RX_DLK_RST_EN);
  /* RX MPDU max length: min(c0_rx_qta=320, 127) * 128 B, capped 11966,
   * then divided by 512 -> 23. */
  wr_field(r::R_BE_RX_FLTR_OPT, r::B_BE_RX_MPDU_MAX_LEN_MASK, 23u);
  clr32(r::R_BE_PLCP_HDR_FLTR, r::B_BE_VHT_SU_SIGB_CRC_CHK);
  set32(r::R_BE_RCR, r::B_BE_BUSY_CHKSN);
  set32(r::R_BE_RX_PLCP_EXT_OPTION_1, r::B_BE_PLCP_SU_PSDU_LEN_SRC);
  _logger->info("HalBe: rmac bacam=0x{:08x} dlk=0x{:08x} rxopt=0x{:08x}",
                rd32(r::R_BE_RESPBA_CAM_CTRL), rd32(r::R_BE_DLK_PROTECT_CTL),
                rd32(r::R_BE_RX_FLTR_OPT));
  step("rmac_init");
  return true;
}

bool HalBe::resp_pktctl_init() {
  /* DLE_RSVD_QT_B0_CSI: start = ple_free_pg + mpdu_info_tbl = 2688 + 2,
   * pages = b0_csi + 1 = 107 + 1. */
  wr_field(r::R_BE_RESP_CSI_RESERVED_PAGE,
           r::B_BE_CSI_RESERVED_START_PAGE_MASK, 2690u);
  wr_field(r::R_BE_RESP_CSI_RESERVED_PAGE,
           r::B_BE_CSI_RESERVED_PAGE_NUM_MASK, 108u);
  _logger->info("HalBe: resp csi page=0x{:08x}",
                rd32(r::R_BE_RESP_CSI_RESERVED_PAGE));
  step("resp_pktctl_init");
  return true;
}

bool HalBe::cmac_com_init() {
  /* MAC0 sub-band values: 20M=8, 40M=4, 80M=2, 160M=1. */
  wr_field(r::R_BE_TX_SUB_BAND_VALUE, r::B_BE_TXSB_20M_MASK, 8u);
  wr_field(r::R_BE_TX_SUB_BAND_VALUE, r::B_BE_TXSB_40M_MASK, 4u);
  wr_field(r::R_BE_TX_SUB_BAND_VALUE, r::B_BE_TXSB_80M_MASK, 2u);
  wr_field(r::R_BE_TX_SUB_BAND_VALUE, r::B_BE_TXSB_160M_MASK, 1u);
  _logger->info("HalBe: cmac_com subband=0x{:08x}",
                rd32(r::R_BE_TX_SUB_BAND_VALUE));
  step("cmac_com_init");
  return true;
}

bool HalBe::ptcl_init() {
  /* POH SIFS/CTS2SELF and PTCL timeouts. */
  wr_field(r::R_BE_SIFS_SETTING, r::B_BE_HW_CTS2SELF_PKT_LEN_TH_MASK, 4u);
  wr_field(r::R_BE_SIFS_SETTING, r::B_BE_HW_CTS2SELF_PKT_LEN_TH_TWW_MASK, 1u);
  set32(r::R_BE_SIFS_SETTING, r::B_BE_HW_CTS2SELF_EN);
  wr_field(r::R_BE_PTCL_FSM_MON, r::B_BE_PTCL_TX_ARB_TO_THR_MASK, 0x3Fu);
  clr32(r::R_BE_PTCL_FSM_MON, r::B_BE_PTCL_TX_ARB_TO_MODE);
  set32(r::R_BE_PTCL_COMMON_SETTING_0,
        r::B_BE_CMAC_TX_MODE_0 | r::B_BE_CMAC_TX_MODE_1);
  clr32(r::R_BE_PTCL_COMMON_SETTING_0,
        r::B_BE_PTCL_TRIGGER_SS_EN_0 | r::B_BE_PTCL_TRIGGER_SS_EN_1 |
        r::B_BE_PTCL_TRIGGER_SS_EN_UL);
  wr_field(r::R_BE_AMPDU_AGG_LIMIT, r::B_BE_AMPDU_MAX_TIME_MASK, 0x9Eu);
  _logger->info("HalBe: ptcl sifs=0x{:08x} fsm=0x{:08x} common=0x{:08x} "
                "agg=0x{:08x}",
                rd32(r::R_BE_SIFS_SETTING), rd32(r::R_BE_PTCL_FSM_MON),
                rd32(r::R_BE_PTCL_COMMON_SETTING_0),
                rd32(r::R_BE_AMPDU_AGG_LIMIT));
  step("ptcl_init");
  return true;
}

bool HalBe::cmac_dma_init() {
  /* WLCPU_RXCH2_QID = 0xA for both TX-report and F2P cmd report queues. */
  wr_field(r::R_BE_RX_CTRL_1, r::B_BE_RXDMA_TXRPT_QUEUE_ID_SW_MASK, 0xAu);
  wr_field(r::R_BE_RX_CTRL_1, r::B_BE_RXDMA_F2PCMDRPT_QUEUE_ID_SW_MASK, 0xAu);
  _logger->info("HalBe: cmac_dma rx_ctrl1=0x{:08x}",
                rd32(r::R_BE_RX_CTRL_1));
  step("cmac_dma_init");
  return true;
}

bool HalBe::set_host_rpr() {
  /* Use STF (internal store-and-forward release), not POH.  This backend has
   * no host POH consumer, so the PCIe-default POH mode makes WDRLS release
   * reports go nowhere and the 104-page WDE pool never returns; CH8 then
   * parks after ~100 frames.  STF lets the MAC recycle pages internally. */
  wr_field(r::R_BE_WDRLS_CFG, r::B_BE_WDRLS_MODE_MASK, 1u); /* STF */
  wr_field(r::R_BE_RLSRPT0_CFG0, r::B_BE_RLSRPT0_QID_MASK, 0u);
  /* Match rtw89_set_host_rpr_be() for RTL8922A: TXOK|RTYLMT|LIFTIM|MACID.
   * There is no PLRLS_EN in R_BE_WDRLS_CFG; bit10 is part of the buffer
   * request timeout field.  FWRLS (RLSRPT0_CFG0 bit31) is not set by the
   * kernel either, so leave it clear and let the STF engine recycle. */
  wr_field(r::R_BE_RLSRPT0_CFG1, r::B_BE_RLSRPT0_FLTR_MAP_MASK, 0xFu);
  wr_field(r::R_BE_RLSRPT0_CFG1, r::B_BE_RLSRPT0_AGGNUM_MASK, 30u);
  wr_field(r::R_BE_RLSRPT0_CFG1, r::B_BE_RLSRPT0_TO_MASK, 255u);
  _logger->info("HalBe: rpr wdrls=0x{:08x} rlsrpt0=0x{:08x}/0x{:08x}",
                rd32(r::R_BE_WDRLS_CFG), rd32(r::R_BE_RLSRPT0_CFG0),
                rd32(r::R_BE_RLSRPT0_CFG1));
  step("set_host_rpr");
  return true;
}

bool HalBe::pci_dma_pre_init() {
  /* Stop the AXI master before touching indices (rtw89_pci_ctrl_trxdma_pcie_be). */
  set32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_STOP_AXI_MST);
  clr32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_TXDMA_EN | r::B_BE_RXDMA_EN);

  wr32(kTxbdRwptrClr1, 0x00007FFFu); /* every TX ring index (8922A mask) */
  wr32(kRxbdRwptrClr1V1, 0x3u);     /* RXQ0 | RPQ0 */

  if (!poll32(kHaxiDmaBusy1, 0x00007FFFu, false, "dma all idle"))
    return false;

  /* mode_op: TX burst 256B (2), RX burst 128B (1), WD idle/active 256 ns (1),
   * multi-tag 8 -- rtw8922ae.c's pci_info values. */
  {
    uint32_t v = rd32(r::R_BE_HAXI_INIT_CFG1);
    v = (v & ~0x0000000Fu) | 0x2u | (1u << 2);
    v = (v & ~0xFF000000u) | (1u << 28) | (1u << 24);
    wr32(r::R_BE_HAXI_INIT_CFG1, v);
    uint32_t e = rd32(kHaxiExpCtrlV1);
    e = (e & ~0x0000000Fu) | 8u;
    wr32(kHaxiExpCtrlV1, e);
  }

  /* rtw8922ae.c has bd_ram_table == NULL, so mainline never loads the
   * default BD-RAM boundary for this chip.  Loading it capped CH8's device
   * read index at 104 while the host ring was 256, parking TX.  Keep it off
   * unless explicitly requested. */
  if (std::getenv("BE_BDRAM_BOUND") != nullptr) {
    set32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_SET_BDRAM_BOUND);
    if (!poll32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_SET_BDRAM_BOUND, false,
                "bdram reset"))
      return false;
  }

  /* rtw89_mac_dmac_func_pre_en_be(): DMAC table takes addresses in the
   * 40-bit format used by the BD option word. */
  set32(r::R_BE_DMAC_TABLE_CTRL, r::B_BE_DMAC_ADDR_MODE);

  /* rtw89_pci_debounce_be() */
  {
    uint32_t v = rd32(0x000Cu); /* R_BE_SYS_PAGE_CLK_GATED */
    v &= ~0x00C00000u;          /* PCIE_PRST_DEBUNC_PERIOD */
    v |= 0x00200000u;           /* SYM_PRST_DEBUNC_SEL */
    wr32(0x000Cu, v);
  }
  /* rtw89_pci_ldo_low_pwr_be() */
  set32(r::R_BE_SYS_PW_CTRL, 0x00004000u /* PSUS_OFF_CAPC_EN */);
  set32(0x000Cu, 0x00040000u | 0x00100000u | 0x01000000u);
  clr32(r::R_BE_SYS_SDIO_CTRL, 0x00001000u | 0x00004000u | 0x00008000u);
  clr32(0x3110u, 0x00000001u); /* PCIE_DIS_L1_2_CTRL_HCILDO */
  /* rtw89_pci_pcie_setting_be(), CAV branch */
  set32(0x3004u, 0x00000001u); /* PCIE_FRZ_CLK: PCIE_EN_AUX_CLK */
  clr32(0x3008u, 0x00000080u); /* PCIE_PS_CTRL: CMAC_EXIT_L1_EN */

  /* All data channels and WPDMA stopped while the rings get programmed;
   * pci_dma_arm() opens CH12 afterwards, mirroring the kernel order. */
  {
    uint32_t v = rd32(r::R_BE_HAXI_DMA_STOP1);
    v |= 0x00000FFFu | (1u << 13) | (1u << 14) | r::B_BE_STOP_WPDMA;
    wr32(r::R_BE_HAXI_DMA_STOP1, v);
  }

  step("pci_dma_pre_init");
  return true;
}

bool HalBe::pci_dma_arm() {
  /* rtw89_mac_hfc_init(reset, en=false, h2c_en=true) for QTA_DLFW: disable
   * flow control, program the CH12 precedence (c2 => h2c_prec 0), then re-enable
   * only the H2C half.  CH12 stays gated without HCI_FC_CH12_EN. */
  {
    uint32_t fc = rd32(r::R_BE_HCI_FC_CTRL);
    wr32(r::R_BE_HCI_FC_CTRL,
         fc & ~(r::B_BE_HCI_FC_EN | r::B_BE_HCI_FC_CH12_EN));
    wr32(r::R_BE_CH_PAGE_CTRL,
         rd32(r::R_BE_CH_PAGE_CTRL) &
             ~r::B_BE_PREC_PAGE_CH12_V1_MASK); /* c2.h2c_prec == 0 */
    wr32(r::R_BE_HCI_FC_CTRL, rd32(r::R_BE_HCI_FC_CTRL) |
                                  r::B_BE_HCI_FC_CH12_EN);
  }

  /* rtw89_pci_ops_mac_pre_init_be tail: CH0..14 stopped except CH12, then
   * the AXI master and both HCI DMA directions are enabled. */
  {
    uint32_t v = rd32(r::R_BE_HAXI_DMA_STOP1);
    v |= 0x00007FFFu;
    wr32(r::R_BE_HAXI_DMA_STOP1, v);
    v &= ~r::B_BE_STOP_CH12;
    wr32(r::R_BE_HAXI_DMA_STOP1, v);
  }
  clr32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_STOP_AXI_MST);
  set32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_TXDMA_EN | r::B_BE_RXDMA_EN);
  {
    uint32_t v = rd32(kHaxiMstWdtSelV1);
    v = (v & ~0x1Fu) | 4u;
    wr32(kHaxiMstWdtSelV1, v);
  }
  step("pci_dma_arm");
  return true;
}

uint32_t HalBe::wcpu_fw_ctrl() { return rd32(r::R_BE_WCPU_FW_CTRL); }

bool HalBe::sys_init() {
  /* The firmware needs a moment after FREERTOS_DONE before the WLMAC/CMAC
   * window answers; the first MAC writes must wait it out, otherwise the
   * CMAC function-enable lands on the 0xeaeaea bus-error pattern and every
   * later BACAM access stays dead. */
  if (const char *d = std::getenv("BE_POST_FW_DELAY_MS")) {
    const int ms = std::atoi(d);
    if (ms > 0) {
      _logger->info("HalBe: pre-sys settle {} ms ic=0x{:08x} cmac=0x{:08x}",
                    ms, rd32(0x03F0u), rd32(r::R_BE_CMAC_FUNC_EN));
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
      _logger->info("HalBe: post-sys settle cmac=0x{:08x} 0x1143c=0x{:08x}",
                    rd32(r::R_BE_CMAC_FUNC_EN), rd32(0x1143Cu));
    }
  }
  /* sys_init_be(): dmac_func_en returns early on 8922A, cmac_share_func_en
   * too, so only CMAC0 power + clock + function enable remain. */
  if (std::getenv("BE_CLK_ON") != nullptr) {
    /* If the firmware parks the MAC clock tree, every CMAC register reads the
     * bus-error pattern even though IC_PWR_STATE says MAC_ON.  Re-open the
     * always-on clock gates and look again. */
    set32(r::R_BE_SYS_CLK_CTRL,
          (1u << 11) | (1u << 13) | (1u << 14) | (1u << 5));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: clk on sys_clk=0x{:08x} cmac=0x{:08x} "
                  "bacam=0x{:08x}",
                  rd32(r::R_BE_SYS_CLK_CTRL), rd32(r::R_BE_CMAC_FUNC_EN),
                  rd32(0x1143Cu));
  }
  if (std::getenv("BE_CMAC_WAKE") != nullptr) {
    /* Reads are the cheapest way to poke a possibly L1-asleep link.  Poll
     * 0x10000 until it stops answering with the bus-error pattern. */
    uint32_t v = 0;
    int i = 0;
    for (; i < 200; ++i) {
      v = rd32(r::R_BE_CMAC_FUNC_EN);
      if (v != 0xEAEAEAEAu && v != 0xEAEAEA27u)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    _logger->info("HalBe: cmac wake after {} ms value=0x{:08x}", i, v);
  }
  if (std::getenv("BE_CMAC_ABS_WRITE") != nullptr) {
    /* While the CMAC window is gated every read returns 0xeaeaea27, so the
     * usual set32/clr32 read-modify-write would write that garbage back.
     * Use the known-good absolute values from power_on instead. */
    wr32(r::R_BE_CK_EN, 0x400001FFu /* B_BE_CK_EN_SET */);
    wr32(r::R_BE_CMAC_FUNC_EN, 0xF00001FFu /* B_BE_CMAC_FUNC_EN_SET */);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: cmac abs write ck=0x{:08x} cmac=0x{:08x} "
                  "bacam=0x{:08x}",
                  rd32(r::R_BE_CK_EN), rd32(r::R_BE_CMAC_FUNC_EN),
                  rd32(0x1143Cu));
  }
  if (std::getenv("BE_CMAC_FEN_CLR") != nullptr) {
    clr32(r::R_BE_FEN_RST_ENABLE, 1u << 16 /* B_BE_CMAC0_FEN */);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: cmac fen clr fen=0x{:08x} c0=0x{:08x} bacam=0x{:08x}",
                  rd32(r::R_BE_FEN_RST_ENABLE), rd32(r::R_BE_CMAC_FUNC_EN),
                  rd32(0x1143Cu));
  }
  if (std::getenv("BE_WCPU_WARM") != nullptr) {
    set32(r::R_BE_PLATFORM_ENABLE, 1u << 9 /* B_BE_WCPU_WARM_EN */);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: wcpu warm plat=0x{:08x} c0=0x{:08x} bacam=0x{:08x}",
                  rd32(r::R_BE_PLATFORM_ENABLE), rd32(r::R_BE_CMAC_FUNC_EN),
                  rd32(0x1143Cu));
  }
  if (std::getenv("BE_ENABLE_BB_RF") != nullptr) {
    /* rtw89_chip_enable_bb_rf() runs in mac_init before sys_init().  It sets
     * FEN's BBPLAT_RSTB/BB_IP_RSTN and programs DMAC_SYS_CR32B; try it to see
     * whether the CMAC window opens once those resets are released. */
    set32(r::R_BE_FEN_RST_ENABLE, 0x3u);
    wr32(r::R_BE_DMAC_SYS_CR32B, 0x7FF97FF9u);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: enable bb rf fen=0x{:08x} c32b=0x{:08x} "
                  "c0=0x{:08x} bacam=0x{:08x}",
                  rd32(r::R_BE_FEN_RST_ENABLE), rd32(r::R_BE_DMAC_SYS_CR32B),
                  rd32(r::R_BE_CMAC_FUNC_EN), rd32(0x1143Cu));
  }
  set32(r::R_BE_AFE_CTRL1, 0x1F000000u /* R_SYM_WLCMAC0_ALL_EN */);
  if (std::getenv("BE_WLRESUME") != nullptr) {
    /* rtw8922a_pwr_on_func() also sets WLRESUME_CTRL's LPSROP_CMAC0/1
     * (0x0094 BIT12/BIT13) and WLLPS_CTRL's DIS_WLBT_LPSEN_LOPC (BIT1).
     * Those release the CMAC islands from LPS; without them 0x10000/0x1143c
     * keep answering with the 0xeaeaea bus-error pattern even though the
     * WLAN CPU is running. */
    set32(0x0094u, (1u << 12) | (1u << 13));
    set32(0x0090u, 1u << 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: wlresume 0x94=0x{:08x} 0x90=0x{:08x} "
                  "cmac_func=0x{:08x} bacam=0x{:08x}",
                  rd32(0x0094u), rd32(0x0090u), rd32(r::R_BE_CMAC_FUNC_EN),
                  rd32(0x1143Cu));
  }
  if (std::getenv("BE_CMAC_PWR_CYCLE") != nullptr) {
    /* The firmware seems to leave the CMAC0 island gated after boot while
     * the DMAC block keeps answering.  Re-run rtw89 cmac_pwr_en(false/true)
     * to power-cycle it, then look at 0x10000 / 0x1143c again. */
    clr32(r::R_BE_FEN_RST_ENABLE, 1u << 16 /* B_BE_CMAC0_FEN */);
    set32(r::R_BE_FEN_RST_ENABLE, 1u << 24 /* B_BE_R_SYM_ISO_CMAC02PP */);
    clr32(r::R_BE_AFE_CTRL1, 0x1F000000u);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    set32(r::R_BE_AFE_CTRL1, 0x1F000000u);
    clr32(r::R_BE_FEN_RST_ENABLE, 1u << 24);
    set32(r::R_BE_FEN_RST_ENABLE, 1u << 16);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    _logger->info("HalBe: cmac power cycle fen=0x{:08x} afe=0x{:08x} "
                  "cmac_func=0x{:08x} bacam=0x{:08x}",
                  rd32(r::R_BE_FEN_RST_ENABLE), rd32(r::R_BE_AFE_CTRL1),
                  rd32(r::R_BE_CMAC_FUNC_EN), rd32(0x1143Cu));
  }
  /* power_on leaves R_SYM_FEN_WLMACOFF (BIT(31)) asserted: the WLMAC domain
   * stays off until the firmware is up. rtw89_mac_pwr_on_be() ends with
   * EN_WLON + APFN_ONMAC, which releases it; without that the whole CMAC
   * window (CMAC_FUNC_EN, BACAM at 0x1143c, ...) reads 0xeaeaea. */
  if (std::getenv("BE_CLR_WLMACOFF") != nullptr) {
    clr32(r::R_BE_FEN_RST_ENABLE, 1u << 31);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: wlmacoff cleared fen=0x{:08x} cmac=0x{:08x}",
                  rd32(r::R_BE_FEN_RST_ENABLE), rd32(r::R_BE_CMAC_FUNC_EN));
  }
  clr32(r::R_BE_FEN_RST_ENABLE, 0x01000000u /* R_SYM_ISO_CMAC02PP */);
  set32(r::R_BE_FEN_RST_ENABLE, r::B_BE_CMAC0_FEN);
  set32(r::R_BE_CK_EN, r::B_BE_CK_EN_SET);
  set32(r::R_BE_CMAC_FUNC_EN, r::B_BE_CMAC_FUNC_EN_SET);
  _logger->info("HalBe: sys_init afe=0x{:08x} fen=0x{:08x} ck=0x{:08x} "
                "cmac=0x{:08x}",
                rd32(r::R_BE_AFE_CTRL1), rd32(r::R_BE_FEN_RST_ENABLE),
                rd32(r::R_BE_CK_EN), rd32(r::R_BE_CMAC_FUNC_EN));
  step("sys_init");
  return true;
}

bool HalBe::pci_mac_post_init() {
  /* rtw89_pci_ops_mac_post_init_be(): AXI on, WPDMA on, every TX channel and
   * the fwcmd channel open, MIT configured. */
  clr32(r::R_BE_HAXI_INIT_CFG1, r::B_BE_STOP_AXI_MST);
  {
    uint32_t v = rd32(r::R_BE_HAXI_DMA_STOP1);
    v &= ~r::B_BE_STOP_WPDMA;
    v &= ~0x00000FFFu;             /* CH0..CH11 */
    v &= ~r::B_BE_STOP_CH12;
    v |= (1u << 13) | (1u << 14);  /* CH13/CH14 stay stopped */
    wr32(r::R_BE_HAXI_DMA_STOP1, v);
  }
  {
    uint32_t v = rd32(r::R_BE_HAXI_MST_WDT_TIMEOUT_SEL_V1);
    v = (v & ~r::B_BE_HAXI_MST_WDT_TIMEOUT_SEL_MASK) | 4u;
    wr32(r::R_BE_HAXI_MST_WDT_TIMEOUT_SEL_V1, v);
  }
  /* RX_STOP: only WOWLAN sets B_BE_HOST_RX_STOP; clear it explicitly so a
   * previous warm run cannot leave host RX gated. */
  {
    const uint32_t rx_stop_before = rd32(0x8914u);
    clr32(0x8914u, 1u << 16);
    _logger->info("HalBe: rx_stop before=0x{:08x} after=0x{:08x}",
                  rx_stop_before, rd32(0x8914u));
  }
  _logger->info("HalBe: mac_post_init init1=0x{:08x} stop1=0x{:08x} "
                "idct=0x{:08x}",
                rd32(r::R_BE_HAXI_INIT_CFG1), rd32(r::R_BE_HAXI_DMA_STOP1),
                rd32(r::R_BE_HAXI_IDCT));
  /* Clear CH8's host/device index *after* TXDMA is enabled.  The earlier
   * clear in pci_dma_pre_init runs while CH8 is still disabled, so the
   * device read pointer survives a service restart (observed RP=104 while
   * the host ring had only three entries). */
  wr32(0xB014u, 1u << 8);
  wr32(0xB120u, 0);
  step("pci_mac_post_init");
  return true;
}

uint8_t HalBe::fwdl_status() {
  const uint32_t v = rd32(r::R_BE_WCPU_FW_CTRL);
  if (!(v & r::B_BE_WLANCPU_FWDL_EN))
    return 3; /* map: WCPU_FW_INIT_RDY */
  return static_cast<uint8_t>((v & r::B_BE_WCPU_FWDL_STATUS_MASK) >> 26);
}

bool HalBe::bb_preinit() {
  if (std::getenv("BE_BB_VENDOR_PWR") != nullptr) {
    set32(r::R_BE_PLATFORM_ENABLE, 1u << 14);
    clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    _logger->info("HalBe: bb vendor power platform=0x{:08x}",
                  rd32(r::R_BE_PLATFORM_ENABLE));
    return true;
  }
  if (std::getenv("BE_BB_MEM_MUX") != nullptr) {
    /* SYM_WLPLT_MEM_MUX_EN (PLATFORM_ENABLE BIT10) may be what routes the
     * WLPLT memory bus to the BBMCU loader; also make sure BB memory is not
     * left in deep sleep (WLLPS_CTRL LPSOP_BBMEMDS/BBOFF). */
    set32(r::R_BE_PLATFORM_ENABLE, 1u << 10);
    clr32(0x0090u, (1u << 30) | (1u << 29));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    _logger->info("HalBe: bb mem mux plat=0x{:08x} wllps=0x{:08x}",
                  rd32(r::R_BE_PLATFORM_ENABLE), rd32(0x0090u));
  }
  if (std::getenv("BE_BB_FEN_INIT") != nullptr) {
    _logger->info("HalBe: bb fen before=0x{:08x}", rd32(r::R_BE_FEN_RST_ENABLE));
    wr32(r::R_BE_FEN_RST_ENABLE, 0x80C30707u);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    _logger->info("HalBe: bb fen after=0x{:08x}", rd32(r::R_BE_FEN_RST_ENABLE));
  }
  /* Vendor BIT(14) behaves as BBMCU reset assert on this board; release it. */
  if (std::getenv("BE_BB_NO_BIT14") == nullptr)
    clr32(r::R_BE_PLATFORM_ENABLE, 1u << 14);
  if (std::getenv("BE_BB_KEEP_HOLD") == nullptr)
    clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  auto setm = [&](uint32_t addr, uint32_t mask, uint32_t v) {
    wr32(addr, (rd32(addr) & ~mask) | (v & mask));
  };
  const bool no_cr = std::getenv("BE_BB_NO_CR") != nullptr;
  if (!no_cr)
    setm(r::R_BE_DMAC_SYS_CR32B, r::B_BE_DMAC_BB_PHY0_MASK, 0x7FF9u);
  const bool no_rst = std::getenv("BE_BB_NO_RST") != nullptr;
  if (!no_rst) {
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BB_IP_RSTN, 0);
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BBPLAT_RSTB, 0);
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BB_IP_RSTN,
         r::B_BE_FEN_BB_IP_RSTN);
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_BOOT_RDY0, 0);
  }
  if (std::getenv("BE_BB_NO_DS") == nullptr)
    setm(r::R_BE_MEM_PWR_CTRL, r::B_BE_MEM_BBMCU0_DS_V1, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  static constexpr uint32_t kCr[][2] = {
      {0x6990, 0x00000000u}, {0x6994, 0x00000000u}, {0x6998, 0x00000000u},
      {0x6820, 0xFFFFFFFEu}, {0x6800, 0xC0000FFEu}, {0x6808, 0x76543210u},
      {0x6814, 0xBFBFB000u}, {0x6818, 0x0478C009u}, {0x6800, 0xC0000FFFu},
      {0x6820, 0xFFFFFFFFu},
  };
  if (!no_cr) {
    for (const auto &r : kCr)
      wr32(0x30000u + r[0], r[1]);
  }
  /* rtw89_chip_bb_preinit() also runs bb_preinit(PHY_1) whenever dbcc_en is
   * set 鈥?and rtw89_core_init() sets dbcc_en for every BE chip.  Without
   * this the BB1 block (and its MCU CR window at 0x20000+0x30000) is never
   * brought out of reset, and the BBMCU download path stays dead. */
  if (std::getenv("BE_BB_PHY1") != nullptr && !no_cr) {
    setm(r::R_BE_DMAC_SYS_CR32B, r::B_BE_DMAC_BB_PHY1_MASK, 0x7FF9u);
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BB1_IP_RSTN, 0);
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BB1PLAT_RSTB, 0);
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BB1_IP_RSTN,
         r::B_BE_FEN_BB1_IP_RSTN);
    /* rtw8922a_bb_preinit(): rdy = 1 for PHY_1, unlike PHY_0. */
    setm(r::R_BE_FEN_RST_ENABLE, r::B_BE_BOOT_RDY1, r::B_BE_BOOT_RDY1);
    setm(r::R_BE_MEM_PWR_CTRL, r::B_BE_MEM_BBMCU0_DS_V1, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    for (const auto &r2 : kCr)
      wr32(0x20000u + 0x30000u + r2[0], r2[1]);
    /* Drop the PHY1 window selection again: while it is set, ordinary
     * register reads come back as 0xeaeaea27 because the MAC view is
     * switched onto the (unclocked) PHY1 domain. */
    if (std::getenv("BE_BB_PHY1_KEEP") == nullptr)
      setm(r::R_BE_DMAC_SYS_CR32B, r::B_BE_DMAC_BB_PHY1_MASK, 0);
    _logger->info("HalBe: bb_preinit phy1 fen=0x{:08x} cr 6800=0x{:08x} "
                  "6820=0x{:08x}",
                  rd32(r::R_BE_FEN_RST_ENABLE), rd32(0x20000u + 0x36800u),
                  rd32(0x20000u + 0x36820u));
  }
  _logger->info("HalBe: bb_preinit cr32b=0x{:08x} fen=0x{:08x} mem=0x{:08x} "
                "cr 6990=0x{:08x} 6994=0x{:08x} 6998=0x{:08x} "
                "6800=0x{:08x} 6808=0x{:08x} 6814=0x{:08x} "
                "6818=0x{:08x} 6820=0x{:08x}",
                rd32(r::R_BE_DMAC_SYS_CR32B), rd32(r::R_BE_FEN_RST_ENABLE),
                rd32(r::R_BE_MEM_PWR_CTRL), rd32(0x36990u), rd32(0x36994u),
                rd32(0x36998u), rd32(0x36800u), rd32(0x36808u),
                rd32(0x36814u), rd32(0x36818u), rd32(0x36820u));
  /* rtw8922a_bbmcu_cr_init(BBMCU0): the BB MCU page must be unlocked before
   * its application firmware can leave ROM. Kernel writes these through
   * RTW89_BBMCU_ADDR_OFFSET (0x30000). */
  static const uint32_t bbmcu0[][2] = {
      {0x6990, 0x00000000}, {0x6994, 0x00000000}, {0x6998, 0x00000000},
      {0x6820, 0xFFFFFFFE}, {0x6800, 0xC0000FFE}, {0x6808, 0x76543210},
      {0x6814, 0xBFBFB000}, {0x6818, 0x0478C009}, {0x6800, 0xC0000FFF},
      {0x6820, 0xFFFFFFFF},
  };
  for (const auto &reg : bbmcu0)
    wr32(0x30000u + reg[0], reg[1]);
  _logger->info("HalBe: bbmcu_cr_init wrote {} regs 6800=0x{:08x} "
                "6820=0x{:08x}",
                static_cast<int>(sizeof(bbmcu0) / sizeof(bbmcu0[0])),
                rd32(0x30000u + 0x6800u), rd32(0x30000u + 0x6820u));
  return true;
}

uint32_t HalBe::bb_phy_read(uint32_t addr) {
  return rd32(0x20000u + addr);
}

bool HalBe::bb_reg_apply(const std::vector<uint8_t> &element) {
  if (element.size() < 16) {
    _logger->warn("HalBe: bb_reg element too short ({})", element.size());
    return false;
  }
  const uint8_t idx = element[0];
  auto rdv = [&](size_t p) {
    return uint32_t(element[p]) | (uint32_t(element[p + 1]) << 8) |
           (uint32_t(element[p + 2]) << 16) |
           (uint32_t(element[p + 3]) << 24);
  };
  size_t n = 0, applied = 0;
  for (size_t p = 8; p + 8 <= element.size(); p += 8, ++n) {
    const uint32_t addr = rdv(p);
    const uint32_t data = rdv(p + 4);
    if ((addr >> 28) != 0 || addr > 0xFFFFu)
      continue;
    wr32(0x20000u + addr, data);
    ++applied;
  }
  _logger->info("HalBe: bb_reg idx={} entries={} applied={} clk=0x{:08x} "
                "0xb0=0x{:08x} phy0=0x{:08x}",
                idx, n, applied, rd32(0x20000u),
                rd32(0x20000u + 0xB0u), rd32(0x20000u));
  return applied != 0;
}

bool HalBe::nctl_preinit() {
  auto setm = [&](uint32_t a, uint32_t mask, uint32_t v) {
    const uint32_t addr = 0x20000u + a;
    wr32(addr, (rd32(addr) & ~mask) | (v & mask));
  };
  setm(0xE464u, 3u << 27, 3u << 27);  /* GOTX_IQKDPK_C0 */
  setm(0xE564u, 3u << 27, 3u << 27);  /* GOTX_IQKDPK_C1 */
  setm(0x2AB8u, 1u << 28, 1u << 28);  /* IQKDPK_HC */
  setm(0x1008u, 0x1FFFFFFu, 0x1FFFFFFu); /* CLK_GCK */
  setm(0x0C60u, 0x3u, 0x3u);          /* IOQ_IQK_DPK clken */
  setm(0x0C6Cu, 1u, 1u);              /* IQK_DPK_RST */
  setm(0xE4ACu, 1u << 27, 1u << 27);  /* IQK_DPK_PRST */
  setm(0xE5ACu, 1u << 27, 1u << 27);  /* IQK_DPK_PRST_C1 */
  setm(0x0C7Cu, 7u << 21, 1u << 21);  /* TXRFC_RST */
  setm(0x0CC8u, 1u << 9, 1u << 9);    /* RX_CFIR_PATH_EN */
  _logger->info("HalBe: nctl_preinit c0=0x{:08x} clk=0x{:08x} "
                "ioq=0x{:08x} t2r=0x{:08x}",
                rd32(0x20000u + 0xE464u), rd32(0x20000u + 0x1008u),
                rd32(0x20000u + 0x0C60u), rd32(0x20000u + 0x0CC8u));
  return true;
}

bool HalBe::rfk_pll_init() {
  auto wr = [&](uint8_t off, uint8_t val, uint8_t mask) {
    const uint32_t cmd = (uint32_t)off | ((uint32_t)val << 8) |
                         ((uint32_t)mask << 16) | (1u << 31);
    wr32(0x0270u, cmd);
    for (int i = 0; i < 1000; ++i) {
      if (!(rd32(0x0270u) & (1u << 31)))
        return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  };
  auto rd = [&](uint8_t off, uint8_t &val) {
    wr32(0x0270u, (uint32_t)off | (1u << 24) | (1u << 31));
    for (int i = 0; i < 1000; ++i) {
      const uint32_t st = rd32(0x0270u);
      if (!(st & (1u << 31))) {
        val = static_cast<uint8_t>((st >> 8) & 0xFF);
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  };
  uint8_t v = 0;
  if (rd(0xE1, v)) wr(0xE1, static_cast<uint8_t>(v | 0xF8), 0xFF);
  if (rd(0xD1, v)) wr(0xD1, static_cast<uint8_t>(v & ~0x60), 0xFF);
  if (rd(0xE0, v)) wr(0xE0, static_cast<uint8_t>(v | 0x38), 0xFF);
  _logger->info("HalBe: rfk_pll_init done");
  return true;
}

bool HalBe::rf_reg_apply(uint8_t path,
                         const std::vector<uint8_t> &element) {
  auto phy_rd = [&](uint32_t a) { return rd32(0x20000u + a); };
  auto phy_wr = [&](uint32_t a, uint32_t v) { wr32(0x20000u + a, v); };
  auto rf_write = [&](uint32_t addr, uint32_t data) {
    const uint32_t idle = 0x2C24u + path * 0x100u;
    const uint32_t data_reg = 0x2AE0u + path * 0x100u;
    for (int i = 0; i < 3800; ++i) {
      if ((phy_rd(idle) & (1u << 29)) == 0)
        break;
      std::this_thread::sleep_for(std::chrono::microseconds(1));
    }
    phy_wr(data_reg, (addr & 0xFFu) | ((data & 0xFFFFFu) << 8));
  };
  auto rf_read = [&](uint32_t addr) -> uint32_t {
    const uint32_t add = 0x2ADCu + path * 0x100u;
    const uint32_t valreg = 0x2C24u + path * 0x100u;
    phy_wr(add, (phy_rd(add) & ~0x7u) | 0x1u);
    for (int i = 0; i < 3800; ++i) {
      if ((phy_rd(valreg) & (1u << 29)) == 0)
        break;
      std::this_thread::sleep_for(std::chrono::microseconds(1));
    }
    uint32_t a = phy_rd(add);
    a = (a & ~0xFF0u) | ((addr & 0xFFu) << 4);
    phy_wr(add, a);
    phy_wr(add, phy_rd(add) | (1u << 2));
    std::this_thread::sleep_for(std::chrono::microseconds(2));
    for (int i = 0; i < 3800; ++i) {
      if (phy_rd(valreg) & (1u << 31))
        break;
      std::this_thread::sleep_for(std::chrono::microseconds(1));
    }
    const uint32_t v = phy_rd(valreg) & 0xFFFFFu;
    phy_wr(add, phy_rd(add) & ~0x3u);
    return v;
  };
  uint32_t applied = 0;
  auto el_rd32 = [&](size_t o) {
    return static_cast<uint32_t>(element[o]) |
           (static_cast<uint32_t>(element[o + 1]) << 8) |
           (static_cast<uint32_t>(element[o + 2]) << 16) |
           (static_cast<uint32_t>(element[o + 3]) << 24);
  };
  const uint32_t applied_before = 0;
  (void)applied_before;
  const uint32_t n = static_cast<uint32_t>(element.size() / 8);
  auto addr_at = [&](uint32_t i) { return el_rd32(8u * i); };
  auto data_at = [&](uint32_t i) { return el_rd32(8u * i + 4); };
  /* Headline: the leading 0xf entries carry (rfe<<16)|cv targets. */
  uint32_t headline_size = 0;
  while (headline_size < n && (addr_at(headline_size) >> 28) == 0xF)
    ++headline_size;
  uint32_t rfe = 0, cv = 0;
  if (const char *p = std::getenv("BE_RFE_TYPE"))
    rfe = static_cast<uint32_t>(std::strtoul(p, nullptr, 0));
  if (const char *p = std::getenv("BE_CV"))
    cv = static_cast<uint32_t>(std::strtoul(p, nullptr, 0));
  const uint32_t want = ((rfe & 0xFFu) << 16) | (cv & 0xFFu);
  uint32_t cfg_target = headline_size ? (addr_at(0) & 0x0FFFFFFFu) : 0;
  for (uint32_t i = 0; i < headline_size; ++i) {
    if ((addr_at(i) & 0x0FFFFFFFu) == want) {
      cfg_target = want;
      break;
    }
  }
  bool matched = true, target_found = false;
  uint32_t target = 0;
  uint32_t check_addr = 0, check_data = 0;
  bool have_check = false;
  for (uint32_t i = headline_size; i < n; ++i) {
    const uint32_t addr = addr_at(i);
    const uint32_t data = data_at(i);
    const uint32_t cond = addr >> 28;
    const uint32_t tgt = addr & 0x0FFFFFFFu;
    if (cond == 0x8 || cond == 0x9) { /* IF / ELIF */
      target = tgt;
      continue;
    }
    if (cond == 0xA) { /* ELSE */
      matched = false;
      continue;
    }
    if (cond == 0xB) { /* END */
      matched = true;
      target_found = false;
      continue;
    }
    if (cond == 0x4) { /* CHECK */
      if (target_found) {
        matched = false;
      } else if (target == cfg_target) {
        matched = true;
        target_found = true;
      } else {
        matched = false;
        target_found = false;
      }
      continue;
    }
    if (cond >= 0x8 || !matched)
      continue;
    if (addr == 0xfe) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }
    if (addr == 0xfd) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    if (addr == 0xfc) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    if (addr & 0x10000u) {
      const uint32_t base = path == 0 ? 0xE000u : 0xF000u;
      wr32(0x20000u + base + ((addr & 0xFFu) << 2), data & 0xFFFFFu);
      ++applied;
      continue;
    }
    rf_write(addr, data);
    if (!have_check) {
      check_addr = addr;
      check_data = data;
      have_check = true;
    }
    ++applied;
  }
  _logger->info("HalBe: rf_reg path={} entries={} applied={} rfe={} cfg=0x{:x} "
                "check[0x{:x}]=0x{:x}/0x{:x}",
                path, n, applied, rfe, cfg_target, check_addr, check_data,
                have_check ? rf_read(check_addr) : 0u);
  return applied != 0;
}

bool HalBe::set_channel_20m(uint8_t band, uint8_t channel, uint8_t width,
                             uint8_t center) {
  auto phy_rd = [&](uint32_t a) { return rd32(0x20000u + a); };
  auto phy_wr = [&](uint32_t a, uint32_t v) { wr32(0x20000u + a, v); };
  auto setm_reg = [&](uint32_t a, uint32_t mask, uint32_t v) {
    wr32(a, (rd32(a) & ~mask) | (v & mask));
  };
  /* rtw89_phy_read_full_rf_v2_a / write_full_rf_v2_a: HWSI indirect. */
  auto rf_hwsi_read = [&](uint32_t path, uint32_t addr) -> uint32_t {
    const uint32_t add = 0x2ADCu + path * 0x100u;
    const uint32_t valreg = 0x2C24u + path * 0x100u;
    phy_wr(add, (phy_rd(add) & ~0x7u) | 0x1u);
    for (int i = 0; i < 3800; ++i) {
      if ((phy_rd(valreg) & (1u << 29)) == 0)
        break;
      std::this_thread::sleep_for(std::chrono::microseconds(1));
    }
    uint32_t a = phy_rd(add);
    a = (a & ~0xFF0u) | ((addr & 0xFFu) << 4);
    phy_wr(add, a);
    phy_wr(add, phy_rd(add) | (1u << 2));
    std::this_thread::sleep_for(std::chrono::microseconds(2));
    for (int i = 0; i < 3800; ++i) {
      if (phy_rd(valreg) & (1u << 31))
        break;
      std::this_thread::sleep_for(std::chrono::microseconds(1));
    }
    const uint32_t v = phy_rd(valreg) & 0xFFFFFu;
    phy_wr(add, phy_rd(add) & ~0x3u);
    return v;
  };
  auto rf_hwsi_write = [&](uint32_t path, uint32_t addr, uint32_t data) {
    const uint32_t idle = 0x2C24u + path * 0x100u;
    const uint32_t data_reg = 0x2AE0u + path * 0x100u;
    for (int i = 0; i < 3800; ++i) {
      if ((phy_rd(idle) & (1u << 29)) == 0)
        break;
      std::this_thread::sleep_for(std::chrono::microseconds(1));
    }
    phy_wr(data_reg,
           (addr & 0xFFu) | ((data & 0xFFFFFu) << 8));
  };
  const uint8_t rf_chan = (width == 80 && center) ? center : channel;
  const uint32_t rf18 = (band == 0 ? 0u : (1u << 8 | 1u << 16)) |
                        (rf_chan & 0xFFu) |
                        (width == 80 ? (2u << 10) : 0u);
  /* rtw8922a_mac_enable_bb_rf(): both resets must be released before the RF
   * block answers on HWSI. */
  set32(r::R_BE_FEN_RST_ENABLE,
        r::B_BE_FEN_BBPLAT_RSTB | r::B_BE_FEN_BB_IP_RSTN);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  _logger->info("HalBe: set_channel fen=0x{:08x} hwsi_add=0x{:08x} "
                "hwsi_val=0x{:08x}",
                rd32(r::R_BE_FEN_RST_ENABLE), phy_rd(0x2ADCu),
                phy_rd(0x2C24u));
  uint32_t rf_paths = 2;
  if (const char *rp = std::getenv("BE_RF_PATHS"))
    rf_paths = static_cast<uint32_t>(std::strtoul(rp, nullptr, 0));
  if (rf_paths > 2)
    rf_paths = 2;
  _logger->info("HalBe: set_channel band={} ch={} paths={} rf18 before "
                "A=0x{:05x}",
                band, channel, rf_paths, rf_hwsi_read(0, 0x18));

  /* rtw8922a_set_channel_mac(), 20 MHz path. MAC_0 registers. */
  {
    const uint32_t rfmod = 0x10010u;   /* R_BE_WMAC_RFMOD */
    const uint32_t subc = 0x10088u;    /* R_BE_TX_SUB_BAND_VALUE */
    const uint32_t chk = 0x10828u;     /* R_BE_TXRATE_CHK */
    const uint32_t pbf = 0x1033Cu;     /* R_BE_PREBKF_CFG_1 */
    const uint32_t muedca = 0x10370u;  /* R_BE_MUEDCA_EN */
    setm_reg(rfmod, 0x7u, width == 80 ? 2u : 0u); /* RFMOD_20M / RFMOD_80M */
    const uint32_t txsb =
        width == 80 ? ((((channel + 6u - rf_chan) / 4u) & 0xFu) |
                       ((channel > rf_chan ? 1u : 0u) << 4))
                    : 0u;
    wr32(subc, txsb);
    uint32_t v = rd32(chk);
    v &= ~0x13u;                        /* BAND_MODE | CCK_EN | RTS_LIMIT */
    if (band != 0)
      v |= 0x03u;
    wr32(chk, v);
    uint32_t p = rd32(pbf);
    p = (p & ~0x7Fu) | 0x3Fu;           /* SIFS_MACTXEN_T1 = 0x3f */
    wr32(pbf, p);
    uint32_t m = rd32(muedca);
    m = (m & ~(0x7Fu << 16)) | (0x3Eu << 16);
    wr32(muedca, m);
  }

  /* RF18 (RR_CFGCH): channel + band + 20 MHz. Both RF paths. */
  for (uint32_t path = 0; path < rf_paths; ++path) {
    uint32_t cur = rf_hwsi_read(path, 0x18);
    _logger->info("HalBe: rf18 raw before path{} =0x{:08x}", path, cur);
    rf_hwsi_write(path, 0x18, (cur & ~0x00031FFFu) | rf18);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    _logger->info("HalBe: rf18 after path{} =0x{:08x}", path,
                  rf_hwsi_read(path, 0x18));
  }
  _logger->info("HalBe: set_channel rf18 after A=0x{:05x}",
                rf_hwsi_read(0, 0x18));

  /* rtw8922a_set_channel_bb() / ctrl_ch / ctrl_bw, 20 MHz. Without these the
   * RF synthesizer moves but the BB NCO and receive chain stay on the old
   * frequency: MAC loopback works, real over-the-air RX gets zero frames. */
  {
    uint32_t central_freq;
    if (band == 0)
      central_freq = (channel == 14) ? 2484u : (2407u + 5u * channel);
    else if (band == 1)
      central_freq = 5000u + 5u * ((width == 80 && center) ? center : channel);
    else
      central_freq = 5955u + 5u * (channel - 1u);
    const bool is_2g = (band == 0);
    auto setm_phy = [&](uint32_t a, uint32_t mask, uint32_t v) {
      const uint32_t reg = 0x20000u + a;
      wr32(reg, (rd32(reg) & ~mask) | (v & mask));
    };
    const uint32_t fc0 = phy_rd(0x6B4Cu);
    setm_phy(0x6B4Cu, 0x1FFFu, central_freq);
    const uint32_t sco =
        (uint32_t)((262144ull + central_freq / 2) / central_freq);
    const uint32_t fc0i = phy_rd(0x6B50u);
    setm_phy(0x6B50u, 0x7Fu, sco);
    setm_phy(0x6B50u, 0xC0000000u, 0u); /* B_SMALLBW = 0 */
    for (uint32_t path = 0; path < 2; ++path)
      setm_phy(0x4160u + path * 0x400u, 1u << 26, is_2g ? (1u << 26) : 0u);
    const uint8_t pri_sb =
        (width == 80 && channel == 44) ? 2 :
        (width == 80 && channel == 149) ? 0 :
        (width == 80 && channel == 36) ? 1 :
        (width == 80 && channel == 48) ? 2 : 0;
    setm_phy(0x6B54u, 0x7000u | 0xF00u,
             width == 80 ? ((2u << 12) | (pri_sb << 8)) : 0u); /* CHBW_BW/PRICH */
    setm_phy(0x625Cu, 0xC0000000u, 1u << 30); /* B_DAC_CLK = 1 */
    setm_phy(0xE44Cu, 1u, width == 80 ? 1u : 0u); /* GAIN_MAP0_EN */
    setm_phy(0xE54Cu, 1u, width == 80 ? 1u : 0u); /* GAIN_MAP1_EN */
    setm_reg(0x734u, 0xFF0000u, channel << 16); /* MAC_PIN_SEL CH_IDX = primary */

    /* rtw8922a_ctrl_sco_cck(): 2.4 GHz CCK/ Barker FC0INV thresholds.
     * Without these the 1/2/5.5/11 Mbps beacons never correlate. */
    static const uint32_t kScoBarker[14] = {
        0x1fe4f, 0x1ff5e, 0x2006c, 0x2017b, 0x2028a, 0x20399, 0x204a8,
        0x205b6, 0x206c5, 0x207d4, 0x208e3, 0x209f2, 0x20b00, 0x20d8a};
    static const uint32_t kScoCck[14] = {
        0x2bdac, 0x2bf21, 0x2c095, 0x2c209, 0x2c37e, 0x2c4f2, 0x2c666,
        0x2c7db, 0x2c94f, 0x2cac3, 0x2cc38, 0x2cdac, 0x2cf21, 0x2d29e};
    if (is_2g && channel >= 1 && channel <= 14) {
      setm_phy(0x6758u, 0x7FFFFu, kScoBarker[channel - 1]); /* R_BK_FC0INV */
      setm_phy(0x675Cu, 0x7FFFFu, kScoCck[channel - 1]);    /* R_CCK_FC0INV */
    }
    /* rtw8922a_ctrl_cck_en(cck_en = is_2g). */
    setm_phy(0x0520u, 1u, is_2g ? 0u : 1u); /* R_RXCCA_BE1_DIS */
    setm_phy(0x0700u, 1u << 5, is_2g ? (1u << 5) : 0u); /* ENABLE_CCK */
    setm_phy(0x0C80u, 1u << 31, is_2g ? 0u : (1u << 31));
    setm_phy(0x0704u, 1u << 1, 1u << 1);    /* RSTB_ASYNC_ALL */
    _logger->info("HalBe: cck en={} rxcca=0x{:08x} clkadc=0x{:08x} "
                  "pd=0x{:08x} rstb=0x{:08x}",
                  is_2g, phy_rd(0x0520u), phy_rd(0x0700u),
                  phy_rd(0x0C80u), phy_rd(0x0704u));
    _logger->info("HalBe: bb chan freq={} fc0 0x{:08x}->0x{:08x} "
                  "fc0i 0x{:08x}->0x{:08x} sco={} ant=0x{:08x} pin=0x{:08x}",
                  central_freq, fc0, phy_rd(0x6B4Cu), fc0i, phy_rd(0x6B50u),
                  sco, phy_rd(0x6B54u), rd32(0x734u));
  }
  return true;
}

void HalBe::tx_path_init() {
  /* rtw8922a_ctrl_tx_path_tmac(RF_PATH_AB): the CMAC TX-path crossbar.
   * Without this the PA/antenna inputs stay disconnected even though CH8
   * fetches every TXWD: DMA succeeds, nothing reaches the air. */
  static constexpr uint32_t kPathAb[7] = {
      0x21C86900u, 0x00E4E433u, 0x39390CC9u, 0x4E433240u,
      0x90CC900Eu, 0x00240393u, 0x201C8600u};
  for (uint32_t i = 0; i < 7; ++i) wr32(0x11A00u + 4u * i, kPathAb[i]);
  /* R_MAC_SEL (PHY 0x09A4) B_MAC_SEL[19:17]=0 selects MAC0. */
  uint32_t macsel = rd32(0x20000u + 0x09A4u);
  wr32(0x20000u + 0x09A4u, macsel & ~(7u << 17));
  /* Kernel rtw8922a_set_txpwr_ctrl() writes OFDM/CCK reference 0. */
  wr32(0x11A20u, rd32(0x11A20u) & ~((0x1FFu << 1) | (0x1FFu << 10)));
  /* Bring the PA out of its reset/default code.  The vendor table normally
   * programs these from efuse; with no efuse mapping they can still read
   * back 0, which leaves the PA at minimum and makes TX look successful at
   * the DMA level while nothing reaches the antenna. */
  const uint32_t txp0 = rd32(0x0EE0Cu), txp1 = rd32(0x0EF0Cu);
  const uint32_t txp0b = rd32(0x2F90Cu), txp1b = rd32(0x2FA0Cu);
  wr32(0x0EE0Cu, (txp0 & ~0x1FFu) | 0x7Fu);
  wr32(0x0EF0Cu, (txp1 & ~0x1FFu) | 0x7Fu);
  wr32(0x2F90Cu, (txp0b & ~0x1FFu) | 0x7Fu);
  wr32(0x2FA0Cu, (txp1b & ~0x1FFu) | 0x7Fu);
  _logger->info("HalBe: txpwr before p0=0x{:08x}/0x{:08x} p1=0x{:08x}/0x{:08x}",
                txp0, txp0b, txp1, txp1b);
  /* Re-assert after mac_post_init, which resets the scheduler page. */
  wr32(0x10398u, (rd32(0x10398u) & 0xFFFC0000u) | 0x3FFFFu);
  _logger->info("HalBe: tx_path AB 11a00=0x{:08x} 11a18=0x{:08x} "
                "pwrref=0x{:08x} macsel=0x{:08x} drv_txen=0x{:08x}",
                rd32(0x11A00u), rd32(0x11A18u), rd32(0x11A20u),
                rd32(0x20000u + 0x09A4u), rd32(0x10398u));
}

bool HalBe::bb_postinit() {
  /* rtw8922a_mac_enable_bb_rf() also writes both PHY halves of CR32B. */
  wr32(r::R_BE_DMAC_SYS_CR32B, 0x7FF97FF9u);
  /* rtw8922a_bb_postinit(), in full. The PHY block on BE lives at
   * R_BE_PHY_BASE (0x20000); these are direct BAR2 offsets, not the
   * indirect PHY window used by older generations. */
  constexpr uint32_t kPhyBase = 0x20000u;
  auto phy_rd = [&](uint32_t addr) { return rd32(kPhyBase + addr); };
  auto phy_wr = [&](uint32_t addr, uint32_t v) {
    wr32(kPhyBase + addr, v);
  };
  auto phy_mask = [&](uint32_t addr, uint32_t mask, uint32_t v) {
    uint32_t shift = 0;
    while (shift < 32 && ((mask >> shift) & 1u) == 0)
      ++shift;
    const uint32_t cur = phy_rd(addr);
    phy_wr(addr, (cur & ~mask) | ((v << shift) & mask));
  };

  set32(r::R_BE_FEN_RST_ENABLE, r::B_BE_BOOT_RDY0 | r::B_BE_FEN_BBPLAT_RSTB);  std::this_thread::sleep_for(
      std::chrono::milliseconds(std::getenv("BE_BB_RST_DELAY_MS") ? 5 : 20));

  /* R_BBCLK is a PHY register at 0x20000, not 0x10000. Writing the wrong
   * alias left bit 2 set in an unrelated block and never clocked the BB. */
  phy_mask(0x0000u, 0x00000004u, 1); /* R_BBCLK | B_CLK_640M */

  phy_mask(0x6284u, 1u << 19, 0);          /* R_TXSCALE | B_TXFCTR_EN */
  phy_mask(0x627Cu, 0x000FFC00u, 0x200);   /* R_TXFCTR | B_TXFCTR_THD */
  phy_mask(0x6B6Cu, 0xF0000000u, 0xA);     /* R_SLOPE | B_EHT_RATE_TH */
  phy_mask(0x6BFCu, 0x78000000u, 0xA);     /* R_BEDGE | B_HE_RATE_TH */
  phy_mask(0x6C00u, 0x00000FFFu, 0xAAA);   /* R_BEDGE2 | B_HT_VHT_TH */
  phy_mask(0x6BFCu, 1u << 31, 1);          /* R_BEDGE | B_EHT_MCS14 */
  phy_mask(0x6C00u, 1u << 31, 1);          /* R_BEDGE2 | B_EHT_MCS15 */
  phy_mask(0x6C04u, 1u << 15, 0);          /* R_BEDGE3 | B_EHTTB_EN */
  phy_mask(0x6C04u, 1u << 19, 0);          /* R_BEDGE3 | B_HEERSU_EN */
  phy_mask(0x6C04u, 1u << 21, 0);          /* R_BEDGE3 | B_HEMU_EN */
  phy_mask(0x6C04u, 1u << 23, 0);          /* R_BEDGE3 | B_TB_EN */
  phy_mask(0x6C08u, 1u << 1, 1);           /* R_SU_PUNC | B_SU_PUNC_EN */
  phy_mask(0x6C10u, 1u << 25, 1);          /* R_BEDGE5 | B_HWGEN_EN */
  phy_mask(0x6C10u, 1u << 20, 1);          /* R_BEDGE5 | B_PWROFST_COMP */
  phy_mask(0x6BF8u, 0xFF000000u, 1);       /* R_MAG_AB | B_BY_SLOPE */
  phy_mask(0x6BF4u, 0xFF000000u, 0xE0);    /* R_MAG_A | B_MGA_AEND */
  phy_mask(0x6BF8u, 0x00FFFFFFu, 0xE0C000); /* R_MAG_AB | B_MAG_AB */
  phy_mask(0x6B6Cu, 0x00003FFFu, 0x3FE0);  /* R_SLOPE | B_SLOPE_A */
  phy_mask(0x6B6Cu, 0x0FFFC000u, 0x3FE0);  /* R_SLOPE | B_SLOPE_B */
  phy_mask(0x6B70u, 0x000007FFu, 0x200);   /* R_SC_CORNER | B_SC_CORNER */
  phy_mask(0x0CBCu, 1u << 19, 0);          /* R_UDP_COEEF | B_UDP_COEEF */
  phy_mask(0x0CBCu, 1u << 19, 1);

  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  if (std::getenv("BE_BB_RELEASE") != nullptr) {
    clr32(r::R_BE_WCPU_FW_CTRL, r::B_BE_BBMCU0_FWDL_EN);
    _logger->info("HalBe: bb released fw_ctrl=0x{:08x}",
                  rd32(r::R_BE_WCPU_FW_CTRL));
  }
  _logger->info("HalBe: bb_postinit fen=0x{:08x} fw_ctrl=0x{:08x} "
                "bbclk=0x{:08x} 36cbc=0x{:08x} 36cbc_win=0x{:08x} "
                "37600_win=0x{:08x} 37680_win=0x{:08x} txscale=0x{:08x} "
                "bedge=0x{:08x}",
                rd32(r::R_BE_FEN_RST_ENABLE), rd32(r::R_BE_WCPU_FW_CTRL),
                phy_rd(0x0000u), rd32(0x36CBCu), rd32(0x66CBCu),
                rd32(0x67600u), rd32(0x67680u), phy_rd(0x6284u),
                phy_rd(0x6BFCu));
  tx_path_init();
  step("bb_postinit");
  return true;
}

void HalBe::cpu_disable() {
  /* rtw89_mac_disable_cpu_be(): pulse WCPU_EN with HOLD_AFTER_RESET, then keep
   * only the run-environment bits of WCPU_FW_CTRL.  This is the first thing
   * __rtw89_fw_download() does, and it is what takes the WLAN firmware off the
   * MAC/BB bus again after the probe-stage download. */
  clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_WCPU_EN);
  set32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
  set32(r::R_BE_PLATFORM_ENABLE, r::B_BE_WCPU_EN);
  wr32(r::R_BE_WCPU_FW_CTRL,
       rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_RUN_ENV_MASK);
  set32(r::R_BE_DCPU_PLATFORM_ENABLE, r::B_BE_DCPU_PLATFORM_EN);
  wr32(r::R_BE_UDM0, 0);
  wr32(r::R_BE_HALT_C2H, 0);
  wr32(r::R_BE_UDM2, 0);
  _logger->info("HalBe: cpu_disable platform=0x{:08x} fw_ctrl=0x{:08x} "
                "cr32b=0x{:08x} dmac=0x{:08x}",
                rd32(r::R_BE_PLATFORM_ENABLE), rd32(r::R_BE_WCPU_FW_CTRL),
                rd32(r::R_BE_DMAC_SYS_CR32B), rd32(r::R_BE_DMAC_FUNC_EN));
}

bool HalBe::fwdl_cpu_on(bool include_bb) {
  _logger->info("HalBe: fwdl_cpu_on enter platform=0x{:08x} fw_ctrl=0x{:08x}",
                rd32(r::R_BE_PLATFORM_ENABLE), rd32(r::R_BE_WCPU_FW_CTRL));
  /* rtw89_mac_fwdl_preconfig_be(): clear the WCPU auto-cal delay.  If the
   * valid bit is left set, the CPU/BBMCU boot path waits before FWDL. */
  {
    const uint32_t acd = rd32(0x188u) & ~((1u << 15) | 0x7FFFu);
    wr32(0x188u, acd);
    _logger->info("HalBe: fwdl preconfig auto_cal_delay=0x{:08x}", acd);
  }
  if (include_bb && std::getenv("BE_BB_PREINIT_EARLY") == nullptr &&
      std::getenv("BE_NO_BB_PREINIT") == nullptr) {
    /* BBMCU0 must be out of deep sleep before its CR window is programmed. */
    clr32(r::R_BE_MEM_PWR_CTRL, r::B_BE_MEM_BBMCU0_DS_V1);
    bb_preinit();
  }
  /* rtw89_mac_disable_cpu_be: pulse WCPU_EN with HOLD_AFTER_RESET, then keep
   * only the run-environment bits of WCPU_FW_CTRL. */
  clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_WCPU_EN);
  set32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
  set32(r::R_BE_PLATFORM_ENABLE, r::B_BE_WCPU_EN);
  wr32(r::R_BE_WCPU_FW_CTRL, rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_RUN_ENV_MASK);
  /* rtw89_mac_disable_cpu_be leaves the data CPU platform enabled on 8922A. */
  set32(r::R_BE_DCPU_PLATFORM_ENABLE, r::B_BE_DCPU_PLATFORM_EN);
  wr32(r::R_BE_UDM0, 0);
  wr32(r::R_BE_HALT_C2H, 0);
  wr32(r::R_BE_UDM2, 0);

  /* fwdl_preconfig: drop the auto-cal delay. */
  clr32(r::R_BE_FW_AUTO_CAL_DELAY, r::B_BE_WCPU_FW_DELAY_COUNT_VALID);
  {
    uint32_t v = rd32(r::R_BE_FW_AUTO_CAL_DELAY);
    v &= ~r::B_BE_WCPU_FW_DELAY_COUNT_MASK;
    wr32(r::R_BE_FW_AUTO_CAL_DELAY, v);
  }

  /* set_cpu_en: WLAN always; BBMCU0 too when its element is present. */
  if (include_bb) {
    /* Vendor BBMCU power sequence sets BIT(14) of R_BE_PLATFORM_ENABLE
     * while releasing HOLD_AFTER_RESET; treat it as the BBMCU/DCPU power
     * enable rather than a reset.  Kernel wcpu_on never touches it, so make
     * it opt-in: on this board BIT(14) reads back as a BBMCU reset assert. */
    if (std::getenv("BE_BB_PWR_BIT14") != nullptr)
      set32(r::R_BE_PLATFORM_ENABLE, 1u << 14);
    clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    _logger->info("HalBe: bbmcu power platform=0x{:08x}",
                  rd32(r::R_BE_PLATFORM_ENABLE));
    /* rtw8922a_pwr_on_func: BBMCU0 SRAM must not stay in deep sleep, or the
     * BB MCU never starts and its FWDL_EN bit never clears. */
    clr32(r::R_BE_MEM_PWR_CTRL, r::B_BE_MEM_BBMCU0_DS_V1);
    /* rtw89_mac_partial_init(): rtw89_chip_bb_preinit() runs before
     * rtw89_fw_download(), i.e. before the WLAN header/data.  It releases
     * the BB resets and fills the BBMCU CR table; without it the BB boot
     * ROM never reacts to its own FWDL header. */
    if (std::getenv("BE_NO_BB_PREINIT") == nullptr)
      bb_preinit();
  }
  /* rtw89_mac_fwdl_preconfig_be(): drop any pending FW auto-cal delay. */
  wr32(0x0188u, rd32(0x0188u) & ~0x0000FFFFu); /* R_BE_FW_AUTO_CAL_DELAY */
  uint32_t fwdl_set = r::B_BE_WLANCPU_FWDL_EN;
  if (include_bb)
    fwdl_set |= r::B_BE_BBMCU0_FWDL_EN;
  set32(r::R_BE_WCPU_FW_CTRL, fwdl_set);
  /* rtw89_mac_disable_cpu_be(): RTL8922A also enables the DCPU platform
   * before the FWDL CPU is released. Without it the BB/DCPU domain never
   * comes out of reset and the BBMCU boot ROM ignores its FWDL header. */
  wr32(0x0888u, rd32(0x0888u) | 0x1u); /* R_BE_DCPU_PLATFORM_ENABLE */

  /* wcpu_on(0, dlfw=true). */
  wr32(r::R_BE_UDM1, 0);
  wr32(r::R_BE_UDM2, 0);
  wr32(r::R_BE_BOOT_DBG, 0);
  wr32(r::R_BE_HALT_H2C, 0);
  wr32(r::R_BE_HALT_C2H, 0);
  wr32(r::R_BE_HALT_H2C_CTRL, 0);
  wr32(r::R_BE_HALT_C2H_CTRL, 0);
  wr32(r::R_BE_HISR0, r::B_BE_HALT_C2H_INT);

  set32(r::R_BE_SYS_CLK_CTRL, r::B_BE_CPU_CLK_EN);
  clr32(r::R_BE_SYS_CFG5, r::B_BE_WDT_WAKE_PCIE_EN | r::B_BE_WDT_WAKE_USB_EN);
  clr32(r::R_BE_WCPU_FW_CTRL,
        r::B_BE_WDT_PLT_RST_EN | r::B_BE_WCPU_ROM_CUT_GET);
  wr32(r::R_BE_SECURE_BOOT_MALLOC_INFO, 0);
  clr32(r::R_BE_GPIO_MUXCFG, r::B_BE_BOOT_MODE);
  /* RTL8922A skips HOST_EXIST (mac_be.c). */
  {
    uint32_t v = rd32(r::R_BE_WCPU_FW_CTRL);
    v &= ~r::B_BE_WCPU_ROM_CUT_VAL_MASK;
    v |= ((_cut + 1u) << 4) & r::B_BE_WCPU_ROM_CUT_VAL_MASK;
    wr32(r::R_BE_WCPU_FW_CTRL, v);
  }
  {
    uint16_t v = static_cast<uint16_t>(rd32(r::R_BE_BOOT_REASON) & 0xFFFF);
    v = static_cast<uint16_t>((v & ~0x7u) | 0u);
    wr32(r::R_BE_BOOT_REASON, v); /* 16-bit register, written 32-bit like the kernel */
  }
  clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_WCPU_EN);
  clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
  set32(r::R_BE_PLATFORM_ENABLE, r::B_BE_WCPU_EN);

  _logger->info("HalBe: cpu_on platform=0x{:08x} clk=0x{:08x} wcpu=0x{:08x}",
                rd32(r::R_BE_PLATFORM_ENABLE), rd32(r::R_BE_SYS_CLK_CTRL),
                rd32(r::R_BE_WCPU_FW_CTRL));
  step("fwdl_cpu_on");
  return true;
}

namespace {

/* [16-byte fwcmd descriptor v2][8-byte h2c header, header packets only][payload].
 * The descriptor carries the packet type (13 = H2C, 14 = FWDL) and a 14-bit
 * length of everything that follows it (rtw89 core.c fwcmd0_v2). */
constexpr uint32_t kDescSize = 24; /* rtw8922a: h2c_desc_size = rxdesc_short_v2 */
constexpr uint32_t kH2cHdrLen = 8;
constexpr uint32_t kRxTypeH2c = 13;
constexpr uint32_t kRxTypeFwdl = 14;
constexpr uint8_t kH2cCatMac = 0x1;
constexpr uint8_t kH2cClassMacFwdl = 0x3;
constexpr uint8_t kH2cFuncFwhdrDl = 0x0;

void put_dword0(uint8_t *buf, uint32_t len, uint32_t type) {
  const uint32_t v = (len & 0xFFFFu) | ((type & 0x3Fu) << 24);
  buf[0] = static_cast<uint8_t>(v);
  buf[1] = static_cast<uint8_t>(v >> 8);
  buf[2] = static_cast<uint8_t>(v >> 16);
  buf[3] = static_cast<uint8_t>(v >> 24);
}

} /* namespace */

bool HalBe::h2c_send(devourer::PcieTransport &transport, uint8_t cat,
                     uint8_t cls, uint8_t func,
                     const std::vector<uint8_t> &payload, std::string *err) {
  auto fail = [&](const std::string &why) {
    if (err)
      *err = why;
    _logger->error("HalBe: h2c {}", why);
    return false;
  };
  if (transport.dma_plane() == nullptr)
    return fail("no DMA plane");
  if (payload.size() + kH2cHdrLen > 0x3FFFu)
    return fail("payload too large");

  const uint32_t total = static_cast<uint32_t>(payload.size()) + kH2cHdrLen;
  std::vector<uint8_t> pkt(kDescSize + total, 0);
  put_dword0(pkt.data(), total, kRxTypeH2c); /* pkt_size excl. desc */
  const uint32_t h2c0 = static_cast<uint32_t>(cat) |
                        (static_cast<uint32_t>(cls) << 2) |
                        (static_cast<uint32_t>(func) << 8);
  const uint32_t h2c1 = total & 0x3FFFu;
  std::memcpy(pkt.data() + kDescSize, &h2c0, 4);
  std::memcpy(pkt.data() + kDescSize + 4, &h2c1, 4);
  if (!payload.empty())
    std::memcpy(pkt.data() + kDescSize + kH2cHdrLen, payload.data(),
                payload.size());

  int sent;
  if (std::getenv("BE_H2C_CH13") != nullptr) {
    transport.dma_plane()->setup_ch13();
    sent = transport.dma_plane()->tx_submit_ch13(pkt.data(), pkt.size(), 100);
  } else {
    sent = transport.dma_plane()->tx_submit(12, pkt.data(), pkt.size(), 100);
  }
  if (sent != static_cast<int>(pkt.size()))
    return fail("tx_submit " + std::to_string(sent));
  _logger->info("HalBe: h2c sent cat={} class={} func={} payload={} total={}",
                cat, cls, func, payload.size(), total);
  return true;
}

bool HalBe::tx_frame(devourer::PcieTransport &transport, uint8_t ch_dma,
                     uint8_t qsel, const uint8_t *frame, size_t len,
                     uint16_t rate, uint8_t bw, bool no_ack, uint16_t seq,
                     std::string *err) {
  auto fail = [&](const std::string &why) {
    if (err)
      *err = why;
    _logger->error("HalBe: tx_frame {}", why);
    return false;
  };
  if (transport.dma_plane() == nullptr)
    return fail("no DMA plane");
  if (frame == nullptr || len < 10 || len > 2047)
    return fail("frame length out of range");
  const bool data = (frame[0] & 0x0Cu) == 0x08u;
  const bool group = (frame[4] & 0x01u) != 0;
  (void)group;
  (void)no_ack;
  uint8_t wd[80];
  std::memset(wd, 0, sizeof(wd));
  /* WD_PAGE must stay 0: this backend puts the 80-byte TXWD and the frame in
   * the same DMA slot (txaddr_info points at frame+80).  Setting WD_PAGE
   * made the MAC allocate a separate WDE page per frame; after the fixed
   * page pool ran dry, the BD ring stopped being fetched (observed stops at
   * 2, 28 and 80 frames). */
  const uint32_t w0 = (1u << 22) |
                      (static_cast<uint32_t>(ch_dma) << 16);
  const uint32_t w1 = 1u << 26; /* addr_info_nr = 1 */
  /* Match rtw89_build_txwd_body2_v2: BK is not set for management frames;
   * the MAC derives group/ACK treatment from addr1.  Forcing BK on a
   * broadcast action frame made the MAC hold the WDE page indefinitely. */
  const uint32_t w2 = (static_cast<uint32_t>(len) & 0x3FFFu) |
                      (static_cast<uint32_t>(qsel) << 17);
  const uint32_t w3 = static_cast<uint32_t>(seq) & 0xFFFu;
  /* rtw89_build_txwd_body6_v2 only writes UPD_WLAN_HDR; BMC/NO_ACK are not
   * host-set on BE v2.  Leave the dword zero. */
  const uint32_t w6 = 0;
  const uint32_t w7 = (1u << 31) | (static_cast<uint32_t>(bw & 7u) << 28) |
                      (static_cast<uint32_t>(rate & 0x1FFFu) << 16);
  /* Exactly rtw89_build_txwd_info0_v2 for a management frame: DISDATAFB. */
  const uint32_t info0 = 1u << 10;
  auto put32 = [](uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
  };
  put32(wd + 0, w0);
  put32(wd + 4, w1);
  put32(wd + 8, w2);
  put32(wd + 12, w3);
  put32(wd + 24, w6);
  put32(wd + 28, w7);
  put32(wd + 32, info0);
  const uint16_t txwp = static_cast<uint16_t>(_tx_seq | 0x8000u);
  std::memcpy(wd + 64, &txwp, 2);
  _tx_seq = static_cast<uint16_t>((_tx_seq + 1) & 0x7FFFu);
  const int sent = transport.dma_plane()->tx_submit_wd_page(
      ch_dma, wd, sizeof(wd), const_cast<uint8_t *>(frame), len, 100);
  if (sent != static_cast<int>(sizeof(wd) + len))
    return fail("tx_submit_wd_page " + std::to_string(sent));
  _logger->info("HalBe: tx_frame ch={} qsel={} len={} rate=0x{:04x} "
                "no_ack={} txwp=0x{:04x} ok",
                ch_dma, qsel, len, rate, no_ack, txwp);
  return true;
}

bool HalBe::set_station_identity(devourer::PcieTransport &transport,
                                  const uint8_t mac[6], const uint8_t bssid[6]) {
  using namespace be::vifc;
  auto put = [](uint32_t base, uint32_t mask, uint32_t v) {
    uint32_t sh = 0;
    while (sh < 32 && ((mask >> sh) & 1u) == 0)
      ++sh;
    return base | ((v << sh) & mask);
  };
  auto hash = [](const uint8_t a[6]) {
    uint8_t h = 0;
    for (int i = 0; i < 6; ++i)
      h ^= a[i];
    return static_cast<uint32_t>(h);
  };
  std::vector<uint32_t> a(15, 0);
  a[1] = put(0, ADDR_CAM_W1_IDX, 0) | put(0, ADDR_CAM_W1_OFFSET, 0) |
         put(0, ADDR_CAM_W1_LEN, ADDR_CAM_ENT_SHORT_SIZE);
  a[2] = ADDR_CAM_W2_VALID | put(0, ADDR_CAM_W2_NET_TYPE, 1) |
         put(0, ADDR_CAM_W2_SMA_HASH, hash(mac)) |
         put(0, ADDR_CAM_W2_TMA_HASH, hash(bssid));
  a[3] = put(0, ADDR_CAM_W3_BSSID_CAM_IDX, 0);
  a[4] = static_cast<uint32_t>(mac[0]) | (static_cast<uint32_t>(mac[1]) << 8) |
         (static_cast<uint32_t>(mac[2]) << 16) |
         (static_cast<uint32_t>(mac[3]) << 24);
  a[5] = static_cast<uint32_t>(mac[4]) | (static_cast<uint32_t>(mac[5]) << 8) |
         (static_cast<uint32_t>(bssid[0]) << 16) |
         (static_cast<uint32_t>(bssid[1]) << 24);
  a[6] = static_cast<uint32_t>(bssid[2]) |
         (static_cast<uint32_t>(bssid[3]) << 8) |
         (static_cast<uint32_t>(bssid[4]) << 16) |
         (static_cast<uint32_t>(bssid[5]) << 24);
  a[8] = put(0, ADDR_CAM_W8_MACID, 0);
  a[9] = put(0, ADDR_CAM_W9_SEC_ENT_MODE, 2);
  a[12] = put(0, ADDR_CAM_W12_BSSID_IDX, 0) |
          put(0, ADDR_CAM_W12_BSSID_OFFSET, 0) |
          put(0, ADDR_CAM_W12_BSSID_LEN, BSSID_CAM_ENT_SIZE);
  a[13] = ADDR_CAM_W13_BSSID_VALID |
          put(0, ADDR_CAM_W13_BSSID_MASK, RTW89_BSSID_MATCH_ALL) |
          put(0, ADDR_CAM_W13_BSSID_BSSID0, bssid[0]) |
          put(0, ADDR_CAM_W13_BSSID_BSSID1, bssid[1]);
  a[14] = static_cast<uint32_t>(bssid[2]) |
          (static_cast<uint32_t>(bssid[3]) << 8) |
          (static_cast<uint32_t>(bssid[4]) << 16) |
          (static_cast<uint32_t>(bssid[5]) << 24);
  std::vector<uint8_t> payload(a.size() * 4);
  for (size_t i = 0; i < a.size(); ++i) {
    payload[i * 4 + 0] = static_cast<uint8_t>(a[i]);
    payload[i * 4 + 1] = static_cast<uint8_t>(a[i] >> 8);
    payload[i * 4 + 2] = static_cast<uint8_t>(a[i] >> 16);
    payload[i * 4 + 3] = static_cast<uint8_t>(a[i] >> 24);
  }
  std::string err;
  if (!h2c_send(transport, H2C_CAT_MAC, H2C_CL_MAC_ADDR_CAM_UPDATE,
                H2C_FUNC_MAC_ADDR_CAM_UPD, payload, &err)) {
    _logger->error("HalBe: ADDR CAM update failed: {}", err);
    return false;
  }
  /* mac_be.c returns early for RTL8922A in set_edcca_mode_be, so the ACK/BA
   * responder registers are never programmed by the kernel path.  The
   * monitor MAC has to answer unicast itself; without this, TCP to a peer
   * times out even though its SYN data frame went out. */
  const uint32_t resp_ack = r::B_BE_ACK_BA_RESP_LEGACY_CHK_BTCCA |
                            r::B_BE_ACK_BA_RESP_LEGACY_CHK_TX_NAV;
  wr_field(r::R_BE_WMAC_ACK_BA_RESP_LEGACY, 0xFFFFu, resp_ack);
  wr_field(r::R_BE_WMAC_ACK_BA_RESP_HE, 0xFFFFu, resp_ack);
  wr_field(r::R_BE_WMAC_ACK_BA_RESP_EHT_LEG_PUNC, 0xFFFFu, resp_ack);
  _logger->warn("HalBe: identity mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} "
                "bssid={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} ack=0x{:04x}",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], bssid[0],
                bssid[1], bssid[2], bssid[3], bssid[4], bssid[5], resp_ack);
  return true;
}

bool HalBe::vif_init(devourer::PcieTransport &transport, const uint8_t mac[6],
                     const uint8_t bssid[6], std::string *err) {
  using namespace be::vifc;
  auto fail = [&](const std::string &why) {
    if (err)
      *err = why;
    _logger->error("HalBe: vif_init {}", why);
    return false;
  };
  auto put = [](uint32_t base, uint32_t mask, uint32_t v) {
    uint32_t sh = 0;
    while (sh < 32 && ((mask >> sh) & 1u) == 0)
      ++sh;
    return base | ((v << sh) & mask);
  };
  auto send = [&](uint32_t cat, uint32_t cls, uint32_t func,
                  const std::vector<uint32_t> &w) {
    std::vector<uint8_t> b(w.size() * 4);
    for (size_t i = 0; i < w.size(); ++i) {
      b[i * 4 + 0] = static_cast<uint8_t>(w[i]);
      b[i * 4 + 1] = static_cast<uint8_t>(w[i] >> 8);
      b[i * 4 + 2] = static_cast<uint8_t>(w[i] >> 16);
      b[i * 4 + 3] = static_cast<uint8_t>(w[i] >> 24);
    }
    std::string e;
    if (!h2c_send(transport, static_cast<uint8_t>(cat),
                  static_cast<uint8_t>(cls), static_cast<uint8_t>(func), b,
                  &e))
      return "h2c " + e;
    return std::string();
  };
  if (!port_init_adhoc())
    return fail("port init");

  std::vector<uint32_t> w;
  /* MACID 0 unpause + wake. */
  w.assign(64, 0);
  w[4] = 1u << 0;
  w[12] = 1u << 0;
  if (auto e = send(H2C_CAT_MAC, H2C_CL_MAC_FW_OFLD, 0x28 /* MACID pause */, w);
      !e.empty())
    return fail(e);

  /* Role maintain: MACID0, client self role, ADHOC, create. */
  {
    uint32_t r = put(0, RTW89_H2C_ROLE_MAINTAIN_W0_MACID, 0) |
                 put(0, RTW89_H2C_ROLE_MAINTAIN_W0_SELF_ROLE, 0) |
                 put(0, RTW89_H2C_ROLE_MAINTAIN_W0_UPD_MODE, 0) |
                 put(0, RTW89_H2C_ROLE_MAINTAIN_W0_WIFI_ROLE, 4);
    if (auto e = send(H2C_CAT_MAC, H2C_CL_MAC_MEDIA_RPT,
                      H2C_FUNC_MAC_FWROLE_MAINTAIN, {r});
        !e.empty())
      return fail(e);
  }

  /* join_info v1: disconnected ADHOC, MACID0, MLSR. */
  {
    uint32_t w0 = put(0, RTW89_H2C_JOININFO_W0_MACID, 0) |
                  put(0, RTW89_H2C_JOININFO_W0_OP, 1) |
                  put(0, RTW89_H2C_JOININFO_W0_NET_TYPE, 1) |
                  put(0, RTW89_H2C_JOININFO_W0_WIFI_ROLE, 4) |
                  put(0, RTW89_H2C_JOININFO_W0_SELF_ROLE, 0);
    uint32_t w1 = put(0, RTW89_H2C_JOININFO_W1_STA_TYPE, 1) |
                  put(0, RTW89_H2C_JOININFO_W1_MAIN_MACID, 0) |
                  put(0, RTW89_H2C_JOININFO_W1_MLO_MODE,
                      RTW89_H2C_JOININFO_MLO_MODE_MLSR) |
                  put(0, RTW89_H2C_JOININFO_W1_EMLSR_PADDING, 4) |
                  put(0, RTW89_H2C_JOININFO_W1_EMLSR_TRANS_DELAY, 5);
    if (auto e = send(H2C_CAT_MAC, H2C_CL_MAC_MEDIA_RPT,
                      H2C_FUNC_MAC_JOININFO, {w0, w1, 0});
        !e.empty())
      return fail(e);
  }

  /* Address CAM 0 + BSSID CAM 0.  This also runs again when awdld adopts the
   * random AWDL address: the card only acknowledges unicast addressed to the
   * MAC in this CAM entry, so it must be the AWDL address, not the efuse one. */
  if (!set_station_identity(transport, mac, bssid))
    return false;

  /* Default CMAC table G7 for MACID0. */
  {
    std::vector<uint32_t> c(33, 0);
    c[0] = put(0, CCTLINFO_G7_C0_MACID, 0) | CCTLINFO_G7_C0_OP;
    c[1] = put(0, CCTLINFO_G7_W0_DATARATE, 4) | CCTLINFO_G7_W0_MGQ_RPT_EN;
    c[2] = put(0, CCTLINFO_G7_W1_DATA_RTY_LOWEST_RATE, 4) |
           put(0, CCTLINFO_G7_W1_RTSRATE, 0xA) |
           put(0, CCTLINFO_G7_W1_RTS_RTY_LOWEST_RATE, 4);
    c[5] = put(0, CCTLINFO_G7_W4_ACT_SUBCH_CBW, 0xFFFF);
    c[6] = put(0, CCTLINFO_G7_W5_NOMINAL_PKT_PADDING0, 2) |
           put(0, CCTLINFO_G7_W5_NOMINAL_PKT_PADDING1, 2) |
           put(0, CCTLINFO_G7_W5_NOMINAL_PKT_PADDING2, 2) |
           put(0, CCTLINFO_G7_W5_NOMINAL_PKT_PADDING3, 2) |
           put(0, CCTLINFO_G7_W5_NOMINAL_PKT_PADDING4, 2);
    c[7] = put(0, CCTLINFO_G7_W6_RESP_REF_RATE, 0xB);
    c[8] = put(0, CCTLINFO_G7_W7_NC, 1) | put(0, CCTLINFO_G7_W7_NR, 1) |
           put(0, CCTLINFO_G7_W7_CB, 1) | put(0, CCTLINFO_G7_W7_CSI_PARA_EN, 1) |
           put(0, CCTLINFO_G7_W7_CSI_FIX_RATE, 0xB);
    const uint32_t all[16] = {
        CCTLINFO_G7_W0_ALL, CCTLINFO_G7_W1_ALL, CCTLINFO_G7_W2_ALL,
        CCTLINFO_G7_W3_ALL, CCTLINFO_G7_W4_ALL, CCTLINFO_G7_W5_ALL,
        CCTLINFO_G7_W6_ALL, CCTLINFO_G7_W7_ALL, CCTLINFO_G7_W8_ALL,
        0, 0, 0, 0, 0, CCTLINFO_G7_W14_ALL, CCTLINFO_G7_W15_ALL};
    for (int i = 0; i < 16; ++i)
      c[17 + i] = all[i];
    if (auto e = send(H2C_CAT_MAC, H2C_CL_MAC_FR_EXCHG,
                      H2C_FUNC_MAC_CCTLINFO_UD_G7, c);
        !e.empty())
      return fail(e);
  }

  /* Default DMAC table v2 for MACID0. */
  {
    std::vector<uint32_t> d(33, 0);
    d[0] = put(0, DCTLINFO_V2_C0_MACID, 0) | DCTLINFO_V2_C0_OP;
    const uint32_t all[13] = {
        DCTLINFO_V2_W0_ALL, DCTLINFO_V2_W1_ALL, DCTLINFO_V2_W2_ALL,
        DCTLINFO_V2_W3_ALL, DCTLINFO_V2_W4_ALL, DCTLINFO_V2_W5_ALL,
        DCTLINFO_V2_W6_ALL, DCTLINFO_V2_W7_ALL, DCTLINFO_V2_W8_ALL,
        DCTLINFO_V2_W9_ALL, DCTLINFO_V2_W10_ALL, DCTLINFO_V2_W11_ALL,
        DCTLINFO_V2_W12_ALL};
    for (int i = 0; i < 13; ++i)
      d[17 + i] = all[i];
    if (auto e = send(H2C_CAT_MAC, H2C_CL_MAC_FR_EXCHG,
                      H2C_FUNC_MAC_DCTLINFO_UD_V2, d);
        !e.empty())
      return fail(e);
  }
  _logger->info("HalBe: vif_init adhoc macid0 done");
  return true;
}

bool HalBe::port_init_adhoc() {
  constexpr uint32_t kPortCfgP0 = 0x10400;
  uint32_t v = rd32(kPortCfgP0);
  v &= ~(1u << 2); /* PORT_FUNC_EN off while changing */
  v &= ~(3u << 10);
  v |= (1u << 10); /* NET_TYPE = AD_HOC */
  v |= (1u << 16); /* BRK_SETUP */
  v |= (1u << 13); /* TBTT_PROHIB_EN */
  v |= (1u << 4);  /* RX_BSSID_FIT_EN */
  v &= ~(1u << 3); /* TSF_UDT_EN */
  v &= ~(1u << 12);/* BCNTX_EN */
  wr32(kPortCfgP0, v);
  set32(kPortCfgP0, 1u << 2); /* PORT_FUNC_EN */
  _logger->info("HalBe: port0 adhoc cfg=0x{:08x}", rd32(kPortCfgP0));
  return true;
}

bool HalBe::fwdl_run(devourer::PcieTransport &transport,
                     const std::vector<uint8_t> &file, const FwSuite &suite,
                     std::string *err,
                     const std::vector<uint8_t> *bbmcu,
                     const std::vector<uint8_t> *bbreg) {
  auto fail = [&](const std::string &why) {
    if (err)
      *err = why;
    _logger->error("HalBe: fwdl {}", why);
    wr32(r::R_BE_HISR0, r::B_BE_HALT_C2H_INT);
    return false;
  };

  /* During firmware download the kernel runs hfc_init(en=false, h2c_en=true):
   * the HCI flow-control engine is off, only the CH12 queue is enabled, so
   * page accounting is bypassed and the boot ROM can take a whole 32 KiB
   * BBMCU section instead of stopping at the 32-page precedence pool. */
  {
    const uint32_t fc = rd32(r::R_BE_HCI_FC_CTRL);
    const uint32_t nv = (fc & ~r::B_BE_HCI_FC_EN) | r::B_BE_HCI_FC_CH12_EN;
    wr32(r::R_BE_HCI_FC_CTRL, nv);
    _logger->info("HalBe: fwdl hci fc 0x{:08x} -> 0x{:08x}", fc,
                  rd32(r::R_BE_HCI_FC_CTRL));
  }

  /* rtw89_mac_dmac_pre_init() runs dle_init(QTA_DLFW) before the download.
   * Without it the WDE/PLE page geometry is whatever SCC left behind, and the
   * BBMCU section (32 KiB exactly) cannot be paged in. Opt-in for now. */
  static bool dle_dlfw_done = false;
  if (std::getenv("BE_DLE_DLFW") != nullptr &&
      !(std::getenv("BE_DLE_ONCE") != nullptr && dle_dlfw_done)) {
    const bool ok = dle_init_dlfw();
    dle_dlfw_done = true;
    _logger->info("HalBe: dle dlfw init {} wde=0x{:08x} ple=0x{:08x} "
                  "dmac=0x{:08x}",
                  ok ? "ok" : "FAIL", rd32(r::R_BE_WDE_PKTBUF_CFG),
                  rd32(r::R_BE_PLE_PKTBUF_CFG), rd32(r::R_BE_DMAC_FUNC_EN));
  }

  if (const char *p = std::getenv("BE_CH12_NUM")) {
    const uint32_t n = static_cast<uint32_t>(std::strtoul(p, nullptr, 0));
    wr32(0xB048u, n);
    _logger->info("HalBe: ch12 num set {} -> 0x{:08x}", n, rd32(0xB048u));
  }
  _logger->info("HalBe: fwdl enter bbpc=0x{:08x} fw_ctrl=0x{:08x} "
                "cmac=0x{:08x} fen=0x{:08x} plat=0x{:08x}",
                rd32(0x36CBCu), rd32(r::R_BE_WCPU_FW_CTRL),
                rd32(r::R_BE_CMAC_FUNC_EN), rd32(r::R_BE_FEN_RST_ENABLE),
                rd32(r::R_BE_PLATFORM_ENABLE));
  if (std::getenv("BE_PUB_CFG") != nullptr) {
    /* rtw8922a_hfc_pubcfg_pcie: G0 = G1 = 1651, public max = 3302 pages. */
    wr32(r::R_BE_PUB_PAGE_CTRL1, (1651u << 16) | 1651u);
    wr32(r::R_BE_PUB_PAGE_CTRL2, 3302u);
    _logger->info("HalBe: pub cfg ctrl1=0x{:08x} ctrl2=0x{:08x} "
                  "info2=0x{:08x} info3=0x{:08x}",
                  rd32(r::R_BE_PUB_PAGE_CTRL1), rd32(r::R_BE_PUB_PAGE_CTRL2),
                  rd32(r::R_BE_PUB_PAGE_INFO2), rd32(r::R_BE_PUB_PAGE_INFO3));
  }

  if (bbmcu != nullptr && !bbmcu->empty() &&
      std::getenv("BE_BB_SPLIT") != nullptr &&
      std::getenv("BE_BB_SPLIT_STAGE") == nullptr) {
    /* This boot ROM accepts exactly one firmware header before it hands the
     * CPU over: a BBMCU header only works when it is the FIRST header.
     * So run the BBMCU suite first, then restart the flow for the WLAN
     * suite.  With WLAN first the BB header is silently dropped and
     * DLFW_PATH_RDY never rises again. */
    _putenv_s("BE_BB_SPLIT_STAGE", "1");
    _putenv_s("BE_WLAN_SKIP", "1");
    std::string e1;
    const bool ok_bb = fwdl_run(transport, file, suite, &e1, bbmcu, bbreg);
    _putenv_s("BE_WLAN_SKIP", "");
    _putenv_s("BE_BB_SKIP", "1");
    std::string e2;
    const bool ok_wlan = fwdl_run(transport, file, suite, &e2, nullptr, bbreg);
    _putenv_s("BE_BB_SKIP", "");
    _putenv_s("BE_BB_SPLIT_STAGE", "");
    if (!ok_bb) {
      if (err)
        *err = "bbmcu first: " + e1;
      return false;
    }
    if (!ok_wlan) {
      if (err)
        *err = "wlan second: " + e2;
      return false;
    }
    _logger->info("HalBe: fwdl split order bb-first done");
    return true;
  }

  if (suite.sections.empty())
    return fail("suite has no sections");
  if (transport.dma_plane() == nullptr)
    return fail("no DMA plane");

  /* rtw89_fw_download_suit(): the secure-boot malloc window goes in first,
   * then the host waits for the ROM to publish the H2C path before handing
   * it the header.  Sending earlier loses the packet. */
  wr32(0x0184, 0x20248000u);
  if (std::getenv("BE_BB_SKIP") != nullptr) {
    /* After the BBMCU run the CH12 ring has stale host/hw indices and the
     * controller stops fetching new entries.  Rebuild the ring and re-open
     * the H2C gate before the WLAN header. */
    if (std::getenv("BE_KEEP_CH12") == nullptr)
      transport.dma_plane()->reset_tx_ring();
    /* B_BE_STOP_WPDMA (BIT31) is raised once the BBMCU finishes its own
     * download; with it set the WPDMA never fetches another CH12 entry. */
    clr32(r::R_BE_HAXI_DMA_STOP1, r::B_BE_STOP_WPDMA);
    /* The BBMCU re-programs the DLE/DMAC/HCI blocks while it boots.  A plain
     * HFC re-init is not enough: rebuild DLE + HFC and re-run the PCIe MAC
     * post-init so CH12 fetches again. */
    if (std::getenv("BE_BB_DMA_REINIT") != nullptr) {
      dle_init_scc();
      hfc_init_scc();
      pci_mac_post_init();
    } else {
      hfc_init_scc();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    _logger->info("HalBe: ch12 re-armed fc=0x{:08x} idx=0x{:08x}",
                  rd32(r::R_BE_HCI_FC_CTRL), rd32(0xB130u));
  }
  if (!poll32(r::R_BE_WCPU_FW_CTRL, r::B_BE_H2C_PATH_RDY, true,
              "h2c path ready"))
    return fail("H2C path not ready");

  /* Vendor pre-config H2C must precede the WLAN image download: the vendor
   * driver sends it from its mac_pre_init path, before rtw89_fw_download().
   * Sending it after the WLAN CPU reports ready rewinds FWDL status to
   * ongoing (0x0c000812 -> 0x04000812) and the BB header is then ignored. */
  if (const char *s = std::getenv("BE_BB_PRECONFIG_EARLY")) {
    std::vector<uint8_t> pl(2, 1);
    pl[0] = static_cast<uint8_t>(std::strtoul(s, nullptr, 0) & 0xFF);
    std::string perr;
    _logger->info("HalBe: bbmcu early preconfig h2c payload={},{}", pl[0],
                  pl[1]);
    if (!h2c_send(transport, 1, 9, 0x2c, pl, &perr))
      _logger->warn("HalBe: bbmcu early preconfig failed: {}", perr);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    _logger->info("HalBe: early preconfig fw_ctrl=0x{:08x} bbpc=0x{:08x} "
                  "phy0=0x{:08x}",
                  rd32(r::R_BE_WCPU_FW_CTRL), rd32(0x36CBCu),
                  bb_phy_read(0x0000u));
  }

  auto dlfw_pulse_check = [&](const char *tag) {
    if (std::getenv("BE_BB_PULSE") == nullptr)
      return;
    uint32_t seen = 0;
    uint32_t first_us = 0;
    uint64_t reads = 0;
    const auto t0 = std::chrono::high_resolution_clock::now();
    while (true) {
      const auto dt = std::chrono::duration_cast<std::chrono::microseconds>(
                          std::chrono::high_resolution_clock::now() - t0)
                          .count();
      if (dt > 100000)
        break;
      if (rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_DLFW_PATH_RDY) {
        if (seen == 0)
          first_us = static_cast<uint32_t>(dt);
        ++seen;
      }
      ++reads;
    }
    _logger->info("HalBe: {} dlfw pulses={}/{} first_us={}", tag, seen, reads,
                  first_us);
  };
  std::vector<uint8_t> wlan_hdr_pkt;
  const bool wlan_skip = std::getenv("BE_WLAN_SKIP") != nullptr;
  uint32_t sent = 0;
  if (!wlan_skip) {
  const uint32_t part_size = suite.part_size ? suite.part_size : 2020u;
  const uint32_t base_hdr_len =
      48u + 16u * static_cast<uint32_t>(suite.sections.size());
  const uint32_t dyn_len =
      suite.dynamic_hdr && suite.hdr_size > base_hdr_len
          ? suite.hdr_size - base_hdr_len
          : 0;
  const uint32_t hdr_len = suite.hdr_size - dyn_len;
  {
    uint64_t sum = 0;
    for (const auto &s : suite.sections)
      sum += s.size;
    _logger->info("HalBe: wlan suite hdr_size={} dyn={} hdr={} secs={} part={} "
                  "sum={} size={}",
                  suite.hdr_size, dyn_len, hdr_len, suite.sections.size(),
                  part_size, sum, suite.size);
  }

  /* ---- header packet: H2C, with the 8-byte h2c header ---- */
  {
    const bool raw_hdr = std::getenv("BE_WLAN_HDR_RAW") != nullptr;
    const uint32_t pre = raw_hdr ? 0u : kH2cHdrLen;
    /* rtw89_fw_download_tweak_hdr_v1(): sections whose info->ignore is set
     * (the type-9 security section when secure boot is off) are dropped from
     * the header table and the section count is lowered accordingly.  The
     * data loop below must skip them too. */
    std::vector<uint8_t> wl_hdr(file.begin() + suite.offset,
                               file.begin() + suite.offset + hdr_len);
    if (std::getenv("BE_WLAN_DROP_SEC") != nullptr &&
        !suite.sections.empty()) {
      const size_t base = wl_hdr.size() - suite.sections.size() * 16;
      std::vector<uint8_t> nh(wl_hdr.begin(), wl_hdr.begin() + base);
      size_t kept = 0;
      for (size_t i = 0; i < suite.sections.size(); ++i) {
        if (suite.sections[i].type == 9)
          continue;
        nh.insert(nh.end(), wl_hdr.begin() + base + i * 16,
                  wl_hdr.begin() + base + i * 16 + 16);
        ++kept;
      }
      uint32_t w6 = 0;
      std::memcpy(&w6, nh.data() + 6 * 4, 4);
      w6 = (w6 & ~0xFF00u) | (static_cast<uint32_t>(kept) << 8);
      std::memcpy(nh.data() + 6 * 4, &w6, 4);
      wl_hdr.swap(nh);
      _logger->info("HalBe: wlan header dropped sec, kept={} hdr={}", kept,
                    wl_hdr.size());
    }
    std::vector<uint8_t> pkt(kDescSize + pre + wl_hdr.size(), 0);
    std::memcpy(pkt.data() + kDescSize + pre, wl_hdr.data(), wl_hdr.size());
    /* Tweak w7 part_size (already equal, but keep the kernel's obligation). */
    uint32_t w7 = 0;
    std::memcpy(&w7, pkt.data() + kDescSize + pre + 7 * 4, 4);
    w7 = (w7 & ~0xFFFFu) | part_size;
    std::memcpy(pkt.data() + kDescSize + pre + 7 * 4, &w7, 4);

    const uint32_t total = wl_hdr.size() + pre;
    /* Kernel rtw89_pci_fwcmd_submit() pushes the 24-byte descriptor and then
     * stores skb->len, so the on-wire length is payload + 24. */
    const uint32_t hdr_dlen =
        std::getenv("BE_WLAN_HDR_DESC_24") != nullptr ? total + kDescSize
                                                     : total;
    put_dword0(pkt.data(), hdr_dlen,
               raw_hdr ? kRxTypeFwdl : kRxTypeH2c);
    if (!raw_hdr) {
      /* hdr0: del_type 0, cat 1, class 3, func 0, seq 0; hdr1: total len. */
      const uint32_t h2c0 =
          kH2cCatMac |
          (static_cast<uint32_t>(kH2cClassMacFwdl) << 2) |
          (static_cast<uint32_t>(kH2cFuncFwhdrDl) << 8);
      const uint32_t h2c1 = total & 0x3FFFu;
      std::memcpy(pkt.data() + kDescSize, &h2c0, 4);
      std::memcpy(pkt.data() + kDescSize + 4, &h2c1, 4);
    }

    if (transport.dma_plane()->tx_submit(12, pkt.data(), pkt.size(), 100) !=
        static_cast<int>(pkt.size()))
      return fail("header not accepted by CH12");

    dlfw_pulse_check("wlan hdr");

    if (!poll32(r::R_BE_WCPU_FW_CTRL, r::B_BE_DLFW_PATH_RDY, true,
                "fwdl path ready")) {
      _logger->warn("HalBe: DLFW_PATH_RDY did not rise (WCPU_FW_CTRL=0x{:08x}) "
                    "鈥?pushing the sections anyway",
                    rd32(r::R_BE_WCPU_FW_CTRL));
      _logger->warn("HalBe: cpu dbg boot=0x{:08x} halt_c2h=0x{:08x} "
                    "udm1=0x{:08x} udm2=0x{:08x} plat=0x{:08x}",
                    rd32(r::R_BE_BOOT_DBG), rd32(r::R_BE_HALT_C2H),
                    rd32(r::R_BE_UDM1), rd32(r::R_BE_UDM2),
                    rd32(r::R_BE_PLATFORM_ENABLE));
      _logger->warn("HalBe: dma idct=0x{:08x} hci_fc=0x{:08x} init1=0x{:08x} "
                    "ch12idx=0x{:08x} dmac=0x{:08x} dle=0x{:08x}/0x{:08x} "
                    "hisr0=0x{:08x}",
                    rd32(r::R_BE_HAXI_IDCT), rd32(r::R_BE_HCI_FC_CTRL),
                    rd32(r::R_BE_HAXI_INIT_CFG1),
                    rd32(0xB130u),
                    rd32(r::R_BE_DMAC_FUNC_EN),
                    rd32(0x8D00u), rd32(0x9100u),
                    rd32(r::R_BE_HISR0));
      _logger->warn("HalBe: h2c pages ctrl=0x{:08x} pub2=0x{:08x} "
                    "pub_info1=0x{:08x}",
                    rd32(r::R_BE_CH_PAGE_CTRL), rd32(r::R_BE_PUB_PAGE_CTRL2),
                    rd32(r::R_BE_PUB_PAGE_INFO1));
    }
    wr32(r::R_BE_HALT_H2C_CTRL, 0);
    wr32(r::R_BE_HALT_C2H_CTRL, 0);
    wlan_hdr_pkt = pkt;
  }

  /* ---- one packet per part_size chunk of each section (FWDL type) ---- */
  sent = 0;
  for (const auto &sec : suite.sections) {
    if (std::getenv("BE_WLAN_DROP_SEC") != nullptr && sec.type == 9) {
      _logger->info("HalBe: wlan sec type 9 skipped size={}", sec.size);
      continue;
    }
    if (sec.size == 0 || sec.offset == 0)
      return fail("bad section");
    if (static_cast<uint64_t>(suite.offset) + sec.offset + sec.size > file.size())
      return fail("section outside file");
    uint32_t left = sec.size;
    _logger->info("HalBe: wlan sec size={} off={} type={}",
                  sec.size, sec.offset, static_cast<int>(sec.type));
    const uint8_t *p = file.data() + suite.offset + sec.offset; /* suite-relative */
    while (left) {
      const uint32_t n = left < part_size ? left : part_size;
      std::vector<uint8_t> pkt(kDescSize + n, 0);
      /* desc_info->pkt_size = skb->len before the descriptor push, i.e. the
       * payload only; rtw89_build_txwd_fwcmd0_v2() encodes that in dword0. */
      const uint32_t dlen = std::getenv("BE_WLAN_DATA_DESC_24") != nullptr
                                ? n + kDescSize
                                : n;
      put_dword0(pkt.data(), dlen, kRxTypeFwdl);
      std::memcpy(pkt.data() + kDescSize, p, n);
      int tx_ms = 100;
      if (const char *tm = std::getenv("BE_WLAN_TX_MS"))
        tx_ms = static_cast<int>(std::strtol(tm, nullptr, 0));
      if (transport.dma_plane()->tx_submit(12, pkt.data(), pkt.size(), tx_ms) !=
          static_cast<int>(pkt.size()))
        return fail("data packet not accepted by CH12");
      p += n;
      left -= n;
      sent++;
    }
  }
  _logger->info("HalBe: wlan data sent={} ch12idx=0x{:08x} fw_ctrl=0x{:08x}",
                sent, rd32(0xB130u), rd32(r::R_BE_WCPU_FW_CTRL));

  /* ---- the CPU runs the image; wait for WCPU_FW_INIT_RDY ---- */
  /* Kernel order matters here: __rtw89_fw_download() finishes and checks the
   * WLAN suite (WLANCPU_FWDL_EN clear) before it starts the BBMCU0 suite.
   * Sending BB while the WLAN CPU is still booting loses the BB header and
   * leaves BBMCU0_FWDL_EN stuck at 1. */
  {
    bool wlan_ready = false;
    if (std::getenv("BE_BB_NO_WLAN_WAIT") != nullptr) {
      /* Kernel __rtw89_fw_download() sends the BBMCU suite immediately after
       * the WLAN data, without waiting for WCPU_FW_INIT_RDY.  Waiting can
       * close the BBMCU FWDL window. */
      wlan_ready = true;
      _logger->info("HalBe: skip WLAN status wait before bbmcu fw_ctrl=0x{:08x}",
                    rd32(r::R_BE_WCPU_FW_CTRL));
    }
    uint32_t wlan_wait_ms = 3000u;
    if (const char *w = std::getenv("BE_WLAN_WAIT_MS"))
      wlan_wait_ms = static_cast<uint32_t>(std::strtoul(w, nullptr, 0));
    for (uint32_t waited = 0; !wlan_ready && waited < wlan_wait_ms;
         waited += kPollIntervalMs) {
      if (fwdl_status() == 3) {
        wlan_ready = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollIntervalMs));
    }
    if (!wlan_ready)
      return fail("WLAN suite not ready before BBMCU download (status " +
                  std::to_string(static_cast<int>(fwdl_status())) + ")");
    _logger->info("HalBe: wlan suite ready before bbmcu fw_ctrl=0x{:08x} "
                  "ch12=0x{:08x} bbpc=0x{:08x}",
                  rd32(r::R_BE_WCPU_FW_CTRL), rd32(0xB130u), rd32(0x36CBCu));
    if (std::getenv("BE_BB_POSTINIT_ALWAYS") != nullptr) {
      bb_postinit();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      _logger->info("HalBe: bb postinit always fen=0x{:08x} bbpc=0x{:08x} "
                    "fw_ctrl=0x{:08x}",
                    rd32(r::R_BE_FEN_RST_ENABLE), rd32(0x36CBCu),
                    rd32(r::R_BE_WCPU_FW_CTRL));
    }
    if (const char *d = std::getenv("BE_BB_DELAY_MS")) {
      const uint32_t ms = static_cast<uint32_t>(std::strtoul(d, nullptr, 0));
      for (uint32_t waited = 0; waited < ms; waited += 200) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        _logger->info("HalBe: bb delay {} ms fw_ctrl=0x{:08x}",
                      waited + 200, rd32(r::R_BE_WCPU_FW_CTRL));
      }
    }
  }
  } /* !wlan_skip */

  /* ---- BBMCU0 element, if the container has one ---- */
  if (bbmcu != nullptr && !bbmcu->empty() &&
      std::getenv("BE_BB_SKIP") == nullptr) {
    if (std::getenv("BE_HFC_BEFORE_BB") != nullptr && !wlan_skip) {
      /* The WLAN firmware owns CH12 once it boots; restore the HCI flow
       * control engine before nudging the BBMCU0 download window. */
      hfc_init_scc();
      _logger->info("HalBe: hfc before bb ctrl=0x{:08x} chpage=0x{:08x}",
                    rd32(r::R_BE_HCI_FC_CTRL), rd32(r::R_BE_CH_PAGE_CTRL));
    }
    be::FwImage bimg;
    std::string berr;
    if (!be::FwImage::parse(*bbmcu, &bimg, &berr) || bimg.suites().empty())
      return fail("bbmcu parse: " + berr);
    const be::FwSuite &bs = bimg.suites()[0];
    if (bs.sections.empty())
      return fail("bbmcu has no sections");
    uint32_t bpart = bs.part_size ? bs.part_size : 2020u;
    if (const char *fh = std::getenv("BE_FC_HEX")) {
      wr32(r::R_BE_HCI_FC_CTRL,
           static_cast<uint32_t>(std::strtoul(fh, nullptr, 0)));
      _logger->info("HalBe: fc override ctrl=0x{:08x}",
                    rd32(r::R_BE_HCI_FC_CTRL));
    }
    if (const char *cm = std::getenv("BE_FC_MODE")) {
      uint32_t mode = static_cast<uint32_t>(std::strtoul(cm, nullptr, 0));
      uint32_t v = rd32(r::R_BE_HCI_FC_CTRL);
      v = (v & ~0x6u) | ((mode & 3u) << 1);
      wr32(r::R_BE_HCI_FC_CTRL, v);
      _logger->info("HalBe: fc mode {} ctrl=0x{:08x}", mode,
                    rd32(r::R_BE_HCI_FC_CTRL));
    }
    if (std::getenv("BE_MEM_WAKE_ALL") != nullptr) {
      wr32(0x00D0u, 0u);
      _logger->info("HalBe: mem wake all mem_pwr=0x{:08x}", rd32(0x00D0u));
    }
    if (std::getenv("BE_DMAC_CR32B") != nullptr) {
      wr32(0x842Cu, 0x7FF97FF9u);
      _logger->info("HalBe: dmac cr32b=0x{:08x}", rd32(0x842Cu));
    }
    if (std::getenv("BE_BB_CLR_RDY") != nullptr) {
      uint32_t v = rd32(r::R_BE_WCPU_FW_CTRL);
      v &= ~r::B_BE_DLFW_PATH_RDY;
      wr32(r::R_BE_WCPU_FW_CTRL, v);
      _logger->info("HalBe: bb rdy cleared fw_ctrl=0x{:08x}", v);
    }
    if (std::getenv("BE_BB_BOOTRDY") != nullptr) {
      set32(r::R_BE_FEN_RST_ENABLE, r::B_BE_BOOT_RDY0);
      _logger->info("HalBe: bb bootrdy set fen=0x{:08x}",
                    rd32(r::R_BE_FEN_RST_ENABLE));
    }
    if (const char *p = std::getenv("BE_BB_PART"))
      bpart = static_cast<uint32_t>(std::strtoul(p, nullptr, 0));
    const uint32_t bbase = 48u + 16u * static_cast<uint32_t>(bs.sections.size());
    const uint32_t bdyn = bs.dynamic_hdr && bs.hdr_size > bbase
                              ? bs.hdr_size - bbase
                              : 0;
    const uint32_t bhdr = bs.hdr_size - bdyn;
    uint32_t bmagic = 0;
    std::memcpy(&bmagic, bbmcu->data() + bs.offset, 4);
    _logger->info("HalBe: bbmcu hdr hdr_size={} bhdr={} bbase={} bdyn={} "
                  "part={} secs={} off={} magic=0x{:08x}",
                  bs.hdr_size, bhdr, bbase, bdyn, bpart, bs.sections.size(),
                  bs.offset, bmagic);
    /* Some BB sections end in a long zero run that is only a secure-boot key
     * placeholder. Sending it as-is makes the BB MCU reject the section, so
     * shrink the declared section length to its last non-zero byte and patch
     * the header copy accordingly. */
    std::vector<uint32_t> eff_sizes(bs.sections.size());
    for (size_t i = 0; i < bs.sections.size(); ++i)
      eff_sizes[i] = bs.sections[i].size;
    const bool bb_full_sec = std::getenv("BE_BB_SHRINK_SEC") == nullptr;
    if (!bb_full_sec) {
      for (size_t i = 0; i < bs.sections.size(); ++i) {
        const uint8_t *p = bbmcu->data() + bs.offset + bs.sections[i].offset;
        uint32_t last = bs.sections[i].size;
        while (last > 0 && p[last - 1] == 0)
          --last;
        if (last > 0 && last < bs.sections[i].size) {
          _logger->info("HalBe: bb section {} shrink {} -> {}", i,
                        bs.sections[i].size, last);
          eff_sizes[i] = last;
        }
      }
    }
    const bool bb_ch13 = std::getenv("BE_BB_CH13") != nullptr;
    if (bb_ch13)
      transport.dma_plane()->setup_ch13();
    _logger->info("HalBe: bb pages start ch12info=0x{:08x} ch0ctrl=0x{:08x} "
                  "ch0info=0x{:08x} pub3=0x{:08x} pub2=0x{:08x}",
                  rd32(0xB780u), rd32(0xB718u), rd32(0xB750u),
                  rd32(r::R_BE_PUB_PAGE_INFO3), rd32(r::R_BE_PUB_PAGE_INFO2));
    _logger->info("HalBe: bb dle start wde=0x{:08x} ple=0x{:08x} "
                  "dmac=0x{:08x}",
                  rd32(r::R_BE_WDE_PKTBUF_CFG), rd32(r::R_BE_PLE_PKTBUF_CFG),
                  rd32(r::R_BE_DMAC_FUNC_EN));
    {
      if (const char *p = std::getenv("BE_H2C_PREC")) {
        const uint32_t prec = static_cast<uint32_t>(std::strtoul(p, 0, 0));
        const uint32_t v =
            (rd32(r::R_BE_CH_PAGE_CTRL) & 0xFFFFu) |
            ((prec & 0x3Fu) << 16);
        wr32(r::R_BE_CH_PAGE_CTRL, v | 2u);
        _logger->info("HalBe: h2c prec set {} chpage=0x{:08x}", prec,
                      rd32(r::R_BE_CH_PAGE_CTRL));
      }
      if (const char *s = std::getenv("BE_BB_PRECONFIG_H2C")) {
        std::vector<uint8_t> pl(2, 1);
        pl[0] = static_cast<uint8_t>(std::strtoul(s, nullptr, 0) & 0xFF);
        std::string perr;
        _logger->info("HalBe: bbmcu preconfig h2c payload={},{}", pl[0], pl[1]);
        if (!h2c_send(transport, 1, 9, 0x2c, pl, &perr))
          _logger->warn("HalBe: bbmcu preconfig h2c failed: {}", perr);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (std::getenv("BE_BB_PRECONFIG_ONLY") != nullptr) {
          for (int i = 0; i < 15; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if (i % 5 == 0)
              _logger->info("HalBe: preconfig only {} fw_ctrl=0x{:08x} "
                            "bbpc=0x{:08x} phy0=0x{:08x}",
                            i, rd32(r::R_BE_WCPU_FW_CTRL), rd32(0x36CBCu),
                            bb_phy_read(0x0000u));
          }
          _logger->info("HalBe: preconfig only done fw_ctrl=0x{:08x} "
                        "bbpc=0x{:08x} phy0=0x{:08x}",
                        rd32(r::R_BE_WCPU_FW_CTRL), rd32(0x36CBCu),
                        bb_phy_read(0x0000u));
          return true;
        }
      }
      if (std::getenv("BE_BB_PREINIT_BEFORE_HDR") != nullptr) {
        bb_preinit();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: bb preinit before hdr fen=0x{:08x} "
                      "mem=0x{:08x} bbpc=0x{:08x}",
                      rd32(r::R_BE_FEN_RST_ENABLE),
                      rd32(r::R_BE_MEM_PWR_CTRL), rd32(0x36CBCu));
      }
      if (std::getenv("BE_BB_CTRL_EDGE") != nullptr) {
        wr32(r::R_BE_WCPU_FW_CTRL,
             rd32(r::R_BE_WCPU_FW_CTRL) &
                 ~(r::B_BE_BBMCU0_FWDL_EN | r::B_BE_BBMCU1_FWDL_EN));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        set32(r::R_BE_WCPU_FW_CTRL, r::B_BE_WLANCPU_FWDL_EN |
                                        r::B_BE_BBMCU0_FWDL_EN);
        if (std::getenv("BE_BB_CTRL_BIT15") != nullptr)
          set32(r::R_BE_WCPU_FW_CTRL, 1u << 15);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        _logger->info("HalBe: bb ctrl edge fw_ctrl=0x{:08x}",
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      if (std::getenv("BE_BB_BBCLK_EARLY") != nullptr) {
        wr32(0x20000u, 0x1Eu); /* R_BBCLK / B_CLK_640M */
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: bbclk early 0x0=0x{:08x} 0x36cbc=0x{:08x}",
                      rd32(0x20000u), rd32(0x36CBCu));
      }
      if (std::getenv("BE_BB_CLEAR_EN_BEFORE") != nullptr) {
        wr32(r::R_BE_WCPU_FW_CTRL,
             rd32(r::R_BE_WCPU_FW_CTRL) & ~r::B_BE_BBMCU0_FWDL_EN);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: bb en cleared before header fw_ctrl=0x{:08x}",
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      if (std::getenv("BE_BB_CLEAR_WLAN_EN") != nullptr) {
        wr32(r::R_BE_WCPU_FW_CTRL,
             rd32(r::R_BE_WCPU_FW_CTRL) & ~(1u << 9));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: wlan fwdl en cleared fw_ctrl=0x{:08x}",
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      /* Each rtw89_fw_download_suit() re-checks the H2C path before its
       * header, then waits for DLFW_PATH_RDY after it. The WLAN suite
       * leaves both in whatever state its boot ROM chose; the BB suite
       * must re-arm them for its own header or the BB MCU never sees it. */
      if (!poll32(r::R_BE_WCPU_FW_CTRL, r::B_BE_H2C_PATH_RDY, true,
                  "bb h2c path ready"))
        return fail("BB H2C path not ready");
      if (const char *x = std::getenv("BE_BB_FWCTRL_EXTRA")) {
        const uint32_t bits = static_cast<uint32_t>(std::strtoul(x, nullptr, 0));
        set32(r::R_BE_WCPU_FW_CTRL, bits);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: bb fwctrl extra 0x{:08x} -> 0x{:08x}", bits,
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      /* B_BE_HOLD_AFTER_RESET is BIT(11) of R_BE_PLATFORM_ENABLE. Vendor's
       * power-down path sets it; it must stay clear or every CPU, BBMCU
       * included, is held after reset. This was the real reason the BB ROM
       * never reacted to its header. */
      clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      _logger->info("HalBe: bbmcu platform=0x{:08x} mem=0x{:08x} fc=0x{:08x} "
                    "chpage=0x{:08x} ch12info=0x{:08x}",
                    rd32(r::R_BE_PLATFORM_ENABLE), rd32(r::R_BE_MEM_PWR_CTRL),
                    rd32(r::R_BE_HCI_FC_CTRL), rd32(r::R_BE_CH_PAGE_CTRL),
                    rd32(0xB780u));
      if (std::getenv("BE_BB_REPREP") != nullptr) {
        /* After the WLAN suite finishes, its firmware has already touched
         * PLATFORM_ENABLE (bit 9 cleared) and MEM_PWR_CTRL (0x1). Re-apply
         * the BB power/reset preconditions before the BB header. */
        set32(r::R_BE_PLATFORM_ENABLE, 1u << 14);
        clr32(r::R_BE_PLATFORM_ENABLE, r::B_BE_HOLD_AFTER_RESET);
        clr32(r::R_BE_MEM_PWR_CTRL, r::B_BE_MEM_BBMCU0_DS_V1);
        clr32(r::R_BE_FEN_RST_ENABLE, r::B_BE_BOOT_RDY0);
        set32(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BBPLAT_RSTB);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        _logger->info("HalBe: bb reprep plat=0x{:08x} mem=0x{:08x} "
                      "fen=0x{:08x} fw_ctrl=0x{:08x}",
                      rd32(r::R_BE_PLATFORM_ENABLE), rd32(r::R_BE_MEM_PWR_CTRL),
                      rd32(r::R_BE_FEN_RST_ENABLE),
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      if (std::getenv("BE_BB_HDR_FROM_WLAN") != nullptr &&
          !wlan_hdr_pkt.empty()) {
        /* Diagnostic: re-send the WLAN header as the "BB" header.  If
         * DLFW_PATH_RDY rises, the H2C FWDL path itself is fine and the
         * BB header content (or the CPU it selects) is what gets rejected. */
        const int sent = transport.dma_plane()->tx_submit(
            12, wlan_hdr_pkt.data(), wlan_hdr_pkt.size(), 100);
        const bool rdy = poll32(r::R_BE_WCPU_FW_CTRL, r::B_BE_DLFW_PATH_RDY,
                                true, "bb probe wlan hdr", 1200);
        _logger->info("HalBe: bb probe with wlan hdr sent={} rdy={} "
                      "fw_ctrl=0x{:08x}",
                      sent, rdy, rd32(r::R_BE_WCPU_FW_CTRL));
      }
      if (std::getenv("BE_BB_REARM") != nullptr) {
        clr32(r::R_BE_WCPU_FW_CTRL, r::B_BE_BBMCU0_FWDL_EN);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        set32(r::R_BE_WCPU_FW_CTRL, r::B_BE_BBMCU0_FWDL_EN);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: bbmcu rearmed fw_ctrl=0x{:08x}",
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      if (std::getenv("BE_BB_POSTINIT_PRE_HDR") != nullptr) {
        bb_postinit();
        _logger->info("HalBe: bb postinit pre-hdr fen=0x{:08x} bbpc=0x{:08x}",
                      rd32(r::R_BE_FEN_RST_ENABLE), rd32(0x36CBCu));
      }
      if (std::getenv("BE_BB_RELEASE_RST") != nullptr) {
        set32(r::R_BE_FEN_RST_ENABLE, r::B_BE_FEN_BBPLAT_RSTB);
        if (std::getenv("BE_BB_BOOTRDY") != nullptr)
          set32(r::R_BE_FEN_RST_ENABLE, r::B_BE_BOOT_RDY0);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        _logger->info("HalBe: bb reset released fen=0x{:08x} bbpc=0x{:08x}",
                      rd32(r::R_BE_FEN_RST_ENABLE), rd32(0x36CBCu));
      }
      if (bbreg != nullptr &&
          std::getenv("BE_BB_REG_EARLY") != nullptr)
        bb_reg_apply(*bbreg);
      if (std::getenv("BE_BB_SEC_ALLOC") != nullptr) {
        wr32(r::R_BE_SECURE_BOOT_MALLOC_INFO, 0x20248000u);
        _logger->info("HalBe: bb sec alloc 0x{:08x}",
                      rd32(r::R_BE_SECURE_BOOT_MALLOC_INFO));
      }
      /* rtw89_fw_download_tweak_hdr_v1(): sections marked ignore (the
       * security section, type 9) are dropped from the header, the section
       * count is lowered, and the header skb is trimmed.  The section data
       * still starts at the original bhdr offset; only the header shrinks. */
      size_t ignored_secs = 0;
      /* rtw89 only marks a security section ignore when one was already seen
       * (secure_section_exist) or when sb_sel_ver does not match.  A single
       * type-9 section must stay in the header; dropping it leaves the BB
       * ROM with a section table that does not describe the image. */
      if (std::getenv("BE_BB_KEEP_SEC") == nullptr)
        for (const auto &s : bs.sections)
          if (s.type == 9)
            ++ignored_secs;
      const size_t hdr_eff = bhdr - ignored_secs * 16;
      std::vector<uint8_t> pkt(kDescSize + kH2cHdrLen + hdr_eff, 0);
      std::memcpy(pkt.data() + kDescSize + kH2cHdrLen,
                  bbmcu->data() + bs.offset, hdr_eff);
      size_t dst_sec = 0;
      for (size_t i = 0; i < bs.sections.size(); ++i) {
        if (bs.sections[i].type == 9)
          continue;
        uint32_t w1 = 0;
        std::memcpy(&w1, pkt.data() + kDescSize + kH2cHdrLen + 48 +
                            16 * dst_sec + 4,
                    4);
        w1 = (w1 & 0xFF000000u) | (eff_sizes[i] & 0xFFFFFFu);
        std::memcpy(pkt.data() + kDescSize + kH2cHdrLen + 48 + 16 * dst_sec + 4,
                    &w1, 4);
        ++dst_sec;
      }
      uint32_t w6 = 0;
      std::memcpy(&w6, pkt.data() + kDescSize + kH2cHdrLen + 6 * 4, 4);
      w6 = (w6 & ~0xFF00u) | (static_cast<uint32_t>(dst_sec) << 8);
      std::memcpy(&w6, pkt.data() + kDescSize + kH2cHdrLen + 6 * 4, 4);
      uint32_t w7 = 0;
      std::memcpy(&w7, pkt.data() + kDescSize + kH2cHdrLen + 7 * 4, 4);
      w7 = (w7 & ~0xFFFFu) | bpart;
      if (const char *c = std::getenv("BE_BB_W7_CLR")) {
        const uint32_t bits = static_cast<uint32_t>(std::strtoul(c, nullptr, 0));
        w7 &= ~bits;
      }
      if (const char *c = std::getenv("BE_BB_W7_SET")) {
        const uint32_t bits = static_cast<uint32_t>(std::strtoul(c, nullptr, 0));
        w7 |= bits;
      }
      std::memcpy(&w7, pkt.data() + kDescSize + kH2cHdrLen + 7 * 4, 4);
      const uint32_t total = hdr_eff + kH2cHdrLen;
      const bool bb_hdr_type14 = std::getenv("BE_BB_HDR_TYPE14") != nullptr;
      put_dword0(pkt.data(), total,
                 bb_hdr_type14 ? kRxTypeFwdl : kRxTypeH2c);
      auto env_u32 = [](const char *n, uint32_t dflt) -> uint32_t {
        if (const char *v = std::getenv(n))
          return static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        return dflt;
      };
      const uint32_t h2c0 =
          env_u32("BE_BB_HDR_CAT", kH2cCatMac) |
          (env_u32("BE_BB_HDR_CLASS", kH2cClassMacFwdl) << 2) |
          (env_u32("BE_BB_HDR_FUNC", kH2cFuncFwhdrDl) << 8);
      const uint32_t h2c1 = total & 0x3FFFu;
      std::memcpy(pkt.data() + kDescSize, &h2c0, 4);
      std::memcpy(pkt.data() + kDescSize + 4, &h2c1, 4);
      bool hdr_ok = false;
      if (std::getenv("BE_BB_WAIT_H2C_PATH") != nullptr) {
        const bool path_ok = poll32(r::R_BE_WCPU_FW_CTRL,
                                    r::B_BE_H2C_PATH_RDY, true,
                                    "bb h2c path ready", 1000);
        _logger->info("HalBe: bb h2c path ready={} fw_ctrl=0x{:08x}", path_ok,
                      rd32(r::R_BE_WCPU_FW_CTRL));
        if (!path_ok)
          return fail("bb h2c path never ready");
      }
      uint32_t h2c0_seq = 0;
      if (const char *s = std::getenv("BE_BB_HDR_SEQ"))
        h2c0_seq = static_cast<uint32_t>(std::strtoul(s, nullptr, 0));
      if (std::getenv("BE_BB_SET_EN") != nullptr) {
        wr32(r::R_BE_WCPU_FW_CTRL,
             rd32(r::R_BE_WCPU_FW_CTRL) | r::B_BE_BBMCU0_FWDL_EN);
        _logger->info("HalBe: bb set en fw_ctrl=0x{:08x}",
                      rd32(r::R_BE_WCPU_FW_CTRL));
      }
      const auto bb_hdr_t0 = std::chrono::steady_clock::now();
      for (uint32_t attempt = 0; attempt < 3 && !hdr_ok; ++attempt) {
        const uint32_t h2c0_try = h2c0 | ((h2c0_seq + attempt) << 24);
        std::memcpy(pkt.data() + kDescSize, &h2c0_try, 4);
        std::vector<uint8_t> raw;
        const bool bb_hdr_raw = std::getenv("BE_BB_HDR_RAW") != nullptr;
        uint8_t *txbuf = pkt.data();
        size_t txlen = pkt.size();
        if (bb_hdr_raw) {
          raw.assign(kDescSize + bhdr, 0);
          std::memcpy(raw.data() + kDescSize,
                      pkt.data() + kDescSize + kH2cHdrLen, bhdr);
          put_dword0(raw.data(), bhdr + kDescSize, kRxTypeFwdl);
          txbuf = raw.data();
          txlen = raw.size();
        }
        const int hdr_ch = std::getenv("BE_BB_HDR_CH")
                               ? static_cast<int>(std::strtol(
                                     std::getenv("BE_BB_HDR_CH"), nullptr, 0))
                               : 12;
        const int sent = bb_ch13
                             ? transport.dma_plane()->tx_submit_ch13(
                                   txbuf, txlen, 100)
                             : transport.dma_plane()->tx_submit(
                                   hdr_ch, txbuf, txlen, 100);
        if (sent != static_cast<int>(txlen))
          return fail("bbmcu header not accepted by CH12");

        dlfw_pulse_check("bb hdr");

        /* rtw89_fw_download_hdr(): every suite waits for DLFW_PATH_RDY after
         * its header. Without this the 18 data BDs race ahead of the BB boot
         * ROM and it aborts after the first 16 of them. */
        if (std::getenv("BE_BB_NO_WAIT") != nullptr) {
          hdr_ok = true;
        } else {
          /* Kernel timeout is 1 s, not 120 ms. The BB ROM can take several
           * hundred ms to validate a 33 KB image's header. */
          const char *to = std::getenv("BE_BB_HDR_TIMEOUT");
          const uint32_t timeout_ms = to ? std::strtoul(to, nullptr, 0) : 1200;
          hdr_ok = poll32(r::R_BE_WCPU_FW_CTRL, r::B_BE_DLFW_PATH_RDY, true,
                          "bb fwdl path ready", timeout_ms);
        }
        if (!hdr_ok && bb_hdr_type14) {
          /* With a FWDL-typed header the BB ROM clears its FWDL_EN bit
           * instead of raising DLFW_PATH_RDY; treat that as acceptance. */
          hdr_ok = poll32(r::R_BE_WCPU_FW_CTRL, r::B_BE_BBMCU0_FWDL_EN,
                          false, "bb fwdl clear after hdr", 500);
        }
        _logger->info("HalBe: bb header attempt {} ok={} fw_ctrl=0x{:08x} "
                      "boot=0x{:08x} bbpc=0x{:08x} w1e4=0x{:08x} "
                      "w1e8=0x{:08x} w1ec=0x{:08x} ch12=0x{:08x} "
                      "dt_ms={}",
                      attempt, hdr_ok, rd32(r::R_BE_WCPU_FW_CTRL),
                      rd32(r::R_BE_BOOT_DBG), rd32(0x36CBCu),
                      rd32(0x1E4u), rd32(0x1E8u), rd32(0x1ECu),
                      rd32(0xB130u),
                      static_cast<uint64_t>(
                          std::chrono::duration_cast<std::chrono::milliseconds>(
                              std::chrono::steady_clock::now() - bb_hdr_t0)
                              .count()));
        if (!hdr_ok)
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      wr32(r::R_BE_HALT_H2C_CTRL, 0);
      wr32(r::R_BE_HALT_C2H_CTRL, 0);
      _logger->info("HalBe: bb header ready={} fw_ctrl=0x{:08x} "
                    "halt_h2c=0x{:08x} halt_c2h=0x{:08x}",
                    hdr_ok, rd32(r::R_BE_WCPU_FW_CTRL), rd32(r::R_BE_HALT_H2C),
                    rd32(r::R_BE_HALT_C2H));
      _logger->info("HalBe: bb pages after hdr ch12info=0x{:08x} "
                    "ch0ctrl=0x{:08x} ch0info=0x{:08x} pub3=0x{:08x}",
                    rd32(0xB780u), rd32(0xB718u), rd32(0xB750u),
                    rd32(r::R_BE_PUB_PAGE_INFO3));
      if (!hdr_ok)
        return fail("bbmcu header never set DLFW_PATH_RDY");
    }
    if (std::getenv("BE_BB_CLEAR_EN_AFTER_HDR") != nullptr) {
      /* Diagnostic: drop BBMCU0_FWDL_EN once the header is in, so the ROM
       * owns the download window while the section packets arrive. */
      clr32(r::R_BE_WCPU_FW_CTRL, r::B_BE_BBMCU0_FWDL_EN);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      _logger->info("HalBe: bb en cleared after hdr fw_ctrl=0x{:08x} "
                    "bbpc=0x{:08x}",
                    rd32(r::R_BE_WCPU_FW_CTRL), rd32(0x36CBCu));
    }
    if (std::getenv("BE_BB_RELEASE_AFTER_HDR") != nullptr) {
      /* Let the BB ROM run right after it accepted the header, so it can
       * fetch the section packets as they arrive (and free their pages). */
      set32(r::R_BE_FEN_RST_ENABLE,
            r::B_BE_FEN_BBPLAT_RSTB | r::B_BE_BOOT_RDY0);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      _logger->info("HalBe: bb released after hdr fen=0x{:08x} bbpc=0x{:08x} "
                    "fw_ctrl=0x{:08x}",
                    rd32(r::R_BE_FEN_RST_ENABLE), rd32(0x36CBCu),
                    rd32(r::R_BE_WCPU_FW_CTRL));
    }
    if (std::getenv("BE_BB_CLR_ALL_STOP") != nullptr) {
      clr32(r::R_BE_HAXI_DMA_STOP1, r::B_BE_TX_STOP1_MASK);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      _logger->info("HalBe: bb all tx stops cleared stop1=0x{:08x}",
                    rd32(r::R_BE_HAXI_DMA_STOP1));
    }
    uint32_t bsent = 0;
    /* Kernel order: sections in header order, code first. */
    for (size_t si = 0; si < bs.sections.size(); ++si) {
      const auto &sec = bs.sections[si];
      if (sec.size == 0 || sec.offset == 0)
        return fail("bad bbmcu section");
      /* tweak_hdr_v1 drops ignored (security, type 9) sections from the header;
       * their payload must not be sent either. */
      if (sec.type == 9 && std::getenv("BE_BB_KEEP_SEC") == nullptr) {
        _logger->info("HalBe: bbmcu sec {} type 9 skipped", si);
        continue;
      }
      if (static_cast<uint64_t>(bs.offset) + sec.offset + sec.size >
          bbmcu->size())
        return fail("bbmcu section outside image");
      const uint8_t *p = bbmcu->data() + bs.offset + sec.offset;
      uint32_t left = eff_sizes[si];
      while (left) {
        uint32_t n = left < bpart ? left : bpart;
        if (std::getenv("BE_BB_PAD_LAST") != nullptr && left <= bpart)
          n = bpart; /* diagnostic: pad the final packet to part_size */
        std::vector<uint8_t> pkt(kDescSize + n, 0);
        const uint32_t copy = left < bpart ? left : bpart;
        /* Kernel rtw89_fw_h2c_alloc_skb_no_hdr() puts only the section
         * payload in the skb; the descriptor length is skb->len, i.e. n.
         * Keep +24 behind an env switch for comparison with the earlier
         * experiment that needed it. */
        const bool desc_short =
            std::getenv("BE_BB_DESC_SHORT") != nullptr && n < bpart;
        const uint32_t dlen =
            (std::getenv("BE_BB_DATA_DESC") != nullptr || desc_short)
                ? n + kDescSize
                : n;
        const uint32_t dtype = [] {
          const char *v = std::getenv("BE_BB_DATA_TYPE");
          return v ? static_cast<uint32_t>(std::strtoul(v, nullptr, 0))
                   : kRxTypeFwdl;
        }();
        put_dword0(pkt.data(), dlen, dtype);
        std::memcpy(pkt.data() + kDescSize, p, copy);
        const int bto =
            std::getenv("BE_BB_UNPACED") != nullptr ? -1 : 100;
        const int sent = bb_ch13
                             ? transport.dma_plane()->tx_submit_ch13(
                                   pkt.data(), pkt.size(), bto)
                             : transport.dma_plane()->tx_submit(
                                   12, pkt.data(), pkt.size(), bto);
        if (sent != static_cast<int>(pkt.size())) {
          _logger->warn("HalBe: bb stall a pkt={} off={} n={} fw_ctrl=0x{:08x} "
                        "boot=0x{:08x} idct=0x{:08x} busy1=0x{:08x}",
                        bsent, static_cast<unsigned>(bsent * bpart), n,
                        rd32(r::R_BE_WCPU_FW_CTRL), rd32(r::R_BE_BOOT_DBG),
                        rd32(r::R_BE_HAXI_IDCT), rd32(0xB01Cu));
          _logger->warn("HalBe: bb stall b init1=0x{:08x} ch12=0x{:08x} "
                        "ch12info=0x{:08x} pub3=0x{:08x}",
                        rd32(r::R_BE_HAXI_INIT_CFG1), rd32(0xB130u),
                        rd32(0xB780u), rd32(r::R_BE_PUB_PAGE_INFO3));
          _logger->warn("HalBe: bb stall c wde=0x{:08x} ple=0x{:08x} "
                        "bbpc=0x{:08x} b37600=0x{:08x} b37680=0x{:08x} "
                        "b3768c=0x{:08x}",
                        rd32(0x8D00u), rd32(0x9100u), rd32(0x36CBCu),
                        rd32(0x37600u), rd32(0x37680u), rd32(0x3768Cu));
          return fail("bbmcu data rejected at pkt " + std::to_string(bsent));
        }
        if (std::getenv("BE_BB_VERBOSE") != nullptr && bsent < 20) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          _logger->info("HalBe: bb pkt {} n={} ch12=0x{:08x} info=0x{:08x} "
                        "pub3=0x{:08x} bbpc=0x{:08x} fwc=0x{:08x}",
                        bsent, n, rd32(0xB130u), rd32(0xB780u),
                        rd32(r::R_BE_PUB_PAGE_INFO3), rd32(0x36CBCu),
                        rd32(r::R_BE_WCPU_FW_CTRL));
        }
        if (const char *g = std::getenv("BE_BB_GAP_MS"))
          std::this_thread::sleep_for(
              std::chrono::milliseconds(std::strtoul(g, nullptr, 0)));
        if (std::getenv("BE_BB_POLL_AFTER_DATA") != nullptr &&
            (bsent == 0 || (bsent % 16) == 0)) {
          const bool rdy = poll32(r::R_BE_WCPU_FW_CTRL,
                                  r::B_BE_DLFW_PATH_RDY, true,
                                  "bb path after data", 120);
          _logger->info("HalBe: bb path after {} bytes rdy={} fw_ctrl=0x{:08x}",
                        bsent, rdy, rd32(r::R_BE_WCPU_FW_CTRL));
        }
        p += copy;
        left -= copy;
        bsent++;
      }
    }
    if (std::getenv("BE_BB_TAIL") != nullptr) {
      std::vector<uint8_t> tail(kDescSize + 1, 0);
      put_dword0(tail.data(), 1, kRxTypeFwdl);
      transport.dma_plane()->tx_submit(12, tail.data(), tail.size(), -1);
      _logger->info("HalBe: bbmcu tail dummy sent");
    }
    if (const char *dm = std::getenv("BE_BB_DRAIN_MS")) {
      /* Is the BB MCU actually draining the queued CH12 entries?  Sample the
       * ring pointers while nothing else is writing. */
      const unsigned ms = static_cast<unsigned>(std::strtoul(dm, nullptr, 0));
      for (int i = 0; i < 8; ++i) {
        const uint32_t idx = rd32(0xB130u);
        _logger->info("HalBe: bb drain {} ch12idx=0x{:08x} wp={} rp={} "
                      "fw_ctrl=0x{:08x} pc=0x{:08x} b37600=0x{:08x} "
                      "b37680=0x{:08x} b3768c=0x{:08x}",
                      i, idx, idx & 0xFFFFu, (idx >> 16) & 0xFFFu,
                      rd32(r::R_BE_WCPU_FW_CTRL), rd32(0x36CBCu),
                      rd32(0x37600u), rd32(0x37680u), rd32(0x3768Cu));
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
      }
    }
    if (std::getenv("BE_BB_PC_TRACE") != nullptr) {
      for (int i = 0; i < 10; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        _logger->info("HalBe: bb pc trace {} pc=0x{:08x} fw_ctrl=0x{:08x} "
                      "boot_dbg=0x{:08x}",
                      i, rd32(0x36CBCu), rd32(r::R_BE_WCPU_FW_CTRL),
                      rd32(r::R_BE_BOOT_DBG));
      }
    }
    if (std::getenv("BE_BB_POSTINIT_AFTER") != nullptr) {
      set32(r::R_BE_FEN_RST_ENABLE,
            r::B_BE_BOOT_RDY0 | r::B_BE_FEN_BBPLAT_RSTB);
      _logger->info("HalBe: bb postinit after: fen=0x{:08x}",
                    rd32(r::R_BE_FEN_RST_ENABLE));
      const bool done = poll32(r::R_BE_WCPU_FW_CTRL,
                               r::B_BE_BBMCU0_FWDL_EN, false,
                               "bb done after postinit", 2000);
      _logger->info("HalBe: bb postinit poll={} fw_ctrl=0x{:08x} pc=0x{:08x}",
                    done, rd32(r::R_BE_WCPU_FW_CTRL), rd32(0x36CBCu));
    }
    if (std::getenv("BE_BB_WAIT_DONE") != nullptr) {
      const bool done = poll32(r::R_BE_WCPU_FW_CTRL,
                               r::B_BE_BBMCU0_FWDL_EN, false,
                               "bb fwdl done", 2000);
      _logger->info("HalBe: bb done poll={} fw_ctrl=0x{:08x} status={} "
                    "bbpc=0x{:08x}",
                    done, rd32(r::R_BE_WCPU_FW_CTRL),
                    static_cast<int>(fwdl_status()), rd32(0x36CBCu));
    }
    _logger->info("HalBe: bbmcu downloaded: {} packets, {} sections, "
                  "ver {}.{}.{}.{} ch12idx=0x{:08x} eff0={} eff1={}",
                  bsent, bs.sections.size(), bs.version[0], bs.version[1],
                  bs.version[2], bs.version[3], rd32(0xB130u),
                  eff_sizes.size() > 0 ? eff_sizes[0] : 0,
                  eff_sizes.size() > 1 ? eff_sizes[1] : 0);
    if (std::getenv("BE_CH12_SYNC") != nullptr) {
      const uint16_t wp = transport.dma_plane()->sync_tx_to_hw();
      _logger->info("HalBe: ch12 synced to hw wp={} idx=0x{:08x}", wp,
                    rd32(0xB130u));
    }
    if (std::getenv("BE_CH12_RESET_AFTER_BB") != nullptr) {
      /* Stop WPDMA so the hardware page read pointer is re-initialised too. */
      wr32(0xB010u, rd32(0xB010u) | 0x80000000u);
      transport.dma_plane()->reset_tx_ring();
      wr32(0xB010u, rd32(0xB010u) & ~0x80000000u);
      _logger->info("HalBe: ch12 reset after bb idx=0x{:08x} stop1=0x{:08x}",
                    rd32(0xB130u), rd32(0xB010u));
    }
    if (std::getenv("BE_BB_CLEAR_EN") != nullptr) {
      wr32(r::R_BE_WCPU_FW_CTRL,
           rd32(r::R_BE_WCPU_FW_CTRL) & ~(1u << 11));
      _logger->info("HalBe: fw_ctrl after bb en clear=0x{:08x}",
                    rd32(r::R_BE_WCPU_FW_CTRL));
    }
    /* rtw8922a_bb_postinit: release BB platform reset and mark boot ready.
     * Kernel calls this only after mac_init, i.e. after BB FWDL is done. */
    if (std::getenv("BE_BB_POSTINIT_EARLY") != nullptr)
      bb_postinit();
  }

  /* ---- the CPU runs the image; wait for WCPU_FW_INIT_RDY ---- */
  if (bbmcu != nullptr && !bbmcu->empty()) {
    /* Do not reset CH12: the BB engine may still be draining the last BD.
     * Wait for the device index to catch the host index, exactly like the
     * kernel leaves the fwcmd ring alone after BB FWDL. */
    uint32_t settle_limit = 1000u;
    if (const char *p = std::getenv("BE_BB_SETTLE_MS"))
      settle_limit = static_cast<uint32_t>(std::strtoul(p, nullptr, 0));
    uint32_t settle = 0;
    while (settle < settle_limit) {
      const uint32_t raw = rd32(0xB130u);
      if (((raw >> 16) & 0xFFFFu) == (raw & 0xFFFFu))
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      settle += 2;
      if ((settle % 1000u) == 0u)
        _logger->info("HalBe: bb settle {} ms idx=0x{:08x} fw_ctrl=0x{:08x}",
                      settle, rd32(0xB130u), rd32(r::R_BE_WCPU_FW_CTRL));
    }
    _logger->info("HalBe: ch12 settle {} ms idx=0x{:08x}", settle,
                  rd32(0xB130u));
    if (std::getenv("BE_BB_POSTINIT_AFTER") != nullptr) {
      /* rtw89_mac_post_init() releases BOOT_RDY0/BBPLAT_RSTB only after the
       * whole FW download; until that happens the BBMCU keeps FWDL_EN set
       * and never runs its image. */
      bb_postinit();
      _logger->info("HalBe: bb postinit after data fen=0x{:08x} "
                    "bbpc=0x{:08x} fw_ctrl=0x{:08x}",
                    rd32(r::R_BE_FEN_RST_ENABLE), rd32(0x36CBCu),
                    rd32(r::R_BE_WCPU_FW_CTRL));
      for (uint32_t w = 0;
           w < 500 && (rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_BBMCU0_FWDL_EN);
           w += 10)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      _logger->info("HalBe: bbmcu fwdl clear after postinit={} fw_ctrl=0x{:08x}",
                    !(rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_BBMCU0_FWDL_EN),
                    rd32(r::R_BE_WCPU_FW_CTRL));
    }
  }
  if (wlan_skip) {
    step("bb_only_done");
    return true;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  for (uint32_t waited = 0; waited < 3000; waited += kPollIntervalMs) {
    const uint8_t st = fwdl_status();
    if (st == 3) {
      if (bbmcu != nullptr && !bbmcu->empty()) {
        uint32_t bbwait = 0;
        while ((rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_BBMCU0_FWDL_EN) &&
               bbwait < 2000u) {
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
          bbwait += 2;
        }
        _logger->info("HalBe: bbmcu fwdl bit clear={} after {} ms "
                      "(fw_ctrl=0x{:08x})",
                      !(rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_BBMCU0_FWDL_EN),
                      bbwait, rd32(r::R_BE_WCPU_FW_CTRL));
        _logger->info("HalBe: bbmcu dbg 36cbc=0x{:08x} 36cbc_win=0x{:08x} "
                      "37600_win=0x{:08x} 37680_win=0x{:08x} "
                      "3768c_win=0x{:08x}",
                      rd32(0x36CBCu), rd32(0x66CBCu), rd32(0x67600u),
                      rd32(0x67680u), rd32(0x6768Cu));
        if ((rd32(r::R_BE_WCPU_FW_CTRL) & r::B_BE_BBMCU0_FWDL_EN) &&
            std::getenv("BE_FORCE_BB") != nullptr) {
          clr32(r::R_BE_WCPU_FW_CTRL, r::B_BE_BBMCU0_FWDL_EN);
          _logger->info("HalBe: bbmcu forced clear fw_ctrl=0x{:08x}",
                        rd32(r::R_BE_WCPU_FW_CTRL));
        }
      }
      _logger->info("HalBe: fwdl done: {} data packets, status {} (WCPU_FW_INIT_RDY)",
                    sent, st);
      const uint32_t pc0 = rd32(0x03FCu);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      const uint32_t pc1 = rd32(0x03FCu);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      const uint32_t pc2 = rd32(0x03FCu);
      _logger->info("HalBe: wcpu pc 0x{:08x} 0x{:08x} 0x{:08x} "
                    "fw_ctrl=0x{:08x} boot_dbg=0x{:08x}",
                    pc0, pc1, pc2, rd32(r::R_BE_WCPU_FW_CTRL),
                    rd32(r::R_BE_BOOT_DBG));
      step("fwdl_done");
      wr32(r::R_BE_HALT_C2H_CTRL, 0);
      wr32(r::R_BE_HALT_C2H, 0);
      wr32(r::R_BE_HISR0, r::B_BE_HALT_C2H_INT);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      _logger->info("HalBe: halt after clear=0x{:08x} hisr0=0x{:08x}",
                    rd32(r::R_BE_HALT_C2H), rd32(r::R_BE_HISR0));
      return true;
    }
    if (st >= 4 && st <= 9) {
      if (st == 7)
        return fail("firmware cut does not match this die (CV_NOT_MATCH)");
      if (st == 4)
        return fail("firmware checksum fail");
      if (st == 5 || st == 6)
        return fail("firmware security fail");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kPollIntervalMs));
  }
  return fail("timeout waiting WCPU_FW_INIT_RDY (status " +
              std::to_string(static_cast<int>(fwdl_status())) + ")");
}

} /* namespace be */
