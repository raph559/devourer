/* be8922probe 鈥?staged bring-up prober for the BE generation (RTL8922AE,
 * PCI 10EC:8922), the pcieprobe/kestrelprobe sibling for this family.
 *
 * Layers, bottom-up:
 *   id     (M0) register plane only: PCI ids, R_BE_SYS_CHIPINFO @0x00FC,
 *               SYS_PW_CTRL / PLATFORM_ENABLE / HCI_OPT_CTRL before power-on.
 *   power  (M1) + rtw8922a_pwr_on_func (SYS release, AFE/LDO/pad, HAXIDMA +
 *               WLAN IO handshake, XTAL_SI, DMAC/CMAC enables), then a
 *               register dump of the state bits it should have raised.
 *   mac    (M2) + the efuse MAC window at 0x3104, read both in idle and in
 *               the efuse state (0x3104 aliases the physical efuse map there),
 *               plus the DMAC pre-enable that precedes FWDL.
 *   fw          parse an rtw8922a firmware file (MFW container, per-cut
 *               suites, section tables) without touching the card. Needs no
 *               driver and no BAR, so it runs beside a working vendor driver.
 *
 * The transport opens with Config::probe_only: no DMA plane, no locked
 * memory 鈥?this generation's HAXI plane is not ported yet, and nothing here
 * needs frames.
 *
 * Usage: be8922probe <bdf> [id|power|mac]
 *        be8922probe fw <rtw8922a_fw.bin>      (no card, no driver)
 * Windows: the card must be bound to the regproxy driver (bdf is a log label).
 * Linux:   the card must be bound to vfio-pci.
 *
 * Events (stdout JSONL): be.id / be.power / be.mac / be.fw with ok:true|false.
 * Exit code 0 only if the requested stage passed. */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <atomic>
#include <chrono>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "Event.h"
#include "PcieTransport.h"
#include "RtlAdapter.h"
#include "be/BeChip.h"
#include "be/BeRegs.h"
#include "be/FwImage.h"
#include "be/HalBe.h"
#include "logger.h"

namespace {

namespace reg = be::reg;

void print_mac(char out[18], const uint8_t mac[6]) {
  std::snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1],
                mac[2], mac[3], mac[4], mac[5]);
}

} /* namespace */

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s <bdf e.g. 0000:01:00.0> [id|power|mac]\n"
                 "       %s <bdf> fwdl <rtw8922a_fw.bin> [cut 0|1]\n"
                 "       %s fw <rtw8922a_fw.bin>\n",
                 argv[0], argv[0], argv[0]);
    return 2;
  }

  auto logger = std::make_shared<Logger>();

  /* ---- stage fw: the firmware container, independent of the card ---- */
  if (std::strcmp(argv[1], "fw") == 0) {
    if (argc < 3) {
      std::fprintf(stderr, "usage: %s fw <rtw8922a_fw.bin>\n", argv[0]);
      return 2;
    }
    std::ifstream in(argv[2], std::ios::binary);
    if (!in) {
      logger->error("FW: cannot open {}", argv[2]);
      devourer::Ev(logger->events(), "be.fw").f("ok", false).f("why", "open");
      return 1;
    }
    const std::vector<std::uint8_t> bytes{
        std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    be::FwImage img;
    std::string err;
    if (!be::FwImage::parse(bytes, &img, &err)) {
      logger->error("FW: {}: {}", argv[2], err);
      devourer::Ev(logger->events(), "be.fw")
          .f("ok", false)
          .f("why", err.c_str());
      return 1;
    }
    const std::uint8_t *v = img.version();
    logger->info("FW: {} ({} B) {} suites version {}.{}.{}.{}", argv[2],
                 bytes.size(), img.is_mfw() ? "MFW" : "flat",
                 static_cast<int>(v[0]), static_cast<int>(v[1]),
                 static_cast<int>(v[2]), static_cast<int>(v[3]));
    std::uint32_t total_sections = 0;
    for (const auto &s : img.suites()) {
      const char *type = s.type == be::kFwTypeNormal    ? "normal"
                         : s.type == be::kFwTypeWowlan  ? "wowlan"
                         : s.type == 0xFF               ? "board"
                                                        : "other";
      if (!s.parsed) {
        logger->info("FW: suite cut {} type {} ({}) @+0x{:x} size {}: no fw "
                     "header (expected for board data)",
                     static_cast<int>(s.cut), static_cast<int>(s.type), type,
                     s.offset, s.size);
        continue;
      }
      logger->info("FW: suite cut {} type {} ({}) @+0x{:x} size {} hdr v{} "
                   "name {} ver {}.{}.{}.{} commit 0x{:08x} sections {} "
                   "part {} dyn {} hdr_size {}",
                   static_cast<int>(s.cut), static_cast<int>(s.type), type,
                   s.offset, s.size, static_cast<int>(s.hdr_ver), s.name,
                   static_cast<int>(s.version[0]),
                   static_cast<int>(s.version[1]),
                   static_cast<int>(s.version[2]),
                   static_cast<int>(s.version[3]), s.commit, s.sections.size(),
                   s.part_size, s.dynamic_hdr, s.hdr_size);
      for (const auto &sec : s.sections) {
        logger->info("FW:   sec type {} dl 0x{:08x} size {} chk {} redl {} "
                     "@+0x{:x}",
                     static_cast<int>(sec.type), sec.dl_addr, sec.size,
                     sec.checksum, sec.redownload, sec.offset);
        total_sections += 1;
      }
    }
    const bool cut0 = img.find(0, be::kFwTypeNormal) != nullptr;
    const bool cut1 = img.find(1, be::kFwTypeNormal) != nullptr;
    /* A variant may legitimately carry one cut only (-3/-4 ship cut 1
     * alone), so "both cuts" is informational, not a pass condition. */
    bool all_parsed = true;
    for (const auto &s : img.suites()) {
      const bool fw_suite =
          s.type == be::kFwTypeNormal || s.type == be::kFwTypeWowlan;
      if (fw_suite && (!s.parsed || s.sections.empty()))
        all_parsed = false;
    }
    const bool ok = !img.suites().empty() && total_sections > 0 && all_parsed &&
                    (cut0 || cut1);
    devourer::Ev(logger->events(), "be.fw")
        .f("ok", ok)
        .f("mfw", img.is_mfw())
        .f("suites", static_cast<int>(img.suites().size()))
        .f("sections", static_cast<int>(total_sections))
        .f("cut0_normal", cut0)
        .f("cut1_normal", cut1)
        .f("bb_bytes", static_cast<int>(img.bbmcu().size()))
        .f("bb_cv", static_cast<int>(img.bbmcu_cv()))
        .f("bytes", static_cast<int>(bytes.size()));
    return ok ? 0 : 1;
  }

  const std::string bdf = argv[1];
  const std::string stage = argc > 2 ? argv[2] : "id";
  const bool want_macinit = stage == "macinit";
  const bool want_fwdl = stage == "fwdl" || want_macinit;
  if (want_fwdl && argc < 4) {
    std::fprintf(stderr, "usage: %s <bdf> fwdl <rtw8922a_fw.bin> [cut]\n",
                 argv[0]);
    return 2;
  }
  const int want = want_fwdl ? 2 : stage == "mac" ? 2 : stage == "power" ? 1 : 0;

  devourer::PcieTransport::Config cfg;
  cfg.probe_only = !want_fwdl; /* FWDL needs the CH12 ring */
  cfg.use_msi = false;
  auto transport = devourer::PcieTransport::Open(bdf, logger, cfg);
  if (!transport) {
    devourer::Ev(logger->events(), "be.id").f("ok", false).f("why", "open");
    return 1;
  }

  const uint16_t vid = transport->pci_vendor_id();
  const uint16_t did = transport->pci_device_id();
  const be::BeChip *chip = be::find_by_pci_did(did);
  RtlAdapter adapter(transport, logger, {});
  logger->info("M0 (BE): phy@open 0x0=0x{:08x} 0x10000=0x{:08x} "
               "0x20000=0x{:08x} 0x30000=0x{:08x} fen=0x{:08x} mem=0x{:08x}",
               adapter.rtw_read32_wide(0x20000u),
               adapter.rtw_read32_wide(0x10000u),
               adapter.rtw_read32_wide(0x40000u),
               adapter.rtw_read32_wide(0x50000u),
               adapter.rtw_read32_wide(0x0084u),
               adapter.rtw_read32_wide(0x00D0u));

  /* ---- stage id (M0): does the BAR decode and answer as a BE part? ---- */
  const uint8_t chipinfo = adapter.rtw_read8(reg::kSysChipInfo);
  const uint32_t sys_pw = adapter.rtw_read32_wide(reg::kSysPwCtrl);
  const uint32_t platform = adapter.rtw_read32_wide(reg::kPlatformEnable);
  const uint32_t hci_opt = adapter.rtw_read32_wide(reg::kHciOptCtrl);
  const bool known = chip != nullptr;
  const bool id_ok = known && vid == 0x10EC;
  logger->info("M0 (BE): {:04x}:{:04x} {} chipinfo=0x{:02x} SYS_PW_CTRL=0x{:08x} "
               "PLATFORM_EN=0x{:08x} HCI_OPT=0x{:08x} BAR2={} KiB",
               vid, did, known ? chip->name : "(unknown BE part)", chipinfo,
               sys_pw, platform, hci_opt, transport->mmio_len() / 1024);
  devourer::Ev(logger->events(), "be.id")
      .f("ok", id_ok)
      .hexf("vid", vid, 4)
      .hexf("did", did, 4)
      .f("chip", known ? chip->name : "unknown")
      .hexf("chipinfo", chipinfo, 2)
      .hexf("sys_pw_ctrl", sys_pw, 8)
      .hexf("platform_en", platform, 8)
      .hexf("hci_opt", hci_opt, 8)
      .f("bar_kib", transport->mmio_len() / 1024);
  if (!id_ok || want < 1)
    return id_ok ? 0 : 1;

  /* ---- stage power (M1): the pwr_on_func sequence ---- */
  be::HalBe hal(adapter, logger, chip->variant);
  bool power_ok = false;
  try {
    power_ok = hal.power_on();
  } catch (const std::exception &e) {
    logger->error("M1 (BE): power-on threw: {}", e.what());
  }
  const uint32_t pw_after = adapter.rtw_read32_wide(reg::kSysPwCtrl);
  const uint32_t hci_after = adapter.rtw_read32_wide(reg::kHciOptCtrl);
  const uint32_t platform_after = adapter.rtw_read32_wide(reg::kPlatformEnable);
  const uint32_t dmac = adapter.rtw_read32_wide(reg::kDmacFuncEn);
  const uint32_t cmac = adapter.rtw_read32_wide(reg::kCmacFuncEn);
  const bool rdy = (pw_after & reg::kRdySyspwr) != 0;
  const bool wlan_io = (hci_after & reg::kHciWlanIoSt) != 0;
  const bool plat = (platform_after & reg::kPlatformEn) != 0;
  const bool dmac_on = (dmac & reg::kDmacFuncEnBit) != 0;
  const bool cmac_on = (cmac & reg::kCmacEn) != 0;
  const bool ok = power_ok && rdy && wlan_io && plat && dmac_on && cmac_on;
  logger->info("M1 (BE): SYS_PW_CTRL=0x{:08x} (RDY={}) HCI_OPT=0x{:08x} "
               "(WLAN_IO={}) PLATFORM=0x{:08x} DMAC_FUNC=0x{:08x} "
               "CMAC_FUNC=0x{:08x} steps={}",
               pw_after, rdy, hci_after, wlan_io, platform_after, dmac, cmac,
               hal.steps().size());
  for (const auto &s : hal.steps())
    logger->info("M1 (BE): step {}", s);
  devourer::Ev(logger->events(), "be.power")
      .f("ok", ok)
      .hexf("sys_pw_ctrl", pw_after, 8)
      .f("rdy_syspwr", rdy)
      .hexf("hci_opt_ctrl", hci_after, 8)
      .f("wlan_io", wlan_io)
      .hexf("platform_en", platform_after, 8)
      .hexf("dmac_func_en", dmac, 8)
      .f("dmac_on", dmac_on)
      .hexf("cmac_func_en", cmac, 8)
      .f("cmac_on", cmac_on)
      .f("steps", static_cast<int>(hal.steps().size()));
  if (!ok || want < 2)
    return ok ? 0 : 1;

  /* ---- stage mac (M2): the efuse MAC window + the FWDL pre-enable ---- */
  uint8_t mac_idle[6] = {};
  uint8_t mac_efuse[6] = {};
  const bool idle_ok = hal.read_efuse_mac_raw(false, mac_idle);
  const bool efuse_ok = hal.read_efuse_mac_raw(true, mac_efuse);
  uint8_t mac[6] = {};
  bool from_efuse = false;
  const bool mac_ok = hal.read_efuse_mac(mac, &from_efuse);
  char s_idle[18], s_efuse[18], s_chosen[18];
  print_mac(s_idle, mac_idle);
  print_mac(s_efuse, mac_efuse);
  print_mac(s_chosen, mac);

  bool pre_ok = false;
  try {
    pre_ok = hal.dmac_func_pre_en();
  } catch (const std::exception &e) {
    logger->error("M2 (BE): dmac_func_pre_en threw: {}", e.what());
  }
  uint8_t cut = 0;
  bool cut_ok = false;
  try {
    cut_ok = hal.read_cut(cut);
  } catch (const std::exception &e) {
    logger->error("M2 (BE): read_cut threw: {}", e.what());
  }
  const uint32_t haxi = adapter.rtw_read32_wide(reg::kHaxiInitCfg1);
  const uint32_t stop1 = adapter.rtw_read32_wide(reg::kHaxiDmaStop1);
  const uint32_t tbl = adapter.rtw_read32_wide(reg::kDmacTableCtrl);
  const bool haxi_pcie = (haxi & reg::kDmaModeMask) == reg::kDmaModePcieNoDataCpu;
  const bool stop_clear = (stop1 & reg::kTxStop1Mask) == 0;
  const bool addr_mode = (tbl & reg::kDmacAddrMode) != 0;
  const bool ok2 = mac_ok && pre_ok && haxi_pcie && stop_clear && addr_mode &&
                   (cut_ok || want_fwdl);
  logger->info("M2 (BE): MAC idle={} efuse={} chosen={} (from {}) cut={} "
               "(ecv {}) "
               "HAXI_INIT_CFG1=0x{:08x} DMA_STOP1=0x{:08x} DMAC_TABLE=0x{:08x}",
               s_idle, s_efuse, s_chosen, from_efuse ? "efuse" : "idle",
               static_cast<int>(cut), cut_ok ? "ok" : "failed", haxi, stop1,
               tbl);
  devourer::Ev(logger->events(), "be.mac")
      .f("ok", ok2)
      .f("mac_idle", s_idle)
      .f("mac_efuse", s_efuse)
      .f("mac", s_chosen)
      .f("from_efuse_state", from_efuse)
      .f("cut_ok", cut_ok)
      .f("cut", static_cast<int>(cut))
      .hexf("haxi_init_cfg1", haxi, 8)
      .f("dma_mode_pcie", haxi_pcie)
      .hexf("haxi_dma_stop1", stop1, 8)
      .f("tx_stop_clear", stop_clear)
      .hexf("dmac_table_ctrl", tbl, 8)
      .f("dmac_addr_mode", addr_mode);
  if (std::getenv("BE_EFUSE_SEC") != nullptr) {
    /* EFUSE_SB_CRYP_SEL_ADDR = 0x1582, EFUSE_EXTERNALPN = 0x1580,
     * EFUSE_SERIALNUM = 0x1581 (efuse_be.c). 0xFFFF at 0x1582 means the
     * security block is unprogrammed (secure_boot = false). */
    uint8_t sec[8] = {};
    hal.enter_efuse_state(false);
    const bool sec_ok = hal.dump_efuse(0x1580u, 8u, sec, false);
    hal.enter_efuse_state(true);
    logger->info("HalBe: efuse sec 1580..1587 = {:02x} {:02x} {:02x} {:02x} "
                 "{:02x} {:02x} {:02x} {:02x} ok={}",
                 sec[0], sec[1], sec[2], sec[3], sec[4], sec[5], sec[6], sec[7],
                 sec_ok);
  }
  if (!ok2 || !want_fwdl)
    return ok2 ? 0 : 1;

  /* ---- stage fwdl: HAXI CH12 ring -> firmware boot ---- */
  std::ifstream in(argv[3], std::ios::binary);
  if (!in) {
    logger->error("FWDL: cannot open {}", argv[3]);
    devourer::Ev(logger->events(), "be.fwdl").f("ok", false).f("why", "open");
    return 1;
  }
  const std::vector<std::uint8_t> fw_bytes{
      std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  be::FwImage img;
  std::string ferr;
  if (!be::FwImage::parse(fw_bytes, &img, &ferr)) {
    logger->error("FWDL: parse {}: {}", argv[3], ferr);
    devourer::Ev(logger->events(), "be.fwdl").f("ok", false).f("why", "parse");
    return 1;
  }
  uint8_t cut_arg = 0;
  if (argc > 4)
    cut_arg = static_cast<uint8_t>(std::atoi(argv[4]));
  const be::FwSuite *suite = img.find(cut_arg, be::kFwTypeNormal);
  if (suite == nullptr && cut_arg != 0)
    suite = img.find(0, be::kFwTypeNormal);
  if (suite == nullptr) {
    logger->error("FWDL: no normal suite in {}", argv[3]);
    devourer::Ev(logger->events(), "be.fwdl").f("ok", false).f("why", "suite");
    return 1;
  }

  bool hci_ok = false, pci_ok = false, cpu_ok = false, fw_ok = false;
  bool init_ok = false;
  const bool skip_bb = std::getenv("BE_SKIP_BB") != nullptr;
  const bool use_bb = img.has_bbmcu() && !skip_bb;
  try {
    hci_ok = hal.hci_func_en();
    /* Kernel order: rtw89_chip_bb_preinit() precedes rtw89_mac_dmac_pre_init()
     * (dle_init/hfc_init).  Doing it after DLE init leaves the BB MCU page
     * path unconfigured when its own FWDL starts. */
    if (use_bb && std::getenv("BE_BB_PREINIT_BEFORE_DLE") != nullptr) {
      hal.bb_preinit();
      logger->info("HalBe: bb preinit before dle");
    }
    pci_ok = hal.dle_init_dlfw();
    if (std::getenv("BE_BB_PREINIT_EARLY") != nullptr)
      hal.bb_preinit();
    pci_ok = pci_ok && hal.pci_dma_pre_init();
    transport->hci_setup(); /* program CH12 num/idx/desa */
    pci_ok = pci_ok && hal.pci_dma_arm();
    std::atomic<bool> rx_stop{false};
    std::atomic<uint32_t> rx_count{0};
    std::thread rx_thread;
    if (std::getenv("BE_RX_DURING_FWDL") != nullptr)
      rx_thread = std::thread([&] {
        transport->dma_plane()->rx_loop(
            [&](const uint8_t *, int) { rx_count.fetch_add(1); },
            [&] { return rx_stop.load(); });
      });
    const bool skip_bb_dummy = std::getenv("BE_SKIP_BB") != nullptr;
    (void)skip_bb_dummy;
    logger->info("FWDL: bb element {} ({} bytes, cv {}) use_bb={}", img.has_bbmcu(),
                 img.bbmcu().size(), img.bbmcu_cv(), use_bb);
    logger->info("FWDL: bb_reg element {} ({} bytes)", img.has_bbreg(),
                 img.bbreg().size());
    int attempts = 1;
    if (const char *r = std::getenv("BE_RETRY"))
      attempts = std::atoi(r);
    /* rtw89 downloads the WLAN suite once at probe time without BB, then
     * mac_init() redoes HCI DMA + bb_preinit + disable_cpu and downloads the
     * WLAN suite a second time followed by BBMCU0.  BE_TWO_STAGE replays
     * exactly that. */
    const bool two_stage = std::getenv("BE_TWO_STAGE") != nullptr && use_bb;
    if (two_stage && attempts < 2)
      attempts = 2;
    for (int a = 0; a < attempts; ++a) {
      const bool pass_bb = two_stage && a == 0 ? false : use_bb;
      cpu_ok = hal.fwdl_cpu_on(pass_bb);
      fw_ok = hal.fwdl_run(*transport, fw_bytes, *suite, &ferr,
                           pass_bb ? &img.bbmcu() : nullptr,
                           img.has_bbreg() ? &img.bbreg() : nullptr);
      if (two_stage && a == 0) {
        logger->info("FWDL: two-stage first pass done (wlan only), re-init");
        /* rtw89_mac_init() runs after rtw89_mac_preinit() has powered the
         * whole MAC/PHY block up again; without that the DMAC/BB aperture is
         * still gated (every read 0xeaeaea27) because the WLAN firmware
         * powered it down when it started.  Hold the CPU first (the kernel's
         * __rtw89_fw_download prefix) so the bus comes back before BB CR
         * writes. */
        if (std::getenv("BE_TWO_STAGE_LIGHT") == nullptr) {
          hal.cpu_disable();
          hal.power_on();
        }
        hal.bb_preinit();
        transport->hci_setup();
        hal.pci_dma_pre_init();
        hal.pci_dma_arm();
        fw_ok = false;
        continue;
      }
      if (fw_ok && std::getenv("BE_FORCE_RETRY_ALL") == nullptr)
        break;
      logger->warn("FWDL: attempt {}/{} failed: {}", a + 1, attempts, ferr);
    }
    rx_stop.store(true);
    if (rx_thread.joinable())
      rx_thread.join();
    if (std::getenv("BE_RX_DURING_FWDL") != nullptr)
      logger->info("FWDL: concurrent rx reaped {} buffers", rx_count.load());
    if (fw_ok && use_bb && std::getenv("BE_BB_REPREINIT") != nullptr)
      hal.bb_preinit();
    if (fw_ok && !use_bb && std::getenv("BE_BB_CYCLE") != nullptr) {
      hal.bb_preinit();
      if (std::getenv("BE_BB_PRE_ONLY") == nullptr)
        hal.bb_postinit();
    }
    if (fw_ok && !use_bb)
      logger->info("HalBe: bb-skip phy precheck 0x0=0x{:08x} 0x20000=0x{:08x} "
                   "0x36cbc=0x{:08x}",
                   hal.bb_phy_read(0x0000u), hal.bb_phy_read(0x20000u),
                   hal.bb_phy_read(0x36CBCu));
    if (fw_ok && want_macinit) {
      auto step = [&](const char *name, bool ok) {
        logger->info("HalBe: mac step {} {}", name, ok ? "ok" : "FAIL");
        return ok;
      };
      init_ok =
          step("sys", hal.sys_init()) &&
          step("dle_scc", hal.dle_init_scc()) &&
          step("preload", hal.preload_init()) &&
          step("hfc_scc", hal.hfc_init_scc()) &&
          step("sta_sch", hal.sta_sch_init()) &&
          step("mpdu_proc", hal.mpdu_proc_init()) &&
          step("sec_eng", hal.sec_eng_init()) &&
          step("txpktctrl", hal.txpktctrl_init()) &&
          step("mlo", hal.mlo_init()) &&
          step("scheduler", hal.scheduler_init()) &&
          step("addr_cam", hal.addr_cam_init()) &&
          step("rx_fltr", hal.rx_fltr_init()) &&
          step("nav", hal.nav_ctrl_init()) &&
          step("sreuse", hal.spatial_reuse_init()) &&
          step("tmac", hal.tmac_init()) &&
          step("trxptcl", hal.trxptcl_init()) &&
          step("rmac", hal.rmac_init()) &&
          step("resp_pktctl", hal.resp_pktctl_init()) &&
          step("cmac_com", hal.cmac_com_init()) &&
          step("ptcl", hal.ptcl_init()) &&
          step("cmac_dma", hal.cmac_dma_init()) &&
          step("host_rpr", hal.set_host_rpr()) &&
          step("pci_post", hal.pci_mac_post_init());
    }
    if (use_bb && std::getenv("BE_BB_POST_ON_FAIL") != nullptr) {
      hal.bb_preinit();
      hal.bb_postinit();
      logger->info("HalBe: post-on-fail phy 0x0=0x{:08x} 0x10000=0x{:08x} "
                   "0x20000=0x{:08x}",
                   hal.bb_phy_read(0x0000u), hal.bb_phy_read(0x10000u),
                   hal.bb_phy_read(0x20000u));
    }
    if (init_ok && use_bb &&
        std::getenv("BE_NO_BB_POST") == nullptr)
      hal.bb_postinit();
    if (use_bb && std::getenv("BE_BB_REG") != nullptr && img.has_bbreg())
      hal.bb_reg_apply(img.bbreg());
    if (init_ok || std::getenv("BE_CHANNEL_ANY") != nullptr) {
      if (const char *s = std::getenv("BE_CHANNEL")) {
        const uint8_t ch = static_cast<uint8_t>(std::atoi(s));
        const uint8_t band = static_cast<uint8_t>(
            std::atoi(std::getenv("BE_BAND") ? std::getenv("BE_BAND") : "0"));
        hal.set_channel_20m(band, ch);
      }
    }
    /* mac_init resets RXQ0/RPQ0 host indices; re-arm before any RX probe. */
    if (init_ok)
      transport->dma_plane()->rearm_rx();
    if (init_ok && std::getenv("BE_H2C_RESET") != nullptr) {
      transport->dma_plane()->reset_tx_ring();
      logger->info("HalBe: h2c ring reset idx=0x{:08x}",
                   transport->mmio_read<uint32_t>(0xB130));
    }
    if (init_ok && std::getenv("BE_H2CLOG") != nullptr) {
      std::vector<uint8_t> logcfg(12, 0);
      const uint32_t w0 = 4u | (2u << 8); /* LOUD | BIT(C2H) */
      const uint32_t w1 = 0x14001806u; /* INIT|TASK|PS|ERROR|MLO|SCAN */
      std::memcpy(logcfg.data(), &w0, 4);
      std::memcpy(logcfg.data() + 4, &w1, 4);
      std::string herr;
      const uint8_t h2c_func =
          std::getenv("BE_H2C_FUNC1") != nullptr ? 1 : 0;
      const bool h2c_ok =
          hal.h2c_send(*transport, 1, 0, h2c_func, logcfg, &herr);
      logger->info("HalBe: h2c-test func={} ok={} err={}", h2c_func, h2c_ok,
                   herr);
      /* Firmware reconfigures RXQ0 while handling the H2C; re-arm after it. */
      transport->dma_plane()->rearm_rx();

      if (std::getenv("BE_RX_MON") != nullptr) {
        /* rtw89_mac_cfg_phy_rpt_be(): RCR PHY_RPT_SZ=8, HDR_CNV=0,
         * DRV_INFO_OPTION.PHYRPT_EN=1. Kernel calls this right after
         * mac_init; without it the RX BD has no PHY report and the copy
         * engine drops the frame. */
        const uint32_t rcr0 = transport->mmio_read<uint32_t>(0x11400);
        const uint32_t rcr1 = (rcr0 & ~(0x3u << 4)) | (1u << 4);
        transport->mmio_write<uint32_t>(0x11400, rcr1);
        const uint32_t drv0 = transport->mmio_read<uint32_t>(0x11470);
        transport->mmio_write<uint32_t>(0x11470, drv0 | 1u);
        const uint32_t rcr = transport->mmio_read<uint32_t>(0x11400);
        transport->mmio_write<uint32_t>(0x11400, rcr | 1u);
        const uint32_t flt = transport->mmio_read<uint32_t>(0x11420);
        transport->mmio_write<uint32_t>(0x11420, flt | 1u);
        const uint32_t rxe = transport->mmio_read<uint32_t>(0x10C00);
        const uint32_t rxi = transport->mmio_read<uint32_t>(0x10C04);
        logger->info("HalBe: rx err 0x{:08x} imr 0x{:08x}", rxe, rxi);
        const uint32_t rxs = transport->mmio_read<uint32_t>(0x8914);
        transport->mmio_write<uint32_t>(0x8914, rxs & ~(1u << 16));
        /* rtw89_mac_cfg_ppdu_status_be(true): HW_PPDU_STATUS FWD=3 and
         * PPDU_STAT = RPT_EN|RX_CNT|PLCP_HDR|CRC32|DMA (0x6d). Kernel does
         * this right after mac_init; RXQ0 descriptors need the PPDU status
         * block to be produced. */
        const uint32_t hwps = transport->mmio_read<uint32_t>(0x9C30);
        transport->mmio_write<uint32_t>(0x9C30, (hwps & ~0xFFu) | 3u);
        const uint32_t ppdu = transport->mmio_read<uint32_t>(0x11440);
        transport->mmio_write<uint32_t>(0x11440,
                                        std::getenv("BE_NO_PPDU") != nullptr
                                            ? 0u
                                            : 0x6Du);
        logger->info("HalBe: ppdu stat hw 0x{:08x}->0x{:08x} ppdu 0x{:08x}->0x{:08x}",
                     hwps, (hwps & ~0xFFu) | 3u, ppdu,
                     transport->mmio_read<uint32_t>(0x11440));
        /* rtw8922a_bb_cfg_txrx_path() -> rtw8922a_ctrl_rx_path_tmac():
         * R_ANT_CHBW(0x6B54) ANT_RX_SG0[3:0]=3 (RF path A+B) and
         * R_FC0INV_SBW(0x6B50) RX_1RCCA[17:14]=3. PHY window base 0x20000.
         * Without this the RX antenna/ADC path stays disconnected: zero
         * RXQ0 frames and zero RX error flags. */
        const uint32_t ant0 = transport->mmio_read<uint32_t>(0x20000u + 0x6B54u);
        transport->mmio_write<uint32_t>(0x20000u + 0x6B54u, (ant0 & ~0xFu) | 3u);
        const uint32_t fc00 = transport->mmio_read<uint32_t>(0x20000u + 0x6B50u);
        transport->mmio_write<uint32_t>(0x20000u + 0x6B50u,
                                        (fc00 & ~(0xFu << 14)) | (3u << 14));
        logger->info("HalBe: rx path ant 0x{:08x}->0x{:08x} fc0 0x{:08x}->0x{:08x}",
                     ant0, transport->mmio_read<uint32_t>(0x20000u + 0x6B54u),
                     fc00, transport->mmio_read<uint32_t>(0x20000u + 0x6B50u));
        const uint32_t rxapp = transport->mmio_read<uint32_t>(0x8920);
        logger->info("HalBe: rx append 0x{:08x}", rxapp);
        logger->info("HalBe: rx mon phyrpt rcr 0x{:08x}->0x{:08x} drv 0x{:08x}->0x{:08x} rxstop 0x{:08x}->0x{:08x} rxapp 0x{:08x}",
                     rcr0, rcr1, drv0, drv0 | 1u, rxs, rxs & ~(1u << 16), rxapp);
      }
      std::atomic<int> rx_count{0};
      std::atomic<int> wifi_count{0};
      std::atomic<int> ppdu_count{0};
      std::atomic<uint32_t> wifi_first{0};
      std::thread rx;
      /* The H2C log-config handler reprograms RXQ0 asynchronously; re-arm
       * once more after it has settled, immediately before the reap loop. */
      if (std::getenv("BE_NORX") == nullptr) {
        /* The H2C log-config handler also reprograms the RF/BB channel
         * asynchronously; setting it only before the H2C left RX dead on
         * roughly half the runs. Re-apply the full MAC+BB+RF channel last. */
        if (init_ok && std::getenv("BE_CHANNEL") != nullptr) {
          const uint8_t ch = static_cast<uint8_t>(
              std::atoi(std::getenv("BE_CHANNEL")));
          const uint8_t band = static_cast<uint8_t>(
              std::atoi(std::getenv("BE_BAND") ? std::getenv("BE_BAND") : "0"));
          hal.set_channel_20m(band, ch);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        /* The firmware-side log/H2C handler can also rewrite the MAC filters;
         * re-assert the receive path after it has settled. */
        transport->mmio_write<uint32_t>(0x11424u, 0xFFFFu);
        transport->mmio_write<uint32_t>(0x11428u, 0xFFFFu);
        transport->mmio_write<uint32_t>(0x1142Cu, 0xFFFFu);
        transport->mmio_write<uint32_t>(
            0x11420u, transport->mmio_read<uint32_t>(0x11420u) | 1u);
        transport->mmio_write<uint32_t>(
            0x11400u, transport->mmio_read<uint32_t>(0x11400u) | 1u);
        transport->dma_plane()->rearm_rx();
      }
      if (std::getenv("BE_NORX") == nullptr)
        rx = std::thread([&] {
          transport->rx_loop(0, 0,
                             [&](const uint8_t *d, int len) {
                               const int n = rx_count.fetch_add(1);
                               (void)len;
                               if (d == nullptr)
                                 return;
                               uint32_t rxd0 = 0;
                               std::memcpy(&rxd0, d + 4, 4);
                               const uint32_t pkt_type = (rxd0 >> 24) & 0x3Fu;
                               if (pkt_type == 1) {
                                 ppdu_count.fetch_add(1);
                                 return;
                               }
                               const int w = wifi_count.fetch_add(1);
                               if (w == 0)
                                 wifi_first.store(rxd0);
                               if (std::getenv("BE_RX_DUMP") != nullptr &&
                                   w < 3) {
                                 logger->info("HalBe: rx wifi[{}] rxd0=0x{:08x} "
                                              "type={} len={}",
                                              w, rxd0, pkt_type,
                                              rxd0 & 0x3FFFu);
                                 for (int c = 1; c < 7; ++c) {
                                   const int off = c * 16;
                                   char hex[64] = {};
                                   for (int i = 0; i < 16; ++i)
                                     std::snprintf(hex + i * 3, 4, "%02x ",
                                                   d[off + i]);
                                   logger->info("HalBe: rx wifi[{}] +{:02x} {}",
                                                w, off, hex);
                                 }
                               }
                             },
                             [&] { return rx_stop.load(); });
        });
      std::this_thread::sleep_for(std::chrono::seconds(2));
      if (std::getenv("BE_RX_SCAN") != nullptr) {
        for (uint8_t ch = 1; ch <= 13; ++ch) {
          hal.set_channel_20m(0, ch);
          transport->dma_plane()->rearm_rx();
          const int before = rx_count.load();
          std::this_thread::sleep_for(std::chrono::milliseconds(400));
          logger->info("HalBe: rx scan ch={} got={}", ch,
                       rx_count.load() - before);
        }
      }
      rx_stop.store(true);
      if (rx.joinable())
        rx.join();
      logger->info("HalBe: rxq0 2 s probe got {} buffers (wifi {} ppdu {}) "
                   "first=0x{:08x} (idx=0x{:08x} "
                   "rpq=0x{:08x} hisr0=0x{:08x} halt_c2h=0x{:08x} "
                   "udm0=0x{:08x} udm1=0x{:08x} pc=0x{:08x})",
                   rx_count.load(), wifi_count.load(), ppdu_count.load(),
                   wifi_first.load(),
                   transport->mmio_read<uint32_t>(0xB160),
                   transport->mmio_read<uint32_t>(0xB164),
                   transport->mmio_read<uint32_t>(0x1A4),
                   transport->mmio_read<uint32_t>(0x16C),
                   transport->mmio_read<uint32_t>(0x1F0),
                   transport->mmio_read<uint32_t>(0x1F4),
                   transport->mmio_read<uint32_t>(0x3FC));
      if (std::getenv("BE_MAC_LOOPBACK") != nullptr) {
        uint32_t lb = transport->mmio_read<uint32_t>(0x11020);
        lb |= 1u;
        if (std::getenv("BE_MAC_LOOPBACK_STS") != nullptr)
          lb |= 0x20002800u; /* STS_EN | PLCP_DLY=0x28 */
        transport->mmio_write<uint32_t>(0x11020, lb);
        logger->info("HalBe: mac loopback on reg=0x{:08x}",
                     transport->mmio_read<uint32_t>(0x11020));
      }
      if (std::getenv("BE_TX_BEACON") != nullptr) {
        const uint8_t sa[6] = {0xac, 0x36, 0x1b, 0xf8, 0xef, 0xfd};
        hal.port_init_adhoc();
        if (std::getenv("BE_VIF") != nullptr) {
          std::string verr;
          const bool vok = hal.vif_init(*transport, sa, sa, &verr);
          logger->info("HalBe: vif_init ok={} err={}", vok, verr);
        }
        uint8_t beacon[128];
        std::memset(beacon, 0, sizeof(beacon));
        beacon[0] = 0x80;
        std::memset(beacon + 4, 0xff, 6);
        std::memcpy(beacon + 10, sa, 6);
        std::memcpy(beacon + 16, sa, 6);
        beacon[32] = 100;  /* beacon interval 1024 TU */
        beacon[34] = 0x31; /* cap: ESS + short preamble */
        size_t n = 36;
        const char *ssid = "nekodrop-8922";
        beacon[n++] = 0x00;
        beacon[n++] = static_cast<uint8_t>(std::strlen(ssid));
        std::memcpy(beacon + n, ssid, std::strlen(ssid));
        n += std::strlen(ssid);
        beacon[n++] = 0x01;
        beacon[n++] = 4;
        beacon[n++] = 0x82;
        beacon[n++] = 0x84;
        beacon[n++] = 0x8b;
        beacon[n++] = 0x96;
        std::string terr;
        bool tok = true;
        const int beacon_frames =
            std::getenv("BE_BEACON_COUNT") ? std::atoi(std::getenv("BE_BEACON_COUNT")) : 8;
        for (int i = 0; i < beacon_frames && tok; ++i)
          tok = hal.tx_frame(*transport, 8, 0x12, beacon, n, 4, 0, false,
                             static_cast<uint16_t>(i), &terr);
        logger->info("HalBe: tx beacon ok={} n={} err={} ch8_idx=0x{:08x} "
                     "ch8_num=0x{:04x} idct=0x{:08x} ch0page=0x{:08x} "
                     "wppage=0x{:08x} pubinfo=0x{:08x} hci_fc=0x{:08x} "
                     "chpage=0x{:08x}",
                     tok, n, terr, transport->mmio_read<uint32_t>(0xB120),
                     transport->mmio_read<uint16_t>(0xB040),
                     transport->mmio_read<uint32_t>(0xB0BC),
                     transport->mmio_read<uint32_t>(0xB750),
                     transport->mmio_read<uint32_t>(0xB7AC),
                     transport->mmio_read<uint32_t>(0xB78C),
                     transport->mmio_read<uint32_t>(0xB700),
                     transport->mmio_read<uint32_t>(0xB704));
        if (std::getenv("BE_RX_AFTER_TX") != nullptr) {
          transport->dma_plane()->rearm_rx();
          std::atomic<int> n2{0};
          std::atomic<bool> stop2{false};
          std::atomic<uint32_t> f2{0};
          std::thread r2([&] {
            transport->rx_loop(
                0, 0,
                [&](const uint8_t *d, int len) {
                  if (n2.fetch_add(1) == 0 && d != nullptr) {
                    uint32_t v = 0;
                    std::memcpy(&v, d, 4);
                    f2.store(v);
                  }
                  (void)len;
                },
                [&] { return stop2.load(); });
          });
          std::this_thread::sleep_for(std::chrono::seconds(3));
          stop2.store(true);
          if (r2.joinable())
            r2.join();
          logger->info("HalBe: rx after tx got {} first=0x{:08x} idx=0x{} "
                       "rpq=0x{:08x}",
                       n2.load(), f2.load(),
                       transport->mmio_read<uint32_t>(0xB160),
                       transport->mmio_read<uint32_t>(0xB164));
        }
      }
    }
    if (init_ok)
      logger->info("HalBe: haxi 0x{:08x} rxidx 0x{:08x} rxdesa 0x{:08x}",
                   transport->mmio_read<uint32_t>(0xB000),
                   transport->mmio_read<uint32_t>(0xB160),
                   transport->mmio_read<uint32_t>(0xB300));
    if (init_ok)
      logger->info("HalBe: post-init state halt_c2h=0x{:08x} hisr0=0x{:08x} "
                   "pc=0x{:08x} boot_dbg=0x{:08x} rcr=0x{:08x} fltr=0x{:08x}",
                   transport->mmio_read<uint32_t>(0x16C),
                   transport->mmio_read<uint32_t>(0x1A4),
                   transport->mmio_read<uint32_t>(0x3FC),
                   transport->mmio_read<uint32_t>(0x78F0),
                   transport->mmio_read<uint32_t>(0x11400),
                   transport->mmio_read<uint32_t>(0x11420));
  } catch (const std::exception &e) {
    ferr = std::string("exception: ") + e.what();
  }
  const uint8_t st = hal.fwdl_status();
  const uint32_t wfw = hal.wcpu_fw_ctrl();
  logger->info("HalBe: fwdl state halt_c2h=0x{:08x} hisr0=0x{:08x} "
               "pc=0x{:08x} boot_dbg=0x{:08x}",
               transport->mmio_read<uint32_t>(0x16C),
               transport->mmio_read<uint32_t>(0x1A4),
               transport->mmio_read<uint32_t>(0x3FC),
               transport->mmio_read<uint32_t>(0x78F0));
  const bool ok3 = hci_ok && pci_ok && cpu_ok && fw_ok && (!want_macinit || init_ok);
  logger->info("FWDL (BE): hci={} pci={} cpu={} download={} mac={} status={} "
               "WCPU_FW_CTRL=0x{:08x} suite cut {} part {} sections {} err={}",
               hci_ok, pci_ok, cpu_ok, fw_ok, init_ok, static_cast<int>(st), wfw,
               static_cast<int>(suite->cut), suite->part_size,
               suite->sections.size(), ferr);
  devourer::Ev(logger->events(), "be.fwdl")
      .f("ok", ok3)
      .f("hci", hci_ok)
      .f("pci_dma", pci_ok)
      .f("cpu_on", cpu_ok)
      .f("download", fw_ok)
      .f("mac_init", init_ok)
      .f("status", static_cast<int>(st))
      .hexf("wcpu_fw_ctrl", wfw, 8)
      .f("cut", static_cast<int>(suite->cut))
      .f("why", ferr.c_str());
  return ok3 ? 0 : 1;
}


