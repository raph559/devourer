#pragma once

/* HalBe — the MAC bring-up plane of the BE generation (RTL8922A), hand-ported
 * from the rtw89 kernel driver. Scope for this port: identity, the SYS power
 * sequence (rtw8922a_pwr_on_func), the HCI/HAXI handshake inside it, the
 * DMAC/CMAC enables that close it, the DMAC pre-enable that precedes FWDL,
 * and the efuse MAC window.
 *
 * It is deliberately NOT the full HAL: the BB/RF tables (halbb/halrf) and the
 * BE TXWI/RXWD descriptor formats are later phases (see docs/RTL8922AE.md).
 * What is here is what a staged probe can verify on hardware, one layer at a
 * time, exactly like HalKestrel's power_on/read_efuse pair. */

#include <cstdint>
#include <string>
#include <vector>

#include "BeChip.h"
#include "RtlAdapter.h"
#include "logger.h"

namespace devourer {
class PcieTransport;
} /* namespace devourer */

namespace be {

struct FwSuite;

class HalBe {
public:
  HalBe(RtlAdapter &device, Logger_t logger, BeVariant variant);

  BeVariant variant() const { return _variant; }

  /* R_BE_SYS_CHIPINFO (0x00FC). A diagnostic, not a dispatch key on this
   * generation — rtw89 identifies BE parts by PCI device id. */
  uint8_t read_chipinfo();

  /* The full rtw8922a_pwr_on_func sequence: SYS_PW_CTRL release and the
   * RDY_SYSPWR / APFN_ONMAC handshakes, AFE/LDO/pad power, the PCIe
   * HAXIDMA_IO + HCI_WLAN_IO enables, the XTAL_SI writes, then the DMAC and
   * CMAC function enables. Returns false at the first failing step; every
   * step it took is in steps(). */
  bool power_on();

  /* mac_be.c rtw89_mac_dmac_func_pre_en_be: set the HAXI DMA mode to
   * PCIE_NO_DATA_CPU, clear the TX DMA stop bits, set the DMAC address mode.
   * The BE analogue of the AX plane's dmac_pre_init, and a precondition of
   * FWDL. */
  bool dmac_func_pre_en();

  /* mac_be.c rtw89_mac_hci_func_en_be: HCI TX/RX DMA enable. */
  bool hci_func_en();

  /* XTAL_SI indirect write: addr/data/mask packed into R_BE_WLAN_XTAL_SI_CTRL
   * with the poll bit, then waited out (mac_be.c rtw89_mac_write_xtal_si_be). */
  bool xtal_si_write(uint8_t offset, uint8_t val, uint8_t mask);

  /* Enter (idle=false) or leave (idle=true) the efuse state: R_BE_WL_BT_PWR_CTRL
   * BT_DISN_EN clear makes the physical efuse map addressable at 0x3000-0x3FFF
   * and waits for R_BE_IC_PWR_STATE to report MAC_AX_SYS_ACT
   * (rtw89_cnv_efuse_state_be). */
  bool enter_efuse_state(bool idle);

  /* MAC address: 16-bit halves at 0x3104, as rtw8922a_read_efuse_mac_addr does.
   *
   * On this part 0x3104 is inside the efuse map window, so the read is tried
   * in the efuse state as well as in idle and the plausible one is kept: a
   * Realtek OUI (00:E0:4C / 00:00:00 is unprogrammed) or, failing that, a
   * value that is neither all-FF nor all-00. `chosen_efuse_state` reports
   * which read won (nullptr allowed). */
  bool read_efuse_mac(uint8_t out[6], bool *chosen_efuse_state = nullptr);

  /* The raw six bytes as read in each state, for the probe's evidence line. */
  bool read_efuse_mac_raw(bool in_efuse_state, uint8_t out[6]);

  /* Cut version, from the efuse ECV nibble at 0x17CA (rtw89_efuse_read_ecv_be).
   * The kernel's first read runs with the CAV default (no ISO toggles) and so
   * does this one; when that yields the unprogrammed nibble the read is retried
   * with the non-CAV toggles, because a cut-1 die is the case where the first
   * attempt is expected to come back blank. Both raw words are logged. */
  bool read_cut(uint8_t &cut);

  /* Read `len` bytes of the physical efuse map starting at `addr`, which must
   * be 4-byte aligned like the hardware demands. Enters and leaves the efuse
   * state around the read. `non_cav` applies the ISO toggles that
   * rtw89_enable_efuse_pwr_cut_ddv_be uses when the cut is known to be above
   * CAV; the first read on an unknown cut must try both (§read_cut). Exposed
   * so later phases (board data, calibration) can dump regions without
   * re-porting the protocol. */
  bool dump_efuse(uint32_t addr, uint32_t len, uint8_t *out,
                  bool non_cav = false);

  /* ---- FWDL (BE HAXI CH12) ----------------------------------------------
   * pci_dma_pre_init is rtw89_pci_ops_mac_pre_init_be minus the config-space
   * and SER/LTR extras: stop the AXI master, gate TX/RX DMA, clear every ring
   * index, wait the DMA engine idle, reset BDRAM, set the burst/tag mode,
   * leave only CH12 running, then reopen the AXI master.
   * fwdl_cpu_on is __rtw89_fw_download's prefix: disable the CPU, set the
   * FWDL enables, power the WCPU in download mode.
   * fwdl_run streams one suite: the (4096-byte aligned) header first, then
   * every section in part_size pieces, and waits for WCPU_FW_INIT_RDY. */
  /* Programs the QTA_DLFW DLE (H2C/C2H page pools) before any ring starts. */
  bool dle_init_dlfw();
  bool pci_dma_pre_init();
  /* Opens CH12 and the AXI master after the ring registers are programmed. */
  bool pci_dma_arm();
  bool fwdl_cpu_on(bool include_bb = false);
  /* rtw89_mac_disable_cpu_be(): pulse WCPU_EN with HOLD_AFTER_RESET and keep
   * only the run-environment bits of WCPU_FW_CTRL.  Exposed separately so the
   * two-stage bring-up can hold the CPU before touching the BB window. */
  void cpu_disable();
  /* rtw8922a_bb_preinit(): release the BBMCU0 platform reset, bring its SRAM
   * out of deep sleep and program its CR table (phy.h bbmcu window 0x30000). */
  bool bb_preinit();
  /* rtw8922a_bb_postinit(): release BBPLAT reset and mark BOOT_RDY0 after the
   * BBMCU firmware has been downloaded (kernel calls it via enable_bb_rf). */
  bool bb_postinit();
  void tx_path_init();
  /* rtw89_phy_init_bb_reg() on the firmware BB_REG element: the table's
   * addr[31:28]/[23:8] hold PHY branch/RFE/CV conditions; entries whose
   * condition nibble is 0 are unconditional {offset,value} writes to PHY. */
  bool bb_reg_apply(const std::vector<uint8_t> &element);
  /* Apply an RF_RADIO element (id 4/5) to `path` through the HWSI serial
   * interface: 8-byte {addr32, data32}; addr 0xfe is a 50 ms delay. */
  bool rf_reg_apply(uint8_t path, const std::vector<uint8_t> &element);
  /* phy_be.c rtw89_phy_preinit_rf_nctl_be(): RF/BB clock, IQK/DPK reset,
   * TXRFC and RX CFIR path. Must run before the RF_NCTL table. */
  bool nctl_preinit();
  /* rtw8922a_rfk_hw_init(): PLL/APBT/XTAL_PLL via WLAN XTAL SI. */
  bool rfk_pll_init();
  /* Reads a PHY register through the BB CR window; used to check whether the
   * vendor/BB firmware has left the PHY clock alive after a warm handoff. */
  uint32_t bb_phy_read(uint32_t addr);
  /* Minimal rtw8922a_set_channel() for a 20 MHz channel: MAC rfmod/band,
   * RF18 (RR_CFGCH) on both paths, and the async reset release. */
  bool set_channel_20m(uint8_t band, uint8_t channel, uint8_t width = 20,
                       uint8_t center = 0);
  bool fwdl_run(devourer::PcieTransport &transport,
                const std::vector<uint8_t> &file, const FwSuite &suite,
                std::string *err,
                const std::vector<uint8_t> *bbmcu = nullptr,
                const std::vector<uint8_t> *bbreg = nullptr);
  /* Raw WCPU_FW_CTRL word and its FWDL status nibble (mac_be fwdl_status_map). */
  uint32_t wcpu_fw_ctrl();
  uint8_t fwdl_status();

  /* rtw89_mac_init() tail after the firmware image is booting: sys_init_be()
   * (CMAC0 power/clock/function) and rtw89_pci_ops_mac_post_init_be(). */
  bool sys_init();
  bool pci_mac_post_init();

  /* QTA_DLFW -> QTA_SCC resource switch (rtw89_mac_dle_init(mode=SCC) +
   * rtw89_mac_hfc_init(reset=true, en=true, h2c_en=true)). */
  bool dle_init_scc();
  /* txpktctl preload window (10 x 52 entries for MAC0, min reserve 255). */
  bool preload_init();
  bool hfc_init_scc();
  /* rtw89_mac_dmac_init_be() tail after DLE/HFC: STA scheduler, MPDU
   * processor, security engine, txpktctrl MPDU-info queue, MLO table. */
  bool sta_sch_init();
  bool mpdu_proc_init();
  bool sec_eng_init();
  bool txpktctrl_init();
  bool mlo_init();
  /* cmac_init_be() first two sub-inits: scheduler CCA/NAV defaults and the
   * address CAM reset (search range 0x7f, CAM enabled). */
  bool scheduler_init();
  bool addr_cam_init();
  bool rx_fltr_init();
  bool nav_ctrl_init();
  bool spatial_reuse_init();
  bool tmac_init();
  bool trxptcl_init();
  bool rmac_init();
  bool resp_pktctl_init();
  bool cmac_com_init();
  bool ptcl_init();
  bool cmac_dma_init();
  bool set_host_rpr();
  /* Generic H2C over CH12: rtw89 core.c fwcmd v2 (24B desc) + 8B h2c header.
   * cat/class/func per rtw89_h2c_pkt_set_hdr; payload excludes both headers. */
  bool h2c_send(devourer::PcieTransport &transport, uint8_t cat, uint8_t cls,
                uint8_t func, const std::vector<uint8_t> &payload,
                std::string *err);
  /* One 802.11 MPDU over the PCIe WD-page path: 32B txwd body + 32B info +
   * 8B txwp + 8B txaddr info, frame in the same slot right after the page. */
  bool tx_frame(devourer::PcieTransport &transport, uint8_t ch_dma,
                uint8_t qsel, const uint8_t *frame, size_t len, uint16_t rate,
                uint8_t bw, bool no_ack, uint16_t seq, std::string *err);
  /* rtw89_mac_port_update() port 0 in ADHOC role: net type, no beaconing. */
  bool port_init_adhoc();
  /* rtw89_mac_vif_init() for one ADHOC interface: port, MACID0 unpause,
   * role, join info, address CAM, default CMAC/DMAC tables. */
  bool set_station_identity(devourer::PcieTransport &transport,
                            const uint8_t mac[6], const uint8_t bssid[6]);
  bool vif_init(devourer::PcieTransport &transport, const uint8_t mac[6],
                const uint8_t bssid[6], std::string *err);

  const std::vector<std::string> &steps() const { return _steps; }
  void clear_steps() { _steps.clear(); }

private:
  /* Read-modify-write helpers on the wide (32-bit address) plane. */
  uint32_t rd32(uint32_t addr);
  void wr32(uint32_t addr, uint32_t v);
  void set32(uint32_t addr, uint32_t bits);
  void clr32(uint32_t addr, uint32_t bits);
  void wr_field(uint32_t addr, uint32_t mask, uint32_t value);
  uint8_t rd8(uint32_t addr);
  void wr8(uint32_t addr, uint8_t v);
  /* Poll until (rd32(addr) & mask) == (want_set ? mask : 0), 1 ms / 3 s. */
  bool poll32(uint32_t addr, uint32_t mask, bool want_set, const char *what,
              uint32_t timeout_ms = 0);
  /* Poll until the masked field equals `want` (a value, not "all bits set"). */
  bool poll32_field(uint32_t addr, uint32_t mask, uint32_t want,
                    const char *what);
  void step(const std::string &s);

  RtlAdapter &_device;
  Logger_t _logger;
  BeVariant _variant;
  std::vector<std::string> _steps;
  /* CHIP_CAV == 0 in rtw89; unknown until the efuse ECV is read. */
  uint8_t _cut = 0;
  bool _cut_known = false;
  uint16_t _tx_seq = 0;
};

} /* namespace be */
