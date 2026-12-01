#include "be/RtlBeDevice.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <span>
#include <string>
#include <thread>

#include "PcieTransport.h"
#include "RxPacket.h"
#include "be/FwImage.h"

namespace {

constexpr uint32_t kRxdShortLen = 24;

uint32_t rd32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

/* BE short RX descriptor: dword0 [payload_len:14][shift:2][drv_info:2]
 * [hdr_cnv:2][phy_rpt:2][rpkt_type:6]. Kernel rtw89_core_query_rxdesc_v2.
 * When a PHY report follows the RXD (phy_rpt field non-zero) its dword0
 * carries the 12-bit RSSI (BE_RXD_PHY_RSSI); rtw8922a_phy_rpt_to_rssi turns
 * it into dBm as (rssi >> 2) - 110, which is the raw-110 convention of
 * RxAttributes::rssi, so rssi_raw = rssi >> 2 is reported. 0 when absent. */
bool parse_be_rx(const uint8_t *buf, size_t buflen, const uint8_t *&payload,
                 uint32_t &payload_len, uint32_t &rpkt_type, uint16_t &rate,
                 uint8_t &bw, uint32_t &tsfl, uint8_t &rssi_raw) {
  if (buf == nullptr || buflen < 4 + kRxdShortLen)
    return false;
  const uint32_t wsize = rd32(buf) & 0x3FFFu;
  const uint32_t d0 = rd32(buf + 4);
  payload_len = d0 & 0x3FFFu;
  const uint32_t shift = (d0 >> 14) & 0x3u;
  const uint32_t drv = (d0 >> 18) & 0x3u;
  const uint32_t hdr = (d0 >> 20) & 0x3u;
  const uint32_t phy = (d0 >> 22) & 0x3u;
  rpkt_type = (d0 >> 24) & 0x3Fu;
  if (payload_len == 0)
    return false;
  /* The hardware's wsize covers RXBD + short RXD + optional header
   * conversion + payload.  On this part the header-conversion sizes in
   * dword0 are not reliable (a 16-byte conversion block appears with
   * hdr_cnv=0), but wsize - payload_len is exact and matches the kernel's
   * data_offset + rxd_len + shift/drv/phy/hdr sum.  Use it directly. */
  if (wsize < payload_len)
    return false;
  const size_t off = wsize - payload_len;
  if (off < 4 || off + payload_len > buflen)
    return false;
  const uint32_t d1 = rd32(buf + 8);
  rate = static_cast<uint16_t>((d1 >> 16) & 0x1FFu);
  bw = static_cast<uint8_t>((d1 >> 30) & 0x3u);
  tsfl = rd32(buf + 4 + kRxdShortLen - 4);
  /* PHY report: 8 bytes (phy_rpt_size << 3) right after the short RXD. */
  rssi_raw = 0;
  if (phy) {
    const size_t rpt = 4 + kRxdShortLen;
    if (rpt + 8 <= buflen) {
      const uint32_t p0 = rd32(buf + rpt);
      const uint32_t rssi = p0 & 0xFFFu;
      if (rssi > 1 && (rssi >> 2) <= 110)
        rssi_raw = static_cast<uint8_t>(rssi >> 2);
    }
  }
  payload = buf + off;
  return true;
}

/* PPDU status report (rpkt_type 1): the first 8 bytes of the payload are the
 * phy-status header (rtw89_phy_sts_hdr).  w1 carries RSSI_A..D, one byte
 * each, in the chip's raw unit; rtw89 reports (raw >> 1) - 110 dBm
 * (RTW89_RSSI_RAW_TO_DBM with RSSI_FACTOR 1), so raw >> 1 is the value
 * RxAttributes::rssi wants.  Returns false when the report is too short. */
bool parse_be_ppdu_rssi(const uint8_t *payload, uint32_t payload_len,
                        uint8_t &rssi_raw, uint8_t &ie_map) {
  if (payload == nullptr || payload_len < 8)
    return false;
  const uint32_t w0 = rd32(payload), w1 = rd32(payload + 4);
  /* VALID (w0 bit 7) is clear on this part's reports; the kernel accepts
   * reports regardless in monitor mode (rtw89_core_rx_parse_phy_sts), and
   * the per-path RSSI bytes are populated, so go by those. */
  ie_map = static_cast<uint8_t>(w0 & 0x1Fu);
  const uint32_t a = w1 & 0xFFu, b = (w1 >> 8) & 0xFFu;
  const uint32_t best = a > b ? a : b;
  if (best <= 1)
    return false;
  rssi_raw = static_cast<uint8_t>(best >> 1);
  return true;
}

void set_env(const char *name, const char *value) {
  _putenv_s(name, value);
}

} // namespace

RtlBeDevice::RtlBeDevice(RtlAdapter adapter,
                         std::shared_ptr<devourer::PcieTransport> transport,
                         Logger_t logger, devourer::DeviceConfig cfg)
    : _adapter(std::move(adapter)), _transport(std::move(transport)),
      _logger(std::move(logger)), _hal(_adapter, _logger, be::BeVariant::B8922A) {
  (void)cfg;
  /* The BE2 probe stage proved this exact configuration on hardware. Until
   * those knobs are folded into HalBe::Config, pin them for the daemon. */
  set_env("BE_FORCE_PWR_SEQ", "1");
  set_env("BE_BB_KEEP_SEC", "1");
  set_env("BE_BB_NO_WAIT", "1");
  set_env("BE_BB_POSTINIT_AFTER", "1");
  set_env("BE_ENABLE_BB_RF", "1");
  set_env("BE_BB_REG_EARLY", "1");
  set_env("BE_DLE_DLFW", "1");
  set_env("BE_DLE_ONCE", "1");
  set_env("BE_PUB_CFG", "1");
  set_env("BE_H2C_PREC", "256");
  set_env("BE_KEEP_CH12", "1");
  set_env("BE_BB", "1");
  set_env("BE_BB_DATA_DESC", "1");
  set_env("BE_BB_UNPACED", "1");
  set_env("BE_BB_DRAIN_MS", "120");
  set_env("BE_WLAN_TX_MS", "2000");
}

RtlBeDevice::~RtlBeDevice() { _rx_stop.store(true); }

bool RtlBeDevice::load_firmware(std::string *err) {
  std::vector<std::string> candidates;
  if (const char *p = std::getenv("NEKODROP_8922_FW"))
    candidates.push_back(p);
  candidates.push_back("D:\\nekodrop\\fw-cache\\rtw8922a_fw.bin");
  candidates.push_back("D:\\nekodrop\\nekodrop\\third_party\\linux-firmware-rtl8922a\\rtw8922a_fw.bin");
  candidates.push_back("rtw8922a_fw.bin");
  candidates.push_back("third_party\\linux-firmware-rtl8922a\\rtw8922a_fw.bin");
  for (const auto &path : candidates) {
    std::ifstream f(path, std::ios::binary);
    if (!f)
      continue;
    _fw_bytes.assign(std::istreambuf_iterator<char>(f),
                     std::istreambuf_iterator<char>());
    if (!_fw_bytes.empty()) {
      _logger->info("RtlBeDevice: firmware {} ({} bytes)", path,
                    _fw_bytes.size());
      break;
    }
  }
  if (_fw_bytes.empty()) {
    if (err)
      *err = "rtw8922a_fw.bin not found";
    return false;
  }
  if (!be::FwImage::parse(_fw_bytes, &_img, err))
    return false;
  const be::FwSuite *suite = _img.find(0, be::kFwTypeNormal);
  if (suite == nullptr) {
    if (err)
      *err = "no cut-0 normal suite";
    return false;
  }
  _suite = *suite;
  _have_suite = true;
  _logger->info("RtlBeDevice: suite cut={} type={} bb={}({}) bbreg={}({}) "
                "radioA={}({}) radioB={}({}) nctl={}({}) gain={}({})",
                _suite.cut, _suite.type, _img.has_bbmcu(),
                _img.bbmcu().size(), _img.has_bbreg(), _img.bbreg().size(),
                _img.has_radio_a(), _img.radio_a().size(),
                _img.has_radio_b(), _img.radio_b().size(),
                _img.has_rf_nctl(), _img.rf_nctl().size(),
                _img.has_bb_gain(), _img.bb_gain().size());
  return true;
}

bool RtlBeDevice::bring_up() {
  std::string err;
  if (!load_firmware(&err)) {
    _logger->error("RtlBeDevice: load firmware: {}", err);
    return false;
  }

  if (!_hal.power_on()) {
    _logger->error("RtlBeDevice: power_on failed");
    return false;
  }
  if (!_hal.hci_func_en()) {
    _logger->error("RtlBeDevice: hci_func_en failed");
    return false;
  }
  _hal.dle_init_dlfw();
  _hal.pci_dma_pre_init();
  _transport->hci_setup();
  _hal.pci_dma_arm();

  /* First pass: WLAN suite only, exactly rtw89's probe-time download. */
  if (!_hal.fwdl_cpu_on(false) ||
      !_hal.fwdl_run(*_transport, _fw_bytes, _suite, &err, nullptr,
                     _img.has_bbreg() ? &_img.bbreg() : nullptr)) {
    _logger->error("RtlBeDevice: first WLAN FWDL failed: {}", err);
    return false;
  }
  _hal.cpu_disable();
  _hal.power_on();
  _hal.bb_preinit();
  _transport->hci_setup();
  _hal.pci_dma_pre_init();
  _hal.pci_dma_arm();

  /* Second pass: WLAN again followed by BBMCU0 and BB_REG. */
  if (!_hal.fwdl_cpu_on(true) ||
      !_hal.fwdl_run(*_transport, _fw_bytes, _suite, &err,
                     _img.has_bbmcu() ? &_img.bbmcu() : nullptr,
                     _img.has_bbreg() ? &_img.bbreg() : nullptr)) {
    _logger->error("RtlBeDevice: second FWDL failed: {}", err);
    return false;
  }

  const bool mac_ok =
      _hal.sys_init() && _hal.dle_init_scc() && _hal.preload_init() &&
      _hal.hfc_init_scc() && _hal.sta_sch_init() && _hal.mpdu_proc_init() &&
      _hal.sec_eng_init() && _hal.txpktctrl_init() && _hal.mlo_init() &&
      _hal.scheduler_init() && _hal.addr_cam_init() && _hal.rx_fltr_init() &&
      _hal.nav_ctrl_init() && _hal.spatial_reuse_init() && _hal.tmac_init() &&
      _hal.trxptcl_init() && _hal.rmac_init() && _hal.resp_pktctl_init() &&
      _hal.cmac_com_init() && _hal.ptcl_init() && _hal.cmac_dma_init() &&
      _hal.set_host_rpr() && _hal.pci_mac_post_init();
  if (!mac_ok) {
    _logger->error("RtlBeDevice: mac_init step failed");
    return false;
  }
  _hal.bb_postinit();
  if (_img.has_bbreg())
    _hal.bb_reg_apply(_img.bbreg());
  _hal.rfk_pll_init();
  if (_img.has_rf_nctl()) {
    _hal.nctl_preinit();
    _hal.bb_reg_apply(_img.rf_nctl());
  }
  if (_img.has_radio_a())
    _hal.rf_reg_apply(0, _img.radio_a());
  if (_img.has_radio_b())
    _hal.rf_reg_apply(1, _img.radio_b());

  const uint8_t band = _channel.Channel > 14 ? 1 : 0;
  _hal.set_channel_20m(band, _channel.Channel);

  /* rtw8922a_ctrl_rx_path_tmac: both RF paths into the RX sum (RF_PATH_AB). */
  {
    const uint32_t ant = _adapter.rtw_read32_wide(0x26B54u);
    _adapter.rtw_write32_wide(0x26B54u, (ant & ~0xFu) | 0x3u);
    const uint32_t inv = _adapter.rtw_read32_wide(0x26B50u);
    _adapter.rtw_write32_wide(0x26B50u, (inv & ~(0xFu << 14)) | (0x3u << 14));
  }

  _hal.read_efuse_mac(_mac, nullptr);
  if (std::all_of(_mac, _mac + 6, [](uint8_t v) { return v == 0 || v == 0xFF; }))
    _mac[5] = 0xFD;

  if (!_hal.vif_init(*_transport, _mac, _mac, &err))
    _logger->warn("RtlBeDevice: vif_init: {}", err);

  /* Monitor receive path: accept every frame type, sniffer on, RCR channel on. */
  _transport->mmio_write<uint32_t>(0x11424u, 0xFFFFu);
  _transport->mmio_write<uint32_t>(0x11428u, 0xFFFFu);
  _transport->mmio_write<uint32_t>(0x1142Cu, 0xFFFFu);
  _transport->mmio_write<uint32_t>(
      0x11420u, _transport->mmio_read<uint32_t>(0x11420u) | 1u);
  _transport->mmio_write<uint32_t>(
      0x11400u, _transport->mmio_read<uint32_t>(0x11400u) | 1u);
  /* FWD=3 in R_BE_HW_PPDU_STATUS is required for the RX DMA path; with it
   * cleared even real frames disappear. PPDU_STATUS itself can be disabled
   * with BE_NO_PPDU=1 for diagnostics. */
  if (!std::getenv("BE_NO_PPDU")) {
    _transport->mmio_write<uint32_t>(
        0x9C30u, (_transport->mmio_read<uint32_t>(0x9C30u) & ~0xFFu) | 0x3u);
    _transport->mmio_write<uint32_t>(0x11440u, 0x6Du);
  } else {
    _transport->mmio_write<uint32_t>(
        0x9C30u, _transport->mmio_read<uint32_t>(0x9C30u) & ~0xFFu);
    _transport->mmio_write<uint32_t>(0x11440u, 0u);
  }
  rearm_rx();
  _logger->info("RtlBeDevice: bring-up done, monitor ch={} mac={:02x}:{:02x}:"
                "{:02x}:{:02x}:{:02x}:{:02x}",
                _channel.Channel, _mac[0], _mac[1], _mac[2], _mac[3], _mac[4],
                _mac[5]);
  _ready = true;
  return true;
}

void RtlBeDevice::rearm_rx() {
  if (_transport && _transport->dma_plane())
    _transport->dma_plane()->rearm_rx();
}

void RtlBeDevice::InitWrite(SelectedChannel channel) {
  _channel = channel;
  if (_channel.ChannelWidth != CHANNEL_WIDTH_20)
    _channel.ChannelWidth = CHANNEL_WIDTH_20;
  if (_ready)
    return;
  if (!bring_up())
    _logger->error("RtlBeDevice: bring-up failed");
}

void RtlBeDevice::Init(Action_ParsedRadioPacket packetProcessor,
                       SelectedChannel channel) {
  InitWrite(channel);
  StartRxLoop(std::move(packetProcessor));
}

void RtlBeDevice::StartRxLoop(Action_ParsedRadioPacket packetProcessor) {
  if (!_ready || !_transport->dma_plane()) {
    _logger->error("RtlBeDevice: StartRxLoop before InitWrite");
    return;
  }
  _rx_stop.store(false);
  _transport->dma_plane()->rx_loop(
      [&](const uint8_t *buf, int len) {
        const uint8_t *payload = nullptr;
        uint32_t payload_len = 0, rpkt_type = 0, tsfl = 0;
        uint16_t rate = 0;
        uint8_t bw = 0, rssi_raw = 0;
        if (!parse_be_rx(buf, static_cast<size_t>(len), payload, payload_len,
                         rpkt_type, rate, bw, tsfl, rssi_raw))
          return;
        if (rpkt_type != 0) { /* 0 = WIFI; 1 = PPDU status, 10 = C2H */
          if (rpkt_type == 1) {
            const uint64_t p = _rx_ppdu.fetch_add(1) + 1;
            uint8_t pr = 0, ie = 0;
            if (parse_be_ppdu_rssi(payload, payload_len, pr, ie)) {
              _last_rssi.store(pr, std::memory_order_relaxed);
              _last_rssi_ie.store(ie, std::memory_order_relaxed);
            }
            if (p <= 4) {
              char line[160];
              int pos = std::snprintf(line, sizeof(line), "rx ppdu #%llu len=%u rssi_raw=%u ie=%u head=",
                                      static_cast<unsigned long long>(p), payload_len, pr, ie);
              for (uint32_t i = 0; i + 4 <= std::min<uint32_t>(payload_len, 32) && pos < 150; i += 4)
                pos += std::snprintf(line + pos, sizeof(line) - pos, "%08x ", rd32(payload + i));
              _logger->warn("RtlBeDevice: {}", line);
            }
          } else if (rpkt_type == 10) {
            const uint64_t c = _rx_c2h.fetch_add(1) + 1;
            if (c <= 10 || c % 500 == 0) {
              uint32_t w0 = 0, w1 = 0;
              if (payload_len >= 4)
                std::memcpy(&w0, payload, 4);
              if (payload_len >= 8)
                std::memcpy(&w1, payload + 4, 4);
              _logger->warn("RtlBeDevice: rx c2h #{} len={} w0=0x{:08x} "
                            "w1=0x{:08x}",
                            c, payload_len, w0, w1);
            }
          }
          return;
        }
        const uint64_t n = _rx_frames.fetch_add(1) + 1;
        /* The PHY report carries no RSSI on this part (phy_rpt_size 0); the
         * PPDU status report that precedes the frame does. */
        if (!rssi_raw)
          rssi_raw = _last_rssi.load(std::memory_order_relaxed);
        if (n <= 10 || n % 500 == 0)
          _logger->warn("RtlBeDevice: rx wifi #{} len={} rate=0x{:x} bw={} rssi={}",
                        n, payload_len, rate, bw, static_cast<int>(rssi_raw) - 110);
        Packet pkt;
        pkt.RxAtrib.pkt_len = static_cast<uint16_t>(payload_len);
        pkt.RxAtrib.data_rate = rate;
        pkt.RxAtrib.bw = bw;
        pkt.RxAtrib.tsfl = tsfl;
        pkt.RxAtrib.rssi[0] = rssi_raw;
        pkt.RxAtrib.rssi[1] = rssi_raw;
        pkt.RxAtrib.fcs_present = true; /* BE MAC keeps the FCS appended */
        pkt.RxAtrib.crc_err = false;
        pkt.Data = std::span<uint8_t>(
            const_cast<uint8_t *>(payload), payload_len);
        packetProcessor(pkt);
      },
      [&] { return _rx_stop.load(); });
}

void RtlBeDevice::SetMonitorChannel(SelectedChannel channel) {
  _channel = channel;
  if (_channel.ChannelWidth != CHANNEL_WIDTH_20)
    _channel.ChannelWidth = CHANNEL_WIDTH_20;
  if (!_ready)
    return;
  const uint8_t band = _channel.Channel > 14 ? 1 : 0;
  _hal.set_channel_20m(band, _channel.Channel);
  _transport->mmio_write<uint32_t>(
      0x11420u, _transport->mmio_read<uint32_t>(0x11420u) | 1u);
  rearm_rx();
}

bool RtlBeDevice::SetStationIdentity(const devourer::MacAddr &own,
                                     const devourer::MacAddr &bssid) {
  if (!_ready || !_transport)
    return false;
  _logger->warn("RtlBeDevice: SetStationIdentity own={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                own.bytes[0], own.bytes[1], own.bytes[2], own.bytes[3],
                own.bytes[4], own.bytes[5]);
  return _hal.set_station_identity(*_transport, own.data(), bssid.data());
}

bool RtlBeDevice::send_packet(const uint8_t *packet, size_t length) {
  static int tx_calls = 0;
  ++tx_calls;
  if (tx_calls <= 3 || tx_calls % 200 == 0)
    _logger->warn("RtlBeDevice: tx call #{} len={} ready={}", tx_calls, length,
                  _ready);
  if (!_ready || packet == nullptr || length < 4)
    return false;
  size_t off = 0;
  if (packet[0] == 0 && packet[1] == 0) {
    const uint16_t rt_len =
        static_cast<uint16_t>(packet[2] | (packet[3] << 8));
    if (rt_len >= 4 && rt_len < length)
      off = rt_len;
  }
  if (off >= length)
    return false;
  std::string err;
  /* 802.11 management (action/beacon) goes through the CH8 management ring;
   * data (mDNS and AirDrop traffic) belongs on the ACQ ring.  Sending data on
   * CH8/qsel 0x12 made the action frames visible but left every mDNS packet
   * off the air, so an iPhone never saw this PC. */
  static const bool tx_ch0 = std::getenv("BE_TX_CH0") != nullptr;
  const uint8_t fc = packet[off];
  const bool management = ((fc >> 2) & 0x3) == 0;
  const bool use_ch0 = tx_ch0 || !management;
  const bool ok =
      _hal.tx_frame(*_transport, use_ch0 ? 0 : 8,
                    use_ch0 ? 0 : 0x12,
                    packet + off, length - off, 4, 0,
                    true, _tx_seq++, &err);
  if (tx_calls <= 5 || tx_calls % 200 == 0)
    _logger->warn("RtlBeDevice: tx #{} off={} body={} ok={} err={}", tx_calls,
                  off, length - off, ok, err);
  if (!ok)
    _logger->warn("RtlBeDevice: tx_frame failed: {}", err);
  return ok;
}
