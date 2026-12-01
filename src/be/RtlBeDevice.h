#ifndef DEVOURER_BE_RTLBEDEVICE_H
#define DEVOURER_BE_RTLBEDEVICE_H

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "IRtlRadio.h"
#include "RtlAdapter.h"
#include "SelectedChannel.h"
#include "be/FwImage.h"
#include "be/HalBe.h"

namespace devourer {
class PcieTransport;
}

/* RTL8922AE (Wi-Fi 7, BE generation) over PCIe BAR2. The orchestration is the
 * sequence the be8922probe 'macinit' stage proved on hardware: two-stage WLAN
 * FWDL, BBMCU0 + BB_REG, mac_init, BB post-init, RF/BB channel, ADHOC vif. */
class RtlBeDevice final : public IRtlRadio {
public:
  RtlBeDevice(RtlAdapter adapter,
              std::shared_ptr<devourer::PcieTransport> transport,
              Logger_t logger, devourer::DeviceConfig cfg = {});
  ~RtlBeDevice() override;

  void Init(Action_ParsedRadioPacket packetProcessor,
            SelectedChannel channel) override;
  void InitWrite(SelectedChannel channel) override;
  void StartRxLoop(Action_ParsedRadioPacket packetProcessor) override;
  void StopRxLoop() override {
    _rx_stop = true;
    _logger->info("RtlBeDevice: rx stop frames={} ppdu={}", _rx_frames.load(),
                  _rx_ppdu.load());
  }
  void SetMonitorChannel(SelectedChannel channel) override;
  bool SetStationIdentity(const devourer::MacAddr &own,
                          const devourer::MacAddr &bssid) override;

  bool send_packet(const uint8_t *packet, size_t length) override;
  SelectedChannel GetSelectedChannel() override { return _channel; }
  void SetCcaMode(bool disabled) override { (void)disabled; }

private:
  bool load_firmware(std::string *err);
  bool bring_up();
  void rearm_rx();

  RtlAdapter _adapter;
  std::shared_ptr<devourer::PcieTransport> _transport;
  Logger_t _logger;
  be::HalBe _hal;
  std::vector<uint8_t> _fw_bytes;
  be::FwImage _img;
  be::FwSuite _suite;
  bool _have_suite = false;
  bool _ready = false;
  std::atomic<bool> _rx_stop{false};
  SelectedChannel _channel{6, 0, CHANNEL_WIDTH_20, 0};
  uint8_t _mac[6] = {0xac, 0x36, 0x1b, 0xf8, 0xef, 0xfd};
  uint16_t _tx_seq = 0;
  std::atomic<uint64_t> _rx_frames{0};
  std::atomic<uint64_t> _rx_ppdu{0};
  std::atomic<uint64_t> _rx_c2h{0};
  /* RSSI from the most recent PPDU status report (raw >> 1, i.e. dBm + 110),
   * applied to the WIFI frames that follow it; 0 = none seen. */
  std::atomic<uint8_t> _last_rssi{0};
  std::atomic<uint8_t> _last_rssi_ie{0};
};

#endif
