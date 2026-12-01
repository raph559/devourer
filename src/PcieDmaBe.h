#pragma once

/* PcieDmaBe 鈥?the HAXI frame plane of the BE generation (RTL8922AE).
 *
 * First slice: the CH12 "fwcmd" ring only. FWDL and H2C both travel through
 * that one ring, so the bring-up can prove the DMA engine and the CPU
 * handshake before any data ring exists. The data channels (CH0..CH11) and the
 * RXQ0/RPQ0 receive queues are later; tx_submit() accepts only hint 12 and
 * rx_loop() is a no-op until then.
 *
 * Register layout (rtw89 pci.h, rtw89_pci_ch_dma_addr_set_be):
 *   CH12 TXBD num/idx/desa at 0xB048 / 0xB130 / 0xB260 / 0xB264, 256 entries,
 *   8-byte descriptors {u16 len, u16 opt, u32 dma}, same shape as the AX plane.
 *   No BDRAM table on this part (bd_ram_table is NULL for RTL8922A), so the
 *   descriptor ring is host memory addressed by DESA_L/H directly.
 *
 * The slab is one ring plus one 2 KiB bounce slot per descriptor, so a command
 * is copied into a slot and described by a TXBD; the chip fetches it when the
 * host index is written. Completion is the hardware index catching up, polled. */

#include <cstdint>
#include <cstddef>

#include "PcieDmaPlane.h"
#include "logger.h"

namespace devourer {

class PcieTransport;

class PcieDmaBe final : public IPcieDmaPlane {
public:
  static constexpr uint32_t kEntries = 256;
  static constexpr uint32_t kSlotStride = 4096; /* 24 + 2044 max FWDL packet */
  static constexpr uint32_t kTxChFw = 12;
  static constexpr uint32_t kRxEntries = 8;   /* RXQ0 / RPQ0 ring, fits local PLE pool */
  static constexpr uint32_t kRxBuf = 12288; /* kernel uses 11480; round up */
  static constexpr uint32_t kDataEntries = 64; /* power-of-two BE CH8 ring */

  PcieDmaBe(PcieTransport &t, Logger_t logger);

  const char *name() const override { return "be-haxi"; }
  size_t slab_bytes() const override;
  /* HAXI carries the upper address bits in the BD option word and DESA_H,
   * but the BBMCU0 boot ROM ignores them, so keep the whole slab below 4 GiB
   * unless BE_HIGH_DMA says otherwise. */
  unsigned dma_address_bits() const override { return 64; }
  size_t low_slab_bytes() const override;
  std::vector<DmaQuiesceOp> quiesce_ops() const override;
  bool attach(const DmaSlab &slab) override;
  void setup_rings() override;
  int tx_submit(uint8_t hint, uint8_t *buf, size_t len, int timeout_ms) override;
  int tx_submit_wd_page(uint8_t hint, uint8_t *wd, size_t wd_len, uint8_t *frame,
                        size_t frame_len, int timeout_ms) override;
  void rx_loop(const std::function<void(const uint8_t *, int)> &on_data,
               const std::function<bool()> &should_stop) override;
  /* Host-side CH12 index back to zero after a stalled BBMCU transfer. */
  void reset_tx_ring();
  /* Re-seed RXQ0/RPQ0 host indices after MAC init reset them to 0. */
  void rearm_rx();
  uint16_t sync_tx_to_hw();
  /* Experimental BBMCU firmware channel (CH13). Shares the CH12 BD/slot
   * memory because WLAN FWDL and BB FWDL never run at the same time. */
  void setup_ch13();
  int tx_submit_ch13(uint8_t *buf, size_t len, int timeout_ms);
  void reset_ch13();

private:
  struct BdBuf {
    uint16_t len;
    uint16_t opt;
    uint32_t dma;
  };
  static_assert(sizeof(BdBuf) == 8, "BE TXBD is 8 bytes");

  PcieTransport &_t;
  Logger_t _logger;
  bool _attached = false;

  BdBuf *_bd = nullptr;
  uint64_t _bd_iova = 0;
  uint8_t *_slots = nullptr;
  uint64_t _slots_off = 0; /* offset of slot 0 inside the slab */
  DmaSlab _slab;           /* keeps the per-chunk IOVA list for the slots */

  struct TxRing {
    BdBuf *bd = nullptr;
    uint64_t bd_iova = 0;
    uint8_t *slots = nullptr;
    uint64_t slots_off = 0;
    uint16_t wp = 0;
    uint16_t pending = 0;
  };
  TxRing _ch0;
  TxRing _ch8;
  int submit_ring(TxRing &r, uint32_t num_reg, uint32_t idx_reg,
                  uint32_t desaL_reg, uint8_t *buf, size_t len,
                  int timeout_ms);

  uint16_t _wp = 0;   /* host write index */
  uint16_t _pending = 0;
  uint16_t _wp13 = 0; /* host write index for BBMCU CH13 */

  struct RxBd {
    uint32_t lo;
    uint32_t hi;
  };
  RxBd *_rxbd = nullptr;
  uint8_t *_rxbuf = nullptr;
  uint64_t _rxbd_iova = 0;
  uint64_t _rxbuf_iova = 0;
  uint16_t _rx_host = 0; /* host-consumed index */
  RxBd *_rpbd = nullptr;
  uint64_t _rpbd_iova = 0;
  uint8_t *_rpbuf = nullptr;
  uint64_t _rpbuf_iova = 0;
  uint16_t _rp_host = 0; /* host-consumed RPQ0 index (C2H/TX reports) */
};

} /* namespace devourer */
