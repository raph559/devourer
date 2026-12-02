#include "PcieDmaAx.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "PcieDmaAxDesc.h"
#include "PcieDmaUtil.h"
#include "PcieTransport.h"
#include "kestrel/FrameParserKestrel.h"
#include "kestrel/MacRegAx.h"

namespace devourer {

namespace {

constexpr uint32_t IDX_MASK = 0xFFF;
constexpr uint32_t BD_SZ = 8;

/* ---- 8852C HAXI ring registers (vendor _pcie_8852c.c get_txbd/rxbd_reg;
 * rtw89 rtw89_pci_ch_dma_addr_set_v1). num/idx are shared with the 8852A/B
 * layout except CH10/11; bdram/desa are the _V1 bank. ---- */
struct TxChRegs {
  uint16_t num, idx, bdram, desa_l;
  uint8_t bd_start, bd_max, bd_min; /* BDRAM table (rtw89_bd_ram_table_dual) */
};
constexpr TxChRegs kTxCh[PcieDmaAx::kTxChannels] = {
    {0x1024, 0x1058, 0x1300, 0x1230, 0, 5, 2},   /* ACH0 */
    {0x1026, 0x105C, 0x1304, 0x1238, 5, 5, 2},   /* ACH1 */
    {0x1028, 0x1060, 0x1308, 0x1240, 10, 5, 2},  /* ACH2 */
    {0x102A, 0x1064, 0x130C, 0x1248, 15, 5, 2},  /* ACH3 */
    {0x102C, 0x1068, 0x1310, 0x1250, 20, 5, 2},  /* ACH4 */
    {0x102E, 0x106C, 0x1314, 0x1258, 25, 5, 2},  /* ACH5 */
    {0x1030, 0x1070, 0x1318, 0x1260, 30, 5, 2},  /* ACH6 */
    {0x1032, 0x1074, 0x131C, 0x1268, 35, 5, 2},  /* ACH7 */
    {0x1034, 0x1078, 0x1320, 0x1270, 40, 5, 1},  /* CH8  B0MG */
    {0x1036, 0x107C, 0x1324, 0x1278, 45, 5, 1},  /* CH9  B0HI */
    {0x1438, 0x11D0, 0x1420, 0x1458, 50, 5, 1},  /* CH10 B1MG */
    {0x143A, 0x11D4, 0x1424, 0x1460, 55, 5, 1},  /* CH11 B1HI */
    {0x1038, 0x1080, 0x1328, 0x1280, 60, 4, 1},  /* CH12 FWCMD */
};
/* ---- 8852B non-V1 PCIe ring registers (rtw89 rtw8852be.c / pci.h).
 * Inactive channels (ACH4-7, CH10-11) are left zeroed and skipped. ---- */
constexpr TxChRegs kTxCh8852B[PcieDmaAx::kTxChannels] = {
    {0x1024, 0x1058, 0x1200, 0x1110, 0, 5, 2},   /* ACH0 */
    {0x1026, 0x105C, 0x1204, 0x1118, 5, 5, 2},   /* ACH1 */
    {0x1028, 0x1060, 0x1208, 0x1120, 10, 5, 2},  /* ACH2 */
    {0x102A, 0x1064, 0x120C, 0x1128, 15, 5, 2},  /* ACH3 */
    {}, {}, {}, {},                              /* ACH4..7 disabled */
    {0x1034, 0x1078, 0x1220, 0x1150, 20, 4, 1},  /* CH8  B0MG */
    {0x1036, 0x107C, 0x1224, 0x1158, 24, 4, 1},  /* CH9  B0HI */
    {}, {},                                      /* CH10..11 disabled */
    {0x1038, 0x1080, 0x1228, 0x1160, 28, 4, 1},  /* CH12 FWCMD */
};
constexpr uint16_t R_RXQ_NUM = 0x1210, R_RXQ_IDX = 0x1218, R_RXQ_DESA_L = 0x1220;
constexpr uint16_t R_RPQ_NUM = 0x1212, R_RPQ_IDX = 0x121C, R_RPQ_DESA_L = 0x1228;
constexpr uint16_t R_RXQ_NUM_V0 = 0x1020, R_RXQ_IDX_V0 = 0x1050,
                   R_RXQ_DESA_L_V0 = 0x1100;
constexpr uint16_t R_RPQ_NUM_V0 = 0x1022, R_RPQ_IDX_V0 = 0x1054,
                   R_RPQ_DESA_L_V0 = 0x1108;
/* Interrupt masks this plane could enable (unused: polling). */
constexpr uint16_t R_AX_HAXI_HIMR00 = 0x10B0;
constexpr uint16_t R_AX_PCIE_HIMR00_V1 = 0x30B0;
constexpr uint16_t R_AX_PCIE_HIMR10 = 0x13B0;

/* TXBD / addr_info / rxbd_info / RPP field encodings (rtw89 pci.h). */
constexpr uint16_t TXBD_OPTION_LS = 1u << 14;
constexpr uint16_t TXWP_VALID = 1u << 15;
constexpr uint32_t ADDR_INFO_NR_MAX = 10;        /* RTW89_TXADDR_INFO_NR_V1 */
constexpr uint32_t ADDR_INFO_LEN_MAX = 2044;     /* TXADDR_INFO_LENTHG_V1_MAX */
constexpr uint32_t ADDR_INFO_SZ = pcie_ax::kAddrInfoBytes;
constexpr uint32_t ADDR_INFO_V0_SZ = pcie_ax::kAddrInfoBytesV0;
constexpr uint32_t WP_INFO_SZ = 8;
constexpr uint32_t RXBD_INFO_FS = 1u << 15;
constexpr uint32_t RXBD_INFO_LS = 1u << 14;
constexpr uint32_t RXBD_INFO_LEN_MSK = 0x3FFF;
constexpr uint32_t RPP_SEQ_SH = 16, RPP_SEQ_MSK = 0x7FFF;
constexpr uint32_t RPP_STATUS_SH = 13, RPP_STATUS_MSK = 0x7;

/* wd_body dword0/1 bits the plane owns (txdesc.h AX_TXD_*). */
constexpr uint32_t WD_BODY0_WD_PAGE = 1u << 7;
constexpr uint32_t WD_BODY0_STF_MODE = 1u << 10; /* USB store-and-forward */
constexpr uint32_t WD_BODY0_WDINFO_EN = 1u << 22;
constexpr uint32_t WD_BODY1_ADDR_INFO_NUM_SH = 26;
constexpr uint32_t WD_BODY1_ADDR_INFO_NUM_MSK = 0x3F;
constexpr uint32_t WD_BODY_LEN_8852B = 24; /* 8852B wd_body_t */
constexpr uint32_t WD_BODY_LEN_V1 = 32;    /* 8852C wd_body_t_v1 */
constexpr uint32_t WD_INFO_LEN = 24;
constexpr uint16_t DRV_INFO_UNIT_8852B = 8;
constexpr uint16_t DRV_INFO_UNIT_8852C = 16;

constexpr size_t PAGE_SZ = pcie_dma::kPageSize;
using pcie_dma::page_align;
using pcie_dma::sleep_us;

inline uint32_t rd_le32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}
inline void wr_le32(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16);
  p[3] = static_cast<uint8_t>(v >> 24);
}
inline void wr_le16(uint8_t *p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}
using pcie_ax::addr_info_write;
using pcie_ax::addr_info_write_v0;
using pcie_ax::bd_write;

constexpr size_t RING_BYTES = PcieDmaAx::kBdLen * BD_SZ;

constexpr bool is_pow2(size_t v) { return v && (v & (v - 1)) == 0; }
static_assert(is_pow2(RING_BYTES) && is_pow2(PcieDmaAx::kRxBufStride) &&
                  is_pow2(PcieDmaAx::kRxBufStride8852B) &&
                  is_pow2(PcieDmaAx::kWdPageSize) &&
                  is_pow2(PcieDmaAx::kPayloadSize) &&
                  is_pow2(PcieDmaAx::kFwcmdSlotStride),
              "slab strides must be powers of two (chunk-boundary safety)");
static_assert(PcieDmaAx::kRxBufStride >= PcieDmaAx::kRxBufSize &&
                  PcieDmaAx::kRxBufStride8852B >= PcieDmaAx::kRxBufSize8852B &&
                  PcieDmaAx::kFwcmdSlotStride >= PcieDmaAx::kFwcmdSlotSize,
              "a stride must hold its object");

/* Slab layout offsets. Each area starts on a multiple of its power-of-two
 * stride, so no object straddles a chunk at least as large as that stride. */
struct Layout {
  size_t txbd, rxq_bd, rpq_bd, rxq_buf, rpq_buf, wd, payload, fwcmd, total;
};
Layout layout(uint32_t rx_stride) {
  size_t end = 0;
  auto area = [&end](size_t stride, size_t count) {
    const size_t align = stride > PAGE_SZ ? stride : PAGE_SZ;
    const size_t start = (end + align - 1) & ~(align - 1);
    end = start + stride * count;
    return start;
  };
  Layout l{};
  /* First, so that it gets the slab's lowest memory: see low_slab_bytes. */
  l.payload = area(PcieDmaAx::kPayloadSize, PcieDmaAx::kWdPages);
  l.txbd = area(RING_BYTES, PcieDmaAx::kTxChannels);
  l.rxq_bd = area(RING_BYTES, 1);
  l.rpq_bd = area(RING_BYTES, 1);
  l.rxq_buf = area(rx_stride, PcieDmaAx::kBdLen);
  l.rpq_buf = area(rx_stride, PcieDmaAx::kBdLen);
  l.wd = area(PcieDmaAx::kWdPageSize, PcieDmaAx::kWdPages);
  l.fwcmd = area(PcieDmaAx::kFwcmdSlotStride, PcieDmaAx::kBdLen);
  l.total = page_align(end);
  return l;
}

} /* namespace */

PcieDmaAx::PcieDmaAx(PcieTransport &t, Logger_t logger, int rx_poll_us,
                     bool quick_submit, bool is_8852b)
    : _t(t), _logger(std::move(logger)), _rx_poll_us(rx_poll_us),
      _quick_submit(quick_submit), _is_8852b(is_8852b) {
  static_assert(WD_BODY_LEN_V1 + WD_INFO_LEN + WP_INFO_SZ +
                        ADDR_INFO_NR_MAX * ADDR_INFO_SZ <=
                    kWdPageSize,
                "WD page overflow");
  static_assert(WD_BODY_LEN_8852B + WD_INFO_LEN + WP_INFO_SZ +
                        ADDR_INFO_V0_SZ <=
                    kWdPageSize,
                "8852B WD page overflow");
  static_assert(ADDR_INFO_NR_MAX * ADDR_INFO_LEN_MAX >= kPayloadSize,
                "payload bounce not addressable by addr_info");
}

size_t PcieDmaAx::slab_bytes() const { return layout(rx_buf_stride()).total; }

unsigned PcieDmaAx::dma_address_bits() const {
  return _is_8852b ? pcie_ax::kAddressBitsV0 : pcie_ax::kAddressBits;
}

/* The frame payloads (and on 8852B without a DAC-compatible root complex, the
 * entire slab) must stay below 4 GiB. */
size_t PcieDmaAx::low_slab_bytes() const {
  const Layout l = layout(rx_buf_stride());
  if (_is_8852b)
    return l.total;
  return l.payload + static_cast<size_t>(kPayloadSize) * kWdPages;
}

std::vector<DmaQuiesceOp> PcieDmaAx::quiesce_ops() const {
  /* HalKestrel::pcie_ctrl_dma_all(false), then the stop bit of every channel. */
  namespace r = kestrel::reg;
  if (_is_8852b) {
    return {
        {r::R_AX_PCIE_DMA_STOP1, r::B_AX_STOP_PCIEIO, true},
        {r::R_AX_PCIE_INIT_CFG1, r::B_AX_TXHCI_EN | r::B_AX_RXHCI_EN, false},
        {r::R_AX_PCIE_DMA_STOP1,
         r::PCIE_DMA_STOP1_CHANS_8852B | r::B_AX_STOP_WPDMA, true},
    };
  }
  return {
      {r::R_AX_HAXI_INIT_CFG1, r::B_AX_STOP_AXI_MST, true},
      {r::R_AX_HAXI_INIT_CFG1, r::B_AX_TXHCI_EN_V1 | r::B_AX_RXHCI_EN_V1, false},
      {r::R_AX_HAXI_DMA_STOP1,
       r::HAXI_DMA_STOP1_CHANS | r::B_AX_STOP_WPDMA | r::B_AX_STOP_PCIEIO, true},
      {r::R_AX_HAXI_DMA_STOP2, r::HAXI_DMA_STOP2_CHANS, true},
  };
}

bool PcieDmaAx::attach(const DmaSlab &dma) {
  const uint32_t stride = rx_buf_stride();
  const Layout l = layout(stride);
  if (dma.len < l.total ||
      (dma.chunk_bytes && dma.chunk_bytes % stride != 0)) {
    _logger->error("PcieDmaAx: DMA slab unusable ({} B in {} B chunks, need {} "
                   "B in multiples of {} B)",
                   dma.len, dma.chunk_bytes, l.total, stride);
    return false;
  }
  /* Only the low region may sit in a head of smaller chunks. */
  const size_t min_head = low_slab_bytes();
  if (dma.head_bytes &&
      ((_is_8852b ? (dma.head_bytes < min_head) : (dma.head_bytes != min_head)) ||
       dma.head_chunk_bytes % kPayloadSize != 0)) {
    _logger->error("PcieDmaAx: DMA slab head unusable ({} B in {} B chunks)",
                   dma.head_bytes, dma.head_chunk_bytes);
    return false;
  }
  const uint64_t addr_limit =
      _is_8852b ? pcie_ax::kLowAddressLimit : pcie_ax::kAddressLimit;
  const size_t chunk_span = dma.chunk_bytes ? dma.chunk_bytes : dma.len;
  for (const uint64_t base : dma.chunk_iova) {
    if (base + chunk_span > addr_limit) {
      _logger->error("PcieDmaAx: DMA slab at 0x{:x} is beyond the {} address "
                     "bits the descriptors carry",
                     base, dma_address_bits());
      return false;
    }
  }
  for (const uint64_t base : dma.head_iova) {
    if (base + dma.head_chunk_bytes > pcie_ax::kLowAddressLimit) {
      _logger->error("PcieDmaAx: DMA head page at 0x{:x} is not below 4 GiB",
                     base);
      return false;
    }
  }
  for (uint32_t page = 0; page < kWdPages; page++) {
    const uint64_t at =
        dma.iova(l.payload + static_cast<size_t>(page) * kPayloadSize);
    if (at + kPayloadSize > pcie_ax::kLowAddressLimit) {
      _logger->error("PcieDmaAx: frame payload at 0x{:x} is not below 4 GiB",
                     at);
      return false;
    }
  }
  _slab = dma;
  uint8_t *const slab = dma.va;
  const TxChRegs *ch_tbl = _is_8852b ? kTxCh8852B : kTxCh;
  for (uint32_t ch = 0; ch < kTxChannels; ch++) {
    TxRing &r = _tx[ch];
    r = TxRing{};
    if (!tx_ch_active(ch))
      continue;
    const size_t off = l.txbd + static_cast<size_t>(ch) * RING_BYTES;
    r.bd = slab + off;
    r.bd_iova = dma.iova(off);
    r.reg_num = ch_tbl[ch].num;
    r.reg_idx = ch_tbl[ch].idx;
    r.reg_bdram = ch_tbl[ch].bdram;
    r.reg_desa_l = ch_tbl[ch].desa_l;
    r.bdram = ch_tbl[ch].bd_start | (static_cast<uint32_t>(ch_tbl[ch].bd_max) << 8) |
              (static_cast<uint32_t>(ch_tbl[ch].bd_min) << 16);
  }
  _rxq.bd = slab + l.rxq_bd;
  _rxq.bd_iova = dma.iova(l.rxq_bd);
  _rxq.bufs = slab + l.rxq_buf;
  _rxq.bufs_off = l.rxq_buf;
  _rxq.reg_num = _is_8852b ? R_RXQ_NUM_V0 : R_RXQ_NUM;
  _rxq.reg_idx = _is_8852b ? R_RXQ_IDX_V0 : R_RXQ_IDX;
  _rxq.reg_desa_l = _is_8852b ? R_RXQ_DESA_L_V0 : R_RXQ_DESA_L;
  _rpq.bd = slab + l.rpq_bd;
  _rpq.bd_iova = dma.iova(l.rpq_bd);
  _rpq.bufs = slab + l.rpq_buf;
  _rpq.bufs_off = l.rpq_buf;
  _rpq.reg_num = _is_8852b ? R_RPQ_NUM_V0 : R_RPQ_NUM;
  _rpq.reg_idx = _is_8852b ? R_RPQ_IDX_V0 : R_RPQ_IDX;
  _rpq.reg_desa_l = _is_8852b ? R_RPQ_DESA_L_V0 : R_RPQ_DESA_L;
  for (uint32_t i = 0; i < kBdLen; i++) {
    arm_rx_bd(_rxq, i);
    arm_rx_bd(_rpq, i);
  }
  _wd_pages = slab + l.wd;
  _wd_off = l.wd;
  _payload = slab + l.payload;
  _payload_off = l.payload;
  _fwcmd = slab + l.fwcmd;
  _fwcmd_off = l.fwcmd;
  _free_pages.clear();
  _free_pages.reserve(kWdPages);
  for (uint32_t i = kWdPages; i-- > 0;)
    _free_pages.push_back(static_cast<uint16_t>(i));
  _page_busy.fill(false);
  return true;
}

void PcieDmaAx::arm_rx_bd(RxRing &r, uint32_t idx) {
  bd_write(r.bd + static_cast<size_t>(idx) * BD_SZ,
           static_cast<uint16_t>(rx_buf_size()), 0,
           _slab.iova(r.bufs_off + static_cast<size_t>(idx) * rx_buf_stride()));
}

uint32_t PcieDmaAx::hw_idx(uint16_t reg_idx) {
  /* A ring index register reads back its 12-bit hardware index in [27:16].
   * All-ones is the PCIe "nobody answered" value (device in reset / off the
   * bus), never a valid index for a 256-entry ring: report it as kBdLen so
   * every caller's `wp != hw` loop terminates instead of spinning forever. */
  const uint32_t v = _t.mmio_read<uint32_t>(reg_idx);
  if (v == 0xFFFFFFFFu) {
    if (!_dead_logged.exchange(true))
      _logger->error("PcieDmaAx: ring index 0x{:04x} reads all-ones — the "
                     "device stopped answering (reset / link down)",
                     reg_idx);
    return kBdLen;
  }
  const uint32_t hw = (v >> 16) & IDX_MASK;
  return hw < kBdLen ? hw : kBdLen;
}

void PcieDmaAx::setup_rings() {
  /* rtw89_pci_reset_trx_rings: per TX channel num + BDRAM + ring base, per RX
   * ring num + ring base; host indices to 0. The index registers themselves
   * were cleared by the HAL's clr_idx_all just before. */
  std::lock_guard<std::mutex> lk(_pool_mu);
  /* desa_h sits right after desa_l in every bank. */
  auto write_ring_base = [this](uint16_t reg_desa_l, uint64_t iova) {
    _t.mmio_write<uint32_t>(reg_desa_l, static_cast<uint32_t>(iova));
    _t.mmio_write<uint32_t>(reg_desa_l + 4u, static_cast<uint32_t>(iova >> 32));
  };
  uint32_t active_tx = 0;
  for (uint32_t ch = 0; ch < kTxChannels; ch++) {
    if (!tx_ch_active(ch))
      continue;
    TxRing &r = _tx[ch];
    r.wp = 0;
    r.hw_seen = 0;
    r.told = 0;
    _t.mmio_write<uint16_t>(r.reg_num, static_cast<uint16_t>(kBdLen & IDX_MASK));
    _t.mmio_write<uint32_t>(r.reg_bdram, r.bdram);
    write_ring_base(r.reg_desa_l, r.bd_iova);
    active_tx++;
  }
  for (RxRing *r : {&_rxq, &_rpq}) {
    r->wp = 0;
    for (uint32_t i = 0; i < kBdLen; i++)
      arm_rx_bd(*r, i);
    _t.mmio_write<uint16_t>(r->reg_num, static_cast<uint16_t>(kBdLen & IDX_MASK));
    write_ring_base(r->reg_desa_l, r->bd_iova);
  }
  /* Every page is free again: the DMA engine was stopped + index-cleared
   * before this, so nothing in flight can still name an old page. */
  _free_pages.clear();
  for (uint32_t i = kWdPages; i-- > 0;)
    _free_pages.push_back(static_cast<uint16_t>(i));
  _page_busy.fill(false);
  _rx_assembling = false;
  _rx_assembly.clear();
  std::atomic_thread_fence(std::memory_order_seq_cst);
  _logger->info("PcieDmaAx: rings programmed ({} TX x {} BDs, RXQ/RPQ {} x "
                "{} B, {} WD pages @ IOVA 0x{:x})",
                active_tx, kBdLen, kBdLen, rx_buf_size(), kWdPages,
                _slab.iova(_wd_off));
}

bool PcieDmaAx::ring_has_room(TxRing &r, int ch) {
  /* Submissions a timed-out wait left unconsumed stay in the ring. The
   * hardware index can only be trusted as "caught up" while fewer than
   * kBdLen-1 entries are outstanding; at that point refuse rather than let a
   * wrapped write index meet a stalled hardware index and read as success. */
  const uint32_t hw = hw_idx(r.reg_idx);
  if (hw >= kBdLen)
    return false; /* device gone — hw_idx logged it */
  r.hw_seen = hw;
  const uint32_t outstanding = (r.wp + kBdLen - hw) % kBdLen;
  if (outstanding >= kBdLen - 1) {
    _logger->error("PcieDmaAx: CH{} ring stalled ({} unconsumed entries, hw={} "
                   "wp={}) — refusing the submission",
                   ch, outstanding, hw, r.wp);
    return false;
  }
  return true;
}

bool PcieDmaAx::wait_consumed(TxRing &r, int ch, int timeout_ms) {
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 20);
  for (;;) {
    const uint32_t hw = hw_idx(r.reg_idx);
    if (hw == r.wp)
      return true;
    if (hw >= kBdLen)
      return false; /* device gone — hw_idx logged it */
    if (std::chrono::steady_clock::now() > deadline) {
      _logger->error("PcieDmaAx: CH{} TXBD not consumed (wp={} hw={}) within "
                     "{} ms",
                     ch, r.wp, hw, timeout_ms > 0 ? timeout_ms : 20);
      return false;
    }
    sleep_us(10);
  }
}

int PcieDmaAx::tx_submit(uint8_t hint, uint8_t *buf, size_t len,
                         int timeout_ms) {
  if (hint >= kTxChannels || !tx_ch_active(hint)) {
    _logger->error("PcieDmaAx: tx on unsupported DMA channel {}", hint);
    return -1;
  }
  /* One lock per channel: the rings are independent (CH12 fwcmd vs a data or
   * mgmt frame in flight), only the WD page pool is shared and it has its
   * own mutex. */
  std::lock_guard<std::mutex> lk(_tx_mu[hint]);
  if (hint == kFwcmdCh)
    return submit_fwcmd(buf, len, timeout_ms);
  return submit_wd(hint, buf, len, timeout_ms);
}

int PcieDmaAx::submit_fwcmd(uint8_t *buf, size_t len, int timeout_ms) {
  /* rtw89_pci_fwcmd_submit: the whole [rxd_short 16 B][payload] buffer is the
   * DMA source; one TXBD with LS. The slot is reused once the hardware index
   * has passed it, which the synchronous wait below guarantees. */
  if (len < 16 || len > kFwcmdSlotSize) {
    _logger->error("PcieDmaAx: fwcmd len {} out of range (16..{})", len,
                   kFwcmdSlotSize);
    return -1;
  }
  TxRing &r = _tx[kFwcmdCh];
  if (!ring_has_room(r, kFwcmdCh))
    return -1;
  const uint32_t slot = r.wp;
  const size_t slot_off = static_cast<size_t>(slot) * kFwcmdSlotStride;
  std::memcpy(_fwcmd + slot_off, buf, len);
  const uint64_t iova = _slab.iova(_fwcmd_off + slot_off);
  bd_write(r.bd + static_cast<size_t>(slot) * BD_SZ, static_cast<uint16_t>(len),
           TXBD_OPTION_LS, iova);
  std::atomic_thread_fence(std::memory_order_seq_cst);
  r.wp = (r.wp + 1) % kBdLen;
  _t.mmio_write<uint16_t>(r.reg_idx, static_cast<uint16_t>(r.wp & IDX_MASK));
  return wait_consumed(r, kFwcmdCh, timeout_ms) ? static_cast<int>(len) : -1;
}

int PcieDmaAx::submit_wd(int ch, uint8_t *buf, size_t len, int timeout_ms) {
  /* The HAL hands us [wd_body[_v1]][wd_info if WDINFO_EN][frame] exactly as it
   * would bulk-OUT it on USB. */
  const uint32_t wd_body_len = _is_8852b ? WD_BODY_LEN_8852B : WD_BODY_LEN_V1;
  if (len < wd_body_len) {
    _logger->error("PcieDmaAx: WD buffer too short ({})", len);
    return -1;
  }
  uint32_t dw0 = rd_le32(buf);
  const uint32_t wd_len =
      wd_body_len + ((dw0 & WD_BODY0_WDINFO_EN) ? WD_INFO_LEN : 0);
  if (len < wd_len) {
    _logger->error("PcieDmaAx: WD buffer shorter than its descriptor ({} < {})",
                   len, wd_len);
    return -1;
  }
  const uint32_t flen = static_cast<uint32_t>(len - wd_len);
  if (flen == 0 || flen > kPayloadSize) {
    _logger->error("PcieDmaAx: frame of {} B exceeds the {} B payload bounce",
                   flen, kPayloadSize);
    return -1;
  }
  /* The hardware index only moves forward, so the last one read can only
   * overstate what is outstanding: the ring need not be asked again before
   * half of it may be in use. */
  TxRing &ring = _tx[ch];
  const bool room_known =
      _quick_submit &&
      (ring.wp + kBdLen - ring.hw_seen) % kBdLen < kBdLen / 2;
  if (!room_known && !ring_has_room(ring, ch))
    return -1;

  /* A free page, reaping release reports first; starve → wait on the RPQ.
   * The receive loop reaps them as well, so a quick submission only does
   * while pages are short. */
  uint16_t page;
  {
    std::unique_lock<std::mutex> lk(_pool_mu);
    if (!_quick_submit || _free_pages.size() < kWdPages / 4)
      reap_rpq_locked();
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 20);
    while (_free_pages.empty()) {
      lk.unlock();
      if (std::chrono::steady_clock::now() > deadline) {
        _logger->error("PcieDmaAx: CH{} no free WD page ({} in flight, RPQ "
                       "released none within the timeout)",
                       ch, kWdPages);
        return -1;
      }
      sleep_us(50);
      lk.lock();
      reap_rpq_locked();
    }
    page = _free_pages.back();
    _free_pages.pop_back();
    _page_busy[page] = true;
  }

  const size_t pg_off = static_cast<size_t>(page) * kWdPageSize;
  const size_t pl_off = static_cast<size_t>(page) * kPayloadSize;
  uint8_t *pg = _wd_pages + pg_off;
  const uint64_t pg_iova = _slab.iova(_wd_off + pg_off);
  uint8_t *pl = _payload + pl_off;
  const uint64_t pl_iova = _slab.iova(_payload_off + pl_off);

  std::memcpy(pl, buf + wd_len, flen);
  std::memset(pg, 0, kWdPageSize);
  std::memcpy(pg, buf, wd_len);

  /* wp_info: seq0 = page index | VALID; seq1..3 = 0 (rtw89_pci_txwd_submit). */
  uint8_t *wp = pg + wd_len;
  wr_le16(wp + 0, static_cast<uint16_t>(page | TXWP_VALID));
  wr_le16(wp + 2, 0);
  wr_le16(wp + 4, 0);
  wr_le16(wp + 6, 0);

  /* addr_info: 8852B uses one 8-byte addr_info_32 entry; 8852C uses
   * addr_info_v1 x n (rtw89_pci_fill_txaddr_info[_v1]). */
  uint8_t *ai = wp + WP_INFO_SZ;
  uint32_t n = 0;
  uint32_t page_len = 0;
  if (_is_8852b) {
    addr_info_write_v0(ai, flen, /*last=*/true, pl_iova);
    n = 1;
    page_len = wd_len + WP_INFO_SZ + ADDR_INFO_V0_SZ;
  } else {
    uint32_t remain = flen;
    uint64_t dma = pl_iova;
    for (; n < ADDR_INFO_NR_MAX && remain; n++) {
      const uint32_t chunk =
          remain > ADDR_INFO_LEN_MAX ? ADDR_INFO_LEN_MAX : remain;
      remain -= chunk;
      addr_info_write(ai, chunk, /*last=*/remain == 0, dma);
      dma += chunk;
      ai += ADDR_INFO_SZ;
    }
    page_len = wd_len + WP_INFO_SZ + n * ADDR_INFO_SZ;
  }

  /* wd_body patch: this is a WD page (not an inline frame), no USB
   * store-and-forward, and the addr_info count. WP_OFFSET stays as the HAL
   * set it (rtw89 uses a non-zero offset only for a security header). */
  dw0 = (dw0 | WD_BODY0_WD_PAGE) & ~WD_BODY0_STF_MODE;
  wr_le32(pg + 0, dw0);
  uint32_t dw1 = rd_le32(pg + 4);
  dw1 = (dw1 & ~(WD_BODY1_ADDR_INFO_NUM_MSK << WD_BODY1_ADDR_INFO_NUM_SH)) |
        ((n & WD_BODY1_ADDR_INFO_NUM_MSK) << WD_BODY1_ADDR_INFO_NUM_SH);
  wr_le32(pg + 4, dw1);

  TxRing &r = _tx[ch];
  bd_write(r.bd + static_cast<size_t>(r.wp) * BD_SZ,
           static_cast<uint16_t>(page_len), TXBD_OPTION_LS, pg_iova);
  std::atomic_thread_fence(std::memory_order_seq_cst);
  r.wp = (r.wp + 1) % kBdLen;
  /* Deferred, the frame waits in the ring for tx_kick(). */
  if (_quick_submit && _kick_deferred)
    return static_cast<int>(len);
  _t.mmio_write<uint16_t>(r.reg_idx, static_cast<uint16_t>(r.wp & IDX_MASK));
  r.told = r.wp;
  /* The page stays busy either way: a timed-out fetch may still complete,
   * and only its RPP can prove the hardware is done with the buffers. */
  if (_quick_submit)
    return static_cast<int>(len);
  return wait_consumed(r, ch, timeout_ms) ? static_cast<int>(len) : -1;
}

void PcieDmaAx::release_page(uint32_t seq, uint32_t status) {
  if (seq >= kWdPages || !_page_busy[seq]) {
    _rpp.unknown_seq++;
    return;
  }
  _page_busy[seq] = false;
  _free_pages.push_back(static_cast<uint16_t>(seq));
  _rpp.pages_freed++;
  switch (status) {
  case 0: _rpp.tx_done++; break;
  case 1: _rpp.retry_limit++; break;
  case 2: _rpp.lifetime++; break;
  case 3: _rpp.macid_drop++; break;
  default: break;
  }
}

uint32_t PcieDmaAx::reap_rpq_locked() {
  const uint32_t hw = hw_idx(_rpq.reg_idx);
  if (hw == _rpq.wp || hw >= kBdLen)
    return 0;
  std::atomic_thread_fence(std::memory_order_acquire);
  uint32_t n = 0;
  const uint32_t max_rx = rx_buf_size();
  const uint32_t stride = rx_buf_stride();
  const uint16_t drv_unit =
      _is_8852b ? DRV_INFO_UNIT_8852B : DRV_INFO_UNIT_8852C;
  while (_rpq.wp != hw && n < kBdLen) {
    const uint8_t *buf = _rpq.bufs + static_cast<size_t>(_rpq.wp) * stride;
    const uint32_t info = rd_le32(buf);
    const uint32_t blen = info & RXBD_INFO_LEN_MSK;
    const bool fs = info & RXBD_INFO_FS, ls = info & RXBD_INFO_LS;
    if (fs && ls && blen > 4 && blen <= max_rx) {
      /* rxd (16/32 B) + drv_info, then 4-byte RPP words to the end. */
      kestrel::KestrelRxFrame f{};
      if (kestrel::parse_rx_8852b(buf + 4, blen - 4, f, drv_unit)) {
        for (uint32_t off = 0; off + 4 <= f.payload_len; off += 4) {
          const uint32_t rpp = rd_le32(f.payload + off);
          release_page((rpp >> RPP_SEQ_SH) & RPP_SEQ_MSK,
                       (rpp >> RPP_STATUS_SH) & RPP_STATUS_MSK);
        }
      } else {
        _logger->warn("PcieDmaAx: RPQ buffer {} unparseable (len {})", _rpq.wp,
                      blen);
      }
    } else {
      _logger->warn("PcieDmaAx: RPQ buffer {} not FS+LS (info 0x{:08x})",
                    _rpq.wp, info);
    }
    arm_rx_bd(_rpq, _rpq.wp);
    _rpq.wp = (_rpq.wp + 1) % kBdLen;
    n++;
  }
  std::atomic_thread_fence(std::memory_order_release);
  _t.mmio_write<uint16_t>(_rpq.reg_idx, static_cast<uint16_t>(_rpq.wp & IDX_MASK));
  return n;
}

uint32_t PcieDmaAx::reap_rxq(
    const std::function<void(const uint8_t *, int)> &on_data) {
  const uint32_t hw = hw_idx(_rxq.reg_idx);
  if (hw == _rxq.wp || hw >= kBdLen)
    return 0;
  std::atomic_thread_fence(std::memory_order_acquire);
  uint32_t n = 0;
  const uint32_t max_rx = rx_buf_size();
  const uint32_t stride = rx_buf_stride();
  while (_rxq.wp != hw && n < kBdLen) {
    const uint8_t *buf = _rxq.bufs + static_cast<size_t>(_rxq.wp) * stride;
    const uint32_t info = rd_le32(buf);
    const uint32_t blen = info & RXBD_INFO_LEN_MSK;
    const bool fs = info & RXBD_INFO_FS, ls = info & RXBD_INFO_LS;
    if (blen > 4 && blen <= max_rx) {
      const uint8_t *data = buf + 4;
      const int dlen = static_cast<int>(blen - 4);
      if (fs && dlen >= 4) {
        const uint32_t t = (rd_le32(data) >> 24) & 0xf;
        _rx_types[t]++;
      }
      if (fs && ls) {
        on_data(data, dlen);
        _rx_delivered++;
      } else if (fs) {
        _rx_assembly.assign(data, data + dlen);
        _rx_assembling = true;
      } else if (_rx_assembling) {
        _rx_assembly.insert(_rx_assembly.end(), data, data + dlen);
        if (ls) {
          on_data(_rx_assembly.data(), static_cast<int>(_rx_assembly.size()));
          _rx_delivered++;
          _rx_assembling = false;
          _rx_assembly.clear();
        }
      } else {
        _logger->warn("PcieDmaAx: RXQ continuation without a first segment "
                      "(info 0x{:08x})",
                      info);
      }
    } else {
      _rx_bad_len++;
    }
    arm_rx_bd(_rxq, _rxq.wp);
    _rxq.wp = (_rxq.wp + 1) % kBdLen;
    n++;
  }
  std::atomic_thread_fence(std::memory_order_release);
  _t.mmio_write<uint16_t>(_rxq.reg_idx, static_cast<uint16_t>(_rxq.wp & IDX_MASK));
  return n;
}

void PcieDmaAx::rx_loop(
    const std::function<void(const uint8_t *, int)> &on_data,
    const std::function<bool()> &should_stop) {
  _logger->info("PcieDmaAx: RX loop started (polled, {} us; RXQ + RPQ)",
                _rx_poll_us);
  uint64_t rxq_bufs = 0, rpq_bufs = 0;
  while (!should_stop()) {
    uint32_t n = reap_rxq(on_data);
    uint32_t m;
    {
      std::lock_guard<std::mutex> lk(_pool_mu);
      m = reap_rpq_locked();
    }
    rxq_bufs += n;
    rpq_bufs += m;
    if (n == 0 && m == 0)
      sleep_us(static_cast<unsigned>(_rx_poll_us > 0 ? _rx_poll_us : 200));
  }
  const RppStats s = rpp_stats();
  std::string types;
  for (size_t t = 0; t < _rx_types.size(); t++)
    if (_rx_types[t])
      types += " t" + std::to_string(t) + "=" + std::to_string(_rx_types[t]);
  _logger->info("PcieDmaAx: RX loop exited ({} RXQ bufs / {} packets, {} RPQ "
                "bufs, {} bad-len; rpkt types:{}; RPP done={} rty={} life={} "
                "drop={} unknown={})",
                rxq_bufs, _rx_delivered, rpq_bufs, _rx_bad_len, types,
                s.tx_done, s.retry_limit, s.lifetime, s.macid_drop,
                s.unknown_seq);
}

void PcieDmaAx::irq_mask() {
  if (_is_8852b) {
    _t.mmio_write<uint32_t>(R_AX_HAXI_HIMR00, 0);
    _t.mmio_write<uint32_t>(R_AX_PCIE_HIMR10, 0);
    return;
  }
  _t.mmio_write<uint32_t>(R_AX_PCIE_HIMR00_V1, 0);
  _t.mmio_write<uint32_t>(R_AX_HAXI_HIMR00, 0);
}

void PcieDmaAx::set_tx_kick_deferred(bool deferred) {
  _kick_deferred = deferred;
  if (!deferred) tx_kick();
}

bool PcieDmaAx::tx_kick() {
  bool any = false;
  for (uint32_t ch = 0; ch < kTxChannels; ch++) {
    if (ch == kFwcmdCh || !tx_ch_active(ch)) continue;
    std::lock_guard<std::mutex> lk(_tx_mu[ch]);
    TxRing &r = _tx[ch];
    if (r.told == r.wp) continue;
    _t.mmio_write<uint16_t>(r.reg_idx, static_cast<uint16_t>(r.wp & IDX_MASK));
    r.told = r.wp;
    any = true;
  }
  return any;
}

void PcieDmaAx::add_tx_reports(TxStats &stats) const {
  const RppStats s = rpp_stats();
  stats.given_up = s.retry_limit + s.lifetime + s.macid_drop;
  stats.reported = s.tx_done + stats.given_up;
}

PcieDmaAx::RppStats PcieDmaAx::rpp_stats() const {
  std::lock_guard<std::mutex> lk(_pool_mu); /* written under it by release_page */
  return _rpp;
}

} /* namespace devourer */
