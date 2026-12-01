#include "PcieDmaBe.h"

#include <cstdlib>
#include <cstring>

#if defined(_M_X64) || defined(_M_IX86)
#include <immintrin.h>
#endif

#include "PcieDmaUtil.h"
#include "PcieTransport.h"

namespace devourer {

namespace {
/* rtw89 pci.h, BE ring bank. */
constexpr uint32_t kCh12Num = 0xB048;
constexpr uint32_t kCh12Idx = 0xB130;
constexpr uint32_t kCh12DesaL = 0xB260;
constexpr uint32_t kCh12DesaH = 0xB264;
/* RXQ0 (BE pci.h). */
constexpr uint32_t kRxqNum = 0xB050;
constexpr uint32_t kRxqIdx = 0xB160;
constexpr uint32_t kRxqDesaL = 0xB300;
constexpr uint32_t kRxqDesaH = 0xB304;
constexpr uint32_t kRpqNum = 0xB052;
constexpr uint32_t kRpqIdx = 0xB164;
constexpr uint32_t kRpqDesaL = 0xB308;
constexpr uint32_t kRpqDesaH = 0xB30C;
constexpr uint16_t kTxbdOptLs = 1u << 14;
/* The 2 KiB per-descriptor alignment keeps every slot start 4-byte aligned;
 * a fwcmd packet is at most 16 (txdesc) + 8 (h2c hdr) + 2024 (part) = 2048. */
constexpr unsigned kSlotShift = 11;

/* The slab pages come from user-mode VA mapped into the probe driver; unless
 * they are mapped write-combined the chip reads stale lines from memory.  Push
 * every dirty line to DRAM before ringing the doorbell. */
void cache_push(const void *p, size_t len) {
#if defined(_M_X64) || defined(_M_IX86)
  const uintptr_t begin = reinterpret_cast<uintptr_t>(p) & ~uintptr_t{63};
  const uintptr_t end =
      (reinterpret_cast<uintptr_t>(p) + len + 63u) & ~uintptr_t{63};
  for (uintptr_t a = begin; a < end; a += 64)
    _mm_clflush(reinterpret_cast<const void *>(a));
  /* The slab is mapped write-combined. CLFLUSH does not write back WC
   * buffers; only SFENCE makes the descriptor and slot stores visible to the
   * PCIe master. Without this CH8 fetched an all-zero descriptor and stayed
   * busy forever (tx_submit_wd_page -3). */
  _mm_sfence();
  _mm_mfence();
#else
  (void)p;
  (void)len;
#endif
}

uint64_t ring_iova(const DmaSlab &s, size_t off) { return s.iova(off); }
} /* namespace */

PcieDmaBe::PcieDmaBe(PcieTransport &t, Logger_t logger)
    : _t(t), _logger(std::move(logger)) {}

size_t PcieDmaBe::slab_bytes() const {
  return pcie_dma::page_align(kEntries * sizeof(BdBuf)) +
         static_cast<size_t>(kEntries) * kSlotStride +
         pcie_dma::page_align(kRxEntries * sizeof(RxBd)) +
         static_cast<size_t>(kRxEntries) * kRxBuf + 4096 +
         2 * (pcie_dma::page_align(kDataEntries * sizeof(BdBuf)) +
               static_cast<size_t>(kDataEntries) * kSlotStride + 4096);
}

size_t PcieDmaBe::low_slab_bytes() const {
  /* The BBMCU0 boot ROM is a 32-bit engine: it does not look at the high
   * address bits a BE BD carries, so a slab above 4 GiB would make every
   * firmware page land at the wrong place. */
  return std::getenv("BE_HIGH_DMA") != nullptr ? 0 : slab_bytes();
}

std::vector<DmaQuiesceOp> PcieDmaBe::quiesce_ops() const {
  /* rtw89_pci_ops_mac_pre_init_be's stop half: gate the AXI master, then stop
   * every channel incl. the fwcmd one and WPDMA. */
  return {
      {0xB000, 0x00000080u, true},              /* STOP_AXI_MST */
      {0xB010, 0x00007FFFu | 0x80000000u, true} /* STOP1: all + WPDMA */
  };
}

bool PcieDmaBe::attach(const DmaSlab &slab) {
  const size_t bd_bytes = kEntries * sizeof(BdBuf);
  if (slab.len < slab_bytes()) {
    _logger->error("PcieDmaBe: slab {} B < needed {}", slab.len, slab_bytes());
    return false;
  }
  if (slab.chunk_bytes &&
      (bd_bytes > slab.chunk_bytes ||
       (slab.iova(0) & 0xFFF) + bd_bytes > slab.chunk_bytes)) {
    _logger->error("PcieDmaBe: BD ring does not fit one slab chunk");
    return false;
  }
  _bd = reinterpret_cast<BdBuf *>(slab.va);
  std::memset(_bd, 0, bd_bytes);
  cache_push(_bd, bd_bytes);
  _bd_iova = ring_iova(slab, 0);
  _slab = slab;
  _slots_off = pcie_dma::page_align(bd_bytes);
  _slots = slab.va + _slots_off;
  /* RXQ0 probe ring: 8 address BDs + 8 x 2 KiB buffers. */
  const size_t rx_off = _slots_off + static_cast<size_t>(kEntries) * kSlotStride;
  _rxbd = reinterpret_cast<RxBd *>(slab.va + rx_off);
  std::memset(_rxbd, 0, kRxEntries * sizeof(RxBd));
  _rxbd_iova = ring_iova(slab, rx_off);
  _rxbuf = slab.va + rx_off + pcie_dma::page_align(kRxEntries * sizeof(RxBd));
  _rxbuf_iova = ring_iova(slab, rx_off + pcie_dma::page_align(kRxEntries * sizeof(RxBd)));
  for (uint32_t i = 0; i < kRxEntries; ++i) {
    std::memset(_rxbuf + i * kRxBuf, 0, kRxBuf);
    const uint64_t a = _rxbuf_iova + i * kRxBuf;
    /* rtw89_pci_rx_bd_32: { u16 buf_size, u16 opt(DMA_HI[13:6]), u32 dma }.
     * buf_size must be RTW89_PCI_RX_BUF_SIZE (11498); a larger value makes
     * the RX DMA reject the descriptor. */
    _rxbd[i].lo = 11498u |
                  (static_cast<uint32_t>((a >> 32) & 0xFFu) << 6);
    _rxbd[i].hi = static_cast<uint32_t>(a & 0xFFFFFFFFu);
  }
  cache_push(_rxbd, kRxEntries * sizeof(RxBd));
  cache_push(_rxbuf, static_cast<size_t>(kRxEntries) * kRxBuf);
  /* RPQ0: firmware C2H/control queue, same 8 x 12 KiB layout. */
  const size_t rp_off = rx_off + pcie_dma::page_align(kRxEntries * sizeof(RxBd)) +
                        static_cast<size_t>(kRxEntries) * kRxBuf;
  _rpbd = reinterpret_cast<RxBd *>(slab.va + rp_off);
  std::memset(_rpbd, 0, kRxEntries * sizeof(RxBd));
  _rpbd_iova = ring_iova(slab, rp_off);
  _rpbuf = slab.va + rp_off + pcie_dma::page_align(kRxEntries * sizeof(RxBd));
  _rpbuf_iova = ring_iova(slab, rp_off + pcie_dma::page_align(kRxEntries * sizeof(RxBd)));
  for (uint32_t i = 0; i < kRxEntries; ++i) {
    std::memset(_rpbuf + i * kRxBuf, 0, kRxBuf);
    const uint64_t a = _rpbuf_iova + i * kRxBuf;
    _rpbd[i].lo = static_cast<uint32_t>(kRxBuf) |
                  (static_cast<uint32_t>((a >> 32) & 0xFFu) << 6);
    _rpbd[i].hi = static_cast<uint32_t>(a & 0xFFFFFFFFu);
  }
  cache_push(_rpbd, kRxEntries * sizeof(RxBd));
  cache_push(_rpbuf, static_cast<size_t>(kRxEntries) * kRxBuf);
  _rp_host = static_cast<uint16_t>(kRxEntries - 1);
  {
    const size_t tx0_off =
        rp_off + pcie_dma::page_align(kRxEntries * sizeof(RxBd)) +
        static_cast<size_t>(kRxEntries) * kRxBuf;
    _ch0.bd = reinterpret_cast<BdBuf *>(slab.va + tx0_off);
    _ch0.bd_iova = ring_iova(slab, tx0_off);
    _ch0.slots_off = tx0_off + pcie_dma::page_align(kDataEntries * sizeof(BdBuf));
    _ch0.slots = slab.va + _ch0.slots_off;
    std::memset(_ch0.bd, 0, kDataEntries * sizeof(BdBuf));
    _ch8.bd = reinterpret_cast<BdBuf *>(
        slab.va + _ch0.slots_off + static_cast<size_t>(kDataEntries) * kSlotStride);
    _ch8.bd_iova = ring_iova(slab, _ch0.slots_off +
                                     static_cast<size_t>(kDataEntries) * kSlotStride);
    _ch8.slots_off = _ch0.slots_off +
                     static_cast<size_t>(kDataEntries) * kSlotStride +
                     pcie_dma::page_align(kDataEntries * sizeof(BdBuf));
    _ch8.slots = slab.va + _ch8.slots_off;
    std::memset(_ch8.bd, 0, kDataEntries * sizeof(BdBuf));
  }
  _rx_host = static_cast<uint16_t>(kRxEntries - 1);
  _attached = true;
  return true;
}

void PcieDmaBe::setup_rings() {
  if (!_attached) {
    _logger->error("PcieDmaBe: setup_rings before attach");
    return;
  }
  _t.mmio_write<uint16_t>(kCh12Num, static_cast<uint16_t>(kEntries));
  _t.mmio_write<uint16_t>(kCh12Idx, 0);
  _t.mmio_write<uint32_t>(kCh12DesaL, static_cast<uint32_t>(_bd_iova));
  _t.mmio_write<uint32_t>(kCh12DesaH,
                          static_cast<uint32_t>(_bd_iova >> 32));

  /* rtw89_pci_init_wp_16sel: map the 16 byte lanes of the write-pointer
   * selection so the chip knows which half of each idx dword is the host wp.
   * 8922AE's pci_info carries wp_sel_addr, and the kernel always programs
   * this right after resetting the rings. */
  constexpr uint32_t kKpSel0to3 = 0xB420;
  constexpr uint32_t kKpSel[4] = {0x03020100u, 0x07060504u, 0x0B0A0908u,
                                  0x0F0E0D0Cu};
  for (int i = 0; i < 4; ++i)
    _t.mmio_write<uint32_t>(kKpSel0to3 + 4u * static_cast<uint32_t>(i),
                            kKpSel[i]);

  _logger->info("PcieDmaBe: ring num=0x{:04x} desa=0x{:08x} stop1=0x{:08x} "
                "idx=0x{:08x}",
                _t.mmio_read<uint16_t>(kCh12Num),
                _t.mmio_read<uint32_t>(kCh12DesaL),
                _t.mmio_read<uint32_t>(0xB010),
                _t.mmio_read<uint32_t>(kCh12Idx));
  _logger->info("PcieDmaBe: hci func=0x{:08x} opt=0x{:08x}",
                _t.mmio_read<uint32_t>(0x7880),
                _t.mmio_read<uint32_t>(0x0074));
  _logger->info("PcieDmaBe: hci fc=0x{:08x} chpage=0x{:08x} busy1=0x{:08x}",
                _t.mmio_read<uint32_t>(0xB700),
                _t.mmio_read<uint32_t>(0xB704),
                _t.mmio_read<uint32_t>(0xB01C));
  _wp = 0;
  /* rtw89_pci_rst_bdram_be(): pulse BDRAM_BOUND (INIT_CFG1 bit16) and wait
   * for the chip to self-clear. Without this the internal BD RAM never
   * accepts ring descriptors, which shows up as a perfectly configured but
   * permanently idle RXQ0. */
  _t.mmio_write<uint32_t>(0xB000,
                          _t.mmio_read<uint32_t>(0xB000) | (1u << 16));
  for (int i = 0; i < 500; ++i) {
    if ((_t.mmio_read<uint32_t>(0xB000) & (1u << 16)) == 0)
      break;
    pcie_dma::sleep_us(1000);
  }
  /* RTL8922A uses multi-tag PCIe addressing (rtw8922a_pci_info tag_mode =
   * MAC_AX_TAG_MULTI, multi_tag_num = 8): HAXI_EXP_CTRL_V1[3:0] must hold the
   * tag count or the RX/TX DMA tag engine never fetches a descriptor. */
  _t.mmio_write<uint32_t>(0xB020,
                          (_t.mmio_read<uint32_t>(0xB020) & ~0xFu) | 8u);
  /* rtw89_pci_clr_idx_all_be(): pulse every TX channel's read/write page
   * pointers before seeding CH12 and CH8.  Missing the CH8 bit left the data
   * ring perfectly configured but permanently unfetched: every frame ended in
   * tx_submit_wd_page -3 after 100 ms. */
  _t.mmio_write<uint32_t>(0xB014u, 0x7FFFu);
  /* Program RXQ0: 8 BDs pointing at the probe buffers. The kernel pulses
   * R_BE_RXBD_RWPTR_CLR1_V1 (RXQ0|RPQ0) before seeding the indices; without
   * it the two rings stay asleep and the device never writes a buffer. */
  _t.mmio_write<uint32_t>(0xB018, 0x1u | 0x2u);
  _t.mmio_write<uint16_t>(kRxqNum, static_cast<uint16_t>(kRxEntries));
  /* rtw89_pci_clr_idx_all_be() writes len-1 into the 16-bit host index so the
   * device owns every RXQ0 descriptor; the device index (high half) stays 0. */
  _t.mmio_write<uint16_t>(kRxqIdx, static_cast<uint16_t>(kRxEntries - 1));
  _t.mmio_write<uint32_t>(kRxqDesaL, static_cast<uint32_t>(_rxbd_iova));
  _t.mmio_write<uint32_t>(kRxqDesaH, static_cast<uint32_t>(_rxbd_iova >> 32));
  _t.mmio_write<uint16_t>(kRpqNum, static_cast<uint16_t>(kRxEntries));
  _t.mmio_write<uint16_t>(kRpqIdx, static_cast<uint16_t>(kRxEntries - 1));
  _t.mmio_write<uint32_t>(kRpqDesaL, static_cast<uint32_t>(_rpbd_iova));
  _t.mmio_write<uint32_t>(kRpqDesaH, static_cast<uint32_t>(_rpbd_iova >> 32));
  cache_push(_rpbd, kRxEntries * sizeof(RxBd));
  cache_push(_rxbd, kRxEntries * sizeof(RxBd));
  _logger->info("PcieDmaBe: rxq0 num={} desa=0x{:08x} idx=0x{:08x} "
                "rpq0 num={} idx=0x{:08x}",
                _t.mmio_read<uint16_t>(kRxqNum),
                _t.mmio_read<uint32_t>(kRxqDesaL),
                _t.mmio_read<uint32_t>(kRxqIdx),
                _t.mmio_read<uint16_t>(kRpqNum),
                _t.mmio_read<uint32_t>(kRpqIdx));
  /* BE TXBD_CFG is not a count: num_sel[2:0] = log2(count) - 5 (256 -> 3)
   * and start_offset[12:4] is the ring's byte offset from the group base in
   * 512-byte units.  Writing the raw count 256 put a bogus 8 KiB start
   * offset into the ring, so the chip fetched descriptors past the 32-entry
   * array until it stalled. */
  /* rtw8922ae.c sets group_bd_addr = false, so the register takes the raw
   * ring length.  CH8's BD-RAM stops at descriptor 104; keep the host ring
   * at 100 usable slots so its wrap lands before the four reserved entries. */
  constexpr uint16_t kBeTxbdCfg = 0x0040u; /* 64 entries, matches kDataEntries */
  _t.mmio_write<uint16_t>(0xB030, kBeTxbdCfg);
  _t.mmio_write<uint32_t>(0xB100, 0);
  _t.mmio_write<uint32_t>(0xB200, static_cast<uint32_t>(_ch0.bd_iova));
  _t.mmio_write<uint32_t>(0xB204, static_cast<uint32_t>(_ch0.bd_iova >> 32));
  _t.mmio_write<uint16_t>(0xB040, kBeTxbdCfg); /* raw length, no flag */
  /* CH8 has its own read/write page pointer in RWPTR_CLR1 bit 8. */
  _t.mmio_write<uint32_t>(0xB014u, 1u << 8);
  _t.mmio_write<uint32_t>(0xB120, 0);
  _t.mmio_write<uint32_t>(0xB240, static_cast<uint32_t>(_ch8.bd_iova));
  _t.mmio_write<uint32_t>(0xB244, static_cast<uint32_t>(_ch8.bd_iova >> 32));
  _ch0.wp = _ch0.pending = 0;
  _ch8.wp = _ch8.pending = 0;
  _logger->info("PcieDmaBe: ch0 num={} idx=0x{:08x} ch8 num={} idx=0x{:08x}",
                _t.mmio_read<uint16_t>(0xB030),
                _t.mmio_read<uint32_t>(0xB100),
                _t.mmio_read<uint16_t>(0xB040),
                _t.mmio_read<uint32_t>(0xB120));
  _pending = 0;
  /* The management qsel (0x12) was stopping after exactly 18 frames: its
   * WDE queue quota was the firmware default. Give every WDE queue the whole
   * 3328-page pool so a management burst is not throttled to 18 pages. */
  for (uint32_t i = 0; i < 5; ++i)
    _t.mmio_write<uint32_t>(0x8C40u + 4u * i, 3328u << 16);
  /* Page-pool baseline (BE reg.h): PUB_PAGE_INFO3 G1/G0 aval, WP_PAGE_INFO1
   * aval, CH0_PAGE_INFO aval/use.  Re-read when a WD page stops being fetched
   * to tell a drained pool from a stuck ring. */
  _logger->info("PcieDmaBe: pages pub3=0x{:08x} pub2=0x{:08x} wp=0x{:08x} "
                "ch0pg=0x{:08x} chpgctrl=0x{:08x} wdecfg=0x{:08x}",
                _t.mmio_read<uint32_t>(0xB78C),
                _t.mmio_read<uint32_t>(0xB7A0),
                _t.mmio_read<uint32_t>(0xB7AC),
                _t.mmio_read<uint32_t>(0xB750),
                _t.mmio_read<uint32_t>(0xB704),
                _t.mmio_read<uint32_t>(0x8C08));
}

int PcieDmaBe::submit_ring(TxRing &r, uint32_t num_reg, uint32_t idx_reg,
                           uint32_t desaL_reg, uint8_t *buf, size_t len,
                           int timeout_ms) {
  (void)num_reg;
  (void)desaL_reg;
  if (len == 0 || len > kSlotStride)
    return -1;
  const uint64_t deadline = static_cast<uint64_t>(timeout_ms) * 1000;
  uint64_t waited = 0;
  while (r.pending >= kDataEntries) {
    if (waited >= deadline)
      return -2;
    pcie_dma::sleep_us(50);
    waited += 50;
    const uint16_t hw =
        static_cast<uint16_t>((_t.mmio_read<uint32_t>(idx_reg) >> 16) & 0xFFFu);
    r.pending = static_cast<uint16_t>(
        r.wp >= hw ? r.wp - hw : r.wp + kDataEntries - hw);
  }
  uint8_t *slot = r.slots + static_cast<size_t>(r.wp) * kSlotStride;
  std::memcpy(slot, buf, len);
  BdBuf &bd = r.bd[r.wp];
  bd.len = static_cast<uint16_t>(len);
  const uint64_t slot_iova =
      _slab.iova(r.slots_off + static_cast<size_t>(r.wp) * kSlotStride);
  bd.dma = static_cast<uint32_t>(slot_iova);
  bd.opt = static_cast<uint16_t>(
      kTxbdOptLs | (((slot_iova >> 32) & 0xFFu) << 6));
  cache_push(slot, len);
  cache_push(&bd, sizeof(bd));
  _mm_mfence();
  const uint16_t wp_next = static_cast<uint16_t>((r.wp + 1) % kDataEntries);
  r.wp = wp_next;
  r.pending++;
  _t.mmio_write<uint16_t>(idx_reg, wp_next);
  if (timeout_ms < 0)
    return static_cast<int>(len);
  while (true) {
    const uint32_t raw = _t.mmio_read<uint32_t>(idx_reg);
    const uint16_t hw = static_cast<uint16_t>((raw >> 16) & 0xFFFu);
    if (hw == wp_next) {
      r.pending = 0;
      return static_cast<int>(len);
    }
    if (waited >= deadline) {
      _logger->warn("PcieDmaBe: data ring ch not fetched within {} ms "
                    "(idx=0x{:08x} stop1=0x{:08x})",
                    timeout_ms, raw, _t.mmio_read<uint32_t>(0xB010));
      return -3;
    }
    pcie_dma::sleep_us(50);
    waited += 50;
  }
}

int PcieDmaBe::tx_submit_wd_page(uint8_t hint, uint8_t *wd, size_t wd_len,
                                 uint8_t *frame, size_t frame_len,
                                 int timeout_ms) {
  if (!_attached || wd_len < 80 || frame_len == 0 || frame_len > 2047)
    return -1;
  TxRing *r = nullptr;
  uint32_t idx_reg = 0;
  if (hint == 0) {
    r = &_ch0;
    idx_reg = 0xB100;
  } else if (hint == 8) {
    r = &_ch8;
    idx_reg = 0xB120;
  } else {
    return -1;
  }
  /* BE parks the TX ring after one descriptor on this part. Restart the CH8
   * read/write pointers for each management frame so every submit is a
   * single-descriptor run; 25 action frames/s is far below what a reset
   * costs. */
  if (false) {
    if (hint == 8) {
      _t.mmio_write<uint32_t>(0xB014, 1u << 8);
      _t.mmio_write<uint16_t>(idx_reg, 0);
      _t.mmio_write<uint16_t>(0xB040, 0x0064u);
    } else {
      _t.mmio_write<uint32_t>(0xB014, 1u);
      _t.mmio_write<uint16_t>(idx_reg, 0);
      _t.mmio_write<uint16_t>(0xB030, 0x0064u);
    }
    r->wp = 0;
    r->pending = 0;
  }
  /* The BE engine can run its CH8 read pointer past the host write pointer
   * after a stalled descriptor; every later submit then waits for equality
   * that never comes (idx=0x002b0060, hw=43, wp=96). Resync to the engine's
   * read pointer before writing the next descriptor. */
  {
    const uint16_t hw_now = static_cast<uint16_t>(
        (_t.mmio_read<uint32_t>(idx_reg) >> 16) & 0xFFFu);
    if (hw_now != r->wp) {
      r->wp = hw_now;
      r->pending = 0;
    }
  }
  const uint64_t deadline = static_cast<uint64_t>(timeout_ms) * 1000;
  uint64_t waited = 0;
  while (r->pending >= kDataEntries) {
    if (waited >= deadline)
      return -2;
    pcie_dma::sleep_us(50);
    waited += 50;
    const uint16_t hw =
        static_cast<uint16_t>((_t.mmio_read<uint32_t>(idx_reg) >> 16) & 0xFFFu);
    r->pending = static_cast<uint16_t>(
        r->wp >= hw ? r->wp - hw : r->wp + kDataEntries - hw);
  }
  uint8_t *slot = r->slots + static_cast<size_t>(r->wp) * kSlotStride;
  std::memcpy(slot, wd, wd_len);
  const uint64_t slot_iova =
      _slab.iova(r->slots_off + static_cast<size_t>(r->wp) * kSlotStride);
  const uint64_t frame_iova = slot_iova + wd_len;
  /* v1 txaddr_info: length[10:0] | DMA high [14:11] | LS(15). */
  const uint16_t length_opt = static_cast<uint16_t>(
      (frame_len & 0x7FFu) | (((frame_iova >> 32) & 0xFu) << 11) | 0x8000u);
  const uint16_t lo = static_cast<uint16_t>(frame_iova & 0xFFFFu);
  const uint16_t hi = static_cast<uint16_t>((frame_iova >> 16) & 0xFFFFu);
  std::memcpy(slot + wd_len - 8, &length_opt, 2);
  std::memcpy(slot + wd_len - 6, &lo, 2);
  std::memcpy(slot + wd_len - 4, &hi, 2);
  std::memcpy(slot + wd_len, frame, frame_len);
  BdBuf &bd = r->bd[r->wp];
  /* BE v2 TXWD is 80 bytes: body32 + info32 + txwp8 + address-info8.
   * 78 truncated the address-info tail and left the engine with a
   * syntactically valid but unusable descriptor. */
  bd.len = static_cast<uint16_t>(wd_len);
  bd.dma = static_cast<uint32_t>(slot_iova);
  bd.opt = static_cast<uint16_t>(
      kTxbdOptLs | (((slot_iova >> 32) & 0xFFu) << 6));
  cache_push(slot, wd_len + frame_len);
  cache_push(&bd, sizeof(bd));
  _mm_mfence();
  const uint16_t wp_next = static_cast<uint16_t>((r->wp + 1) % kDataEntries);
  r->wp = wp_next;
  r->pending++;
  _t.mmio_write<uint16_t>(idx_reg, wp_next);
  if (timeout_ms < 0)
    return static_cast<int>(wd_len + frame_len);
  while (true) {
    const uint32_t raw = _t.mmio_read<uint32_t>(idx_reg);
    const uint16_t hw = static_cast<uint16_t>((raw >> 16) & 0xFFFu);
    if (hw == wp_next) {
      r->pending = 0;
      return static_cast<int>(wd_len + frame_len);
    }
    if (waited >= deadline) {
      _logger->warn("PcieDmaBe: wd page on ch{} not fetched within {} ms "
                    "(idx=0x{:08x} num=0x{:04x} desa=0x{:08x} clr=0x{:08x} "
                    "stop1=0x{:08x} txen=0x{:08x} busy1=0x{:08x} "
                    "wde=0x{:08x} wde_q0=0x{:08x} rpq=0x{:08x} "
                    "pub3=0x{:08x} wp=0x{:08x} ch0pg=0x{:08x})",
                    hint, timeout_ms, raw,
                    _t.mmio_read<uint16_t>(hint == 8 ? 0xB040 : 0xB030),
                    _t.mmio_read<uint32_t>(hint == 8 ? 0xB240 : 0xB200),
                    _t.mmio_read<uint32_t>(0xB014), _t.mmio_read<uint32_t>(0xB010),
                    _t.mmio_read<uint32_t>(0x10398), _t.mmio_read<uint32_t>(0xB01C),
                    _t.mmio_read<uint32_t>(0x8D00),
                    _t.mmio_read<uint32_t>(0x8D10),
                    _t.mmio_read<uint32_t>(kRpqIdx),
                    _t.mmio_read<uint32_t>(0xB78C),
                    _t.mmio_read<uint32_t>(0xB7AC),
                    _t.mmio_read<uint32_t>(0xB750));
      return -3;
    }
    pcie_dma::sleep_us(50);
    waited += 50;
  }
}

int PcieDmaBe::tx_submit(uint8_t hint, uint8_t *buf, size_t len,
                         int timeout_ms) {
  if (!_attached)
    return -1;
  if (hint == 0)
    return submit_ring(_ch0, 0xB030, 0xB100, 0xB200, buf, len, timeout_ms);
  if (hint == 8)
    return submit_ring(_ch8, 0xB040, 0xB120, 0xB240, buf, len, timeout_ms);
  if (hint != kTxChFw) {
    _logger->warn("PcieDmaBe: channel {} not ported", hint);
    return -1;
  }
  if (len == 0 || len > kSlotStride) {
    _logger->warn("PcieDmaBe: fwcmd length {} out of range", len);
    return -1;
  }

  const uint64_t deadline =
      static_cast<uint64_t>(timeout_ms) * 1000; /* in us */
  uint64_t waited = 0;
  /* Full ring: wait for the chip to release one entry. */
  while (_pending >= kEntries) {
    if (waited >= deadline)
      return -2;
    pcie_dma::sleep_us(50);
    waited += 50;
    const uint16_t hw = static_cast<uint16_t>(
        (_t.mmio_read<uint32_t>(kCh12Idx) >> 16) & 0xFFFu);
    _pending = static_cast<uint16_t>((_wp - hw) & (kEntries - 1));
  }

  uint8_t *slot = _slots + static_cast<size_t>(_wp) * kSlotStride;
  std::memcpy(slot, buf, len);
  BdBuf &bd = _bd[_wp];
  bd.len = static_cast<uint16_t>(len);
  const uint64_t slot_iova =
      _slab.iova(_slots_off + static_cast<size_t>(_wp) * kSlotStride);
  bd.dma = static_cast<uint32_t>(slot_iova);
  bd.opt = static_cast<uint16_t>(
      kTxbdOptLs | (((slot_iova >> 32) & 0xFFu) << 6));
  cache_push(slot, len);
  cache_push(&bd, sizeof(bd));
  _mm_mfence();

  const uint16_t wp_next = static_cast<uint16_t>((_wp + 1) & (kEntries - 1));
  _wp = wp_next;
  _pending++;
  /* Doorbell: rtw89 writes only the low 16 bits (host write index). */
  _t.mmio_write<uint16_t>(kCh12Idx, wp_next);

  /* FWDL callers that fill a multi-entry ring up front can skip the per-entry
   * completion wait: timeout_ms < 0 means fire-and-forget. */
  if (timeout_ms < 0)
    return static_cast<int>(len);

  /* Wait until the chip has consumed it.  The register packs host wp in
   * bits 11:0 and the hardware read index in bits 27:16. */
  while (true) {
    const uint32_t raw = _t.mmio_read<uint32_t>(kCh12Idx);
    const uint16_t hw = static_cast<uint16_t>((raw >> 16) & 0xFFFu);
    if (hw == wp_next) {
      _pending = 0;
      return static_cast<int>(len);
    }
    if (waited >= deadline) {
      _logger->warn("PcieDmaBe: CH12 entry not fetched within {} ms "
                    "(idx=0x{:08x} idct=0x{:08x} stop1=0x{:08x} "
                    "init=0x{:08x} busy1=0x{:08x})",
                    timeout_ms, _t.mmio_read<uint32_t>(kCh12Idx),
                    _t.mmio_read<uint32_t>(0xB0BC),
                    _t.mmio_read<uint32_t>(0xB010),
                    _t.mmio_read<uint32_t>(0xB000),
                    _t.mmio_read<uint32_t>(0xB01C));
      return -3;
    }
    pcie_dma::sleep_us(50);
    waited += 50;
  }
}

void PcieDmaBe::reset_tx_ring() {
  _wp = 0;
  _pending = 0;
  /* R_BE_TXBD_RWPTR_CLR1 bit12: clear CH12 read/write page pointers. */
  _t.mmio_write<uint32_t>(0xB014u, 1u << 12);
  _t.mmio_write<uint32_t>(kCh12Idx, 0);
  _t.mmio_write<uint16_t>(kCh12Num, static_cast<uint16_t>(kEntries));
  _t.mmio_write<uint32_t>(kCh12DesaL, static_cast<uint32_t>(_bd_iova));
  _t.mmio_write<uint32_t>(kCh12DesaH, static_cast<uint32_t>(_bd_iova >> 32));
  _logger->info("PcieDmaBe: ch12 reset idx=0x{:08x}",
                _t.mmio_read<uint32_t>(kCh12Idx));
}

uint16_t PcieDmaBe::sync_tx_to_hw() {
  const uint32_t raw = _t.mmio_read<uint32_t>(kCh12Idx);
  const uint16_t hw = static_cast<uint16_t>((raw >> 16) & 0xFFFu);
  _wp = static_cast<uint16_t>(hw & (kEntries - 1));
  _pending = 0;
  _logger->info("PcieDmaBe: ch12 sync wp={} idx=0x{:08x}", _wp, raw);
  return _wp;
}

void PcieDmaBe::setup_ch13() {
  constexpr uint32_t kCh13Num = 0xB04C;
  constexpr uint32_t kCh13Idx = 0xB134;
  constexpr uint32_t kCh13DesaL = 0xB268;
  constexpr uint32_t kCh13DesaH = 0xB26C;
  _wp13 = 0;
  _t.mmio_write<uint16_t>(kCh13Num, static_cast<uint16_t>(kEntries));
  _t.mmio_write<uint16_t>(kCh13Idx, 0);
  _t.mmio_write<uint32_t>(kCh13DesaL, static_cast<uint32_t>(_bd_iova));
  _t.mmio_write<uint32_t>(kCh13DesaH, static_cast<uint32_t>(_bd_iova >> 32));
}

void PcieDmaBe::reset_ch13() {
  constexpr uint32_t kCh13Idx = 0xB134;
  _wp13 = 0;
  _t.mmio_write<uint16_t>(kCh13Idx, 0);
}

int PcieDmaBe::tx_submit_ch13(uint8_t *buf, size_t len, int timeout_ms) {
  if (len == 0 || len > kSlotStride)
    return -2;
  constexpr uint32_t kCh13Idx = 0xB134;
  uint8_t *slot = _slots + static_cast<size_t>(_wp13 % kEntries) * kSlotStride;
  std::memcpy(slot, buf, len);
  BdBuf &bd = _bd[_wp13 % kEntries];
  bd.len = static_cast<uint16_t>(len);
  const uint64_t slot_iova =
      _slab.iova(_slots_off + static_cast<size_t>(_wp13 % kEntries) * kSlotStride);
  bd.dma = static_cast<uint32_t>(slot_iova);
  bd.opt = static_cast<uint16_t>(kTxbdOptLs | (((slot_iova >> 32) & 0xFFu) << 6));
  cache_push(slot, len);
  cache_push(&bd, sizeof(bd));
  _mm_mfence();
  const uint16_t next = static_cast<uint16_t>((_wp13 + 1) & (kEntries - 1));
  _wp13 = next;
  _t.mmio_write<uint16_t>(kCh13Idx, next);
  if (timeout_ms < 0)
    return static_cast<int>(len);
  uint64_t waited = 0;
  while (waited < static_cast<uint64_t>(timeout_ms) * 1000u) {
    const uint32_t raw = _t.mmio_read<uint32_t>(kCh13Idx);
    if (((raw >> 16) & 0xFFFu) == next)
      return static_cast<int>(len);
    pcie_dma::sleep_us(50);
    waited += 50;
  }
  _logger->warn("PcieDmaBe: CH13 entry not fetched within {} ms (idx=0x{:08x})",
                timeout_ms, _t.mmio_read<uint32_t>(kCh13Idx));
  return -3;
}

void PcieDmaBe::rearm_rx() {
  /* mac_init (rmac/pci_post) clears RXQ0/RPQ0 host indices to 0. With the
   * eq_is_full formulation every descriptor is then owned by the host and
   * the device never fills one. Pulse the RWPTR clear and put the host index
   * back to len-1 so the device owns all entries again. */
  _t.mmio_write<uint32_t>(0xB018, 0x1u | 0x2u);
  _t.mmio_write<uint32_t>(kRxqIdx,
                          static_cast<uint32_t>(kRxEntries - 1));
  _t.mmio_write<uint32_t>(kRpqIdx,
                          static_cast<uint32_t>(kRxEntries - 1));
  _rx_host = static_cast<uint16_t>(kRxEntries - 1);
  _rp_host = static_cast<uint16_t>(kRxEntries - 1);
  if (std::getenv("BE_RX_REARM_LOG") != nullptr)
    _logger->info("PcieDmaBe: rearm rx idx=0x{:08x} rpq=0x{:08x}",
                  _t.mmio_read<uint32_t>(kRxqIdx),
                  _t.mmio_read<uint32_t>(kRpqIdx));
}

void PcieDmaBe::rx_loop(const std::function<void(const uint8_t *, int)> &on_data,
                        const std::function<bool()> &should_stop) {
  bool logged = false;
  uint32_t zero_ticks = 0;
  /* RXQ0: the chip writes buffers and bumps the device index (bits 27:16);
   * the host index lives in bits 11:0 and is written back after each reap. */
  while (!should_stop()) {
    const uint32_t raw = _t.mmio_read<uint32_t>(kRxqIdx);
    /* The firmware's late H2C log-config handler occasionally reprograms
     * RXQ0 and clears both halves of the index back to 0. Host is still at
     * len-1 then, so eq_is_full reports "empty" forever. Detect that state
     * and re-arm the ring instead of waiting on a dead index. */
    if (raw == 0 && _rx_host != static_cast<uint16_t>(kRxEntries - 1)) {
      if (++zero_ticks >= 100) {
        zero_ticks = 0;
        rearm_rx();
        pcie_dma::sleep_us(1000);
        continue;
      }
    } else {
      zero_ticks = 0;
    }
    if (!logged && std::getenv("BE_RX_LOG") != nullptr) {
      logged = true;
      _logger->info("PcieDmaBe: rxloop raw=0x{:08x} host={}",
                    raw, _rx_host);
    }
    /* RXQ0: `hw` is the device's *next* descriptor to fill, not the last
     * filled one.  With host=len-1 / hw=0 the ring is empty but all entries
     * are owned by the device.  The old code treated hw as the next pending
     * index and advanced host to hw without processing the entry that just
     * landed, so RX died after the first few frames.  Pending entries are
     * host+1 .. hw-1; consume them and leave host at hw-1. */
    const uint16_t hw = static_cast<uint16_t>((raw >> 16) & 0xFFFu);
    const uint16_t next = static_cast<uint16_t>(
        (_rx_host + 1) & (kRxEntries - 1));
    if (hw != next) {
      const uint16_t count = static_cast<uint16_t>(
          (hw - next) & (kRxEntries - 1));
      for (uint16_t n = 0; n < count; ++n) {
        const uint16_t i = static_cast<uint16_t>(
            (next + n) & (kRxEntries - 1));
        on_data(_rxbuf + i * kRxBuf, static_cast<int>(kRxBuf));
      }
      _rx_host = static_cast<uint16_t>((hw - 1) & (kRxEntries - 1));
      _t.mmio_write<uint32_t>(kRxqIdx,
                              (raw & 0xFFFF0000u) | (_rx_host & 0xFFFu));
    }

    /* RPQ0 carries firmware C2H / TX RPP records.  They must be consumed or
     * the 8-entry ring fills and the firmware stops posting completions,
     * which in turn keeps TX WDE pages busy and eventually parks CH8.
     * Feed them through the same RXD parser; the radio layer only logs them
     * today, but advancing the host index is what unblocks the queue. */
    const uint32_t rp_raw = _t.mmio_read<uint32_t>(kRpqIdx);
    const uint16_t rp_hw = static_cast<uint16_t>((rp_raw >> 16) & 0xFFFu);
    const uint16_t rp_next = static_cast<uint16_t>(
        (_rp_host + 1) & (kRxEntries - 1));
    if (rp_hw != rp_next) {
      const uint16_t count = static_cast<uint16_t>(
          (rp_hw - rp_next) & (kRxEntries - 1));
      if (std::getenv("BE_RPQ_LOG") != nullptr)
        _logger->info("PcieDmaBe: rpq0 reap {} entries host={} hw={}",
                      count, _rp_host, rp_hw);
      for (uint16_t n = 0; n < count; ++n) {
        const uint16_t i = static_cast<uint16_t>(
            (rp_next + n) & (kRxEntries - 1));
        on_data(_rpbuf + i * kRxBuf, static_cast<int>(kRxBuf));
      }
      _rp_host = static_cast<uint16_t>((rp_hw - 1) & (kRxEntries - 1));
      _t.mmio_write<uint32_t>(kRpqIdx,
                              (rp_raw & 0xFFFF0000u) | (_rp_host & 0xFFFu));
    }
    pcie_dma::sleep_us(1000);
  }
}

} /* namespace devourer */
