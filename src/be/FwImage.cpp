/* FwImage.cpp — see FwImage.h for the on-disk layout being read. */

#include "be/FwImage.h"

#include <cstring>

namespace be {
namespace {

constexpr uint8_t kMfwSig = 0xFF;
/* rtw89 FWDL_SECTION_MAX_NUM. */
constexpr uint32_t kMaxSections = 10;
/* struct rtw89_mfw_info: 4 bytes of ids, two u32, four reserved. */
constexpr size_t kMfwInfoSize = 16;
constexpr size_t kMfwInfoBase = 0x10;

uint32_t rd32(const std::vector<uint8_t> &b, size_t off) {
  return static_cast<uint32_t>(b[off]) |
         (static_cast<uint32_t>(b[off + 1]) << 8) |
         (static_cast<uint32_t>(b[off + 2]) << 16) |
         (static_cast<uint32_t>(b[off + 3]) << 24);
}

std::string ascii4(const std::vector<uint8_t> &b, size_t off) {
  std::string s;
  for (size_t i = 0; i < 8 && off + i < b.size(); ++i) {
    const uint8_t c = b[off + i];
    if (c < 0x20 || c > 0x7E)
      break;
    s.push_back(static_cast<char>(c));
  }
  return s;
}

bool fail(std::string *err, const char *what) {
  if (err)
    *err = what;
  return false;
}

/* Parse one suite in place: fill header fields and the section table. */
bool parse_suite(const std::vector<uint8_t> &b, FwSuite *s, std::string *err) {
  const size_t base = s->offset;
  /* Only the firmware suites must look like firmware; the board/BB element
   * (type 0xFF) is raw tables and is kept as an opaque range. */
  const bool fw_suite = s->type == kFwTypeNormal || s->type == kFwTypeWowlan;
  if (s->size < 48 || base + 48 > b.size()) {
    if (!fw_suite)
      return true;
    return fail(err, "suite header truncated");
  }

  const uint32_t w1 = rd32(b, base + 4);
  const uint32_t w2 = rd32(b, base + 8);
  const uint32_t w3 = rd32(b, base + 12);
  s->version[0] = static_cast<uint8_t>(w1 & 0xFF);
  s->version[1] = static_cast<uint8_t>((w1 >> 8) & 0xFF);
  s->version[2] = static_cast<uint8_t>((w1 >> 16) & 0xFF);
  s->version[3] = static_cast<uint8_t>((w1 >> 24) & 0xFF);
  s->commit = w2;
  s->hdr_ver = static_cast<uint8_t>((w3 >> 24) & 0xFF);

  size_t hdr_words, sec_size;
  uint32_t sec_num;
  const uint32_t w6 = rd32(b, base + 24);
  const uint32_t w7 = rd32(b, base + 28);
  if (s->hdr_ver == 1) {
    hdr_words = 12;
    sec_size = 16;
    sec_num = (w6 >> 8) & 0xFF;
    s->part_size = static_cast<uint16_t>(w7 & 0xFFFF);
    s->dynamic_hdr = (w7 >> 16) & 1;
    s->hdr_size = (rd32(b, base + 20) >> 16) & 0xFFFF;
    s->name = ascii4(b, base + 32);
  } else if (s->hdr_ver == 0) {
    hdr_words = 8;
    sec_size = 12;
    sec_num = (w6 >> 8) & 0xFF;
    s->part_size = static_cast<uint16_t>(w7 & 0xFFFF);
    s->dynamic_hdr = (w7 >> 16) & 1;
    s->hdr_size = 0;
  } else {
    /* Not a firmware header (the board/BB element, type 0xFF). Expected. */
    return true;
  }

  if (sec_num == 0 || sec_num > kMaxSections) {
    if (!fw_suite)
      return true;
    return fail(err, "implausible section count");
  }

  const size_t table_end = hdr_words * 4 + sec_size * sec_num;
  const size_t body = s->hdr_size ? s->hdr_size : table_end;
  if (body < table_end)
    return fail(err, "header size shorter than the section table");
  if (body > s->size)
    return fail(err, "section bodies start past the suite");

  size_t off = body;
  for (uint32_t i = 0; i < sec_num; ++i) {
    const size_t p = hdr_words * 4 + sec_size * i;
    const uint32_t a = rd32(b, base + p);
    const uint32_t bb = rd32(b, base + p + 4);
    FwSection sec;
    sec.dl_addr = a;
    sec.size = bb & 0xFFFFFF;
    sec.type = static_cast<uint8_t>((bb >> 24) & 0xF);
    sec.checksum = (bb >> 28) & 1;
    sec.redownload = (bb >> 29) & 1;
    sec.offset = off;
    if (off + sec.size > s->size)
      return fail(err, "section body runs past the suite");
    off += sec.size;
    s->sections.push_back(sec);
  }
  s->parsed = true;
  return true;
}

} /* namespace */

bool FwImage::parse(const std::vector<uint8_t> &bytes, FwImage *out,
                    std::string *err) {
  out->_mfw = false;
  out->_suites.clear();
  out->_bbmcu.clear();
  out->_bbreg.clear();
  out->_radio_a.clear();
  out->_radio_b.clear();
  out->_rf_nctl.clear();
  out->_bb_gain.clear();
  out->_bbmcu_cv = 0xFF;
  std::memset(out->_version, 0, sizeof(out->_version));

  if (bytes.size() < 4)
    return fail(err, "file too short");
  if (bytes[0] != kMfwSig) {
    /* A single flat image: rtw89 would still call this a "fw suit". */
    out->_version[0] = bytes[1];
    out->_version[1] = bytes[2];
    out->_version[2] = bytes[3];
    out->_version[3] = 0;
    FwSuite s;
    s.offset = 0;
    s.size = bytes.size();
    s.type = kFwTypeNormal;
    if (!parse_suite(bytes, &s, err))
      return false;
    out->_suites.push_back(s);
    return true;
  }

  if (bytes.size() < kMfwInfoBase)
    return fail(err, "mfw header truncated");
  out->_mfw = true;
  out->_version[0] = bytes[4];
  out->_version[1] = bytes[5];
  out->_version[2] = bytes[6];
  out->_version[3] = bytes[7];
  const uint32_t nr = bytes[1];
  if (nr == 0 || nr > 32)
    return fail(err, "implausible firmware count");
  if (kMfwInfoBase + nr * kMfwInfoSize > bytes.size())
    return fail(err, "mfw directory runs past the file");

  for (uint32_t i = 0; i < nr; ++i) {
    const size_t p = kMfwInfoBase + i * kMfwInfoSize;
    FwSuite s;
    s.cut = bytes[p];
    s.type = bytes[p + 1];
    s.mp = bytes[p + 2] != 0;
    s.offset = rd32(bytes, p + 4);
    s.size = rd32(bytes, p + 8);
    if (s.offset > bytes.size() || s.size > bytes.size() - s.offset)
      return fail(err, "suite runs past the file");
    if (!parse_suite(bytes, &s, err))
      return false;
    out->_suites.push_back(s);
  }
  /* rtw89_fw_recognize_elements(): elements live right after the MFW
   * directory, 16-byte aligned. sizeof(rtw89_fw_element_hdr) is 32 bytes:
   * {u32 id, u32 size, ver[4], aid, rsvd0, rsvd1, rsvd2} = 24, then the
   * 8-byte union prefix (cv/priv for BBMCU, idx/rsvd for reg2). `size`
   * excludes that 32-byte header, so the next element is at
   * ALIGN(off + 32 + size, 16). */
  const size_t elem_base =
      (rd32(bytes, kMfwInfoBase + (nr - 1) * kMfwInfoSize + 4) +
       rd32(bytes, kMfwInfoBase + (nr - 1) * kMfwInfoSize + 8) + 15u) &
      ~size_t(15);
  constexpr size_t kElemHdr = 32;
  size_t off = elem_base;
  while (off + kElemHdr <= bytes.size()) {
    const uint32_t id = rd32(bytes, off);
    const uint32_t size = rd32(bytes, off + 4);
    if (size > bytes.size() - off - kElemHdr)
      break;
    const uint8_t *payload = bytes.data() + off + kElemHdr;
    switch (id) {
    case 0: { /* BBMCU0: cv at +24, image at +32 */
      if (size < 4 || rd32(bytes, off + 32) != 0x89227101u)
        break;
      const uint8_t cv = bytes[off + 24];
      const uint8_t want_cv = std::getenv("BE_BB_CV1") != nullptr ? 1 : 0;
      if (out->_bbmcu.empty() ||
          (cv == want_cv && out->_bbmcu_cv != want_cv)) {
        out->_bbmcu.assign(payload, payload + size);
        out->_bbmcu_cv = cv;
      }
      break;
    }
    case 2: /* BB_REG */
      if (out->_bbreg.empty() && size >= 8 && size % 8 == 0)
        out->_bbreg.assign(payload, payload + size);
      break;
    case 3: /* BB_GAIN */
      if (out->_bb_gain.empty() && size >= 8 && size % 8 == 0)
        out->_bb_gain.assign(payload, payload + size);
      break;
    case 4: /* RADIO_A */
      if (out->_radio_a.empty() && size >= 8 && size % 8 == 0)
        out->_radio_a.assign(payload, payload + size);
      break;
    case 5: /* RADIO_B */
      if (out->_radio_b.empty() && size >= 8 && size % 8 == 0)
        out->_radio_b.assign(payload, payload + size);
      break;
    case 8: /* RF_NCTL */
      if (out->_rf_nctl.empty() && size >= 8 && size % 8 == 0)
        out->_rf_nctl.assign(payload, payload + size);
      break;
    default:
      break;
    }
    off = (off + kElemHdr + size + 15u) & ~size_t(15);
  }
  return true;
}

const FwSuite *FwImage::find(uint8_t cut, uint8_t type) const {
  const FwSuite *best = nullptr;
  for (const auto &s : _suites) {
    if (!s.parsed || s.cut != cut || s.type != type)
      continue;
    /* A larger suite of the same kind would be odd, but prefer the first. */
    if (!best)
      best = &s;
  }
  return best;
}

} /* namespace be */
