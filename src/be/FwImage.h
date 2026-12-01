/* FwImage.h — an rtw89 firmware file, parsed.
 *
 * The file rtw89 loads for a Wi-Fi 7 part is a "MFW" container: a directory of
 * firmware suites, one per die cut, each with its own header and section
 * table, plus a board/BB element. That is a different shape from the AX
 * generation's single flat image, and FWDL needs it split before it can
 * download anything — the driver picks the suite whose cut matches the chip's
 * efuse ECV, then streams each section to its dl address in `part_size` pieces.
 *
 * Layout (rtw89 fw.h/fw.c):
 *
 *   mfw header, when byte 0 is 0xFF:
 *     0x00 sig, 0x01 fw_nr, 0x02..03 rsvd, 0x04..07 version, 0x08..0f rsvd
 *     0x10 + 16*i: rtw89_mfw_info { cv, type, mp, rsvd, shift:u32, size:u32,
 *                                    rsvd2[4] }
 *
 *   suite header v1 (struct rtw89_fw_hdr_v1, 12 words = 48 bytes):
 *     w1 version bytes, w2 commit id, w3[31:24] header version,
 *     w5[31:16] header size, w6[15:8] section count,
 *     w7[15:0] part size, w7[16] dynamic header, w7[21:18] idmem share mode,
 *     w8/w9 ASCII chip name. Sections: 16 bytes each.
 *
 *   suite header v0 (struct rtw89_fw_hdr, 8 words = 32 bytes), sections 12.
 *
 *   section: w0 dl address, w1[23:0] size, w1[27:24] type, w1[28] checksum,
 *            w1[29] redownload, w2 mssc.
 *
 * This parses the container and every suite; it does not check firmware
 * signatures or the secure-boot section (rtw89_fw_secure), which only matter
 * once FWDL itself is ported. Header-only in spirit: no I/O, no logging, so it
 * can be exercised by the probe and later by the download path. */
#ifndef DEVOURER_BE_FWIMAGE_H
#define DEVOURER_BE_FWIMAGE_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace be {

inline constexpr uint8_t kFwTypeNormal = 1;  /* RTW89_FW_NORMAL */
inline constexpr uint8_t kFwTypeWowlan = 3;  /* RTW89_FW_WOWLAN */

struct FwSection {
  uint32_t dl_addr = 0;
  uint32_t size = 0;
  size_t offset = 0;      /* inside the file */
  uint8_t type = 0;       /* section type, rtw89 FWSECTION_HDR_W1_SECTIONTYPE */
  bool checksum = false;
  bool redownload = false;
};

struct FwSuite {
  uint8_t cut = 0;        /* MFW `cv`, the die cut this suite is built for */
  uint8_t type = 0;       /* kFwTypeNormal / kFwTypeWowlan / board (0xFF) */
  bool mp = false;
  size_t offset = 0;      /* suite start inside the file */
  size_t size = 0;
  bool parsed = false;    /* false for elements that carry no fw header */
  uint8_t hdr_ver = 0;
  std::string name;       /* ASCII chip name from a v1 header, e.g. RTL8922A */
  uint32_t commit = 0;
  uint8_t version[4] = {};/* major, minor, sub, index */
  uint16_t part_size = 0; /* bytes per FWDL packet */
  bool dynamic_hdr = false;
  uint32_t hdr_size = 0;
  std::vector<FwSection> sections;
};

class FwImage {
 public:
  /* Parse a whole file. Returns false only when the container itself is
   * unusable; a suite that carries no firmware header (the board element)
   * is kept with parsed=false. `err` gets a one-line reason on failure. */
  static bool parse(const std::vector<std::uint8_t> &bytes, FwImage *out,
                    std::string *err);

  bool is_mfw() const { return _mfw; }
  const std::vector<FwSuite> &suites() const { return _suites; }
  /* Container version (mfw header) or the single suite's version. */
  const std::uint8_t *version() const { return _version; }

  /* BBMCU0 element (id 0) contents: a complete firmware image that rtw89
   * downloads as a second suit right after the WLAN suit. Empty when the
   * container has no such element. */
  bool has_bbmcu() const { return !_bbmcu.empty(); }
  const std::vector<std::uint8_t> &bbmcu() const { return _bbmcu; }
  std::uint8_t bbmcu_cv() const { return _bbmcu_cv; }

  /* BB_REG element (id 2): 8-byte {idx, rsvd[7]} then a table of
   * {addr32, data32} pairs carrying PHY condition bits in addr[31:28]. */
  bool has_bbreg() const { return !_bbreg.empty(); }
  const std::vector<std::uint8_t> &bbreg() const { return _bbreg; }

  /* RF radio tables: id 4 (RADIO_A/path A) and id 5 (RADIO_B/path B), each
   * 8-byte {idx, rsvd[7]} + {addr32, data32} pairs. */
  bool has_radio_a() const { return !_radio_a.empty(); }
  const std::vector<std::uint8_t> &radio_a() const { return _radio_a; }
  bool has_radio_b() const { return !_radio_b.empty(); }
  const std::vector<std::uint8_t> &radio_b() const { return _radio_b; }

  /* RF_NCTL (id 8) and BB_GAIN (id 3), same reg2 layout. */
  bool has_rf_nctl() const { return !_rf_nctl.empty(); }
  const std::vector<std::uint8_t> &rf_nctl() const { return _rf_nctl; }
  bool has_bb_gain() const { return !_bb_gain.empty(); }
  const std::vector<std::uint8_t> &bb_gain() const { return _bb_gain; }

  /* The suite FWDL wants for this die: cut match first, then type. Returns
   * nullptr when this file has no such suite. */
  const FwSuite *find(std::uint8_t cut, std::uint8_t type) const;

 private:
  bool _mfw = false;
  std::uint8_t _version[4] = {};
  std::vector<FwSuite> _suites;
  std::vector<std::uint8_t> _bbmcu;
  std::uint8_t _bbmcu_cv = 0xFF;
  std::vector<std::uint8_t> _bbreg;
  std::vector<std::uint8_t> _radio_a;
  std::vector<std::uint8_t> _radio_b;
  std::vector<std::uint8_t> _rf_nctl;
  std::vector<std::uint8_t> _bb_gain;
};

} /* namespace be */

#endif /* DEVOURER_BE_FWIMAGE_H */
