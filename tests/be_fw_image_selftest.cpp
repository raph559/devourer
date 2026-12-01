/* Headless guard for src/be/FwImage.cpp — the rtw89 firmware container parser.
 *
 * The shapes come from the real rtw8922a_fw*.bin files (MFW container with a
 * per-cut suite directory, v1 suite headers, a board element without a fw
 * header) and from the AX-era flat v0 image; each is rebuilt here byte by
 * byte so the test needs no firmware on disk and stays true to the layout in
 * fw.h.
 */
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "be/FwImage.h"

namespace {

int g_fail = 0;

void check(bool ok, const char *what) {
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    g_fail++;
  }
}

void put32(std::vector<std::uint8_t> &b, size_t off, std::uint32_t v) {
  b[off] = static_cast<std::uint8_t>(v & 0xFF);
  b[off + 1] = static_cast<std::uint8_t>((v >> 8) & 0xFF);
  b[off + 2] = static_cast<std::uint8_t>((v >> 16) & 0xFF);
  b[off + 3] = static_cast<std::uint8_t>((v >> 24) & 0xFF);
}

/* One v1 suite: 48-byte header, `sections` 16-byte entries, body at hdr_size. */
void write_v1_suite(std::vector<std::uint8_t> &b, size_t base,
                    std::uint8_t major, std::uint8_t minor, std::uint8_t cv,
                    std::uint32_t section_bytes) {
  const std::uint32_t sec_num = 1;
  const std::uint32_t hdr_size = 48 + 16 * sec_num;
  put32(b, base + 4, (static_cast<std::uint32_t>(minor) << 8) | major);
  put32(b, base + 8, 0x1234ABCDu); /* commit */
  put32(b, base + 12, 1u << 24);   /* hdr version 1 */
  put32(b, base + 20, hdr_size << 16);
  put32(b, base + 24, sec_num << 8);
  put32(b, base + 28, 0x07E4u | (1u << 16)); /* part 2020, dynamic hdr */
  const std::string name = "RTL8922A";
  for (size_t i = 0; i < name.size(); ++i)
    b[base + 32 + i] = static_cast<std::uint8_t>(name[i]);
  /* section: dl addr, size+type, mssc */
  put32(b, base + 48, 0x20100000u);
  put32(b, base + 52, section_bytes | (2u << 24)); /* type 2 */
  put32(b, base + 56, 0);
  (void)cv;
}

/* MFW container: sig 0xFF, `nr` entries at 0x10, suites at the given offsets. */
std::vector<std::uint8_t> build_mfw() {
  const std::uint32_t first = 0x40, second = 0x40 + 0x60;
  const std::uint32_t total = second + 0x60;
  std::vector<std::uint8_t> b(total, 0);
  b[0] = 0xFF;
  b[1] = 3; /* two firmware suites + one board element */
  b[4] = 0;
  b[5] = 35;
  b[6] = 18;
  b[7] = 0;
  /* entry 0: cut 0 normal @0x40, 0x60 bytes */
  b[0x10] = 0;
  b[0x11] = be::kFwTypeNormal;
  put32(b, 0x14, first);
  put32(b, 0x18, 0x60);
  write_v1_suite(b, first, 0, 40, 0, 16);
  /* entry 1: cut 1 normal @second */
  b[0x20] = 1;
  b[0x21] = be::kFwTypeNormal;
  put32(b, 0x24, second);
  put32(b, 0x28, 0x60);
  write_v1_suite(b, second, 0, 35, 1, 16);
  /* entry 2: the board element, no fw header (junk that must not be parsed) */
  b[0x30] = 0;
  b[0x31] = 0xFF;
  put32(b, 0x34, 0x20); /* overlaps the directory on purpose: never read */
  put32(b, 0x38, 0x20);
  return b;
}

void test_flat_v0() {
  /* 32-byte header + 2 * 12-byte sections; bodies follow the table. */
  const std::uint32_t body = 32 + 2 * 12;
  const std::uint32_t total = body + 64 + 32;
  std::vector<std::uint8_t> b(total, 0);
  b[1] = 7;
  b[2] = 40;
  b[3] = 0;
  put32(b, 12, 0u); /* hdr version 0 */
  put32(b, 24, 2u << 8);
  put32(b, 28, 0x7E4u);
  put32(b, 32, 0x20100000u);
  put32(b, 36, 64u | (2u << 24));
  put32(b, 44, 0x20200000u);
  put32(b, 48, 32u | (1u << 24));

  be::FwImage img;
  std::string err;
  check(be::FwImage::parse(b, &img, &err), "flat v0 parses");
  check(!img.is_mfw(), "flat image is not an MFW");
  check(img.suites().size() == 1, "one suite");
  const be::FwSuite &s = img.suites()[0];
  check(s.parsed && s.hdr_ver == 0, "v0 header recognized");
  check(s.sections.size() == 2, "two sections");
  check(s.part_size == 0x7E4, "part size");
  check(s.sections[0].offset == body && s.sections[0].size == 64,
        "section 0 offset/size");
  check(s.sections[1].offset == body + 64 && s.sections[1].size == 32,
        "section 1 offset/size");
}

void test_mfw() {
  const auto b = build_mfw();
  be::FwImage img;
  std::string err;
  check(be::FwImage::parse(b, &img, &err), "mfw parses");
  check(img.is_mfw(), "reports MFW");
  check(img.suites().size() == 3, "three directory entries");
  check(img.suites()[0].parsed && img.suites()[0].hdr_ver == 1,
        "v1 suite parsed");
  check(img.suites()[0].name == "RTL8922A", "chip name read from the header");
  check(!img.suites()[2].parsed, "board element kept opaque");
  const be::FwSuite *cut0 = img.find(0, be::kFwTypeNormal);
  const be::FwSuite *cut1 = img.find(1, be::kFwTypeNormal);
  check(cut0 != nullptr && cut0->offset == 0x40, "cut 0 lookup");
  check(cut1 != nullptr && cut1->offset == 0x40 + 0x60, "cut 1 lookup");
  check(img.find(0, be::kFwTypeWowlan) == nullptr, "absent type is nullptr");

  /* Suite directory entry that runs past the file must be refused. */
  auto bad = b;
  put32(bad, 0x18, 0x7FFFFFFF);
  be::FwImage broken;
  std::string err2;
  check(!be::FwImage::parse(bad, &broken, &err2), "overrun refused");
}

void test_truncated() {
  std::vector<std::uint8_t> tiny(8, 0);
  tiny[0] = 0xFF;
  tiny[1] = 1;
  be::FwImage img;
  std::string err;
  check(!be::FwImage::parse(tiny, &img, &err), "truncated container refused");
}

} /* namespace */

int main() {
  test_flat_v0();
  test_mfw();
  test_truncated();
  if (g_fail) {
    std::printf("%d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("be_fw_image: all checks passed\n");
  return 0;
}
