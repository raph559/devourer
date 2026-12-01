#pragma once

/* BE-generation chip identity (RTL8922A family). The BE parts are dispatched
 * by PCI device id, like the AX ones: rtw89's core matches rtwdev->chip from
 * the pci_device_id table and never reads a chip-id register for this
 * generation (the byte at 0x00FC is R_BE_SYS_CHIPINFO, kept as a diagnostic).
 *
 * 10EC:8922 is the RTL8922AE — Wi-Fi 7 (802.11be), 2T2R, PCIe. */

#include <cstdint>

namespace be {

enum class BeVariant {
  B8922A = 0, /* RTL8922AE, PCI 10EC:8922 */
};

struct BeChip {
  BeVariant variant;
  uint16_t pci_did;   /* PCI device id (vendor is 10EC for all of them) */
  const char *name;   /* "RTL8922AE" */
  const char *family; /* rtw89 chip id: "RTL8922A" */
  uint8_t rf_paths;   /* 2 for the 8922A */
};

inline constexpr BeChip kBe8922a{BeVariant::B8922A, 0x8922, "RTL8922AE",
                                 "RTL8922A", 2};

inline const BeChip *find_by_pci_did(uint16_t did) {
  if (did == kBe8922a.pci_did)
    return &kBe8922a;
  return nullptr;
}

} /* namespace be */
