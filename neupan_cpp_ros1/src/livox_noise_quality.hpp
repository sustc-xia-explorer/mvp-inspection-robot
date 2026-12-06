// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

namespace neupan_perception {
// MID-360 series protocol 2.4: other / particles / adhesion confidence.
// 0=normal, 1=medium, 2=low, 3=reserved. Persistence is NOT independent
// confirmation when the sensor itself has labelled a return unreliable.
// Medium confidence alone is not sufficient evidence to erase a thin object.
inline bool unreliableLivoxReturn(std::uint8_t tag) {
  return ((tag>>4)&3u)>=2u || ((tag>>2)&3u)>=2u || (tag&3u)>=2u;
}
}  // namespace neupan_perception
