// ESP32-DevKitC V4 <-> SLB9670 wiring (see README section 3). VSPI bus.
#pragma once

#include <stdint.h>

namespace board {

constexpr int8_t kPinSck  = 18;
constexpr int8_t kPinMiso = 19;
constexpr int8_t kPinMosi = 23;
constexpr int8_t kPinCs   = 5;
constexpr int8_t kPinRst  = 4;

}  // namespace board
