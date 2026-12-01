#include "phase2_diag.h"

#include <driver/gpio.h>

#include "board_config.h"
#include "serial_util.h"

namespace phase2 {

namespace {

constexpr uint32_t kTestClocks[] = {1000000, 4000000};
constexpr int kIterationsPerClock = 200;

void printHints(const uint8_t* headerMiso, const uint8_t* data, tpm::Status st) {
  bool misoAllHigh = true, misoAllLow = true;
  for (int i = 0; i < 4; ++i) {
    misoAllHigh &= headerMiso[i] == 0xFF;
    misoAllLow &= headerMiso[i] == 0x00;
  }
  Serial.println("  Hints:");
  if (st == tpm::Status::WaitStateTimeout && misoAllLow) {
    Serial.println("   - MISO stays low: check MISO (GPIO19) wiring, TPM power (green LED),");
    Serial.println("     and that RST# (GPIO4) is released high. Try 'd' (MISO pull test).");
  } else if (st == tpm::Status::Ok && misoAllHigh && data[0] == 0xFF && data[1] == 0xFF) {
    Serial.println("   - MISO stays high: the TPM is not driving the bus. Check CS# (GPIO5),");
    Serial.println("     SCLK (GPIO18), MOSI (GPIO23), GND and VDD wiring. Try 'd' / 'w'.");
  } else {
    Serial.println("   - Unexpected data: check for swapped MOSI/MISO, loose jumpers or");
    Serial.println("     long wires; try the 1 MHz result first.");
  }
}

void printInfoRegisters(tpm::TisSpi& spi) {
  uint8_t rid = 0, access = 0;
  tpm::Status st = spi.readRegister(tpm::kRegRid0, &rid, 1);
  Serial.printf("[info] TPM_RID_0    = 0x%02X (%s, wait states %u)\n", rid,
                tpm::statusToString(st), spi.lastWaitStates());

  st = spi.readRegister(tpm::kRegAccess0, &access, 1);
  Serial.printf("[info] TPM_ACCESS_0 = 0x%02X (%s, wait states %u)\n", access,
                tpm::statusToString(st), spi.lastWaitStates());
  Serial.printf("       tpmRegValidSts=%u activeLocality=%u beenSeized=%u pendingRequest=%u "
                "requestUse=%u tpmEstablishment=%u\n",
                (access >> 7) & 1, (access >> 5) & 1, (access >> 4) & 1, (access >> 2) & 1,
                (access >> 1) & 1, access & 1);
}

// Repeated DID_VID reads at one clock. Returns true when every read matched.
bool stressDidVid(tpm::TisSpi& spi, uint32_t clockHz, int iterations) {
  spi.setClock(clockHz);

  uint32_t waitHistogram[tpm::TisSpi::kMaxWaitStates + 1] = {0};
  int ok = 0, mismatch = 0, timeout = 0;
  uint8_t firstBad[4] = {0};
  bool haveBad = false;

  const uint32_t startUs = micros();
  for (int i = 0; i < iterations; ++i) {
    uint8_t data[4] = {0};
    const tpm::Status st = spi.readRegister(tpm::kRegDidVid0, data, sizeof(data));
    if (st == tpm::Status::WaitStateTimeout) {
      ++timeout;
      continue;
    }
    ++waitHistogram[spi.lastWaitStates()];
    const uint16_t vid = data[0] | (data[1] << 8);
    const uint16_t did = data[2] | (data[3] << 8);
    if (vid == tpm::kVidInfineon && did == tpm::kDidSlb9670) {
      ++ok;
    } else {
      ++mismatch;
      if (!haveBad) {
        memcpy(firstBad, data, sizeof(firstBad));
        haveBad = true;
      }
    }
  }
  const uint32_t elapsedUs = micros() - startUs;

  const bool pass = ok == iterations;
  Serial.printf("[stress] %lu Hz x %d: ok=%d mismatch=%d timeout=%d (%.1f us/read) -> %s\n",
                static_cast<unsigned long>(clockHz), iterations, ok, mismatch, timeout,
                static_cast<float>(elapsedUs) / iterations, pass ? "PASS" : "FAIL");
  Serial.print("         wait-state histogram:");
  for (size_t n = 0; n <= tpm::TisSpi::kMaxWaitStates; ++n) {
    if (waitHistogram[n]) {
      Serial.printf(" [%u]=%lu", n, static_cast<unsigned long>(waitHistogram[n]));
    }
  }
  Serial.println();
  if (haveBad) {
    Serial.print("         first mismatching data: ");
    printHex(firstBad, sizeof(firstBad));
    Serial.println();
  }
  return pass;
}

enum class MisoPull { None, Up, Down };

// Changes only the pad pull resistor; the pin stays routed to the SPI peripheral
// (Arduino pinMode() would detach it).
void setMisoPull(MisoPull pull) {
  const gpio_num_t pin = static_cast<gpio_num_t>(board::kPinMiso);
  switch (pull) {
    case MisoPull::None: gpio_set_pull_mode(pin, GPIO_FLOATING); break;
    case MisoPull::Up:   gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY); break;
    case MisoPull::Down: gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY); break;
  }
}

struct PullResult {
  int match = 0, allFF = 0, timeout = 0, other = 0;
};

PullResult readDidVidWithPull(tpm::TisSpi& spi, MisoPull pull, int iterations) {
  setMisoPull(pull);
  delay(5);
  PullResult r;
  for (int i = 0; i < iterations; ++i) {
    uint8_t d[4] = {0};
    const tpm::Status st = spi.readRegister(tpm::kRegDidVid0, d, sizeof(d));
    const uint16_t vid = d[0] | (d[1] << 8);
    const uint16_t did = d[2] | (d[3] << 8);
    if (st == tpm::Status::WaitStateTimeout) ++r.timeout;
    else if (vid == tpm::kVidInfineon && did == tpm::kDidSlb9670) ++r.match;
    else if (d[0] == 0xFF && d[1] == 0xFF && d[2] == 0xFF && d[3] == 0xFF) ++r.allFF;
    else ++r.other;
  }
  return r;
}

}  // namespace

bool tracedDidVidRead(tpm::TisSpi& spi) {
  uint8_t data[4] = {0};
  const tpm::Status st = spi.readRegister(tpm::kRegDidVid0, data, sizeof(data));

  Serial.printf("[trace] read TPM_DID_VID_0 @ %lu Hz\n", static_cast<unsigned long>(spi.clock()));
  Serial.println("  MOSI header : 83 D4 0F 00");
  Serial.print("  MISO header : ");
  printHex(spi.lastHeaderMiso(), 4);
  Serial.printf(" (bit0 of last byte = %u)\n", spi.lastHeaderMiso()[3] & 0x01);
  Serial.printf("  wait states : %u\n", spi.lastWaitStates());
  Serial.printf("  status      : %s\n", tpm::statusToString(st));

  if (st != tpm::Status::Ok) {
    printHints(spi.lastHeaderMiso(), data, st);
    return false;
  }

  Serial.print("  data (LE)   : ");
  printHex(data, sizeof(data));
  Serial.println();

  const uint16_t vid = data[0] | (data[1] << 8);
  const uint16_t did = data[2] | (data[3] << 8);
  const bool ok = vid == tpm::kVidInfineon && did == tpm::kDidSlb9670;
  Serial.printf("  VID = 0x%04X (expect 0x%04X), DID = 0x%04X (expect 0x%04X) -> %s\n", vid,
                tpm::kVidInfineon, did, tpm::kDidSlb9670, ok ? "MATCH" : "MISMATCH");
  if (!ok) printHints(spi.lastHeaderMiso(), data, st);
  return ok;
}

void run(tpm::TisSpi& spi) {
  const uint32_t savedClock = spi.clock();
  Serial.println();
  Serial.println("=== Phase 2: SLB9670 SPI bring-up ===");
  Serial.printf("Pins: SCK=%d MISO=%d MOSI=%d CS#=%d RST#=%d, SPI mode 0\n", board::kPinSck,
                board::kPinMiso, board::kPinMosi, board::kPinCs, board::kPinRst);

  spi.setClock(kTestClocks[0]);
  Serial.println("[reset] RST# low 10 ms, then high + 100 ms settle");
  spi.hardwareReset(10, 100);

  bool allPass = tracedDidVidRead(spi);
  printInfoRegisters(spi);

  for (uint32_t hz : kTestClocks) {
    allPass &= stressDidVid(spi, hz, kIterationsPerClock);
  }
  spi.setClock(savedClock);

  Serial.printf("=== Phase 2 result: %s ===\n", allPass ? "PASS" : "FAIL");
}

// If the TPM drives MISO, the internal pull resistor (~45 kOhm) has no effect.
// If MISO is floating, a pull-up gives all-0xFF and a pull-down gives timeouts.
void runMisoPullTest(tpm::TisSpi& spi) {
  constexpr int kIterations = 50;
  const uint32_t savedClock = spi.clock();
  Serial.println();
  Serial.println("=== MISO pull test (1 MHz) ===");
  spi.setClock(1000000);
  spi.hardwareReset(10, 100);

  const PullResult up = readDidVidWithPull(spi, MisoPull::Up, kIterations);
  const PullResult down = readDidVidWithPull(spi, MisoPull::Down, kIterations);
  setMisoPull(MisoPull::None);
  spi.setClock(savedClock);

  Serial.printf("  pull-up  : match=%d allFF=%d timeout=%d other=%d\n", up.match, up.allFF,
                up.timeout, up.other);
  Serial.printf("  pull-down: match=%d allFF=%d timeout=%d other=%d\n", down.match, down.allFF,
                down.timeout, down.other);

  Serial.print("  verdict  : ");
  if (up.match == kIterations && down.match == kIterations) {
    Serial.println("TPM drives MISO and answers correctly.");
  } else if (up.allFF >= kIterations * 9 / 10 && down.timeout >= kIterations * 9 / 10) {
    Serial.println("MISO follows the pull resistor -> the TPM is NOT driving MISO.");
    Serial.println("             Suspect: MISO/MOSI swapped or wrong hole, CS#/SCLK not reaching");
    Serial.println("             the TPM, RST# held low, or TPM not powered. Run 'w' next.");
  } else {
    Serial.println("Mixed result: MISO is driven sometimes -> suspect a loose contact or");
    Serial.println("             signal integrity (shorten wires, common GND, try 1 MHz).");
  }
}

// Drives each output line high for a few seconds while the others stay low so
// that each TPM connector pin can be checked with a multimeter against GND.
void runWiringTest(tpm::TisSpi& spi) {
  struct Line {
    int8_t pin;
    const char* name;
    const char* tpmHole;
  };
  const Line lines[] = {
      {board::kPinCs,   "CS#",  "lower row, col 2"},
      {board::kPinSck,  "SCLK", "lower row, col 5"},
      {board::kPinMosi, "MOSI", "lower row, col 6"},
      {board::kPinRst,  "RST#", "upper row, col 3"},
  };
  constexpr uint32_t kHoldMs = 5000;

  Serial.println();
  Serial.println("=== Wiring test ===");
  Serial.println("Measure each TPM connector pin against GND with a multimeter.");
  Serial.println("Only the announced pin should read ~3.3 V; the other three ~0 V.");

  spi.end();
  for (const Line& l : lines) {
    pinMode(l.pin, OUTPUT);
    digitalWrite(l.pin, LOW);
  }

  for (const Line& l : lines) {
    Serial.printf("  GPIO%-2d %-4s (TPM %s): HIGH for %lu s\n", l.pin, l.name, l.tpmHole,
                  static_cast<unsigned long>(kHoldMs / 1000));
    digitalWrite(l.pin, HIGH);
    delay(kHoldMs);
    digitalWrite(l.pin, LOW);
  }

  Serial.println("  MISO (GPIO19, TPM upper row col 6) cannot be driven from here:");
  Serial.println("  check it with a continuity test with the power OFF.");
  Serial.println("  Done. Restoring SPI and resetting the TPM.");

  spi.begin(spi.clock());  // CS# high, RST# high, SPI pins re-attached
  spi.hardwareReset(10, 100);
}

}  // namespace phase2
