// SLB9670 (TPM 2.0) hardware RNG bridge on ESP32-DevKitC V4.
//
// At boot the TPM is initialised (locality 0 + TPM2_Startup) and the ESP32 then
// serves random numbers to the PC over UART (921600 bps) using the binary frame
// protocol in bridge.h (phase 4). Frames start with 0xA5; any other byte is a
// text diagnostic command:
//
// Phase 3 test (text output):
//   1. RST# hardware reset, DID_VID sanity check
//   2. Acquire locality 0 (TPM_ACCESS_0)
//   3. TPM2_Startup(TPM_SU_CLEAR)
//   4. TPM2_GetRandom (single call trace, looped 256-byte read, throughput)
//   The SPI wait-state statistics are printed per step to verify the wait-state path.
//
// Text diagnostic commands:
//   'r' = reset the TPM and run phase 3
//   'g' = TPM2_GetRandom 32 bytes and print them
//   'c' = cycle the SPI clock (1 / 4 / 10 / 20 MHz); send 'r' afterwards
//   'x' = RST# effectiveness test (does the RST# pulse really reset the TPM?)
//   'i' = show the boot-time TPM2_Startup result and bridge frame counters
//   'h' = hold RST# low / release it (to trace the signal with a multimeter)
//   '2' = phase 2 test, 'd' = MISO pull test, 'w' = wiring test (these reset the TPM)
#include <Arduino.h>
#include <SPI.h>
#include <driver/gpio.h>

#include "board_config.h"
#include "bridge.h"
#include "phase2_diag.h"
#include "serial_util.h"
#include "tpm2.h"
#include "tpm_tis.h"
#include "tpm_tis_spi.h"

namespace {

constexpr uint32_t kUartBaud = 921600;

constexpr uint32_t kClocks[] ={1000000, 4000000, 10000000, 20000000};
constexpr size_t kNumClocks = sizeof(kClocks) / sizeof(kClocks[0]);
size_t clockIndex = 1;  // 4 MHz: verified in phase 2

constexpr size_t kLoopTestBytes = 256;
constexpr size_t kThroughputBytes = 4096;

SPIClass vspi(VSPI);
tpm::TisSpi tpmSpi(vspi, board::kPinSck, board::kPinMiso, board::kPinMosi, board::kPinCs,
                   board::kPinRst);
tpm::Tis tis(tpmSpi);
tpm2::Tpm2 tpm2dev(tis);

bool tpmStarted = false;    // TPM2_Startup done since the last reset
tpm::WaitStateStats runStats;  // accumulated over one phase 3 run
bool resetWarning = false;     // Startup said "already started" right after RST#

// The first TPM2_Startup after power-on is the only one that can return SUCCESS
// while RST# is not wired to the chip, and it happens before a monitor attaches.
// Keep it so that 'i' can show it later.
struct BootStartupRecord {
  bool valid = false;
  tpm2::Result result;
  uint8_t rsp[tpm::Tis::kResponseHeaderSize] = {0};
  size_t rspLen = 0;
  uint32_t atMs = 0;
} bootStartup;

void recordBootStartup(const tpm2::Result& r) {
  if (bootStartup.valid) return;
  bootStartup.valid = true;
  bootStartup.result = r;
  bootStartup.rspLen = min(tpm2dev.lastResponseLen(), sizeof(bootStartup.rsp));
  memcpy(bootStartup.rsp, tpm2dev.lastResponse(), bootStartup.rspLen);
  bootStartup.atMs = millis();
}

// Locality 0 + TPM2_Startup without trace output (used at boot and by the bridge).
tpm2::Result initTpm() {
  tpm2::Result r;
  r.status = tis.requestLocality0();
  if (r.status == tpm::Status::Ok) {
    r = tpm2dev.startup(tpm2::kSuClear);
    recordBootStartup(r);
  }
  tpmStarted = tpm2::startupUsable(r);
  return r;
}

const bridge::Hooks kBridgeHooks = {
    []() { return tpmStarted; },
    []() { return initTpm(); },
    []() { return bootStartup.valid && bootStartup.result.status == tpm::Status::Ok
                      ? bootStartup.result.rc
                      : bridge::kNoBootStartup; },
};
bridge::Bridge rngBridge(Serial, tpmSpi, tpm2dev, kBridgeHooks, kUartBaud);

void accumulate(tpm::WaitStateStats& total, const tpm::WaitStateStats& s) {
  total.transfers += s.transfers;
  total.withWait += s.withWait;
  total.totalWaitBytes += s.totalWaitBytes;
  total.timeouts += s.timeouts;
  if (s.maxWait > total.maxWait) total.maxWait = s.maxWait;
}

void printWaitStats(const tpm::WaitStateStats& w, const char* indent) {
  Serial.printf("%s[wait-state] frames=%lu withWait=%lu waitBytes=%lu max=%u timeouts=%lu\n",
                indent, static_cast<unsigned long>(w.transfers),
                static_cast<unsigned long>(w.withWait), static_cast<unsigned long>(w.totalWaitBytes),
                w.maxWait, static_cast<unsigned long>(w.timeouts));
}

// Prints and accumulates the wait-state statistics of the step that just ended.
void endStep() {
  printWaitStats(tpmSpi.waitStats(), "  ");
  accumulate(runStats, tpmSpi.waitStats());
  tpmSpi.resetWaitStats();
}

void printResult(const char* what, const tpm2::Result& r) {
  if (what[0] != '\0') Serial.printf("  %s: ", what);
  if (r.status != tpm::Status::Ok) {
    Serial.printf("transport error %s\n", tpm::statusToString(r.status));
  } else {
    Serial.printf("rc=0x%03lX %s\n", static_cast<unsigned long>(r.rc), tpm2::rcToString(r.rc));
  }
}

void printLastExchange() {
  Serial.print("  cmd : ");
  printHex(tpm2dev.lastCommand(), tpm2dev.lastCommandLen());
  Serial.println();
  Serial.print("  rsp : ");
  printHex(tpm2dev.lastResponse(), tpm2dev.lastResponseLen());
  Serial.println();
}

void printStsAndAccess() {
  uint8_t s = 0, acc = 0;
  uint16_t burst = 0;
  tis.readSts(&s, &burst);
  tis.readAccess(&acc);
  Serial.printf("  TPM_ACCESS_0=0x%02X TPM_STS_0=0x%02X (burstCount=%u)\n", acc, s, burst);
}

bool allBytesEqual(const uint8_t* p, size_t n) {
  for (size_t i = 1; i < n; ++i) {
    if (p[i] != p[0]) return false;
  }
  return true;
}

size_t distinctByteValues(const uint8_t* p, size_t n) {
  bool seen[256] = {false};
  size_t count = 0;
  for (size_t i = 0; i < n; ++i) {
    if (!seen[p[i]]) {
      seen[p[i]] = true;
      ++count;
    }
  }
  return count;
}

bool finishPhase3(bool pass) {
  Serial.println("[summary]");
  printWaitStats(runStats, "  ");
  if (runStats.withWait > 0) {
    Serial.printf("  wait-state release path exercised in %lu frame(s) (max %u bytes)\n",
                  static_cast<unsigned long>(runStats.withWait), runStats.maxWait);
  } else {
    Serial.println("  wait-state release path NOT exercised: the TPM inserted no wait states");
    Serial.println("  at this clock (try 'c' to raise the clock, then 'r').");
  }
  if (resetWarning) {
    Serial.println("  WARNING: TPM2_Startup returned TPM_RC_INITIALIZE right after the RST# pulse,");
    Serial.println("  so the TPM was probably NOT reset. Run 'x' (RST# effectiveness test).");
  }
  Serial.printf("=== Phase 3 result: %s%s ===\n", pass ? "PASS" : "FAIL",
                pass && resetWarning ? " (with RST# warning)" : "");
  Serial.println("(send 'r' = rerun, 'g' = 32 random bytes, 'c' = change clock, "
                 "'x' = RST# test, '2' / 'd' / 'w' = phase 2 diagnostics)");
  return pass;
}

bool runPhase3() {
  tpmStarted = false;
  resetWarning = false;
  runStats = tpm::WaitStateStats();
  tpmSpi.setClock(kClocks[clockIndex]);

  Serial.println();
  Serial.printf("=== Phase 3: TPM init + GetRandom @ %lu Hz ===\n",
                static_cast<unsigned long>(tpmSpi.clock()));

  // 0. Reset + DID_VID
  Serial.println("[0] RST# reset + DID_VID check");
  tpmSpi.hardwareReset(10, 100);
  tpmSpi.resetWaitStats();
  if (!phase2::tracedDidVidRead(tpmSpi)) return finishPhase3(false);
  endStep();

  // 1. Locality 0
  Serial.println("[1] Request locality 0");
  tpm::Status st = tis.requestLocality0();
  Serial.printf("  requestLocality0: %s\n", tpm::statusToString(st));
  printStsAndAccess();
  endStep();
  if (st != tpm::Status::Ok) return finishPhase3(false);

  // 2. TPM2_Startup(TPM_SU_CLEAR)
  Serial.println("[2] TPM2_Startup(TPM_SU_CLEAR)");
  tpm2::Result r = tpm2dev.startup(tpm2::kSuClear);
  recordBootStartup(r);
  printLastExchange();
  printResult("Startup", r);
  Serial.printf("  execution time: %lu ms\n", static_cast<unsigned long>(tis.lastExecMs()));
  endStep();
  if (r.status == tpm::Status::Ok && r.rc == tpm2::kRcInitialize) {
    Serial.println("  -> already started although RST# was just pulsed; continuing (see summary)");
    resetWarning = true;
  } else if (!r.ok()) {
    return finishPhase3(false);
  }
  tpmStarted = true;

  // 3. Single GetRandom, fully traced
  Serial.println("[3] TPM2_GetRandom(32) single call");
  uint8_t first[32] = {0};
  uint16_t got = 0;
  r = tpm2dev.getRandomOnce(first, sizeof(first), &got);
  printLastExchange();
  printResult("GetRandom", r);
  endStep();
  if (!r.ok()) return finishPhase3(false);
  Serial.printf("  returned %u bytes:\n", got);
  hexDump(first, got, "    ");

  // 4. Looped GetRandom
  Serial.printf("[4] GetRandom loop: %u bytes\n", static_cast<unsigned>(kLoopTestBytes));
  uint8_t buf[kLoopTestBytes] = {0};
  uint32_t calls = 0;
  r = tpm2dev.getRandom(buf, sizeof(buf), &calls);
  printResult("GetRandom loop", r);
  endStep();
  if (!r.ok()) return finishPhase3(false);
  Serial.printf("  %lu calls, max %u bytes per call\n", static_cast<unsigned long>(calls),
                tpm2dev.maxRandomSeen());
  hexDump(buf, sizeof(buf), "    ");

  // 5. Sanity checks (proper statistics are phase 5)
  Serial.println("[5] Sanity checks");
  const bool notStuck = !allBytesEqual(buf, sizeof(buf));
  const bool differs = got > 0 && memcmp(first, buf, got) != 0;
  const size_t distinct = distinctByteValues(buf, sizeof(buf));
  const bool distinctOk = distinct >= 100;  // ~162 expected for 256 random bytes
  Serial.printf("  not stuck at one value       : %s\n", notStuck ? "OK" : "NG");
  Serial.printf("  differs from [3] output      : %s\n", differs ? "OK" : "NG");
  Serial.printf("  distinct byte values in 256  : %u (expect ~162) %s\n",
                static_cast<unsigned>(distinct), distinctOk ? "OK" : "NG");
  if (!(notStuck && differs && distinctOk)) return finishPhase3(false);

  // 6. Throughput
  Serial.printf("[6] Throughput: %u bytes\n", static_cast<unsigned>(kThroughputBytes));
  const uint32_t startUs = micros();
  for (size_t done = 0; done < kThroughputBytes; done += sizeof(buf)) {
    r = tpm2dev.getRandom(buf, sizeof(buf), nullptr);
    if (!r.ok()) break;
  }
  const uint32_t elapsedUs = micros() - startUs;
  printResult("GetRandom bulk", r);
  endStep();
  if (!r.ok()) return finishPhase3(false);
  Serial.printf("  %lu us -> %.0f bytes/s\n", static_cast<unsigned long>(elapsedUs),
                kThroughputBytes * 1e6 / elapsedUs);

  return finishPhase3(true);
}

void getRandomOnDemand() {
  if (!tpmStarted) {
    Serial.println("TPM not started since the last reset: send 'r' first.");
    return;
  }
  uint8_t out[32] = {0};
  uint16_t got = 0;
  tpmSpi.resetWaitStats();
  const tpm2::Result r = tpm2dev.getRandomOnce(out, sizeof(out), &got);
  printResult("GetRandom", r);
  if (r.ok()) hexDump(out, got, "    ");
  printWaitStats(tpmSpi.waitStats(), "  ");
}

// Two independent indicators that a TPM reset happened:
//   - TPM_ACCESS_0.activeLocality returns to 0 (locality is dropped by _TPM_Init)
//   - TPM2_Startup succeeds again (it returns TPM_RC_INITIALIZE if already started)
void runResetTest() {
  constexpr uint8_t kActive = tpm::access::kActiveLocality;
  tpmSpi.setClock(kClocks[clockIndex]);
  Serial.println();
  Serial.println("=== RST# effectiveness test ===");

  // Bring the TPM into a known "started, locality held" state.
  tpm::Status st = tis.requestLocality0();
  tpm2::Result r = tpm2dev.startup(tpm2::kSuClear);
  Serial.printf("[1] locality 0: %s, Startup: ", tpm::statusToString(st));
  printResult("", r);
  r = tpm2dev.startup(tpm2::kSuClear);
  Serial.print("[2] Startup again (no reset, expect TPM_RC_INITIALIZE): ");
  printResult("", r);
  const bool secondIsInit = r.status == tpm::Status::Ok && r.rc == tpm2::kRcInitialize;
  if (st != tpm::Status::Ok || !secondIsInit) {
    Serial.println("  precondition failed (TPM not answering as expected); aborting.");
    return;
  }

  uint8_t acc = 0;
  tis.readAccess(&acc);
  Serial.printf("[3] before RST#: TPM_ACCESS_0=0x%02X (activeLocality=%u)\n", acc,
                (acc & kActive) ? 1 : 0);

  // While RST# is held low the TPM must not answer. If DID_VID still reads back
  // correctly, the RST# signal is not reaching the chip.
  Serial.println("[4] RST# held low: read DID_VID (a TPM in reset must NOT answer)");
  // Enable the input buffer too so the pad level can be read back while driving.
  gpio_set_direction(static_cast<gpio_num_t>(board::kPinRst), GPIO_MODE_INPUT_OUTPUT);
  tpmSpi.setResetAsserted(true);
  delay(10);
  const int padLow = gpio_get_level(static_cast<gpio_num_t>(board::kPinRst));
  uint8_t d[4] = {0};
  const tpm::Status dst = tpmSpi.readRegister(tpm::kRegDidVid0, d, sizeof(d));
  const bool answeredInReset = dst == tpm::Status::Ok && d[0] == 0xD1 && d[1] == 0x15 &&
                               d[2] == 0x1B && d[3] == 0x00;
  Serial.printf("    status=%s data=%02X %02X %02X %02X -> %s\n", tpm::statusToString(dst), d[0],
                d[1], d[2], d[3],
                answeredInReset ? "TPM ANSWERED (RST# not reaching the chip)"
                                : "no valid answer (TPM held in reset)");
  tpmSpi.setResetAsserted(false);
  delay(100);
  const int padHigh = gpio_get_level(static_cast<gpio_num_t>(board::kPinRst));
  Serial.printf("    GPIO%d pad read-back: driven low -> %d, driven high -> %d (%s)\n",
                board::kPinRst, padLow, padHigh,
                padLow == 0 && padHigh == 1 ? "ESP32 side toggles correctly"
                                            : "ESP32 pad NOT toggling: shorted or misconfigured");

  tis.readAccess(&acc);
  const bool localityDropped = (acc & kActive) == 0;
  Serial.printf("[5] after RST#:  TPM_ACCESS_0=0x%02X (activeLocality=%u) -> %s\n", acc,
                (acc & kActive) ? 1 : 0, localityDropped ? "dropped (reset seen)" : "STILL HELD");

  st = tis.requestLocality0();
  r = tpm2dev.startup(tpm2::kSuClear);
  const bool startupFresh = r.ok();
  Serial.print("[6] Startup after RST# (expect TPM_RC_SUCCESS): ");
  printResult("", r);
  tpmStarted = st == tpm::Status::Ok &&
               r.status == tpm::Status::Ok && (r.ok() || r.rc == tpm2::kRcInitialize);

  Serial.print("  verdict: ");
  if (localityDropped && startupFresh && !answeredInReset) {
    Serial.println("RST# resets the TPM correctly.");
  } else if (!localityDropped && !startupFresh && answeredInReset) {
    Serial.println("RST# has NO effect on the TPM.");
    Serial.println("           Check that GPIO4 actually reaches the SLB9670 RST# pin (not just");
    Serial.println("           the connector hole): measure at the chip side during 'w'.");
  } else {
    Serial.println("inconsistent (one indicator changed, the other did not); please share the log.");
  }
}

void printBootInfo() {
  Serial.println();
  Serial.printf("=== Boot info (uptime %lu ms) ===\n", static_cast<unsigned long>(millis()));
  Serial.printf("  TPM ready: %s, bridge frames ok=%lu bad=%lu\n", tpmStarted ? "yes" : "no",
                static_cast<unsigned long>(rngBridge.framesOk()),
                static_cast<unsigned long>(rngBridge.framesBad()));
  if (!bootStartup.valid) {
    Serial.println("  boot-time TPM2_Startup was not sent (failed before step [2]).");
    return;
  }
  Serial.printf("  boot-time TPM2_Startup at %lu ms after boot\n",
                static_cast<unsigned long>(bootStartup.atMs));
  Serial.print("  rsp : ");
  printHex(bootStartup.rsp, bootStartup.rspLen);
  Serial.println();
  printResult("Startup", bootStartup.result);
}

// Toggles RST# between held-low and released so the signal can be traced to the
// chip with a multimeter at leisure.
void toggleResetHold() {
  static bool held = false;
  held = !held;
  tpmSpi.setResetAsserted(held);
  if (held) {
    Serial.println("RST# (GPIO4) is now held LOW. Measure the SLB9670 RST# pin: it should read ~0 V.");
    Serial.println("Send 'h' again to release it.");
  } else {
    delay(100);
    Serial.println("RST# released (HIGH). Send 'r' to re-run phase 3.");
  }
}

void cycleClock() {
  clockIndex = (clockIndex + 1) % kNumClocks;
  tpmSpi.setClock(kClocks[clockIndex]);
  Serial.printf("SPI clock = %lu Hz (send 'r' to run phase 3 at this clock)\n",
                static_cast<unsigned long>(kClocks[clockIndex]));
  if (kClocks[clockIndex] > 4000000) {
    Serial.println("  note: > 4 MHz is untested with jumper wires; errors here may be wiring.");
  }
}

}  // namespace

void setup() {
  Serial.begin(kUartBaud);

  tpmSpi.begin(kClocks[clockIndex]);
  tpmSpi.hardwareReset(10, 100);  // no effect while RST# is not wired (see README)
  const tpm2::Result r = initTpm();

  Serial.println();
  Serial.printf("SLB9670 RNG bridge (protocol v%u, %lu bps, SPI %lu Hz)\n",
                bridge::kProtocolVersion, static_cast<unsigned long>(kUartBaud),
                static_cast<unsigned long>(tpmSpi.clock()));
  Serial.print("TPM init: ");
  printResult("", r);
  Serial.println("Text commands: r g c x i h 2 d w (see main.cpp)");
}

void loop() {
  if (Serial.available()) {
    const int c = Serial.read();
    if (c == bridge::kSyncRequest) {
      rngBridge.handleFrame();
      return;
    }
    switch (c) {
      case 'r': case 'R': runPhase3(); break;
      case 'g': case 'G': getRandomOnDemand(); break;
      case 'c': case 'C': cycleClock(); break;
      case 'x': case 'X': runResetTest(); break;
      case 'i': case 'I': printBootInfo(); break;
      case 'h': case 'H': toggleResetHold(); break;
      case '2': phase2::run(tpmSpi); tpmStarted = false; break;
      case 'd': case 'D': phase2::runMisoPullTest(tpmSpi); tpmStarted = false; break;
      case 'w': case 'W': phase2::runWiringTest(tpmSpi); tpmStarted = false; break;
      default: break;
    }
  }
  delay(1);
}
