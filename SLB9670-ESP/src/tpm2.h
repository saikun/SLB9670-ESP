// Minimal TPM 2.0 command set: TPM2_Startup and TPM2_GetRandom.
// Command / response fields are big endian (unlike TIS registers such as DID_VID).
#pragma once

#include <Arduino.h>

#include "tpm_tis.h"

namespace tpm2 {

constexpr uint16_t kStNoSessions = 0x8001;  // TPM_ST_NO_SESSIONS
constexpr uint32_t kCcStartup    = 0x00000144;
constexpr uint32_t kCcGetRandom  = 0x0000017B;
constexpr uint16_t kSuClear      = 0x0000;  // TPM_SU_CLEAR
constexpr uint16_t kSuState      = 0x0001;  // TPM_SU_STATE

// Response codes used here
constexpr uint32_t kRcSuccess    = 0x000;
constexpr uint32_t kRcInitialize = 0x100;  // TPM not started / Startup already done
constexpr uint32_t kRcFailure    = 0x101;  // TPM in failure mode
constexpr uint32_t kRcYielded    = 0x908;  // warning: retry
constexpr uint32_t kRcTesting    = 0x90A;  // warning: self-test running, retry
constexpr uint32_t kRcRetry      = 0x922;  // warning: retry

const char* rcToString(uint32_t rc);

struct Result {
  tpm::Status status = tpm::Status::Ok;  // transport (SPI / TIS) result
  uint32_t rc = kRcSuccess;              // TPM response code (valid when status == Ok)
  bool ok() const { return status == tpm::Status::Ok && rc == kRcSuccess; }
};

// TPM2_Startup outcome that leaves the TPM usable: SUCCESS, or INITIALIZE
// ("already started", e.g. after an ESP32-only reboot since RST# is not effective).
inline bool startupUsable(const Result& r) {
  return r.status == tpm::Status::Ok && (r.rc == kRcSuccess || r.rc == kRcInitialize);
}

class Tpm2 {
 public:
  // Upper bound asked per TPM2_GetRandom call. The TPM returns at most the size of
  // its largest digest (32 bytes on SLB9670) and may return fewer than requested.
  static constexpr uint16_t kMaxRandomPerCall = 64;
  static constexpr int kMaxRetries = 10;  // for TPM_RC_RETRY / YIELDED / TESTING

  explicit Tpm2(tpm::Tis& tis) : tis_(tis) {}

  Result startup(uint16_t startupType = kSuClear);

  // One TPM2_GetRandom call: out receives *got (<= requested) bytes.
  Result getRandomOnce(uint8_t* out, uint16_t requested, uint16_t* got);

  // Fills out[0..len) with repeated TPM2_GetRandom calls.
  Result getRandom(uint8_t* out, size_t len, uint32_t* calls = nullptr);

  // Raw bytes of the last command / response (for tracing).
  const uint8_t* lastCommand() const { return cmd_; }
  size_t lastCommandLen() const { return cmdLen_; }
  const uint8_t* lastResponse() const { return rsp_; }
  size_t lastResponseLen() const { return rspLen_; }
  // Largest byte count the TPM has returned from a single GetRandom call.
  uint16_t maxRandomSeen() const { return maxRandomSeen_; }

 private:
  // Sends cmd_[0..cmdLen_) and checks the response header; retries on TPM warnings.
  Result execute(uint32_t execTimeoutMs);

  tpm::Tis& tis_;
  uint8_t cmd_[32] = {0};
  size_t cmdLen_ = 0;
  uint8_t rsp_[tpm::Tis::kResponseHeaderSize + 2 + kMaxRandomPerCall] = {0};
  size_t rspLen_ = 0;
  uint16_t maxRandomSeen_ = 0;
};

}  // namespace tpm2
