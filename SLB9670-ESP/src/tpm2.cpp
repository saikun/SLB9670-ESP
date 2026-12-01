#include "tpm2.h"

namespace tpm2 {

namespace {

constexpr uint32_t kStartupTimeoutMs = 5000;
constexpr uint32_t kGetRandomTimeoutMs = 2000;
constexpr uint32_t kRetryDelayMs = 10;

void putBe16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v >> 8);
  p[1] = static_cast<uint8_t>(v);
}

void putBe32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v >> 24);
  p[1] = static_cast<uint8_t>(v >> 16);
  p[2] = static_cast<uint8_t>(v >> 8);
  p[3] = static_cast<uint8_t>(v);
}

uint16_t getBe16(const uint8_t* p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }

uint32_t getBe32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

// Builds a TPM_ST_NO_SESSIONS command header with a 2-byte parameter.
size_t buildCommandU16(uint8_t* buf, uint32_t cc, uint16_t param) {
  constexpr size_t kLen = 12;
  putBe16(buf, kStNoSessions);
  putBe32(buf + 2, kLen);
  putBe32(buf + 6, cc);
  putBe16(buf + 10, param);
  return kLen;
}

bool isRetryable(uint32_t rc) {
  return rc == kRcRetry || rc == kRcYielded || rc == kRcTesting;
}

}  // namespace

const char* rcToString(uint32_t rc) {
  switch (rc) {
    case kRcSuccess:    return "TPM_RC_SUCCESS";
    case kRcInitialize: return "TPM_RC_INITIALIZE";
    case kRcFailure:    return "TPM_RC_FAILURE";
    case kRcYielded:    return "TPM_RC_YIELDED";
    case kRcTesting:    return "TPM_RC_TESTING";
    case kRcRetry:      return "TPM_RC_RETRY";
  }
  return "(see TPM 2.0 Part 2, TPM_RC)";
}

Result Tpm2::execute(uint32_t execTimeoutMs) {
  Result r;
  for (int attempt = 0; attempt <= kMaxRetries; ++attempt) {
    r.status = tis_.transmit(cmd_, cmdLen_, rsp_, sizeof(rsp_), &rspLen_, execTimeoutMs);
    if (r.status != tpm::Status::Ok) return r;
    if (getBe32(rsp_ + 2) != rspLen_) {
      r.status = tpm::Status::BadResponse;
      return r;
    }
    r.rc = getBe32(rsp_ + 6);
    if (!isRetryable(r.rc)) return r;
    delay(kRetryDelayMs);
  }
  return r;  // still a warning code after all retries
}

Result Tpm2::startup(uint16_t startupType) {
  cmdLen_ = buildCommandU16(cmd_, kCcStartup, startupType);
  return execute(kStartupTimeoutMs);
}

Result Tpm2::getRandomOnce(uint8_t* out, uint16_t requested, uint16_t* got) {
  *got = 0;
  Result r;
  if (requested == 0 || requested > kMaxRandomPerCall) {
    r.status = tpm::Status::InvalidArgument;
    return r;
  }

  cmdLen_ = buildCommandU16(cmd_, kCcGetRandom, requested);
  r = execute(kGetRandomTimeoutMs);
  if (!r.ok()) return r;

  // Response: header(10) | TPM2B_DIGEST { size(2) | buffer[size] }
  constexpr size_t kHdr = tpm::Tis::kResponseHeaderSize;
  if (rspLen_ < kHdr + 2) {
    r.status = tpm::Status::BadResponse;
    return r;
  }
  const uint16_t n = getBe16(rsp_ + kHdr);
  if (n == 0 || n > requested || rspLen_ != kHdr + 2 + n) {
    r.status = tpm::Status::BadResponse;
    return r;
  }
  memcpy(out, rsp_ + kHdr + 2, n);
  *got = n;
  if (n > maxRandomSeen_) maxRandomSeen_ = n;
  return r;
}

Result Tpm2::getRandom(uint8_t* out, size_t len, uint32_t* calls) {
  Result r;
  uint32_t n = 0;
  size_t done = 0;
  while (done < len) {
    size_t want = len - done;
    if (want > kMaxRandomPerCall) want = kMaxRandomPerCall;
    uint16_t got = 0;
    r = getRandomOnce(out + done, static_cast<uint16_t>(want), &got);
    ++n;
    if (!r.ok()) break;
    done += got;
  }
  if (calls) *calls = n;
  return r;
}

}  // namespace tpm2
