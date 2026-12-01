#include "tpm_tis.h"

namespace tpm {

namespace {

constexpr uint32_t kRegAccessAddr = kRegAccess0;
constexpr uint32_t kPollIntervalUs = 100;

uint32_t readBe32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

}  // namespace

Status Tis::readAccess(uint8_t* access) {
  return spi_.readRegister(kRegAccessAddr, access, 1);
}

Status Tis::requestLocality0(uint32_t timeoutMs) {
  constexpr uint8_t kGranted = access::kRegValid | access::kActiveLocality;
  uint8_t acc = 0;
  Status st = readAccess(&acc);
  if (st != Status::Ok) return st;
  if ((acc & kGranted) == kGranted) return Status::Ok;  // already ours

  const uint8_t req = access::kRequestUse;
  st = spi_.writeRegister(kRegAccessAddr, &req, 1);
  if (st != Status::Ok) return st;

  const uint32_t start = millis();
  do {
    st = readAccess(&acc);
    if (st != Status::Ok) return st;
    if ((acc & kGranted) == kGranted) return Status::Ok;
    delayMicroseconds(kPollIntervalUs);
  } while (millis() - start < timeoutMs);
  return Status::LocalityDenied;
}

Status Tis::releaseLocality0() {
  const uint8_t v = access::kActiveLocality;  // writing 1 relinquishes the locality
  return spi_.writeRegister(kRegAccessAddr, &v, 1);
}

Status Tis::readSts(uint8_t* status, uint16_t* burstCount) {
  uint8_t b[4] = {0};
  const Status st = spi_.readRegister(kRegSts0, b, sizeof(b));
  if (st != Status::Ok) return st;
  if (status) *status = b[0];
  if (burstCount) *burstCount = static_cast<uint16_t>(b[1] | (b[2] << 8));
  return Status::Ok;
}

Status Tis::writeSts(uint8_t value) {
  return spi_.writeRegister(kRegSts0, &value, 1);
}

Status Tis::waitSts(uint8_t mask, uint8_t value, uint32_t timeoutMs, uint8_t* lastStatus) {
  const uint32_t start = millis();
  uint8_t s = 0;
  for (;;) {
    const Status st = readSts(&s, nullptr);
    if (st != Status::Ok) return st;
    if (lastStatus) *lastStatus = s;
    if ((s & mask) == value) return Status::Ok;
    if (millis() - start >= timeoutMs) return Status::Timeout;
    delayMicroseconds(kPollIntervalUs);
  }
}

Status Tis::waitBurstCount(uint16_t* burstCount, uint32_t timeoutMs) {
  const uint32_t start = millis();
  for (;;) {
    uint16_t bc = 0;
    const Status st = readSts(nullptr, &bc);
    if (st != Status::Ok) return st;
    if (bc > 0) {
      *burstCount = bc;
      return Status::Ok;
    }
    if (millis() - start >= timeoutMs) return Status::Timeout;
    delayMicroseconds(kPollIntervalUs);
  }
}

Status Tis::writeFifo(const uint8_t* data, size_t len) {
  return spi_.writeRegister(kRegDataFifo0, data, len);
}

Status Tis::readFifo(uint8_t* data, size_t len) {
  size_t done = 0;
  while (done < len) {
    uint16_t burst = 0;
    Status st = waitBurstCount(&burst, kTimeoutA);
    if (st != Status::Ok) return st;
    size_t n = len - done;
    if (n > burst) n = burst;
    if (n > TisSpi::kMaxTransfer) n = TisSpi::kMaxTransfer;
    st = spi_.readRegister(kRegDataFifo0, data + done, n);
    if (st != Status::Ok) return st;
    done += n;
  }
  return Status::Ok;
}

Status Tis::transmit(const uint8_t* cmd, size_t cmdLen, uint8_t* rsp, size_t rspCap,
                     size_t* rspLen, uint32_t execTimeoutMs) {
  const Status st = transmitInner(cmd, cmdLen, rsp, rspCap, rspLen, execTimeoutMs);
  // Always return the TPM to the Ready state; this also aborts a failed command.
  const Status cleanup = writeSts(sts::kCommandReady);
  return st != Status::Ok ? st : cleanup;
}

Status Tis::transmitInner(const uint8_t* cmd, size_t cmdLen, uint8_t* rsp, size_t rspCap,
                          size_t* rspLen, uint32_t execTimeoutMs) {
  lastExecMs_ = 0;
  if (rspLen) *rspLen = 0;
  if (!cmd || cmdLen < kResponseHeaderSize || !rsp || rspCap < kResponseHeaderSize) {
    return Status::InvalidArgument;
  }

  // 1. Enter the Ready state.
  uint8_t s = 0;
  Status st = readSts(&s, nullptr);
  if (st != Status::Ok) return st;
  if ((s & sts::kCommandReady) == 0) {
    st = writeSts(sts::kCommandReady);
    if (st != Status::Ok) return st;
    st = waitSts(sts::kCommandReady, sts::kCommandReady, kTimeoutB);
    if (st != Status::Ok) return st;
  }

  // 2. Write all but the last byte; the TPM must keep Expect = 1.
  size_t sent = 0;
  while (sent < cmdLen - 1) {
    uint16_t burst = 0;
    st = waitBurstCount(&burst, kTimeoutA);
    if (st != Status::Ok) return st;
    size_t n = cmdLen - 1 - sent;
    if (n > burst) n = burst;
    if (n > TisSpi::kMaxTransfer) n = TisSpi::kMaxTransfer;
    st = writeFifo(cmd + sent, n);
    if (st != Status::Ok) return st;
    sent += n;

    st = waitSts(sts::kValid, sts::kValid, kTimeoutA, &s);
    if (st != Status::Ok) return st;
    if ((s & sts::kExpect) == 0) return Status::StateError;
  }

  // 3. Last byte; now Expect must drop to 0.
  st = writeFifo(cmd + cmdLen - 1, 1);
  if (st != Status::Ok) return st;
  st = waitSts(sts::kValid, sts::kValid, kTimeoutA, &s);
  if (st != Status::Ok) return st;
  if (s & sts::kExpect) return Status::StateError;

  // 4. Execute and wait for the response.
  st = writeSts(sts::kGo);
  if (st != Status::Ok) return st;
  const uint32_t execStart = millis();
  st = waitSts(sts::kValid | sts::kDataAvail, sts::kValid | sts::kDataAvail, execTimeoutMs);
  lastExecMs_ = millis() - execStart;
  if (st != Status::Ok) return st;

  // 5. Read the response header, then the remainder announced by its size field.
  st = readFifo(rsp, kResponseHeaderSize);
  if (st != Status::Ok) return st;
  const uint32_t size = readBe32(rsp + 2);
  if (size < kResponseHeaderSize) return Status::BadResponse;
  if (size > rspCap) return Status::BufferTooSmall;
  if (size > kResponseHeaderSize) {
    st = readFifo(rsp + kResponseHeaderSize, size - kResponseHeaderSize);
    if (st != Status::Ok) return st;
  }

  // 6. The FIFO must now be empty.
  st = waitSts(sts::kValid, sts::kValid, kTimeoutA, &s);
  if (st != Status::Ok) return st;
  if (s & sts::kDataAvail) return Status::StateError;

  if (rspLen) *rspLen = size;
  return Status::Ok;
}

}  // namespace tpm
