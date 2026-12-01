// TPM 2.0 TIS / FIFO interface (TCG PC Client Platform TPM Profile) on top of TisSpi.
//
// Command flow (locality 0):
//   1. TPM_STS.commandReady -> TPM enters the Ready state
//   2. Write the command to TPM_DATA_FIFO in chunks of <= burstCount bytes;
//      TPM_STS.Expect stays 1 until the last byte, then drops to 0
//   3. TPM_STS.tpmGo -> TPM executes the command
//   4. Wait for TPM_STS.dataAvail, read the response (header first, then the rest)
//   5. TPM_STS.commandReady -> back to Idle/Ready
#pragma once

#include <Arduino.h>

#include "tpm_tis_spi.h"

namespace tpm {

constexpr uint32_t kRegSts0      = 0xD40018;  // TPM_STS_0       (4 bytes)
constexpr uint32_t kRegDataFifo0 = 0xD40024;  // TPM_DATA_FIFO_0 (SPI: up to 64 bytes per frame)

namespace access {
constexpr uint8_t kRegValid       = 0x80;  // tpmRegValidSts
constexpr uint8_t kActiveLocality = 0x20;
constexpr uint8_t kRequestUse     = 0x02;
}  // namespace access

namespace sts {
constexpr uint8_t kValid         = 0x80;  // stsValid
constexpr uint8_t kCommandReady  = 0x40;
constexpr uint8_t kGo            = 0x20;  // tpmGo
constexpr uint8_t kDataAvail     = 0x10;
constexpr uint8_t kExpect        = 0x08;
constexpr uint8_t kSelfTestDone  = 0x04;
constexpr uint8_t kResponseRetry = 0x02;
}  // namespace sts

// TCG PTP default timeouts (ms)
constexpr uint32_t kTimeoutA = 750;   // locality / burst count / stsValid
constexpr uint32_t kTimeoutB = 2000;  // commandReady

class Tis {
 public:
  static constexpr size_t kResponseHeaderSize = 10;  // tag(2) + size(4) + rc(4)

  explicit Tis(TisSpi& spi) : spi_(spi) {}

  Status requestLocality0(uint32_t timeoutMs = kTimeoutA);
  Status releaseLocality0();

  // Sends one TPM 2.0 command and reads the complete response into rsp.
  // execTimeoutMs bounds the command execution time (tpmGo -> dataAvail).
  Status transmit(const uint8_t* cmd, size_t cmdLen, uint8_t* rsp, size_t rspCap,
                  size_t* rspLen, uint32_t execTimeoutMs);

  Status readSts(uint8_t* status, uint16_t* burstCount);
  Status readAccess(uint8_t* access);

  // Time spent waiting for dataAvail during the last transmit() (ms).
  uint32_t lastExecMs() const { return lastExecMs_; }

 private:
  Status writeSts(uint8_t value);
  Status waitSts(uint8_t mask, uint8_t value, uint32_t timeoutMs, uint8_t* lastStatus = nullptr);
  Status waitBurstCount(uint16_t* burstCount, uint32_t timeoutMs);
  Status writeFifo(const uint8_t* data, size_t len);
  Status readFifo(uint8_t* data, size_t len);
  Status transmitInner(const uint8_t* cmd, size_t cmdLen, uint8_t* rsp, size_t rspCap,
                       size_t* rspLen, uint32_t execTimeoutMs);

  TisSpi& spi_;
  uint32_t lastExecMs_ = 0;
};

}  // namespace tpm
