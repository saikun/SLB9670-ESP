// Binary UART protocol between the PC and the ESP32 (phase 4).
//
// All multi-byte fields are little endian. CRC is CRC-16/CCITT-FALSE
// (poly 0x1021, init 0xFFFF, no reflection, no final XOR).
//
// Request  (PC -> ESP32):
//   0xA5 | CMD(1) | LEN(2) | PAYLOAD(LEN) | CRC16(2)
//   CRC over CMD..PAYLOAD
//
// Response (ESP32 -> PC):
//   0x5A | CMD(1) | LEN(2) | PAYLOAD(LEN) | STATUS(1) | DETAIL(4) | CRC16(2)
//   CRC over CMD..DETAIL. STATUS/DETAIL come last so that random data can be
//   streamed while it is generated; on failure the payload is zero-padded and
//   must be discarded by the PC.
//
// Any byte other than 0xA5 outside a frame is treated as a text diagnostic
// command (see main.cpp).
#pragma once

#include <Arduino.h>

#include "tpm2.h"
#include "tpm_tis_spi.h"

namespace bridge {

constexpr uint8_t kSyncRequest  = 0xA5;
constexpr uint8_t kSyncResponse = 0x5A;
constexpr uint8_t kProtocolVersion = 1;

enum Command : uint8_t {
  kCmdInfo      = 0x01,  // -> device information (see InfoPayload in README)
  kCmdGetRandom = 0x02,  // u16 count (1..kMaxRandomPerRequest) -> count random bytes
  kCmdReinit    = 0x03,  // re-acquire locality 0 + TPM2_Startup
};

enum Status : uint8_t {
  kStatusOk             = 0x00,
  kStatusBadCrc         = 0x01,
  kStatusBadLength      = 0x02,
  kStatusUnknownCommand = 0x03,
  kStatusTransportError = 0x04,  // DETAIL = tpm::Status (SPI / TIS level)
  kStatusTpmError       = 0x05,  // DETAIL = TPM response code
  kStatusFrameTimeout   = 0x06,  // request frame incomplete
};

constexpr uint16_t kMaxRandomPerRequest = 4096;
constexpr uint32_t kNoBootStartup = 0xFFFFFFFF;

// Hooks into the TPM state owned by main.cpp.
struct Hooks {
  bool (*isReady)();             // locality held and Startup done
  tpm2::Result (*init)();        // locality 0 + TPM2_Startup
  uint32_t (*bootStartupRc)();   // kNoBootStartup if not attempted
};

class Bridge {
 public:
  Bridge(Stream& io, tpm::TisSpi& spi, tpm2::Tpm2& tpm, const Hooks& hooks, uint32_t uartBaud)
      : io_(io), spi_(spi), tpm_(tpm), hooks_(hooks), uartBaud_(uartBaud) {}

  // Call after the 0xA5 sync byte has been read from io.
  void handleFrame();

  // Counters for diagnostics.
  uint32_t framesOk() const { return framesOk_; }
  uint32_t framesBad() const { return framesBad_; }

 private:
  bool readExact(uint8_t* buf, size_t len);
  void drainInput();

  // Streaming response writer.
  void beginResponse(uint8_t cmd, uint16_t len);
  void writePayload(const uint8_t* data, size_t len);
  void endResponse(uint8_t status, uint32_t detail);
  void sendEmpty(uint8_t cmd, uint8_t status, uint32_t detail);

  void handleInfo();
  void handleGetRandom(const uint8_t* payload, uint16_t len);
  void handleReinit();
  // Ensures the TPM is usable; on failure fills status/detail and returns false.
  bool ensureReady(uint8_t* status, uint32_t* detail);

  Stream& io_;
  tpm::TisSpi& spi_;
  tpm2::Tpm2& tpm_;
  Hooks hooks_;
  uint32_t uartBaud_;
  uint16_t crc_ = 0;
  uint32_t framesOk_ = 0;
  uint32_t framesBad_ = 0;
};

uint16_t crc16Update(uint16_t crc, const uint8_t* data, size_t len);

}  // namespace bridge
