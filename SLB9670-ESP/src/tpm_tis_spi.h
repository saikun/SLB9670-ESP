// TPM 2.0 TIS (FIFO) register access over SPI (TCG PC Client Platform TPM Profile).
//
// SPI frame format:
//   Byte 0 : bit7 = 1 for read / 0 for write, bit6 = 0, bits5:0 = (transfer size - 1)
//   Byte 1-3 : 24-bit register address, big endian (e.g. 0xD4 0x0F 0x00)
//   [wait states] : if bit0 of the MISO byte clocked in during header byte 3 is 0,
//                   the TPM is inserting a wait state. The host keeps clocking one
//                   byte at a time (CS# held low) until a MISO byte has bit0 == 1.
//   Data : 1..64 bytes
#pragma once

#include <Arduino.h>
#include <SPI.h>

namespace tpm {

// Locality 0 TIS register addresses
constexpr uint32_t kRegAccess0 = 0xD40000;  // TPM_ACCESS_0   (1 byte)
constexpr uint32_t kRegDidVid0 = 0xD40F00;  // TPM_DID_VID_0  (4 bytes, little endian)
constexpr uint32_t kRegRid0    = 0xD40F04;  // TPM_RID_0      (1 byte)

constexpr uint16_t kVidInfineon = 0x15D1;
constexpr uint16_t kDidSlb9670  = 0x001B;

enum class Status : uint8_t {
  Ok,
  InvalidArgument,   // len == 0 or len > kMaxTransfer
  WaitStateTimeout,  // TPM never released the wait state
};

const char* statusToString(Status s);

class TisSpi {
 public:
  static constexpr size_t kMaxTransfer = 64;     // max data bytes per SPI frame
  static constexpr uint16_t kMaxWaitStates = 50; // same retry limit as Linux tpm_tis_spi

  TisSpi(SPIClass& spi, int8_t pinSck, int8_t pinMiso, int8_t pinMosi,
         int8_t pinCs, int8_t pinRst);

  // Configures pins and the SPI bus. Does not reset the TPM.
  void begin(uint32_t clockHz);
  // Releases the SPI pins (e.g. to drive them as plain GPIOs for diagnostics).
  void end() { spi_.end(); }
  void setClock(uint32_t clockHz) { clockHz_ = clockHz; }
  uint32_t clock() const { return clockHz_; }

  // Drives RST# low for assertMs, releases it and waits settleMs.
  void hardwareReset(uint32_t assertMs = 10, uint32_t settleMs = 100);

  Status readRegister(uint32_t addr, uint8_t* buf, size_t len);
  Status writeRegister(uint32_t addr, const uint8_t* buf, size_t len);

  // Diagnostics for the most recent transfer.
  uint16_t lastWaitStates() const { return lastWaitStates_; }
  // MISO bytes clocked in while the 4-byte header was sent.
  const uint8_t* lastHeaderMiso() const { return lastHeaderMiso_; }

 private:
  Status transfer(bool isRead, uint32_t addr, uint8_t* rx, const uint8_t* tx, size_t len);

  SPIClass& spi_;
  int8_t pinSck_, pinMiso_, pinMosi_, pinCs_, pinRst_;
  uint32_t clockHz_ = 1000000;
  uint16_t lastWaitStates_ = 0;
  uint8_t lastHeaderMiso_[4] = {0, 0, 0, 0};
};

}  // namespace tpm
