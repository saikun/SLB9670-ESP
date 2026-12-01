#include "tpm_tis_spi.h"

namespace tpm {

const char* statusToString(Status s) {
  switch (s) {
    case Status::Ok:               return "OK";
    case Status::InvalidArgument:  return "InvalidArgument";
    case Status::WaitStateTimeout: return "WaitStateTimeout";
    case Status::Timeout:          return "Timeout";
    case Status::LocalityDenied:   return "LocalityDenied";
    case Status::StateError:       return "StateError";
    case Status::BufferTooSmall:   return "BufferTooSmall";
    case Status::BadResponse:      return "BadResponse";
  }
  return "Unknown";
}

TisSpi::TisSpi(SPIClass& spi, int8_t pinSck, int8_t pinMiso, int8_t pinMosi,
               int8_t pinCs, int8_t pinRst)
    : spi_(spi),
      pinSck_(pinSck),
      pinMiso_(pinMiso),
      pinMosi_(pinMosi),
      pinCs_(pinCs),
      pinRst_(pinRst) {}

void TisSpi::begin(uint32_t clockHz) {
  clockHz_ = clockHz;

  // Deassert CS# before the bus starts toggling so the TPM ignores any glitches.
  pinMode(pinCs_, OUTPUT);
  digitalWrite(pinCs_, HIGH);

  pinMode(pinRst_, OUTPUT);
  digitalWrite(pinRst_, HIGH);

  // CS# is driven manually: it must stay low across header, wait states and data.
  spi_.begin(pinSck_, pinMiso_, pinMosi_, -1);
}

void TisSpi::hardwareReset(uint32_t assertMs, uint32_t settleMs) {
  digitalWrite(pinCs_, HIGH);
  digitalWrite(pinRst_, LOW);
  delay(assertMs);
  digitalWrite(pinRst_, HIGH);
  delay(settleMs);
}

Status TisSpi::readRegister(uint32_t addr, uint8_t* buf, size_t len) {
  return transfer(true, addr, buf, nullptr, len);
}

Status TisSpi::writeRegister(uint32_t addr, const uint8_t* buf, size_t len) {
  return transfer(false, addr, nullptr, buf, len);
}

Status TisSpi::transfer(bool isRead, uint32_t addr, uint8_t* rx, const uint8_t* tx,
                        size_t len) {
  lastWaitStates_ = 0;
  if (len == 0 || len > kMaxTransfer) return Status::InvalidArgument;

  const uint8_t header[4] = {
      static_cast<uint8_t>((isRead ? 0x80 : 0x00) | (len - 1)),
      static_cast<uint8_t>(addr >> 16),
      static_cast<uint8_t>(addr >> 8),
      static_cast<uint8_t>(addr),
  };

  Status status = Status::Ok;

  spi_.beginTransaction(SPISettings(clockHz_, MSBFIRST, SPI_MODE0));
  digitalWrite(pinCs_, LOW);

  for (size_t i = 0; i < sizeof(header); ++i) {
    lastHeaderMiso_[i] = spi_.transfer(header[i]);
  }

  // Wait state handling: bit0 of the MISO byte received with header byte 3
  // tells whether the TPM is ready. If not, clock single bytes until it is.
  uint8_t flag = lastHeaderMiso_[3];
  while ((flag & 0x01) == 0) {
    if (lastWaitStates_ >= kMaxWaitStates) {
      status = Status::WaitStateTimeout;
      break;
    }
    flag = spi_.transfer(0x00);
    ++lastWaitStates_;
  }

  if (status == Status::Ok) {
    if (isRead) {
      for (size_t i = 0; i < len; ++i) rx[i] = spi_.transfer(0x00);
    } else {
      for (size_t i = 0; i < len; ++i) spi_.transfer(tx[i]);
    }
  }

  // Raising CS# ends (or, on timeout, aborts) the frame.
  digitalWrite(pinCs_, HIGH);
  spi_.endTransaction();

  ++stats_.transfers;
  if (lastWaitStates_ > 0) {
    ++stats_.withWait;
    stats_.totalWaitBytes += lastWaitStates_;
    if (lastWaitStates_ > stats_.maxWait) stats_.maxWait = lastWaitStates_;
  }
  if (status == Status::WaitStateTimeout) ++stats_.timeouts;

  return status;
}

}  // namespace tpm
