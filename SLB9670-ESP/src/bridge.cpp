#include "bridge.h"

namespace bridge {

namespace {

constexpr uint32_t kFrameTimeoutMs = 100;   // max gap inside a request frame
constexpr size_t kMaxRequestPayload = 16;
constexpr uint32_t kDrainQuietMs = 50;
constexpr uint32_t kDrainMaxMs = 500;

void putLe16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}

void putLe32(uint8_t* p, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i));
}

}  // namespace

uint16_t crc16Update(uint16_t crc, const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

bool Bridge::readExact(uint8_t* buf, size_t len) {
  return io_.readBytes(buf, len) == len;
}

// Discards input until the line has been quiet for a while, so that the rest of
// a broken frame is not interpreted as text commands.
void Bridge::drainInput() {
  const uint32_t start = millis();
  uint32_t lastRx = millis();
  while (millis() - lastRx < kDrainQuietMs && millis() - start < kDrainMaxMs) {
    while (io_.available()) {
      io_.read();
      lastRx = millis();
    }
    delay(1);
  }
}

void Bridge::beginResponse(uint8_t cmd, uint16_t len) {
  uint8_t hdr[4] = {kSyncResponse, cmd, 0, 0};
  putLe16(hdr + 2, len);
  io_.write(hdr, sizeof(hdr));
  crc_ = crc16Update(0xFFFF, hdr + 1, 3);
}

void Bridge::writePayload(const uint8_t* data, size_t len) {
  io_.write(data, len);
  crc_ = crc16Update(crc_, data, len);
}

void Bridge::endResponse(uint8_t status, uint32_t detail) {
  uint8_t trailer[7];
  trailer[0] = status;
  putLe32(trailer + 1, detail);
  crc_ = crc16Update(crc_, trailer, 5);
  putLe16(trailer + 5, crc_);
  io_.write(trailer, sizeof(trailer));
  io_.flush();
}

void Bridge::sendEmpty(uint8_t cmd, uint8_t status, uint32_t detail) {
  beginResponse(cmd, 0);
  endResponse(status, detail);
}

void Bridge::handleFrame() {
  io_.setTimeout(kFrameTimeoutMs);

  uint8_t hdr[3];
  if (!readExact(hdr, sizeof(hdr))) {
    ++framesBad_;
    sendEmpty(0, kStatusFrameTimeout, 0);
    drainInput();
    return;
  }
  const uint8_t cmd = hdr[0];
  const uint16_t len = static_cast<uint16_t>(hdr[1] | (hdr[2] << 8));
  if (len > kMaxRequestPayload) {
    ++framesBad_;
    sendEmpty(cmd, kStatusBadLength, len);
    drainInput();
    return;
  }

  uint8_t payload[kMaxRequestPayload];
  uint8_t crcBytes[2];
  if (!readExact(payload, len) || !readExact(crcBytes, sizeof(crcBytes))) {
    ++framesBad_;
    sendEmpty(cmd, kStatusFrameTimeout, 0);
    drainInput();
    return;
  }
  const uint16_t rxCrc = static_cast<uint16_t>(crcBytes[0] | (crcBytes[1] << 8));
  const uint16_t calc = crc16Update(crc16Update(0xFFFF, hdr, sizeof(hdr)), payload, len);
  if (rxCrc != calc) {
    ++framesBad_;
    sendEmpty(cmd, kStatusBadCrc, calc);
    drainInput();
    return;
  }

  ++framesOk_;
  switch (cmd) {
    case kCmdInfo:      handleInfo(); break;
    case kCmdGetRandom: handleGetRandom(payload, len); break;
    case kCmdReinit:    handleReinit(); break;
    default:            sendEmpty(cmd, kStatusUnknownCommand, cmd); break;
  }
}

bool Bridge::ensureReady(uint8_t* status, uint32_t* detail) {
  if (hooks_.isReady()) return true;
  const tpm2::Result r = hooks_.init();
  if (tpm2::startupUsable(r)) return true;
  if (r.status != tpm::Status::Ok) {
    *status = kStatusTransportError;
    *detail = static_cast<uint32_t>(r.status);
  } else {
    *status = kStatusTpmError;
    *detail = r.rc;
  }
  return false;
}

// Payload (21 bytes):
//   u8  protocolVersion | u16 vid | u16 did | u8 rid | u32 spiClockHz |
//   u32 bootStartupRc   | u8 tpmReady | u16 maxRandomPerRequest | u32 uartBaud
void Bridge::handleInfo() {
  uint8_t didVid[4] = {0};
  uint8_t rid = 0;
  const tpm::Status s1 = spi_.readRegister(tpm::kRegDidVid0, didVid, sizeof(didVid));
  const tpm::Status s2 = spi_.readRegister(tpm::kRegRid0, &rid, 1);

  uint8_t p[21];
  p[0] = kProtocolVersion;
  p[1] = didVid[0];  // VID (LE as read from the TIS register)
  p[2] = didVid[1];
  p[3] = didVid[2];  // DID
  p[4] = didVid[3];
  p[5] = rid;
  putLe32(p + 6, spi_.clock());
  putLe32(p + 10, hooks_.bootStartupRc());
  p[14] = hooks_.isReady() ? 1 : 0;
  putLe16(p + 15, kMaxRandomPerRequest);
  putLe32(p + 17, uartBaud_);

  const tpm::Status st = s1 != tpm::Status::Ok ? s1 : s2;
  beginResponse(kCmdInfo, sizeof(p));
  writePayload(p, sizeof(p));
  endResponse(st == tpm::Status::Ok ? kStatusOk : kStatusTransportError,
              static_cast<uint32_t>(st));
}

void Bridge::handleGetRandom(const uint8_t* payload, uint16_t len) {
  if (len != 2) {
    sendEmpty(kCmdGetRandom, kStatusBadLength, len);
    return;
  }
  const uint16_t count = static_cast<uint16_t>(payload[0] | (payload[1] << 8));
  if (count == 0 || count > kMaxRandomPerRequest) {
    sendEmpty(kCmdGetRandom, kStatusBadLength, count);
    return;
  }

  uint8_t status = kStatusOk;
  uint32_t detail = 0;
  if (!ensureReady(&status, &detail)) {
    sendEmpty(kCmdGetRandom, status, detail);
    return;
  }

  // Stream each TPM2_GetRandom result as soon as it arrives.
  beginResponse(kCmdGetRandom, count);
  uint8_t chunk[tpm2::Tpm2::kMaxRandomPerCall];
  size_t done = 0;
  while (done < count) {
    size_t want = count - done;
    if (want > sizeof(chunk)) want = sizeof(chunk);
    uint16_t got = 0;
    tpm2::Result r = tpm_.getRandomOnce(chunk, static_cast<uint16_t>(want), &got);
    if (!r.ok()) {
      // One recovery attempt: re-acquire locality / Startup and retry.
      if (tpm2::startupUsable(hooks_.init())) {
        r = tpm_.getRandomOnce(chunk, static_cast<uint16_t>(want), &got);
      }
    }
    if (!r.ok()) {
      if (r.status != tpm::Status::Ok) {
        status = kStatusTransportError;
        detail = static_cast<uint32_t>(r.status);
      } else {
        status = kStatusTpmError;
        detail = r.rc;
      }
      break;
    }
    writePayload(chunk, got);
    done += got;
  }

  // Keep the frame length consistent; the PC discards the data on error.
  memset(chunk, 0, sizeof(chunk));
  while (done < count) {
    const size_t n = count - done < sizeof(chunk) ? count - done : sizeof(chunk);
    writePayload(chunk, n);
    done += n;
  }
  endResponse(status, detail);
}

void Bridge::handleReinit() {
  const tpm2::Result r = hooks_.init();
  if (tpm2::startupUsable(r)) {
    sendEmpty(kCmdReinit, kStatusOk, r.rc);
  } else if (r.status != tpm::Status::Ok) {
    sendEmpty(kCmdReinit, kStatusTransportError, static_cast<uint32_t>(r.status));
  } else {
    sendEmpty(kCmdReinit, kStatusTpmError, r.rc);
  }
}

}  // namespace bridge
