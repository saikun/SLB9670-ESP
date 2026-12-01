#!/usr/bin/env python3
"""PC-side client for the SLB9670 (TPM 2.0) RNG bridge on ESP32.

Examples:
    python slb9670_rng.py --port COM16 info
    python slb9670_rng.py --port COM16 get 64 --hex
    python slb9670_rng.py --port COM16 get 1048576 -o random.bin
    python slb9670_rng.py --port COM16 get 4096 > random.bin
    python slb9670_rng.py --port COM16 bench --bytes 65536

Protocol (all little endian, CRC-16/CCITT-FALSE):
    request : A5 | CMD | LEN(2) | PAYLOAD | CRC16(2)                 CRC over CMD..PAYLOAD
    response: 5A | CMD | LEN(2) | PAYLOAD | STATUS | DETAIL(4) | CRC16(2)  CRC over CMD..DETAIL
"""
from __future__ import annotations

import argparse
import binascii
import struct
import sys
import time
from dataclasses import dataclass

import serial

SYNC_REQUEST = 0xA5
SYNC_RESPONSE = 0x5A

CMD_INFO = 0x01
CMD_GET_RANDOM = 0x02
CMD_REINIT = 0x03

STATUS_NAMES = {
    0x00: "OK",
    0x01: "BAD_CRC",
    0x02: "BAD_LENGTH",
    0x03: "UNKNOWN_COMMAND",
    0x04: "TRANSPORT_ERROR",
    0x05: "TPM_ERROR",
    0x06: "FRAME_TIMEOUT",
}

# tpm::Status values (DETAIL of TRANSPORT_ERROR)
TRANSPORT_NAMES = {
    0: "Ok", 1: "InvalidArgument", 2: "WaitStateTimeout", 3: "Timeout",
    4: "LocalityDenied", 5: "StateError", 6: "BufferTooSmall", 7: "BadResponse",
}

TPM_RC_NAMES = {
    0x000: "TPM_RC_SUCCESS",
    0x100: "TPM_RC_INITIALIZE",
    0x101: "TPM_RC_FAILURE",
    0x908: "TPM_RC_YIELDED",
    0x90A: "TPM_RC_TESTING",
    0x922: "TPM_RC_RETRY",
}

NO_BOOT_STARTUP = 0xFFFFFFFF
MAX_RANDOM_PER_REQUEST = 4096
TPM_BYTES_PER_SEC_MIN = 5000  # conservative, for timeouts (measured ~12 KB/s)


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    return binascii.crc_hqx(data, 0xFFFF)


class BridgeError(Exception):
    pass


class DeviceError(BridgeError):
    """The device answered with a non-OK status."""

    def __init__(self, cmd: int, status: int, detail: int):
        self.cmd, self.status, self.detail = cmd, status, detail
        super().__init__(f"cmd 0x{cmd:02X}: {describe_status(status, detail)}")


def describe_status(status: int, detail: int) -> str:
    name = STATUS_NAMES.get(status, f"0x{status:02X}")
    if status == 0x04:
        return f"{name} ({TRANSPORT_NAMES.get(detail, detail)})"
    if status == 0x05:
        return f"{name} (rc=0x{detail:03X} {TPM_RC_NAMES.get(detail, '')})".rstrip()
    if status == 0x00:
        return name
    return f"{name} (detail=0x{detail:X})"


@dataclass
class DeviceInfo:
    protocol_version: int
    vid: int
    did: int
    rid: int
    spi_clock_hz: int
    boot_startup_rc: int
    tpm_ready: bool
    max_random_per_request: int
    uart_baud: int

    @classmethod
    def parse(cls, p: bytes) -> "DeviceInfo":
        if len(p) < 21:
            raise BridgeError(f"INFO payload too short ({len(p)} bytes)")
        ver, vid, did, rid, clk, rc, ready, maxreq, baud = struct.unpack("<BHHBIIBHI", p[:21])
        return cls(ver, vid, did, rid, clk, rc, bool(ready), maxreq, baud)


class Slb9670Rng:
    def __init__(self, port: str, baud: int = 921600, retries: int = 3):
        self.retries = retries
        # Link statistics (for long-running stability checks).
        self.requests = 0        # successful transactions
        self.retry_count = 0     # resends caused by framing / CRC problems
        self.max_latency_s = 0.0 # slowest successful transaction
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 1.0
        # Do not toggle DTR/RTS: on ESP32 dev boards they drive EN / IO0 (auto reset).
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

    def close(self) -> None:
        self.ser.close()

    def __enter__(self) -> "Slb9670Rng":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # --- framing -----------------------------------------------------------

    def _send(self, cmd: int, payload: bytes = b"") -> None:
        body = struct.pack("<BH", cmd, len(payload)) + payload
        self.ser.write(bytes([SYNC_REQUEST]) + body + struct.pack("<H", crc16(body)))
        self.ser.flush()

    def _read_exact(self, n: int, deadline: float) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            if time.perf_counter() > deadline:
                raise BridgeError(f"timeout: got {len(buf)} of {n} bytes")
            buf += self.ser.read(n - len(buf))
        return bytes(buf)

    def _receive(self, cmd: int, timeout_s: float) -> tuple[bytes, int, int]:
        deadline = time.perf_counter() + timeout_s
        # Skip anything before the sync byte (e.g. boot text, stale output).
        while True:
            b = self._read_exact(1, deadline)
            if b[0] == SYNC_RESPONSE:
                break
        hdr = self._read_exact(3, deadline)
        rcmd, length = struct.unpack("<BH", hdr)
        rest = self._read_exact(length + 5 + 2, deadline)
        payload, trailer, rx_crc = rest[:length], rest[length:length + 5], rest[length + 5:]
        if crc16(hdr + payload + trailer) != struct.unpack("<H", rx_crc)[0]:
            raise BridgeError("response CRC mismatch")
        if rcmd != cmd:
            raise BridgeError(f"response for cmd 0x{rcmd:02X}, expected 0x{cmd:02X}")
        status, detail = struct.unpack("<BI", trailer)
        return payload, status, detail

    def _transact(self, cmd: int, payload: bytes = b"", timeout_s: float = 2.0) -> bytes:
        last_err: Exception | None = None
        for attempt in range(self.retries):
            if attempt:
                self.retry_count += 1
                print(f"\n[retry {attempt}] {last_err}", file=sys.stderr)
            self.ser.reset_input_buffer()
            t0 = time.perf_counter()
            self._send(cmd, payload)
            try:
                data, status, detail = self._receive(cmd, timeout_s)
            except BridgeError as e:  # framing problem: resync and retry
                last_err = e
                time.sleep(0.1)
                continue
            if status in (0x01, 0x06):  # BAD_CRC / FRAME_TIMEOUT: request garbled, retry
                last_err = DeviceError(cmd, status, detail)
                continue
            if status != 0x00:
                raise DeviceError(cmd, status, detail)
            self.requests += 1
            self.max_latency_s = max(self.max_latency_s, time.perf_counter() - t0)
            return data
        raise BridgeError(f"giving up after {self.retries} attempts: {last_err}")

    # --- commands ----------------------------------------------------------

    def info(self) -> DeviceInfo:
        return DeviceInfo.parse(self._transact(CMD_INFO))

    def reinit(self) -> None:
        self._transact(CMD_REINIT, timeout_s=10.0)

    def get_random(self, n: int) -> bytes:
        """Returns n random bytes (any size; split into <= 4096-byte requests)."""
        out = bytearray()
        while len(out) < n:
            chunk = min(n - len(out), MAX_RANDOM_PER_REQUEST)
            timeout = 2.0 + chunk / TPM_BYTES_PER_SEC_MIN
            out += self._transact(CMD_GET_RANDOM, struct.pack("<H", chunk), timeout)
        return bytes(out)


# --- CLI -------------------------------------------------------------------

def cmd_info(rng: Slb9670Rng, args) -> int:
    i = rng.info()
    boot = ("not attempted" if i.boot_startup_rc == NO_BOOT_STARTUP
            else f"rc=0x{i.boot_startup_rc:03X} {TPM_RC_NAMES.get(i.boot_startup_rc, '')}")
    print(f"protocol version : {i.protocol_version}")
    print(f"TPM VID / DID    : 0x{i.vid:04X} / 0x{i.did:04X}"
          f"{'  (Infineon SLB9670)' if (i.vid, i.did) == (0x15D1, 0x001B) else ''}")
    print(f"TPM RID          : 0x{i.rid:02X}")
    print(f"TPM ready        : {'yes' if i.tpm_ready else 'no'}")
    print(f"boot Startup     : {boot}")
    print(f"SPI clock        : {i.spi_clock_hz / 1e6:g} MHz")
    print(f"UART baud        : {i.uart_baud}")
    print(f"max per request  : {i.max_random_per_request} bytes")
    return 0


def cmd_get(rng: Slb9670Rng, args) -> int:
    remaining = args.count
    out = open(args.output, "wb") if args.output else None
    done = 0
    t0 = time.perf_counter()
    try:
        while remaining > 0:
            n = min(remaining, args.block)
            data = rng.get_random(n)
            if args.hex:
                for off in range(0, len(data), 16):
                    print(f"{done + off:08X}: {data[off:off + 16].hex(' ').upper()}")
            elif out:
                out.write(data)
            else:
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()
            done += n
            remaining -= n
            if out and not args.quiet:
                rate = done / max(time.perf_counter() - t0, 1e-9)
                print(f"\r{done}/{args.count} bytes ({rate / 1024:.1f} KiB/s)",
                      end="", file=sys.stderr, flush=True)
    finally:
        if out:
            out.close()
            if not args.quiet:
                print(file=sys.stderr)
        if not args.quiet and (out or args.hex):
            dt = time.perf_counter() - t0
            print(f"{done} bytes in {dt:.1f} s ({done / max(dt, 1e-9):,.0f} bytes/s), "
                  f"requests={rng.requests} retries={rng.retry_count} "
                  f"max latency={rng.max_latency_s * 1000:.0f} ms", file=sys.stderr)
    return 0


def cmd_bench(rng: Slb9670Rng, args) -> int:
    rng.get_random(64)  # warm-up
    t0 = time.perf_counter()
    data = rng.get_random(args.bytes)
    dt = time.perf_counter() - t0
    print(f"{len(data)} bytes in {dt:.3f} s -> {len(data) / dt:,.0f} bytes/s "
          f"({len(data) * 8 / dt / 1000:.1f} kbit/s)")
    return 0


def cmd_reinit(rng: Slb9670Rng, args) -> int:
    rng.reinit()
    print("reinit: OK")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial port, e.g. COM16 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600)
    sub = ap.add_subparsers(dest="command", required=True)

    sub.add_parser("info", help="show device / TPM information")

    g = sub.add_parser("get", help="fetch random bytes")
    g.add_argument("count", type=int, help="number of bytes")
    g.add_argument("-o", "--output", help="write to file (default: raw bytes to stdout)")
    g.add_argument("--hex", action="store_true", help="print a hex dump instead")
    g.add_argument("--block", type=int, default=65536, help="bytes per progress step")
    g.add_argument("-q", "--quiet", action="store_true", help="no progress output")

    b = sub.add_parser("bench", help="measure throughput")
    b.add_argument("--bytes", type=int, default=65536)

    sub.add_parser("reinit", help="re-acquire locality 0 and send TPM2_Startup")

    args = ap.parse_args()
    handlers = {"info": cmd_info, "get": cmd_get, "bench": cmd_bench, "reinit": cmd_reinit}
    try:
        with Slb9670Rng(args.port, args.baud) as rng:
            return handlers[args.command](rng, args)
    except (BridgeError, serial.SerialException) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
