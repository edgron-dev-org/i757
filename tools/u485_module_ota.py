# SPDX-License-Identifier: LicenseRef-Edgron-Source-Available
# Copyright (c) 2026 Edgron. See LICENSE at the SDK root.
"""u485_module_ota.py - update the firmware of one Edgron expansion module over a USB-RS485 adapter.

The module is reached the same way as with u485_quickstart.py (through the EX-BUS board, A/B on the
adapter). The image is sent with the module's own bus update commands (Modbus user function codes
0x41 BEGIN, 0x42 DATA, 0x43 COMMIT, 0x44 STATUS). The module writes it to its spare flash bank,
checks a CRC-32 over the whole image, and only then switches banks and restarts. If the transfer is
interrupted or the CRC does not match, nothing is switched and the running firmware stays as it is.
A new firmware that does not answer on the bus for three restarts is rolled back automatically.

Configuration and calibration are stored outside the firmware image and are kept.

Usage:
  python u485_module_ota.py --port COM7 --addr 5 --image PH_EC_v0.42.bin
  python u485_module_ota.py --port COM7 --addr 5 --image PH_EC_v0.42.bin --baud 9600 --type 2
  python u485_module_ota.py --port COM7 --addr 5 --info          # identity only, changes nothing

  --type   expected module type (1 EX_16DO, 2 PH_EC, 3 EX_16DI, 5 EX_8AI); the update is refused
           when the module at --addr reports another type. Default: 2.

Needs Python 3.8+ and pyserial:  pip install pyserial
Keep the module powered and the cable in place until the script prints the new version.
Other masters on the same RS-485 line must be stopped for the duration (close Modbus Poll).
"""
import argparse, struct, sys, time, zlib
try:
    import serial
except ImportError:
    sys.exit("pyserial not installed: pip install pyserial")

BLOCK = 240                     # payload bytes per DATA frame (fixed by the module)
IMAGE_MAX = 56 * 1024           # the last flash sector of the bank holds the configuration
TYPES = {1: "EX_16DO", 2: "PH_EC", 3: "EX_16DI", 5: "EX_8AI"}


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class Bus:
    def __init__(self, port, baud):
        self.baud = baud
        self.s = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0.05)
        self.gap = max(0.005, 40.0 / baud)          # 3.5 characters of silence, with margin

    def txrx(self, addr, pdu, want, timeout=1.0):
        """Send one request, return the reply PDU (without address and CRC) or None."""
        frame = bytes([addr]) + bytes(pdu)
        frame += struct.pack("<H", crc16(frame))
        self.s.reset_input_buffer()
        time.sleep(self.gap)
        self.s.write(frame)
        self.s.flush()
        need = 1 + want + 2
        buf = b""
        t_end = time.time() + timeout + len(frame) * 11.0 / self.baud
        while time.time() < t_end:
            chunk = self.s.read(need - len(buf) if len(buf) < need else 1)
            if chunk:
                buf += chunk
                # an exception reply is 5 bytes: addr, fc|0x80, code, crc
                if len(buf) >= 5 and (buf[1] & 0x80) and crc16(buf[:5]) == 0:
                    return buf[1:3]
                if len(buf) >= need and crc16(buf[:need]) == 0:
                    return buf[1:need - 2]
        return None

    def ident(self, addr):
        """FC04 0x0000..0x0002: (hardware/flags word, module type, firmware version) or None."""
        r = self.txrx(addr, [0x04, 0x00, 0x00, 0x00, 0x03], 2 + 6)
        if r is None or r[0] != 0x04 or len(r) < 8:
            return None
        return struct.unpack(">HHH", r[2:8])


def ver(v):
    return "v%d.%d (0x%04X)" % (v >> 8, v & 0xFF, v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial port of the USB-RS485 adapter, e.g. COM7 or /dev/ttyUSB0")
    ap.add_argument("--addr", type=int, required=True, help="slave address of the module (1..16)")
    ap.add_argument("--baud", type=int, default=9600, help="baud rate the module is running at (default 9600)")
    ap.add_argument("--image", help="firmware image (.bin) for this module type")
    ap.add_argument("--type", type=int, default=2, help="expected module type (default 2 = PH_EC)")
    ap.add_argument("--info", action="store_true", help="print the module identity and exit")
    a = ap.parse_args()
    if not 1 <= a.addr <= 247:
        sys.exit("--addr must be a single module address (broadcast is not accepted for updates)")

    bus = Bus(a.port, a.baud)
    idn = None
    for _ in range(3):
        idn = bus.ident(a.addr)
        if idn:
            break
    if not idn:
        sys.exit("no answer from address %d at %d baud - check wiring, address and baud rate" % (a.addr, a.baud))
    print("module at address %d: type %d (%s), firmware %s" % (a.addr, idn[1], TYPES.get(idn[1], "?"), ver(idn[2])))
    if a.info:
        return
    if not a.image:
        sys.exit("--image is required (or use --info)")
    if idn[1] != a.type:
        sys.exit("module type is %d, expected %d - refusing to send this image" % (idn[1], a.type))

    img = open(a.image, "rb").read()
    if not 1024 <= len(img) <= IMAGE_MAX:
        sys.exit("image size %d is outside 1 KB..56 KB - not a module firmware image" % len(img))
    crc = zlib.crc32(img) & 0xFFFFFFFF
    nblk = (len(img) + BLOCK - 1) // BLOCK
    print("image %s: %d bytes, crc32 %08x, %d blocks" % (a.image, len(img), crc, nblk))

    # BEGIN: the module erases its spare bank, STATUS turns to 2 (ready) when done.
    # A lost reply is covered: STATUS tells whether the module took the BEGIN.
    begin = bytes([0x41]) + struct.pack(">II", len(img), crc)
    ready, t0 = False, time.time()
    for _ in range(4):
        r = bus.txrx(a.addr, begin, 2)
        if r is not None and r[0] == 0x41 and r[1] != 0:
            sys.exit("BEGIN refused (%s) - nothing was changed" % r.hex())
        for _ in range(40):
            r = bus.txrx(a.addr, [0x44], 9, timeout=0.5)
            if r and r[0] == 0x44 and r[1] == 2 and ((r[3] << 8) | r[4]) == 0:
                ready = True
                break
            if r and r[0] == 0x44 and r[1] == 0:
                break                                # the BEGIN never arrived: send it again
            time.sleep(0.1)
        if ready or time.time() - t0 > 20:
            break
    if not ready:
        sys.exit("the module did not get ready for the transfer - nothing was switched; try again")

    # DATA: stop-and-wait, the module tells which block it expects next
    seq, fails, t0 = 0, 0, time.time()
    while seq < nblk:
        part = img[seq * BLOCK:(seq + 1) * BLOCK]
        r = bus.txrx(a.addr, bytes([0x42]) + struct.pack(">H", seq) + part, 4)
        if r and r[0] == 0x42 and len(r) >= 4:
            nxt = (r[2] << 8) | r[3]
            if nxt > seq:                         # accepted now, or accepted earlier and the reply was lost
                fails = 0
            else:
                fails += 1
            seq = nxt                             # always send the block the module asks for
        else:
            fails += 1
        if fails > 8:
            sys.exit("\ntransfer failed at block %d - nothing was switched, the module keeps its firmware; "
                     "run the script again" % seq)
        if seq % 10 == 0 or seq == nblk:
            sys.stdout.write("\r  block %d/%d" % (seq, nblk))
            sys.stdout.flush()
    print("  (%.0f s)" % (time.time() - t0))

    # pre-check: both sides must have the same CRC before COMMIT
    r = None
    for _ in range(4):
        r = bus.txrx(a.addr, [0x44], 9)
        if r and r[0] == 0x44:
            break
    if not r or r[0] != 0x44 or struct.unpack(">I", r[5:9])[0] != crc:
        sys.exit("CRC check before commit failed - nothing was switched; run the script again")
    # COMMIT. Its reply can be lost on the line, and the module restarts 20 ms after accepting it,
    # so the answer that counts is the firmware version the module reports afterwards.
    r = bus.txrx(a.addr, [0x43], 2)
    if r and r[0] == 0x43 and r[1] != 0:
        sys.exit("COMMIT refused (code %d) - nothing was switched, the module keeps its firmware" % r[1])
    print("committed; waiting for the module to restart ..." if r else
          "no reply to COMMIT; checking which firmware the module runs ...")

    # the first valid request after the restart confirms the new firmware to the module
    time.sleep(2.0)
    new = None
    for _ in range(20):
        new = bus.ident(a.addr)
        if new:
            break
        time.sleep(0.5)
    if not new:
        sys.exit("the module does not answer at %d baud after the restart. If its power-up baud rate "
                 "(0x0281) differs, look for it with u485_quickstart.py --baud scan. A firmware that "
                 "stays silent is rolled back by the module after three restarts." % a.baud)
    print("module at address %d now runs firmware %s" % (a.addr, ver(new[2])))
    if new[2] == idn[2]:
        print("the version did not change: the image is the same version, the COMMIT did not reach the "
              "module, or the module rolled back. Run the script again.")


if __name__ == "__main__":
    main()
