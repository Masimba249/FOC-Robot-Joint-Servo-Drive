#!/usr/bin/env python3
"""Firmware update over CANopen (CiA 302-3 style program download).

Sequence:
  1. 0x1F51 sub1 = 0  (stop program)  -> the application resets into the
                                         bootloader, which sends a boot-up
  2. 0x1F51 sub1 = 3  (clear program) -> bootloader erases slot B
  3. 0x1F50 sub1      (program data)  <- signed image, SDO segmented transfer
  4. 0x1F57 sub1      (flash status)  -> must be 0
  5. 0x1F51 sub1 = 1  (start program) -> bootloader verifies CRC, marks the
                                         image pending and resets; the next
                                         boot installs it, the application
                                         confirms itself after self-test
  6. read 0x100A (software version) and compare with the image header

Examples:
  python tools/flash_can.py --interface pcan --channel PCAN_USBBUS1 --node 1 foc_app.bin
  python tools/flash_can.py --interface socketcan --channel can0 --node 1 foc_app.bin
  python tools/flash_can.py --interface virtual --dry-run foc_app.bin     # CI smoke test

Requires: pip install python-can canopen
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sign_image import verify  # noqa: E402

PROGRAM_DATA = 0x1F50
PROGRAM_CONTROL = 0x1F51
FLASH_STATUS = 0x1F57
SW_VERSION = 0x100A


def wait_bootup(net, node_id: int, timeout: float) -> bool:
    """Wait for a boot-up message (0x700 + id, data 0x00) from the node."""
    seen = threading.Event()

    def on_hb(can_id, data, timestamp):
        if len(data) >= 1 and data[0] == 0:
            seen.set()

    net.subscribe(0x700 + node_id, on_hb)
    try:
        return seen.wait(timeout)
    finally:
        net.unsubscribe(0x700 + node_id, on_hb)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", type=Path, help="signed application binary (foc_app.bin)")
    ap.add_argument("--interface", default="socketcan")
    ap.add_argument("--channel", default="can0")
    ap.add_argument("--bitrate", type=int, default=1_000_000)
    ap.add_argument("--node", type=int, default=1)
    ap.add_argument("--eds", type=Path, default=Path(__file__).resolve().parent / "eds" / "foc_servo_drive.eds")
    ap.add_argument("--dry-run", action="store_true", help="validate the image only")
    args = ap.parse_args()

    data = args.image.read_bytes()
    ok, hdr = verify(data)
    if not ok:
        print(f"error: {args.image} is not a valid signed image (run tools/sign_image.py)")
        return 2
    data = data[:hdr["image_size"]]
    print(f"image v{hdr['version_str']} ({hdr['git_hash']}), {len(data)} bytes, crc {hdr['crc32']:#010x}")
    if args.dry_run:
        return 0

    import canopen

    net = canopen.Network()
    net.connect(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    try:
        node = net.add_node(args.node, str(args.eds) if args.eds.exists() else None)
        node.sdo.RESPONSE_TIMEOUT = 2.0

        print("1/5 stop program -> bootloader")
        try:
            node.sdo.download(PROGRAM_CONTROL, 1, bytes([0]))
        except canopen.SdoAbortedError as e:
            print(f"    application refused ({e}); is the drive disabled?")
            return 3
        except canopen.SdoCommunicationError:
            print("    no answer: assuming the bootloader is already running")
        if not wait_bootup(net, args.node, 5.0):
            print("    (no boot-up seen, continuing)")

        print("2/5 clear program (erasing slot B)")
        node.sdo.RESPONSE_TIMEOUT = 10.0          # 112 pages take a few seconds
        node.sdo.download(PROGRAM_CONTROL, 1, bytes([3]))
        node.sdo.RESPONSE_TIMEOUT = 2.0

        print(f"3/5 download {len(data)} bytes")
        t0 = time.time()
        with node.sdo[PROGRAM_DATA][1].open("wb", size=len(data), block_transfer=False) as f:
            chunk = 7 * 64
            for i in range(0, len(data), chunk):
                f.write(data[i:i + chunk])
                done = min(i + chunk, len(data))
                print(f"\r    {done * 100 // len(data):3d} %  {done / max(time.time() - t0, 1e-3) / 1024:.1f} KiB/s",
                      end="", flush=True)
        print()

        status = int.from_bytes(node.sdo.upload(FLASH_STATUS, 1), "little")
        print(f"4/5 flash status {status:#x}")
        if status != 0:
            return 4

        print("5/5 start program (verify + install + reboot)")
        node.sdo.download(PROGRAM_CONTROL, 1, bytes([1]))
        if not wait_bootup(net, args.node, 15.0):
            print("error: the drive did not come back")
            return 5
        time.sleep(0.5)
        version = node.sdo.upload(SW_VERSION, 0).decode(errors="replace")
        print(f"running software version: {version}")
        return 0 if version == hdr["version_str"] else 6
    finally:
        net.disconnect()


if __name__ == "__main__":
    sys.exit(main())
