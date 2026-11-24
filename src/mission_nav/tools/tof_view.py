#!/usr/bin/env python3
"""
Bench viewer for the ESP32 ToF stream (firmware/esp32_tof), without ROS.

Prints the 8 x 8 distance grid in cm, the frame rate, parser error counts
and any text lines from the firmware (boot and error messages). Runs on
Windows Python or Linux; needs pyserial.

    python tof_view.py COM5            # Windows
    python3 tof_view.py /dev/ttyUSB0   # Linux / WSL with usbipd

Zones whose target status is not in --valid show as '  --'; the raw status
code is shown in a second grid with --status.
"""

import argparse
import os
import re
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'lite3_tof'))
from lite3_tof.core.serial_protocol import FrameParser  # noqa: E402

try:
    import serial
except ImportError:
    sys.exit('pyserial missing: pip install pyserial')

TEXT_RE = re.compile(rb'esp32_tof[ -~]*\r?\n')


def grid(values, fmt, side):
    """Return rows of formatted values."""
    return [' '.join(fmt(values[r * side + c]) for c in range(side))
            for r in range(side)]


def main() -> None:
    """Read the port and redraw the grid for each frame."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('port')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--valid', type=int, nargs='*', default=[5, 9],
                    help='target status codes counted as valid')
    ap.add_argument('--status', action='store_true',
                    help='also show the raw status grid')
    args = ap.parse_args()

    port = serial.Serial(args.port, args.baud, timeout=0.05)
    parser = FrameParser()
    text_buf = bytearray()
    messages = []
    frames = 0
    lost = 0
    last_seq = None
    t0 = time.monotonic()
    rate = 0.0
    print(f'reading {args.port} at {args.baud}; Ctrl+C to stop')
    try:
        while True:
            data = port.read(4096)
            if not data:
                continue
            text_buf += data
            end = 0
            for m in TEXT_RE.finditer(text_buf):
                line = m.group().decode(errors='replace').strip()
                messages = (messages + [line])[-5:]
                print(line)
                end = m.end()
            del text_buf[:end]
            del text_buf[:-256]
            for f in parser.feed(data):
                frames += 1
                if last_seq is not None:
                    lost += (f.seq - last_seq - 1) & 0xFFFF
                last_seq = f.seq
                now = time.monotonic()
                if now - t0 >= 1.0:
                    rate = frames / (now - t0)
                    frames, t0 = 0, now
                side = int(round(len(f.distances_mm) ** 0.5))
                dist = [d / 10.0 if s in args.valid and d > 0 else None
                        for d, s in zip(f.distances_mm, f.status)]
                out = ['\x1b[2J\x1b[H'
                       f'seq {f.seq}  {rate:4.1f} Hz  lost {lost}  '
                       f'crc_err {parser.crc_errors}  '
                       f'bad_hdr {parser.bad_headers}  (cm, row 0 first)']
                out += grid(dist, lambda v: '  --' if v is None
                            else f'{v:4.0f}', side)
                if args.status:
                    out.append('status:')
                    out += grid(f.status, lambda v: f'{v:4d}', side)
                out += messages
                print('\n'.join(out), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        port.close()


if __name__ == '__main__':
    main()
