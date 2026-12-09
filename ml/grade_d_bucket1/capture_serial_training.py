#!/usr/bin/env python3
"""Capture full detector-input frames for manually annotated training data."""
import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import struct
import time
import zlib

import serial


def chunk(kind, data):
    return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff)


def png(width, height, rgb):
    rows = b''.join(b'\0' + rgb[y * width * 3:(y + 1) * width * 3] for y in range(height))
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))


def read_frame(port, timeout=240):
    deadline = time.monotonic() + timeout
    rows = []
    size = None
    while time.monotonic() < deadline:
        line = port.readline().strip()
        if line.startswith(b'TRAIN_FRAME_START,'):
            parts = line.split(b',')
            try:
                width, height = int(parts[1]), int(parts[2])
            except (ValueError, IndexError):
                size = None
                continue
            size = (width, height) if (width, height) == (300, 300) else None
            rows = []
        elif line.startswith(b'TRAIN_ROW,') and size:
            try:
                _, index, encoded = line.split(b',', 2)
                decoded = bytes.fromhex(encoded.decode('ascii'))
                if int(index) != len(rows) or len(decoded) != size[0] * 3:
                    size = None
                else:
                    rows.append(decoded)
            except (ValueError, UnicodeDecodeError):
                size = None
        elif line == b'TRAIN_FRAME_END' and size and len(rows) == size[1]:
            return size[0], size[1], b''.join(rows)
    raise TimeoutError('No complete 300x300 frame received; check firmware and serial port.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--label', choices=('basket', 'background'), required=True)
    parser.add_argument('--split', choices=('train', 'validation', 'test'), required=True)
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'data' / 'serial_sessions')
    args = parser.parse_args()
    if args.count < 1:
        parser.error('--count must be positive')
    session = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder = args.output / session / args.split / args.label
    folder.mkdir(parents=True, exist_ok=False)
    manifest = folder.parent.parent / 'manifest.csv'
    with serial.Serial(args.port, 115200, timeout=1) as port, manifest.open('w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        writer.writerow(['filename', 'label', 'split', 'captured_at_utc', 'width', 'height', 'rotation'])
        for i in range(args.count):
            if input('Set up {} {}/{}; press Enter to capture or q to stop: '.format(args.label, i + 1, args.count)).strip().lower() in ('q', 'quit'):
                break
            port.reset_input_buffer()
            width, height, rgb = read_frame(port)
            now = datetime.now(timezone.utc)
            name = now.strftime('%Y%m%dT%H%M%S_%fZ') + '.png'
            (folder / name).write_bytes(png(width, height, rgb))
            writer.writerow(['{}/{}/{}'.format(args.split, args.label, name), args.label, args.split,
                             now.isoformat(timespec='seconds'), width, height, 270])
            file.flush()
            print('Saved', folder / name, flush=True)


if __name__ == '__main__':
    main()
