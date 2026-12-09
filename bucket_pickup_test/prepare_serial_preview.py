#!/usr/bin/env python3
"""Create a serial-preview variant of the local detector without editing it."""
from pathlib import Path
import argparse

SOURCE = Path.home() / 'coral_dev_board/coralmicro/examples/detect_objects/detect_objects.cc'
OLD = '''    if (results.empty()) {
      printf("No detection\\r\\n");'''
NEW = '''    // A small RGB preview uses the same frame and orientation as inference.
    // Hex framing keeps the stream separate from normal console messages.
    constexpr int kPreviewSize = 75;
    printf("PREVIEW_RGB75:");
    for (int y = 0; y < kPreviewSize; ++y) {
      for (int x = 0; x < kPreviewSize; ++x) {
        const int offset = ((y * model_height / kPreviewSize) * model_width +
                            (x * model_width / kPreviewSize)) * 3;
        printf("%02x%02x%02x", image[offset], image[offset + 1], image[offset + 2]);
      }
    }
    printf("\\r\\n");
    if (results.empty()) {
      printf("No detection\\r\\n");'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=SOURCE)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('detect_objects_serial_preview.cc'))
    args = parser.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if source.count(OLD) != 1:
        raise SystemExit('Detector source does not match expected code; no file written.')
    if args.output.exists():
        raise SystemExit('Output already exists; choose a different --output to preserve it.')
    args.output.write_text(source.replace(OLD, NEW, 1), encoding='utf-8')
    print('Created', args.output)


if __name__ == '__main__':
    main()
