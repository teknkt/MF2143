#!/usr/bin/env python3
"""Create a detector variant that emits full inference frames over USB serial."""
import argparse
from pathlib import Path

SOURCE = Path.home() / 'coral_dev_board/coralmicro/examples/detect_objects/detect_objects.before_serial_preview.cc'
OLD = '''    if (results.empty()) {
      printf("No detection\\r\\n");'''
NEW = '''    // Row-framed RGB from the exact image used for inference.
    printf("TRAIN_FRAME_START,%d,%d\\r\\n", model_width, model_height);
    for (int y = 0; y < model_height; ++y) {
      printf("TRAIN_ROW,%d,", y);
      for (int x = 0; x < model_width; ++x) {
        const int offset = (y * model_width + x) * 3;
        printf("%02x%02x%02x", image[offset], image[offset + 1], image[offset + 2]);
      }
      printf("\\r\\n");
    }
    printf("TRAIN_FRAME_END\\r\\n");
    if (results.empty()) {
      printf("No detection\\r\\n");'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=SOURCE)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('detect_objects_serial_capture.cc'))
    args = parser.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if source.count(OLD) != 1 or 'TRAIN_FRAME_START' in source or 'PREVIEW_RGB75' in source:
        raise SystemExit('Unexpected source; choose the unmodified detector source. No file written.')
    if args.output.exists():
        raise SystemExit('Output exists; choose a different --output to preserve it.')
    args.output.write_text(source.replace(OLD, NEW, 1), encoding='utf-8')
    print('Created', args.output)


if __name__ == '__main__':
    main()
