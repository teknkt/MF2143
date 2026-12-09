#!/usr/bin/env python3
"""Start the modular pickup test in XRP RAM, without replacing board files."""
import argparse
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='XRP USB serial port, e.g. COM6')
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.error('pyserial is required; install it in your project environment')
    here = Path(__file__).resolve().parent
    motion = (here / 'pickup_motion.py').read_text(encoding='utf-8')
    receiver = (here / 'xrp_pickup_test.py').read_text(encoding='utf-8')
    import_line = 'from pickup_motion import PickupFault, run_pickup'
    if receiver.count(import_line) != 1:
        raise RuntimeError('Unexpected receiver import; refusing to run')
    # Execute both local modules in RAM; no board-side file is created/replaced.
    combined = motion + '\n' + receiver.replace(import_line, '# included in RAM')
    with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=5) as port:
        port.write(b'\x03')  # Interrupt the existing running program.
        time.sleep(0.3)
        port.reset_input_buffer()
        port.write(b'\x05')  # MicroPython paste mode.
        time.sleep(0.3)
        port.write(('exec(' + repr(combined) + ')\r\n').encode('utf-8'))
        port.write(b'\x04')
        output = bytearray()
        end = time.monotonic() + 8
        while time.monotonic() < end:
            output.extend(port.read(port.in_waiting or 1))
            if any(line.strip() == b'PICKUP_READY,one_shot' for line in output.splitlines()):
                print('PICKUP_READY,one_shot — XRP waiting; no pickup has started.')
                return
        print(output.decode('utf-8', errors='replace'))
        raise RuntimeError('XRP did not report readiness; do not start the camera trigger')


if __name__ == '__main__':
    main()
