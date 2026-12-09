#!/usr/bin/env python3
"""Start Grade C XRP controller in RAM without writing board files."""
import argparse
from pathlib import Path
import threading
import time

import serial


def build_program(folder, line_version='9dec'):
    line_module = 'line_follow_9_december.py' if line_version == '9dec' else 'line_following.py'
    names = ('communication.py', line_module, 'voice_control.py', 'arm_pickup.py', 'mission.py')
    parts = [(folder / name).read_text(encoding='utf-8') for name in names]
    main = (folder / 'main.py').read_text(encoding='utf-8')
    for line in ('from communication import LineReceiver', 'from line_follow_9_december import LineFollower',
                 'from mission import Mission', 'from voice_control import VoiceActions',
                 'from arm_pickup import ArmPickup'):
        if main.count(line) != 1:
            raise RuntimeError('Unexpected main module; refusing to load')
        main = main.replace(line, '# Included in RAM')
    # Explicit name makes the entry point independent of the REPL context.
    return '\n'.join(parts) + '\n' + main


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='Verified XRP serial port, not the Coral port')
    parser.add_argument('--line-version', choices=('standard', '9dec'), default='9dec')
    args = parser.parse_args()
    program = build_program(Path(__file__).resolve().parent, args.line_version)
    with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=15) as port:
        port.write(b'\x03\x03')  # Interrupt the existing running program; no persistent file writes.
        time.sleep(0.5)
        port.reset_input_buffer()
        port.write(b'\x05')  # MicroPython paste mode.
        time.sleep(0.3)
        output = bytearray()
        stop_reader = threading.Event()
        ready = threading.Event()

        def drain_console():
            pending = bytearray()
            while not stop_reader.is_set():
                try:
                    chunk = port.read(port.in_waiting or 1)
                except (serial.SerialException, OSError):
                    return
                if not chunk:
                    continue
                output.extend(chunk)
                if len(output) > 65536:
                    del output[:-65536]
                pending.extend(chunk)
                while b'\n' in pending:
                    line, _, rest = pending.partition(b'\n')
                    pending = bytearray(rest)
                    if line.strip() == b'GRADE_C_READY,STOPPED':
                        ready.set()
                if len(pending) > 65536:
                    del pending[:-65536]

        reader = threading.Thread(target=drain_console, daemon=True)
        reader.start()
        try:
            payload = ('exec(' + repr(program) + ')\r\n').encode('utf-8')
            for start in range(0, len(payload), 64):
                port.write(payload[start:start + 64])
                time.sleep(0.01)
            port.write(b'\x04')
            if not ready.wait(20):
                raise RuntimeError('XRP readiness not confirmed; do not start motion')
            print('GRADE_C_READY,STOPPED: XRP controller started in RAM; line version {}.'.format(args.line_version))
        except Exception:
            try:
                port.write(b'\x03\x03')
            except (serial.SerialException, OSError):
                pass
            print(output[-4000:].decode('utf-8', errors='replace'))
            raise
        finally:
            stop_reader.set()
            reader.join(timeout=2)


if __name__ == '__main__':
    main()
