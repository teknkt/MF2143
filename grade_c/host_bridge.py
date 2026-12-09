"""Relay Coral keyword output to the XRP; console supplies follow/stop."""
import argparse
from contextlib import ExitStack
import queue
import re
import threading
import time

import serial

PREDICTION = re.compile(r'^Prediction:\s*(left|right|go|down|unknown)\s*,\s*confidence:\s*([0-9.]+)', re.I)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--coral-port', help='Coral serial port; omit for XRP-only testing')
    parser.add_argument('--xrp-port', required=True)
    args = parser.parse_args()
    if args.coral_port == args.xrp_port:
        parser.error('Coral and XRP ports must differ')
    commands = queue.Queue()

    def read_keyboard():
        while True:
            try:
                commands.put(input().strip().lower())
            except EOFError:
                commands.put('quit')
                break

    with ExitStack() as stack:
        coral = (stack.enter_context(serial.Serial(args.coral_port, 115200, timeout=0, write_timeout=1))
                 if args.coral_port else None)
        xrp = stack.enter_context(serial.Serial(args.xrp_port, 115200, timeout=0, write_timeout=1))
        if coral:
            coral.reset_input_buffer()
        else:
            print('XRP-only mode: no Coral predictions or voice commands.', flush=True)
        xrp.reset_input_buffer()
        threading.Thread(target=read_keyboard, daemon=True).start()
        print('Type voice, enable, arm, down, follow, stop, or quit. Commands can move the robot.', flush=True)
        coral_buffer = bytearray()
        xrp_buffer = bytearray()
        last_ping = 0.0
        last_pong = None
        sequence = 0
        voice_monitor_only = True
        try:
            while True:
                now = time.monotonic()
                if now - last_ping >= 1:
                    xrp.write(b'KWS_TEST_PING\n')
                    last_ping = now
                xrp_buffer.extend(xrp.read(xrp.in_waiting or 1))
                while b'\n' in xrp_buffer:
                    raw, _, rest = xrp_buffer.partition(b'\n')
                    xrp_buffer = bytearray(rest)
                    line = raw.decode('utf-8', errors='replace').strip()
                    if line == 'KWS_TEST_PONG':
                        if last_pong is None or now - last_pong >= 3:
                            print('XRP heartbeat connected.', flush=True)
                        last_pong = now
                    elif line:
                        print('XRP:', line, flush=True)
                if coral:
                    coral_buffer.extend(coral.read(coral.in_waiting or 1))
                while b'\n' in coral_buffer:
                    raw, _, rest = coral_buffer.partition(b'\n')
                    coral_buffer = bytearray(rest)
                    line = raw.decode('utf-8', errors='replace').strip()
                    match = PREDICTION.match(line)
                    if not match:
                        if line.startswith('Detection:') or line == 'No detection':
                            print('Coral:', line, flush=True)
                        continue
                    word = match.group(1).lower()
                    print('Coral:', line, flush=True)
                    if not voice_monitor_only and word != 'unknown' and last_pong is not None and now - last_pong < 3:
                        sequence += 1
                        xrp.write(('KWS_TEST_CMD,{},{}\n'.format(sequence, word)).encode())
                if len(coral_buffer) > 4096:
                    coral_buffer.clear()
                if len(xrp_buffer) > 4096:
                    xrp_buffer.clear()
                while not commands.empty():
                    command = commands.get_nowait()
                    if command in ('stop', 'quit'):
                        xrp.write(b'STOP\n')
                        voice_monitor_only = True
                        if command == 'quit':
                            return
                    elif command == 'voice':
                        xrp.write(b'STOP\n')
                        voice_monitor_only = True
                        print('Voice check: predictions only; movement commands are not forwarded.', flush=True)
                    elif command == 'follow' and last_pong is not None and now - last_pong < 3:
                        xrp.write(b'FOLLOW_LINE\n')
                        voice_monitor_only = False
                    elif command == 'enable' and last_pong is not None and now - last_pong < 3:
                        xrp.write(b'ARM\n')
                        voice_monitor_only = False
                    elif command == 'arm' and last_pong is not None and now - last_pong < 3:
                        xrp.write(b'PICKUP\n')
                    elif command == 'down' and last_pong is not None and now - last_pong < 3:
                        sequence += 1
                        xrp.write(('KWS_TEST_CMD,{},down\n'.format(sequence)).encode())
                    else:
                        print('Use voice, enable, arm, down, follow, stop, or quit.', flush=True)
                time.sleep(0.02)
        finally:
            try:
                xrp.write(b'STOP\n')
            except (serial.SerialException, OSError):
                pass


if __name__ == '__main__':
    main()
