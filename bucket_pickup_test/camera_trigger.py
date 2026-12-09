#!/usr/bin/env python3
"""Trigger a pickup from the Coral model's RPC detections; dry-run by default."""
import argparse
import math
import re
import time
from coral_detector import fetch_detection


DETECTION = re.compile(r'^id:\s*(\d+)\s*--\s*score:\s*([0-9.eE+-]+)\s*--')


def serial_detection(line):
    """Parse one fresh detector console line; other output cannot trigger."""
    match = DETECTION.match(line.strip())
    if not match:
        return None
    score = float(match.group(2))
    if not math.isfinite(score) or not 0 <= score <= 1:
        return None
    return {'id': int(match.group(1)), 'score': score}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', default='10.10.10.1')
    p.add_argument('--coral-port', help='Read fresh detections from the Coral USB serial port instead of HTTP')
    p.add_argument('--min-score', type=float, default=0.7, help='Provisional detection threshold, evaluate on real negatives')
    p.add_argument('--class-id', type=int, help='Verified basket class ID reported by this detector')
    p.add_argument('--confirm-basket-model', action='store_true', help='Confirm the running firmware uses the trained basket model')
    p.add_argument('--stable-frames', type=int, default=3)
    p.add_argument('--execute', action='store_true', help='Send one trigger to the XRP')
    p.add_argument('--port', help='XRP serial device, e.g. COM6')
    args = p.parse_args()
    if not 0 < args.min_score <= 1 or args.stable_frames < 1:
        p.error('min-score must be in (0, 1]; stable-frames must be positive')
    if args.execute and (not args.port or args.class_id is None or not args.confirm_basket_model):
        p.error('--execute requires --port, verified --class-id, and --confirm-basket-model')
    link = None
    coral = None
    try:
        if args.coral_port and args.port == args.coral_port:
            p.error('Coral and XRP must use different serial ports')
        if args.coral_port:
            try:
                import serial
            except ImportError:
                p.error('pyserial is required for Coral serial detection')
            coral = serial.Serial(args.coral_port, 115200, timeout=2)
            coral.reset_input_buffer()  # Discard detections from before this run.
        if args.execute:
            try:
                import serial
            except ImportError:
                p.error('pyserial is required for --execute; install in your project environment')
            link = serial.Serial(args.port, 115200, timeout=0, write_timeout=1)
            print('EXECUTE enabled. XRP must already run xrp_pickup_test.py.', flush=True)
            print('Ctrl+C aborts; keep a physical power stop available.', flush=True)
        else:
            print('DRY RUN: no commands will be sent to the robot.', flush=True)
        consecutive = 0
        while True:
            if coral:
                line = coral.readline().decode('utf-8', errors='replace').strip()
                detection = serial_detection(line)
            else:
                detection = fetch_detection(args.host)
            qualifies = (detection is not None and detection['score'] >= args.min_score
                         and (args.class_id is None or detection['id'] == args.class_id))
            consecutive = consecutive + 1 if qualifies else 0
            print('detection={} stable={}/{}'.format(detection, consecutive, args.stable_frames), flush=True)
            if consecutive >= args.stable_frames:
                print('DETECTED: model result; model identity and physical alignment must be verified.', flush=True)
                if not link:
                    return
                # Require an XRP response before triggering any movement.
                alive = False
                handshake_deadline = time.monotonic() + 3
                next_ping = 0.0
                response = bytearray()
                while time.monotonic() < handshake_deadline:
                    if time.monotonic() >= next_ping:
                        link.write(b'PICKUP_HEARTBEAT\n')
                        next_ping = time.monotonic() + 0.4
                    response.extend(link.read(link.in_waiting or 1))
                    if b'PICKUP_ALIVE' in response:
                        alive = True
                        break
                    time.sleep(0.02)
                if not alive:
                    raise TimeoutError('XRP pickup receiver did not answer; no start sent')
                print('XRP pickup receiver responding.', flush=True)
                # One start only. No automatic retrigger.
                link.write(b'PICKUP_START\n')
                deadline = time.monotonic() + 40
                last_heartbeat = 0.0
                pending = bytearray()
                while time.monotonic() < deadline:
                    if time.monotonic() - last_heartbeat >= 0.4:
                        link.write(b'PICKUP_HEARTBEAT\n')
                        last_heartbeat = time.monotonic()
                    pending.extend(link.read(link.in_waiting or 1))
                    while b'\n' in pending:
                        line, _, pending = pending.partition(b'\n')
                        line = line.decode('utf-8', errors='replace').strip()
                        if line and line != 'PICKUP_ALIVE':
                            print('XRP:', line, flush=True)
                        if line == 'PICKUP_STOPPED':
                            return
                    time.sleep(0.02)
                raise TimeoutError('No PICKUP_STOPPED within 40 seconds')
            time.sleep(0.2)
    except KeyboardInterrupt:
        print('\nStopped by user.', flush=True)
    finally:
        if coral:
            coral.close()
        if link:
            try:
                link.write(b'PICKUP_ABORT\n')
            except Exception:
                pass
            link.close()


if __name__ == '__main__':
    main()
