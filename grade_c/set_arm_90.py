#!/usr/bin/env python3
"""Interrupt XRP RAM program and command servo one to 90 degrees once."""
import argparse
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='XRP USB serial port')
    args = parser.parse_args()
    with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=3) as port:
        port.write(b'\x03\x03')
        time.sleep(0.5)
        port.reset_input_buffer()
        port.write(b'\x05')
        time.sleep(0.3)
        port.write(b"from XRPLib.defaults import drivetrain, servo_one\r\ndrivetrain.set_speed(0, 0)\r\ndrivetrain.set_effort(0, 0)\r\nservo_one.set_angle(90)\r\nprint('ARM_90_COMMAND_SENT')\r\n")
        port.write(b'\x04')
        output = bytearray()
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            output.extend(port.read(port.in_waiting or 1))
            if any(line.strip() == b'ARM_90_COMMAND_SENT' for line in output.splitlines()):
                print('ARM_90_COMMAND_SENT: servo commanded to 90 degrees.')
                return
        print(output.decode('utf-8', errors='replace'))
        raise RuntimeError('No confirmation from XRP; arm position is unknown')


if __name__ == '__main__':
    main()
