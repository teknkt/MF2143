#!/usr/bin/env python3
"""Relay Coral KWS predictions and typed commands to the XRP over USB."""

import argparse
import os
import re
import select
import sys
import termios
import time


PREDICTION_PATTERN = re.compile(
    r"Prediction:\s*(left|right|go|down|unknown),\s*confidence:\s*([0-9.]+)",
    re.IGNORECASE,
)
MIN_CONFIDENCE = 0.50
REPEAT_DELAY_SECONDS = 6.0
STOP_REPEAT_DELAY_SECONDS = 1.0


PREDICTION_COMMANDS = {
    "left": "MANUAL_LEFT",
    "right": "MANUAL_RIGHT",
    "go": "MANUAL_GO",
    "down": "STOP_FOLLOW",
}
VALID_COMMANDS = {
    "PING",
    "START_FOLLOW",
    "STOP_FOLLOW",
    "MANUAL_LEFT",
    "MANUAL_RIGHT",
    "MANUAL_GO",
}


def open_serial_port(path, baud):
    speed = getattr(termios, "B{}".format(baud), None)
    if speed is None:
        raise ValueError("Unsupported baud rate: {}".format(baud))

    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        settings = termios.tcgetattr(fd)
        settings[0] = 0
        settings[1] = 0
        settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        settings[3] = 0
        settings[4] = speed
        settings[5] = speed
        settings[6][termios.VMIN] = 0
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        return fd
    except Exception:
        os.close(fd)
        raise


def command_for_prediction(label):
    return PREDICTION_COMMANDS.get(label)


def write_command(xrp_fd, command):
    message = (command + "\n").encode("ascii")
    offset = 0
    while offset < len(message):
        _, writable, _ = select.select([], [xrp_fd], [], 1.0)
        if not writable:
            raise TimeoutError("Timed out writing to the XRP USB serial port")
        offset += os.write(xrp_fd, message[offset:])
    print("[Bridge -> XRP] {}".format(command), flush=True)


def process_coral_line(line, xrp_fd, last_keyword_sent):
    text = line.decode("utf-8", errors="replace").strip()
    if not text:
        return
    print("[Coral] {}".format(text), flush=True)

    match = PREDICTION_PATTERN.search(text)
    if not match:
        return

    label = match.group(1).lower()
    confidence = float(match.group(2))
    if label == "unknown" or confidence < MIN_CONFIDENCE:
        return

    command = command_for_prediction(label)
    if command is None:
        return

    now = time.monotonic()
    repeat_delay = (
        STOP_REPEAT_DELAY_SECONDS
        if command == "STOP_FOLLOW"
        else REPEAT_DELAY_SECONDS
    )
    if now - last_keyword_sent.get(label, 0.0) < repeat_delay:
        return
    last_keyword_sent[label] = now
    write_command(xrp_fd, command)


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Bridge Coral USB console predictions to the XRP USB serial "
            "command listener."
        )
    )
    parser.add_argument("--coral-port", required=True, help="Coral USB serial device")
    parser.add_argument("--xrp-port", required=True, help="XRP USB serial device")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    coral_fd = open_serial_port(args.coral_port, args.baud)
    try:
        xrp_fd = open_serial_port(args.xrp_port, args.baud)
    except Exception:
        os.close(coral_fd)
        raise

    print(
        "USB bridge ready. Type PING, START_FOLLOW, STOP_FOLLOW, "
        "MANUAL_LEFT, MANUAL_RIGHT, or MANUAL_GO and press Enter."
    )
    print(
        "Coral left/right/go cause low-speed manual nudges; down stops. "
        "Nudges require line following to be active."
    )
    print("Press Ctrl+C to exit.", flush=True)

    readers = [coral_fd, xrp_fd]
    stdin_fd = sys.stdin.fileno()
    if sys.stdin.isatty():
        readers.append(stdin_fd)

    coral_buffer = b""
    xrp_buffer = b""
    stdin_buffer = b""
    last_keyword_sent = {}

    try:
        while True:
            ready, _, _ = select.select(readers, [], [], 0.2)
            for fd in ready:
                try:
                    data = os.read(fd, 4096)
                except BlockingIOError:
                    continue
                if not data:
                    continue

                if fd == coral_fd:
                    coral_buffer += data
                    while b"\n" in coral_buffer:
                        line, coral_buffer = coral_buffer.split(b"\n", 1)
                        process_coral_line(
                            line,
                            xrp_fd,
                            last_keyword_sent,
                        )
                    if len(coral_buffer) > 4096:
                        coral_buffer = coral_buffer[-1024:]
                elif fd == xrp_fd:
                    xrp_buffer += data
                    while b"\n" in xrp_buffer:
                        line, xrp_buffer = xrp_buffer.split(b"\n", 1)
                        text = line.decode("utf-8", errors="replace").strip()
                        if text:
                            print("[XRP] {}".format(text), flush=True)
                    if len(xrp_buffer) > 4096:
                        xrp_buffer = xrp_buffer[-1024:]
                else:
                    stdin_buffer += data
                    while b"\n" in stdin_buffer:
                        line, stdin_buffer = stdin_buffer.split(b"\n", 1)
                        command = line.decode("ascii", errors="ignore").strip().upper()
                        if command in VALID_COMMANDS:
                            write_command(xrp_fd, command)
                        elif command:
                            print(
                                "[Bridge] Unsupported command. Use PING, "
                                "START_FOLLOW, STOP_FOLLOW, MANUAL_LEFT, "
                                "MANUAL_RIGHT, or MANUAL_GO.",
                                flush=True,
                            )
    except KeyboardInterrupt:
        print("\nStopping USB bridge.")
    finally:
        os.close(coral_fd)
        os.close(xrp_fd)


if __name__ == "__main__":
    main()
