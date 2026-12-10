"""Coral-to-XRP UART keyword monitor; no motion or servo commands."""

import math
import re
import time

DURATION_MS = 30000
MIN_CONFIDENCE = 0.50
PATTERN = re.compile(r"Prediction:\s*(left|right|go|down|unknown),\s*confidence:\s*([0-9.]+)")


def parse_prediction(line):
    match = PATTERN.search(line)
    if not match:
        return None
    try:
        score = float(match.group(2))
    except ValueError:
        return None
    if not math.isfinite(score) or not 0 <= score <= 1:
        return None
    return match.group(1), score


def main():
    from machine import UART, Pin
    from XRPLib.differential_drive import DifferentialDrive
    drive = DifferentialDrive.get_default_differential_drive()
    drive.stop()
    receiver = None
    try:
        # Native UART configures TX16 even though this program never writes to
        # UART. That pin MUST be physically disconnected from Coral RX.
        receiver = UART(0, baudrate=115200, bits=8, parity=None, stop=1,
                        tx=Pin(16), rx=Pin(17), timeout=10, rxbuf=2048)
        counts = {word: 0 for word in ("go", "left", "right", "down", "unknown")}
        rejected = total_bytes = predictions = 0
        buffer = bytearray()
        overflow = False
        started = last_report = time.ticks_ms()
        print("Listening for spoken keywords — 30 seconds; motors stopped; no servo actions.")
        print("Say go, left, right, with about three seconds between words.")
        while time.ticks_diff(time.ticks_ms(), started) < DURATION_MS:
            drive.stop()
            if receiver.any():
                chunk = receiver.read(min(receiver.any(), 512)) or b""
                total_bytes += len(chunk)
                for value in chunk:
                    if value in (10, 13):
                        if buffer and not overflow:
                            result = parse_prediction(buffer.decode("ascii", "replace"))
                            if result:
                                word, score = result
                                predictions += 1
                                if word == "unknown":
                                    counts[word] += 1
                                elif score >= MIN_CONFIDENCE:
                                    counts[word] += 1
                                    print("KWS_HEARD,{},{:.4f}".format(word, score))
                                else:
                                    rejected += 1
                        buffer = bytearray()
                        overflow = False
                    elif not overflow:
                        if len(buffer) >= 512:
                            buffer = bytearray()
                            overflow = True
                        else:
                            buffer.append(value)
            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= 5000:
                print("MONITOR,elapsed_s={},bytes={},predictions={}".format(
                    time.ticks_diff(now, started) // 1000, total_bytes, predictions))
                last_report = now
            time.sleep_ms(5)
        print("KWS_SUMMARY", counts, "below_threshold", rejected,
              "uart_bytes", total_bytes, "prediction_lines", predictions)
        print("Counts are inference windows, not distinct utterances or measured accuracy.")
    finally:
        drive.stop()
        if receiver is not None:
            receiver.deinit()
        print("KEYWORD_MONITOR_COMPLETE; motors stopped")


if __name__ == "__main__":
    main()
