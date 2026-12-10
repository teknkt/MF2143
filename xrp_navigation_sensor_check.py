"""MicroPython XRP navigation preflight. Never commands motor movement."""

import math
import select
import sys
import time


SAMPLE_PERIOD_MS = 200
POLL_PERIOD_MS = 20
RANGE_WINDOW = 5
MIN_VALID_SAMPLES = 3
MIN_RANGE_CM = 2.0
MAX_RANGE_CM = 400.0
# Relative to the camera/normal forward direction. Verify on the physical robot.
ULTRASONIC_OFFSET_DEG = 180.0
CALIBRATION_SECONDS = 2


def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0


def valid_distance(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
        and MIN_RANGE_CM <= value <= MAX_RANGE_CM
    )


def median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return (ordered[middle - 1] + ordered[middle]) / 2.0


class RangeFilter:
    def __init__(self):
        self.samples = []

    def add(self, raw):
        # A failed current reading invalidates the estimate immediately. Never
        # keep reporting a previously valid distance as fresh after a timeout.
        if not valid_distance(raw):
            self.samples = []
            return None, "UNKNOWN"
        self.samples.append(float(raw))
        if len(self.samples) > RANGE_WINDOW:
            self.samples.pop(0)
        if len(self.samples) < MIN_VALID_SAMPLES:
            return None, "WARMUP"
        return median(self.samples), "VALID"


class Commands:
    def __init__(self):
        self.poller = select.poll()
        self.poller.register(sys.stdin, select.POLLIN)
        self.buffer = ""
        self.overflow = False

    def read(self):
        while self.poller.poll(0):
            character = sys.stdin.read(1)
            if not character:
                break
            if character in ("\n", "\r"):
                command = self.buffer.strip().upper()
                self.buffer = ""
                overflow, self.overflow = self.overflow, False
                if overflow:
                    return "COMMAND_TOO_LONG"
                if command:
                    return command
            elif len(self.buffer) < 40 and not self.overflow:
                self.buffer += character
            else:
                self.overflow = True
        return None


def calibrate(imu, drivetrain):
    drivetrain.stop()
    print("Keep XRP STILL and LEVEL. Calibration begins in two seconds.")
    time.sleep(2)
    imu.calibrate(CALIBRATION_SECONDS)
    imu.reset_yaw()
    print("CALIBRATED: relative yaw zeroed; this is not magnetic/absolute heading.")


def main():
    print("XRP SENSOR CHECK: no driving or automatic turning in this program.")
    print("Keep the board still during XRPLib initialization/calibration.")
    # Import individual default objects to avoid initializing unused servos and
    # extra motors through XRPLib.defaults. Names match the official XRP API.
    from XRPLib.differential_drive import DifferentialDrive
    from XRPLib.imu import IMU
    from XRPLib.rangefinder import Rangefinder
    from XRPLib.board import Board

    drivetrain = DifferentialDrive.get_default_differential_drive()
    try:
        drivetrain.stop()
        imu = IMU.get_default_imu()
        rangefinder = Rangefinder.get_default_rangefinder()
        board = Board.get_default_board()
        for name in ("calibrate", "reset_yaw", "get_yaw"):
            if not hasattr(imu, name):
                raise RuntimeError("Installed XRPLib is missing IMU." + name)
        if not hasattr(rangefinder, "distance"):
            raise RuntimeError("Installed XRPLib is missing Rangefinder.distance")
        if hasattr(imu, "is_connected") and not imu.is_connected():
            raise RuntimeError("IMU is not connected; check the board/firmware")

        print("Press the XRP USER button to begin, then release and leave it still.")
        board.wait_for_button()
        while board.is_button_pressed():
            time.sleep_ms(POLL_PERIOD_MS)
        calibrate(imu, drivetrain)
        commands = Commands()
        ranges = RangeFilter()
        reference = 0.0
        reference_time = time.ticks_ms()
        last_sample = time.ticks_add(reference_time, -SAMPLE_PERIOD_MS)
        print("READY: PING, MARK, ZERO, CALIBRATE, HELP, STOP")
        print("MARK stores your manually aligned heading, not a measured wall direction.")
        print("Rear sensor assumed 180 deg from camera forward; verify this mounting.")
        print("DATA,t_ms,yaw_deg,heading_error_deg,reference_age_s,"
              "rear_bearing_deg,raw_cm,median_cm,range_state,left_cm,right_cm")
        start = reference_time
        while not board.is_button_pressed():
            drivetrain.stop()
            command = commands.read()
            if command in ("STOP", "QUIT", "STOP_FOLLOW"):
                print("STOPPED")
                break
            elif command == "PING":
                print("PONG")
            elif command in ("ZERO", "CALIBRATE"):
                if command == "CALIBRATE":
                    calibrate(imu, drivetrain)
                else:
                    imu.reset_yaw()
                reference = 0.0
                reference_time = time.ticks_ms()
                ranges = RangeFilter()
                print("REFERENCE RESET")
            elif command == "MARK":
                reference = imu.get_yaw()
                reference_time = time.ticks_ms()
                print("MARK heading_deg={:.2f}".format(reference))
            elif command == "HELP":
                print("PING=link check; MARK=store current heading; ZERO=zero yaw; "
                      "CALIBRATE=keep still; STOP/USER button=exit. No motion commands.")
            elif command:
                print("ERR unsupported command; motors remain stopped")

            now = time.ticks_ms()
            if time.ticks_diff(now, last_sample) >= SAMPLE_PERIOD_MS:
                last_sample = now
                yaw = float(imu.get_yaw())
                if not math.isfinite(yaw):
                    raise RuntimeError("IMU returned invalid heading")
                try:
                    raw = rangefinder.distance()
                except OSError as error:
                    print("RANGE_ERROR", error)
                    raw = None
                filtered, state = ranges.add(raw)
                raw_text = "{:.1f}".format(raw) if valid_distance(raw) else "NA"
                filtered_text = "{:.1f}".format(filtered) if filtered is not None else "NA"
                print("DATA,{},{:.2f},{:.2f},{:.1f},{:.2f},{},{},{},{:.2f},{:.2f}".format(
                    time.ticks_diff(now, start), yaw, wrap_degrees(reference-yaw),
                    time.ticks_diff(now, reference_time)/1000.0,
                    (yaw+ULTRASONIC_OFFSET_DEG) % 360.0,
                    raw_text, filtered_text, state,
                    drivetrain.get_left_encoder_position(),
                    drivetrain.get_right_encoder_position()))
            time.sleep_ms(POLL_PERIOD_MS)
    finally:
        drivetrain.stop()
        print("Motors stopped. Sensor check ended.")


if __name__ == "__main__":
    main()
