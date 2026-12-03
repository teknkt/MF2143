import select
import sys
import time

from XRPLib.defaults import board, drivetrain, reflectance


COMMAND_POLL = select.poll()
COMMAND_POLL.register(sys.stdin, select.POLLIN)
command_buffer = ""

CONTROL_PERIOD_MS = 20
CALIBRATION_SAMPLES = 30
SAMPLE_DELAY_MS = 10

BASE_SPEED_CM_S = 12.0
MIN_TURN_SPEED_CM_S = 7.0
GAP_SPEED_CM_S = 2.5
MANUAL_SPEED_CM_S = 2.5
MANUAL_NUDGE_MS = 5000
MAX_CORRECTION_CM_S = 2.5
KP = 2.0
KD = 0.03
FILTER_ALPHA = 0.35

LINE_THRESHOLD = 0.20
GAP_GRACE_MS = 600
MIN_CALIBRATION_CONTRAST = 0.08


def read_command():
    global command_buffer

    while COMMAND_POLL.poll(0):
        character = sys.stdin.read(1)
        if not character:
            return None
        if character in ("\r", "\n"):
            command = command_buffer.strip().upper()
            command_buffer = ""
            if command:
                return command
        elif len(command_buffer) < 32:
            command_buffer += character
        else:
            command_buffer = ""
            print("ERR COMMAND_TOO_LONG")

    return None


def wait_for_command():
    while True:
        command = read_command()
        if command:
            return command
        time.sleep_ms(CONTROL_PERIOD_MS)


def clear_pending_commands():
    global command_buffer

    while COMMAND_POLL.poll(0):
        if not sys.stdin.read(1):
            break
    command_buffer = ""


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def read_sensors():
    return reflectance.get_left(), reflectance.get_right()


def average_sensors():
    left_total = 0.0
    right_total = 0.0

    for _ in range(CALIBRATION_SAMPLES):
        left, right = read_sensors()
        left_total += left
        right_total += right
        time.sleep_ms(SAMPLE_DELAY_MS)

    return (
        left_total / CALIBRATION_SAMPLES,
        right_total / CALIBRATION_SAMPLES,
    )


def calibrate():
    print("Calibration: put both sensors over the white floor.")
    print("Press the XRP button to measure white.")
    board.wait_for_button()
    white_left, white_right = average_sensors()

    print("Put the black tape under the LEFT sensor; keep the right over white.")
    print("Press the XRP button to measure the left sensor on black.")
    board.wait_for_button()
    black_left, _ = average_sensors()

    print("Put the black tape under the RIGHT sensor; keep the left over white.")
    print("Press the XRP button to measure the right sensor on black.")
    board.wait_for_button()
    _, black_right = average_sensors()

    left_contrast = black_left - white_left
    right_contrast = black_right - white_right
    print(
        "Measured white L/R={:.3f}/{:.3f}, black L/R={:.3f}/{:.3f}, "
        "contrast L/R={:.3f}/{:.3f}".format(
            white_left,
            white_right,
            black_left,
            black_right,
            left_contrast,
            right_contrast,
        )
    )
    if (
        left_contrast < MIN_CALIBRATION_CONTRAST
        or right_contrast < MIN_CALIBRATION_CONTRAST
    ):
        raise ValueError(
            "Calibration contrast is too low. Check the readings above; "
            "place each floor-facing sensor directly over the tape, then retry."
        )

    return white_left, black_left, white_right, black_right


def normalize(value, white, black):
    return clamp((value - white) / (black - white), 0.0, 1.0)


def manual_speeds(command):
    if command == "MANUAL_GO":
        return MANUAL_SPEED_CM_S, MANUAL_SPEED_CM_S
    if command == "MANUAL_LEFT":
        return 0.0, MANUAL_SPEED_CM_S
    if command == "MANUAL_RIGHT":
        return MANUAL_SPEED_CM_S, 0.0
    return None


def follow_line(calibration):
    white_left, black_left, white_right, black_right = calibration
    raw_left, raw_right = read_sensors()
    left = normalize(raw_left, white_left, black_left)
    right = normalize(raw_right, white_right, black_right)

    if max(left, right) < LINE_THRESHOLD:
        print("ERR NO_LINE")
        return

    error = left - right
    filtered_error = error
    previous_error = error
    last_seen_error = error
    last_line_time = time.ticks_ms()
    last_print_time = last_line_time
    last_speed_sample_time = last_line_time
    last_left_position = drivetrain.get_left_encoder_position()
    last_right_position = drivetrain.get_right_encoder_position()
    manual_command = None
    manual_until = 0

    print(
        "Following line. Voice commands briefly override; "
        "send STOP_FOLLOW or press the XRP button to stop."
    )

    try:
        while not board.is_button_pressed():
            command = read_command()
            if command == "PING":
                print("PONG")
            elif command in ("STOP", "STOP_FOLLOW"):
                print("ACK STOP_FOLLOW")
                break
            elif command in ("MANUAL_GO", "MANUAL_LEFT", "MANUAL_RIGHT"):
                manual_command = command
                manual_until = time.ticks_add(
                    time.ticks_ms(), MANUAL_NUDGE_MS
                )
                print("ACK {}".format(command))
            elif command == "START_FOLLOW":
                print("ACK ALREADY_FOLLOWING")
            elif command:
                print("ERR UNKNOWN_COMMAND")

            loop_start = time.ticks_ms()
            if manual_command and time.ticks_diff(manual_until, loop_start) > 0:
                left_speed, right_speed = manual_speeds(manual_command)
                drivetrain.set_speed(left_speed, right_speed)
                elapsed = time.ticks_diff(time.ticks_ms(), loop_start)
                if elapsed < CONTROL_PERIOD_MS:
                    time.sleep_ms(CONTROL_PERIOD_MS - elapsed)
                continue

            if manual_command:
                drivetrain.stop()
                manual_command = None
                raw_left, raw_right = read_sensors()
                left = normalize(raw_left, white_left, black_left)
                right = normalize(raw_right, white_right, black_right)
                if max(left, right) < LINE_THRESHOLD:
                    print("ERR LINE_NOT_REACQUIRED")
                    break
                error = left - right
                filtered_error = error
                previous_error = error
                last_seen_error = error
                now = time.ticks_ms()
                last_line_time = now
                last_print_time = now
                last_speed_sample_time = now
                last_left_position = drivetrain.get_left_encoder_position()
                last_right_position = drivetrain.get_right_encoder_position()

            raw_left, raw_right = read_sensors()
            left = normalize(raw_left, white_left, black_left)
            right = normalize(raw_right, white_right, black_right)
            error = left - right
            filtered_error += FILTER_ALPHA * (error - filtered_error)

            now = time.ticks_ms()
            line_detected = max(left, right) >= LINE_THRESHOLD
            if line_detected:
                last_seen_error = filtered_error
                last_line_time = now
                turn_fraction = min(abs(filtered_error), 1.0)
                base_speed = BASE_SPEED_CM_S - (
                    BASE_SPEED_CM_S - MIN_TURN_SPEED_CM_S
                ) * turn_fraction
                timestep = max(
                    time.ticks_diff(now, loop_start) / 1000.0,
                    CONTROL_PERIOD_MS / 1000.0,
                )
                derivative = (filtered_error - previous_error) / timestep
                previous_error = filtered_error
                correction = KP * filtered_error + KD * derivative
            else:
                gap_ms = time.ticks_diff(now, last_line_time)
                if gap_ms > GAP_GRACE_MS:
                    print("ERR LINE_LOST")
                    break

                base_speed = GAP_SPEED_CM_S
                remaining = 1.0 - gap_ms / GAP_GRACE_MS
                correction = KP * last_seen_error * remaining
                previous_error = filtered_error

            correction = clamp(
                correction, -MAX_CORRECTION_CM_S, MAX_CORRECTION_CM_S
            )
            left_speed = max(0.0, base_speed - correction)
            right_speed = max(0.0, base_speed + correction)
            drivetrain.set_speed(left_speed, right_speed)

            if time.ticks_diff(now, last_print_time) >= 200:
                left_position = drivetrain.get_left_encoder_position()
                right_position = drivetrain.get_right_encoder_position()
                sample_time = time.ticks_diff(
                    now, last_speed_sample_time
                ) / 1000.0
                left_actual = (left_position - last_left_position) / sample_time
                right_actual = (right_position - last_right_position) / sample_time
                print(
                    "L={:.2f} R={:.2f} error={:+.2f} "
                    "target={:.1f}/{:.1f} average={:.1f}/{:.1f} cm/s".format(
                        left,
                        right,
                        filtered_error,
                        left_speed,
                        right_speed,
                        left_actual,
                        right_actual,
                    )
                )
                last_print_time = now
                last_speed_sample_time = now
                last_left_position = left_position
                last_right_position = right_position

            elapsed = time.ticks_diff(time.ticks_ms(), loop_start)
            if elapsed < CONTROL_PERIOD_MS:
                time.sleep_ms(CONTROL_PERIOD_MS - elapsed)
    finally:
        drivetrain.stop()


def main():
    try:
        print("Two-sensor XRP line follower")
        print("Keep the robot on a short, clear test track.")
        calibration = calibrate()

        clear_pending_commands()
        print("READY: send PING, START_FOLLOW, or STOP_FOLLOW")
        while True:
            command = wait_for_command()
            if command == "PING":
                print("PONG")
            elif command == "START_FOLLOW":
                print("ACK START_FOLLOW")
                follow_line(calibration)
                print("READY: send PING, START_FOLLOW, or STOP_FOLLOW")
            elif command in ("STOP", "STOP_FOLLOW"):
                drivetrain.stop()
                print("ACK STOP_FOLLOW")
            else:
                print("ERR UNKNOWN_COMMAND")
    finally:
        drivetrain.stop()
        print("Motors stopped.")


main()
