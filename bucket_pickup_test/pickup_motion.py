"""XRP MicroPython pickup movements; no hardware is touched on import."""
import time

ARM_UP = 150
ARM_DOWN = 200
ARM_STEP = 2
ARM_STEP_MS = 60
APPROACH_CM = 2.0  # Initial supervised test only; tune for handle distance.
APPROACH_DIRECTION = -1  # Rear-mounted arm approaches the bucket in reverse.
LEFT_EFFORT = 0.22
RIGHT_EFFORT = 0.22
POLL_MS = 20
MOVE_TIMEOUT_MS = 5000
STALL_TIMEOUT_MS = 1200
MIN_PROGRESS_CM = 0.1


class PickupFault(Exception):
    pass


def sweep_arm(servo, start, target, check_link):
    # Start angle must have been set/verified on the physical robot beforehand.
    direction = 1 if target > start else -1
    angle = start
    servo.set_angle(angle)
    while angle != target:
        check_link()
        angle += direction * min(ARM_STEP, abs(target - angle))
        servo.set_angle(angle)
        time.sleep_ms(ARM_STEP_MS)


def move_wheels(drive, direction, left_cm, right_cm, check_link):
    """Drive each wheel to an independent positive distance; always stop."""
    if direction not in (-1, 1) or left_cm <= 0 or right_cm <= 0:
        raise PickupFault("invalid move")
    start_l = drive.get_left_encoder_position()
    start_r = drive.get_right_encoder_position()
    start_time = time.ticks_ms()
    last_progress_time = start_time
    last_progress = 0.0
    try:
        while True:
            check_link()
            now = time.ticks_ms()
            dl = direction * (drive.get_left_encoder_position() - start_l)
            dr = direction * (drive.get_right_encoder_position() - start_r)
            if dl < -0.5 or dr < -0.5:
                raise PickupFault("encoder direction mismatch")
            done_l, done_r = dl >= left_cm, dr >= right_cm
            if done_l and done_r:
                break
            if time.ticks_diff(now, start_time) >= MOVE_TIMEOUT_MS:
                raise PickupFault("drive timeout")
            # Use the slowest unfinished wheel to catch an individual stalled wheel.
            progress = min(dl if not done_l else left_cm, dr if not done_r else right_cm)
            if progress - last_progress >= MIN_PROGRESS_CM:
                last_progress = progress
                last_progress_time = now
            elif time.ticks_diff(now, last_progress_time) >= STALL_TIMEOUT_MS:
                raise PickupFault("encoder stall")
            drive.set_effort(0 if done_l else direction * LEFT_EFFORT,
                             0 if done_r else direction * RIGHT_EFFORT)
            time.sleep_ms(POLL_MS)
    finally:
        drive.set_effort(0, 0)
    # Sample after a brief stopped period to include some coast in the return.
    time.sleep_ms(100)
    return (direction * (drive.get_left_encoder_position() - start_l),
            direction * (drive.get_right_encoder_position() - start_r))


def run_pickup(drive, servo, check_link):
    """Lower arm, reverse toward handle, lift slowly, retrace wheel distances."""
    drive.set_speed(0, 0)
    drive.set_effort(0, 0)
    try:
        print("PICKUP_STATE,LOWER")
        sweep_arm(servo, ARM_UP, ARM_DOWN, check_link)
        print("PICKUP_STATE,APPROACH")
        left, right = move_wheels(drive, APPROACH_DIRECTION, APPROACH_CM, APPROACH_CM, check_link)
        print("PICKUP_DISTANCE,{:.2f},{:.2f}".format(left, right))
        print("PICKUP_STATE,LIFT")
        sweep_arm(servo, ARM_DOWN, ARM_UP, check_link)
        print("PICKUP_STATE,RETURN")
        move_wheels(drive, -APPROACH_DIRECTION, left, right, check_link)
        print("PICKUP_COMPLETE,approximate_return")
    finally:
        drive.set_effort(0, 0)
