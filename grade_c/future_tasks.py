"""Explicit Grade C placeholders: these never command hardware."""


def detect_bucket():
    raise NotImplementedError('TODO: consume and validate Coral bucket detections')


def pickup_and_return():
    raise NotImplementedError('TODO: verify physical pickup, positioning and return to line')


def pressure_plate_and_return():
    raise NotImplementedError('TODO: locate plate, approach, wait 3–5 seconds, return to line')


def arrow_and_exit():
    raise NotImplementedError('TODO: detect overhead arrow, navigate to exit and follow line')
