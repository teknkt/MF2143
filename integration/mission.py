"""Hardware-independent mission interlocks for staged XRP integration.

Outputs are command proposals, NOT hardware calls. Pickup/approach remain
blocked until mechanism, geometry, and controller feedback are configured.
Times are monotonic seconds supplied by the caller.
"""

import math


def valid_target(detection):
    try:
        if detection.get("class_name") not in (None, "basket1"):
            return False
        if int(detection["id"]) != 0:
            return False
        score = float(detection["score"])
        values = [float(detection[k]) for k in ("xmin", "ymin", "xmax", "ymax")]
        return (math.isfinite(score) and 0 <= score <= 1
                and all(math.isfinite(v) for v in values)
                and 0 <= values[0] < values[2] <= 1
                and 0 <= values[1] < values[3] <= 1)
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def overlap(first, second):
    a = [float(first[k]) for k in ("xmin", "ymin", "xmax", "ymax")]
    b = [float(second[k]) for k in ("xmin", "ymin", "xmax", "ymax")]
    intersection = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
    return intersection / (area(a) + area(b) - intersection)


class Mission:
    """Default dry-run coordinator. Never assumes that a pickup succeeded."""

    def __init__(self, min_score=0.8, confirmations=3, vision_timeout=2.5):
        if not 0 <= min_score <= 1 or confirmations < 1 or vision_timeout <= 0:
            raise ValueError("Invalid mission parameters")
        self.min_score = min_score
        self.confirmations = confirmations
        self.vision_timeout = vision_timeout
        self.state = "STOPPED"
        self.target = None
        self.hits = 0
        self.last_frame = None
        self.last_sequence = -1
        self.last_voice = None
        self.last_voice_time = -100.0
        self.picked_up = False

    def reset_target(self):
        self.target = None
        self.hits = 0

    def start_following(self):
        self.reset_target()
        self.state = "FOLLOWING"
        return {"command": "START_FOLLOW", "reason": "Explicit start requested"}

    def stop(self, reason):
        self.state = "STOPPED"
        self.reset_target()
        return {"command": "STOP_FOLLOW", "reason": reason}

    def keyword(self, label, score, now):
        if not isinstance(score, (int, float)) or not math.isfinite(score) or not 0 <= score <= 1:
            return None
        if label == "unknown" or score < 0.5:
            return None
        # Stop is never suppressed by motion repeat limits.
        if label == "down":
            return self.stop("Voice stop")
        commands = {"left": "MANUAL_LEFT", "right": "MANUAL_RIGHT", "go": "MANUAL_GO"}
        if label not in commands:
            return None
        if self.last_voice == label and now - self.last_voice_time < 1.0:
            return None
        # No implicit start/restart from a voice movement prediction.
        if self.state == "STOPPED":
            return None
        self.last_voice, self.last_voice_time = label, now
        self.state = "MANUAL"
        self.reset_target()
        return {"command": commands[label], "reason": "Voice override; bounded receiver action required"}

    def vision(self, detections, sequence, captured_at, now):
        if sequence <= self.last_sequence:
            return None
        self.last_sequence = sequence
        if not math.isfinite(captured_at) or not 0 <= now - captured_at <= self.vision_timeout:
            return self.stop("Stale or invalid vision timestamp") if self.state == "VERIFYING_BUCKET" else None
        previous_frame = self.last_frame
        self.last_frame = captured_at
        if self.picked_up or self.state not in ("FOLLOWING", "VERIFYING_BUCKET"):
            return None
        targets = [d for d in detections if valid_target(d) and float(d["score"]) >= self.min_score]
        if not targets:
            was_verifying = self.state == "VERIFYING_BUCKET"
            self.reset_target()
            if was_verifying:
                return self.stop("Candidate lost during confirmation")
            return None
        target = max(targets, key=lambda d: float(d["score"]))
        consecutive = (self.target is not None and previous_frame is not None
                       and captured_at - previous_frame <= self.vision_timeout
                       and overlap(self.target, target) >= 0.3)
        self.hits = self.hits + 1 if consecutive else 1
        self.target = dict(target)
        self.state = "VERIFYING_BUCKET"
        if self.hits < self.confirmations:
            return {"command": "STOP_FOLLOW", "reason": "Stop to inspect bucket candidate"}
        self.state = "AWAITING_PICKUP_SETUP"
        return {
            "command": "STOP_FOLLOW",
            "reason": "Candidate consistent, but mechanism/approach not configured",
            "event": "BUCKET_CANDIDATE_CONFIRMED", "target": dict(self.target),
        }

    def tick(self, now):
        if self.state == "VERIFYING_BUCKET" and (
                self.last_frame is None or now - self.last_frame > self.vision_timeout):
            return self.stop("Vision stream timed out")
        return None
