"""Stationary camera evidence only: never imports robot control or enables pickup."""

import json
from datetime import datetime, timezone
from pathlib import Path

from integration.vision_pickup import valid_bucket_box


def reach_candidate(detections):
    candidates = [d for d in detections if isinstance(d, dict) and valid_bucket_box(d)]
    if len(candidates) != 1:
        raise ValueError('Need exactly one valid bucket box; '
                         'wait for an unambiguous box and confirm it visually.')
    return dict(candidates[0])


def save_reach_sample(image, detection, folder, *, confirmed=False):
    if not confirmed:
        raise ValueError('Confirm the box matches the real bucket at a reachable pickup-start pose.')
    if not valid_bucket_box(detection):
        raise ValueError('Invalid bucket box')
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    record = {
        'recorded_at_utc': stamp,
        'image': stamp + '.png',
        'user_confirmed_reachable_start_pose': True,
        'detection': detection,
        'score_review': 'Human-confirmed evidence only; motion eligibility is controlled separately by the selected pickup profile.',
        'geometry': {
            'cx': (detection['xmin'] + detection['xmax']) / 2,
            'cy': (detection['ymin'] + detection['ymax']) / 2,
            'height': detection['ymax'] - detection['ymin'],
            'width': detection['xmax'] - detection['xmin'],
            'aspect': ((detection['xmax'] - detection['xmin']) /
                       (detection['ymax'] - detection['ymin'])),
            'area': ((detection['xmax'] - detection['xmin']) *
                     (detection['ymax'] - detection['ymin'])),
        },
        'selected_servo_angles': {'down': 115, 'up': 80},
        'mechanism_verified': False,
        'note': 'Camera evidence only. No actuation, range-in-cm estimate, '
                'automatic reach-zone expansion, or profile activation.',
    }
    image.save(folder / record['image'], format='PNG')
    target = folder / (stamp + '.json')
    target.write_text(json.dumps(record, indent=2) + '\n')
    return target, record['geometry']
