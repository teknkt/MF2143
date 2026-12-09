"""Read the Coral detect_objects firmware's detect_from_camera RPC."""
import json
import math
import re
from urllib.request import Request, urlopen


def parse_response(payload):
    # The existing SDK may return Python-style None for an empty detection.
    text = payload.decode('utf-8')
    text = re.sub(r'("detection"\s*:\s*)None(?=\s*[,}])', r'\1null', text)
    response = json.loads(text)
    if 'error' in response:
        raise RuntimeError('Detector RPC error: {}'.format(response['error']))
    result = response.get('result')
    if not isinstance(result, dict) or 'detection' not in result:
        raise ValueError('Detector response has no detection field')
    detection = result['detection']
    if detection is None:
        return None
    if not isinstance(detection, dict):
        raise ValueError('Invalid detector result')
    class_id, score = detection.get('id'), detection.get('score')
    if isinstance(class_id, bool) or not isinstance(class_id, int):
        raise ValueError('Invalid detector class ID')
    if isinstance(score, bool) or not isinstance(score, (int, float)) or not math.isfinite(score) or not 0 <= score <= 1:
        raise ValueError('Invalid detector confidence')
    return detection


def fetch_detection(host):
    body = json.dumps({'id': 0, 'jsonrpc': '2.0', 'method': 'detect_from_camera', 'params': []}).encode('utf-8')
    request = Request('http://{}:80/jsonrpc'.format(host), data=body,
                      headers={'Content-Type': 'application/json'})
    with urlopen(request, timeout=15) as response:
        return parse_response(response.read())
