"""Host-only, manually measured two-point camera/arm calibration. No motion."""

import json
from datetime import datetime, timezone
from pathlib import Path

from integration.vision_pickup import validate_range_calibration, valid_bucket_box, estimate_pickup_gap


def estimate_frame_gap(detections, calibration, image_size):
    """Host preview estimate only: calibrated pickup gap, NOT camera depth."""
    validate_range_calibration(calibration)
    if list(image_size)!=calibration['pickup']['image_size']:
        raise ValueError('Image size differs from the saved calibration')
    targets=[d for d in detections if isinstance(d,dict) and valid_bucket_box(d)]
    if len(targets)!=1:
        raise ValueError('Need one unambiguous full-bucket detection')
    target=targets[0]
    if (target['xmin']<=0 or target['ymin']<=0 or
            target['xmax']>=1 or target['ymax']>=1):
        raise ValueError('Bucket box touches the image edge')
    height=target['ymax']-target['ymin']
    gap=estimate_pickup_gap(height,calibration)
    if gap is None:
        raise ValueError('Bucket size is outside the calibrated range')
    near,far=calibration['pickup'],calibration['reference']
    fraction=max(0,min(1,(height-far['height'])/(near['height']-far['height'])))
    expected_x=far['cx']+fraction*(near['cx']-far['cx'])
    expected_y=far['cy']+fraction*(near['cy']-far['cy'])
    x,y=(target['xmin']+target['xmax'])/2,(target['ymin']+target['ymax'])/2
    return {'gap_cm':gap,'on_reference_path':abs(x-expected_x)<=.06 and abs(y-expected_y)<=.06,
            'score':target['score']}


def save_range_reference(image, samples, gap_cm, path):
    """Samples are recent (time, detection, image-size) records from the viewer."""
    if len(samples)<3:
        raise ValueError('Keep robot/bucket stationary until three consecutive bucket frames are available')
    records=samples[-3:]
    geometry=[]
    for _,d,size in records:
        geometry.append(dict(height=d['ymax']-d['ymin'],
                             cx=(d['xmin']+d['xmax'])/2,
                             cy=(d['ymin']+d['ymax'])/2))
    for field in ('height','cx','cy'):
        values=[g[field] for g in geometry]
        tolerance=min(values)*.12 if field=='height' else .025
        if max(values)-min(values)>tolerance:
            raise ValueError('Bucket box is unstable; wait for three consistent stopped frames')
    path=Path(path)
    payload=json.loads(path.read_text()) if path.exists() else {}
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    key='pickup' if gap_cm==0 else 'reference'
    sample={field:sorted(g[field] for g in geometry)[1] for field in geometry[0]}
    sample.update(gap_cm=gap_cm,image_size=list(image.size),recorded_at_utc=stamp,
                  image=key+'_'+stamp+'.png',human_measured=True)
    payload[key]=sample
    payload.update(schema_version=1,same_mount_and_bucket_confirmed=True,
                   method='gap_cm = A / normalized_full_bucket_box_height + B',
                   note='Experimental two-point estimate. Same bucket, same box convention, fixed camera. No actuation or automatic deployment.')
    if 'pickup' in payload and 'reference' in payload:
        validate_range_calibration(payload)
    path.parent.mkdir(parents=True,exist_ok=True)
    image.save(path.parent/sample['image'],format='PNG')
    temporary=path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(payload,indent=2)+'\n')
    temporary.replace(path)
    return 'pickup' in payload and 'reference' in payload
