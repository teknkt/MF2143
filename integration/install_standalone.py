#!/usr/bin/env python3
"""Build USER-button boot firmware; install only with --install. No motor test.

No board reset or execution of the generated main.py is performed by installer.
Old main.py is backed up before the boot-file swap; readback checks the staged
file's bytes, not robot behavior.
"""

import argparse
import hashlib
import json
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

try:
    from integration.start_uart_line import build_program
    from integration.vision_pickup import validate_profile
except ModuleNotFoundError:
    from start_uart_line import build_program
    from vision_pickup import validate_profile


HERE=Path(__file__).resolve().parent


def remote(mpremote,port,*command):
    result=subprocess.run([mpremote,'connect',port,*command],text=True,capture_output=True)
    if result.stdout:print(result.stdout.strip(),flush=True)
    if result.returncode:
        raise RuntimeError('mpremote operation failed: '+(result.stderr or result.stdout or str(result.returncode)).strip())
    return result.stdout


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install',action='store_true',help='Back up and replace XRP boot main.py, without resetting or starting it')
    parser.add_argument('--port',help='Optional explicit XRP port; otherwise select the sole verified SparkFun XRP')
    parser.add_argument('--profile',type=Path,default=HERE/'pickup_profile.floor_reach_trial.json')
    parser.add_argument('--calibration',type=Path,default=HERE/'data/pickup_range.json')
    parser.add_argument('--output',type=Path,default=HERE/'data/standalone/main.py')
    parser.add_argument('--speed',type=float,default=6)
    parser.add_argument('--approach-max-cm',type=float,default=60)
    parser.add_argument('--mpremote',default=str(Path.home()/'.venvs/mf2143-tools/bin/mpremote'))
    args=parser.parse_args()
    if not 1<=args.speed<=12 or not 5<=args.approach_max_cm<=60:
        parser.error('Speed must be 1–12 cm/s and approach budget 5–60 cm')
    try:
        profile=json.loads(args.profile.read_text())
        calibration=json.loads(args.calibration.read_text())
    except (OSError,ValueError) as error:parser.error(str(error))
    if profile.get('ultrasonic_mount')!='front':
        parser.error('This standalone preset requires the confirmed front-mounted ultrasonic setup')
    profile.update(distance_pickup=True,adaptive_pickup=True,ultrasonic_pickup=True,
                   ultrasonic_facing_bucket=True,range_calibration=calibration,
                   pickup_stop_cm=5,approach_only=False,single_detection_trial=False,
                   final_advance_cm=0,lost_target_creep_cm=0,pickup_extra_cm=0)
    profile.setdefault('camera_stow_angle',profile.get('up_angle'))
    profile.setdefault('arm_lower_before_cm',3)
    try:validate_profile(profile,stationary_trial=True)
    except ValueError as error:parser.error(str(error))
    program=build_program(motion=True,start_following=False,speed=args.speed,
                          steering_sign=1,controller='pi',pickup_mode='approach-trial',
                          pickup_profile=profile,approach_max_cm=args.approach_max_cm,
                          verify_pickup=False,pickup_retries=0,standalone=True)
    # Build-time syntax validation only; the generated controller is not executed.
    compile(program,'<standalone-main>','exec')
    payload=program.encode('utf-8')
    digest=hashlib.sha256(payload).hexdigest()
    output=args.output.resolve()
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_bytes(payload)
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    manifest=dict(built_at_utc=stamp,program=str(output),sha256=digest,bytes=len(payload),
                  start='USER button only; wheels DISARMED on boot',overall_timeout=None,
                  usb_logging=False,installed=False,down_angle=profile['down_angle'],
                  up_angle=profile['up_angle'],camera_stow_angle=profile['camera_stow_angle'],
                  speed_cm_s=args.speed,approach_max_cm=args.approach_max_cm,
                  source_profile=str(args.profile.resolve()),source_calibration=str(args.calibration.resolve()))
    manifest_path=output.with_suffix('.manifest.json')
    manifest_path.write_text(json.dumps(manifest,indent=2)+'\n')
    print('Prepared standalone boot program: '+str(output),flush=True)
    print('USER start/stop; no automatic countdown/start, no 120-second expiry, USB logging disabled.',flush=True)
    if not args.install:
        print('NOT installed. Connect XRP by USB once and rerun with --install.',flush=True)
        return
    from serial.tools import list_ports
    ports=[p for p in list_ports.comports() if (p.vid,p.pid)==(0x1b4f,0x0046)]
    if args.port:ports=[p for p in ports if p.device==args.port]
    if len(ports)!=1:parser.error('Need exactly one connected verified SparkFun XRP; nothing written to a board')
    port=ports[0].device
    backup_dir=HERE/'data/standalone_backups'/stamp
    backup_dir.mkdir(parents=True,exist_ok=False)
    # Installation interrupts the RAM trial and explicitly stops wheels only.
    status=remote(args.mpremote,port,'exec',
        "import os\nfrom XRPLib.differential_drive import DifferentialDrive\nDifferentialDrive.get_default_differential_drive().stop()\nprint('BOOT_MAIN_EXISTS=' + str('main.py' in os.listdir()))")
    if 'BOOT_MAIN_EXISTS=True' in status:had_main=True
    elif 'BOOT_MAIN_EXISTS=False' in status:had_main=False
    else:raise RuntimeError('Could not establish existing boot-file state; installation aborted')
    if had_main:remote(args.mpremote,port,'fs','cp',':main.py',str(backup_dir/'main.py'))
    staged='_standalone_new_'+stamp+'.py'
    remote_backup='_main_before_standalone_'+stamp+'.py'
    remote(args.mpremote,port,'fs','cp',str(output),':'+staged)
    with tempfile.TemporaryDirectory(prefix='mf2143-boot-readback-') as scratch:
        readback=Path(scratch)/'staged.py'
        remote(args.mpremote,port,'fs','cp',':'+staged,str(readback))
        if hashlib.sha256(readback.read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Staged byte verification failed; original main.py not replaced')
    swap=("import os\nhad_main='main.py' in os.listdir()\n"
          "if had_main: os.rename('main.py', {!r})\n"
          "try:\n    os.rename({!r}, 'main.py')\n"
          "except:\n    if had_main: os.rename({!r}, 'main.py')\n    raise\n"
          "print('STANDALONE_INSTALL_OK')\n").format(remote_backup,staged,remote_backup)
    installed=remote(args.mpremote,port,'exec',swap)
    if 'STANDALONE_INSTALL_OK' not in installed:
        raise RuntimeError('Boot-file swap result unknown; inspect before retrying')
    manifest.update(installed=True,port=port,backup_host=str(backup_dir/'main.py') if had_main else None,
                    backup_device=remote_backup if had_main else None)
    manifest_path.write_text(json.dumps(manifest,indent=2)+'\n')
    print('INSTALLED and staged bytes verified. No reset, motor start or robot test performed.',flush=True)
    print('Backup directory: '+str(backup_dir),flush=True)
    print('Power/reset XRP, wait for steady ready LED, press/release USER. USER again or voice down stops.',flush=True)


if __name__=='__main__':main()
