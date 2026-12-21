#!/usr/bin/env python3
"""Build the TB128FU CoreAudio AudioServerPlugIn (hal/Tb128fuAudioPlugIn.c) as an iOS 17 driver bundle.

  build-tb128fu-audio-hal.py OUTDIR [TARGET]

Writes OUTDIR/Tb128fuAudio.driver and OUTDIR/trust.json (the executable's CDHash for owner-trust.bundle).
The iOS SDK omits AudioServerPlugIn headers, so the macOS SDK's CoreAudio headers are symlinked for compilation only.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

DEVICE_ROOT = Path(__file__).resolve().parents[1]
PACKAGE = DEVICE_ROOT / 'package'
HAL = DEVICE_ROOT / 'hal'

if len(sys.argv) not in (2, 3):
    sys.exit(__doc__)

out = Path(sys.argv[1]).resolve()
target = sys.argv[2] if len(sys.argv) == 3 else 'arm64-apple-ios17.0'
ios = subprocess.check_output(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
mac = subprocess.check_output(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], text=True).strip()

bundle = out / 'Tb128fuAudio.driver'
shutil.rmtree(bundle, ignore_errors=True)
bundle.mkdir(parents=True)

with tempfile.TemporaryDirectory() as tmp:
    headers = Path(tmp) / 'CoreAudio'
    headers.mkdir()
    for name in ('AudioServerPlugIn.h', 'AudioHardwareBase.h', 'AudioHardware.h'):
        (headers / name).symlink_to(Path(mac) / 'System/Library/Frameworks/CoreAudio.framework/Headers' / name)
    executable = bundle / 'Tb128fuAudio'
    subprocess.run([
        'xcrun', 'clang', '-target', target, '-isysroot', ios,
        '-I', tmp, '-I', str(PACKAGE),
        '-O2', '-g0', '-Wall', '-Wextra', '-Werror',
        '-bundle', '-fvisibility=hidden',
        '-framework', 'CoreFoundation', '-framework', 'IOKit',
        str(HAL / 'Tb128fuAudioPlugIn.c'), '-o', str(executable),
    ], check=True)

shutil.copy(HAL / 'Info.plist', bundle / 'Info.plist')
pagesize = os.environ.get('UNIXNU_PAGE_SIZE', '4096')
if pagesize not in ('4096', '16384'):
    raise SystemExit(f'UNIXNU_PAGE_SIZE must be 4096 or 16384, got {pagesize!r}')

subprocess.run(['codesign', '--force', '--sign', '-', '--pagesize', pagesize,
                '--identifier', 'org.unixnu.tb128fu.audio', str(bundle)], check=True)
subprocess.run(['codesign', '--verify', '--strict', str(bundle)], check=True)
detail = subprocess.run(['codesign', '--display', '--verbose=4', str(bundle)],
                        capture_output=True, text=True, check=True).stderr
match = re.search(r'^CDHash=([0-9a-f]{40})$', detail, re.M)
if not match:
    raise SystemExit('Could not read CDHash from codesign output')
cdhash = match.group(1)
(out / 'trust.json').write_text(json.dumps({'cdhash': cdhash}, indent=2) + '\n')
print(f'{bundle} CDHash {cdhash}')
