"""Offline integrity and source syntax checks; never imports/starts robot code."""
from pathlib import Path
import ast
import hashlib
import json
import subprocess
import sys
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
manifest = json.loads((root / 'MANIFEST_SHA256.json').read_text())
for name, expected in manifest.items():
    path = root / name
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        sys.exit('Integrity check failed: ' + name)
for path in (root / 'src').rglob('*.py'):
    ast.parse(path.read_bytes(), filename=str(path))
for path in root.glob('*.sh'):
    subprocess.run(['bash', '-n', str(path)], check=True)
packages = []
for path in sorted((root / 'src').glob('*/package.xml')):
    packages.append(ET.parse(path).getroot().findtext('name'))
expected = {'fast_lio', 'lidar_pkg', 'fast_lio_localization', 'g1_nav',
            'g1_nav3d', 'g1_nav3d_rviz', 'g1_velocity_bridge', 'livox_ros_driver2'}
assert set(packages) == expected, packages
for name in ['lib/aarch64/libunitree_sdk2.a', 'thirdparty/lib/aarch64/libddsc.so',
             'thirdparty/lib/aarch64/libddscxx.so',
             'include/unitree/robot/g1/audio/g1_audio_client.hpp']:
    assert (root / 'dependencies/unitree_sdk2' / name).is_file(), name
assert (root / 'dependencies/livox_sdk_arm64/lib/liblivox_lidar_sdk_shared.so').is_file()
print(f'PASS: {len(manifest)} files; 8 ROS packages; Python/Bash syntax; ARM64 SDK files.')
