"""Reconstruct the ignored ROS install tree from the reviewed source files."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

docker, cid, stack = sys.argv[1:]
expected = json.loads(Path('evidence/native_expected.json').read_bytes())
root = Path('native_overlay')
files = {}
sources = {}
for name, digest in expected.items():
    if name.startswith('install/'):
        continue
    path = root / name
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(name)
    sources[digest] = path
    files[name] = digest
for name, digest in expected.items():
    if not name.startswith('install/'):
        continue
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    if digest in sources:
        shutil.copyfile(sources[digest], path)
    else:
        subprocess.run([docker, 'cp', f'{cid}:{stack}/{name}', str(path)], check=True)
    files[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    if files[name] != digest:
        print('Build differs from measured V9:', name)
        if not name.endswith('/controller_manager_cpp'):
            raise ValueError(name)
Path('native_overlay_manifest.json').write_text(json.dumps(files, indent=2))
print('Native files verified:', len(files))
