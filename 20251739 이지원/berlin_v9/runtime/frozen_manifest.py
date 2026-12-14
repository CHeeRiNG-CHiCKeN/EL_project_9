"""Verify the installed driving code/profile before and during evaluation."""
import hashlib
import json
from pathlib import Path


def verify(root):
    root = Path(root)
    manifest = json.loads((root/'frozen_manifest.json').read_text())
    for name, digest in manifest.items():
        path = (root/name).resolve()
        if root.resolve() not in path.parents or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError('Installed evaluation file changed: '+name)
    return hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()
