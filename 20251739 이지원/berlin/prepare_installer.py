"""Build the self-contained installer from the reviewed sources and class map."""
import argparse
import base64
import hashlib
import io
import json
from pathlib import Path
import tarfile
import zipfile


def add_bytes(archive, name, data):
    entry = tarfile.TarInfo(name)
    entry.size = len(data)
    archive.addfile(entry, io.BytesIO(data))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('berlin_map', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    packaging = root / 'packaging'
    source_hashes = json.loads((root / 'evidence/runtime_sha256.json').read_bytes())
    map_hashes = json.loads((packaging / 'map_sha256.json').read_bytes())
    payload = io.BytesIO()
    with tarfile.open(fileobj=payload, mode='w:gz') as archive:
        for name, digest in source_hashes.items():
            data = (root / 'runtime' / name).read_bytes()
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError(f'Runtime differs from the reviewed run: {name}')
            add_bytes(archive, f'payload/runtime/{name}', data)
        with zipfile.ZipFile(args.berlin_map) as maps:
            for name, digest in map_hashes.items():
                data = maps.read(name)
                if hashlib.sha256(data).hexdigest() != digest:
                    raise ValueError(f'Berlin map file differs: {name}')
                add_bytes(archive, 'payload/'+name, data)
        for name in ('install_final_demo.py', 'localize_launch.py'):
            arcname = name if name.startswith('install') else 'payload/'+name
            add_bytes(archive, arcname, (packaging / name).read_bytes())
        add_bytes(archive, 'README.md', (root / 'README.md').read_bytes())
    header = (packaging / 'installer_header.sh').read_bytes()
    (root / 'install_final_demo.sh').write_bytes(header+base64.encodebytes(payload.getvalue()))


if __name__ == '__main__':
    main()
