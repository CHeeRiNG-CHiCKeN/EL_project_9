"""Build the self-contained installer from the reviewed sources and class map."""
import argparse
import base64
import hashlib
import io
import json
from pathlib import Path
import tarfile
import zipfile
from pathlib import PurePosixPath


def add_bytes(archive, name, data):
    entry = tarfile.TarInfo(name)
    entry.size = len(data)
    archive.addfile(entry, io.BytesIO(data))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('berlin_map', type=Path)
    parser.add_argument('final_setting', type=Path, help='Unmodified instructor final_setting.tar.gz')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    packaging = root / 'packaging'
    source_hashes = json.loads((root / 'evidence/runtime_sha256.json').read_bytes())
    map_hashes = json.loads((packaging / 'map_sha256.json').read_bytes())
    official_hashes = json.loads((packaging/'official_source_sha256.json').read_bytes())
    expected_archive = (packaging/'official_archive_sha256.txt').read_text().strip()
    if hashlib.sha256(args.final_setting.read_bytes()).hexdigest()!=expected_archive:
        raise ValueError('Instructor final_setting.tar.gz differs from the reviewed release')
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
        supplied = {}
        with tarfile.open(args.final_setting,'r:gz') as official:
            for entry in official.getmembers():
                if entry.isdir():continue
                relative=PurePosixPath(entry.name)
                if relative.is_absolute() or '..' in relative.parts or not entry.isfile():
                    raise ValueError('Unexpected official archive entry')
                name=str(relative)
                if name not in official_hashes or name in supplied:
                    raise ValueError('Unexpected or duplicate official file: '+name)
                data=official.extractfile(entry).read()
                if hashlib.sha256(data).hexdigest()!=official_hashes[name]:
                    raise ValueError('Official file hash mismatch: '+name)
                supplied[name]=True
                add_bytes(archive,'payload/official/'+name,data)
        if set(supplied)!=set(official_hashes):
            raise ValueError('Official archive is incomplete')
        add_bytes(archive,'payload/official_source_sha256.json',
                  (packaging/'official_source_sha256.json').read_bytes())
        for name in ('install_final_demo.py', 'localize_launch.py'):
            arcname = name if name.startswith('install') else 'payload/'+name
            add_bytes(archive, arcname, (packaging / name).read_bytes())
        native=json.loads((root/'native_overlay_manifest.json').read_text())
        for name,digest in native.items():
            data=(root/'native_overlay'/name).read_bytes()
            if hashlib.sha256(data).hexdigest()!=digest:raise ValueError('Native overlay differs: '+name)
            add_bytes(archive,'payload/native_overlay/'+name,data)
        add_bytes(archive,'payload/native_overlay_manifest.json',(root/'native_overlay_manifest.json').read_bytes())
        add_bytes(archive, 'README.md', (root / 'README.md').read_bytes())
    header = (packaging / 'installer_header.sh').read_bytes()
    (root / 'install_final_demo.sh').write_bytes(header+base64.encodebytes(payload.getvalue()))


if __name__ == '__main__':
    main()
