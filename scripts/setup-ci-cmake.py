#!/usr/bin/env python3
"""Prepare checksum-pinned CMake tools locally, without pip or system installs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def verify_tools(directory, version):
    for tool in ('cmake', 'ctest', 'cpack'):
        output = subprocess.check_output([str(directory / tool), '--version'], text=True)
        if output.splitlines()[0].split()[-1] != version:
            raise RuntimeError(f'Unexpected {tool} version: {output.splitlines()[0]}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, default=ROOT / 'out/ci-cmake')
    parser.add_argument('--offline', action='store_true', help='Only use a verified cached wheel')
    args = parser.parse_args()
    architecture = {'x86_64': 'amd64', 'amd64': 'amd64', 'aarch64': 'arm64', 'arm64': 'arm64'}.get(
        platform.machine().lower())
    if platform.system() != 'Linux' or architecture is None:
        parser.error('Supported hosts: Linux amd64 and arm64')
    lock = json.loads((ROOT / 'packaging/ci-cmake.lock.json').read_text())
    artifact = lock[architecture]
    work = args.work.resolve()
    downloads = work / 'downloads'
    downloads.mkdir(parents=True, exist_ok=True)
    archive = downloads / artifact['url'].rsplit('/', 1)[-1]
    if not archive.exists():
        if args.offline:
            raise RuntimeError(f'Missing cached CMake archive: {archive}')
        partial = archive.with_suffix('.partial')
        with urllib.request.urlopen(artifact['url'], timeout=60) as source, partial.open('wb') as output:
            shutil.copyfileobj(source, output)
        partial.replace(archive)
    if hashlib.sha256(archive.read_bytes()).hexdigest() != artifact['sha256']:
        raise RuntimeError(f'SHA256 mismatch: {archive}')
    prefix = work / 'install'
    stamp = prefix / '.archive-sha256'
    binaries = prefix / 'cmake/data/bin'
    if not stamp.is_file() or stamp.read_text() != artifact['sha256']:
        with tempfile.TemporaryDirectory(prefix='unpack-', dir=work) as temporary:
            extracted = Path(temporary) / 'install'
            with zipfile.ZipFile(archive) as wheel:
                wheel.extractall(extracted)
            for tool in ('cmake', 'ctest', 'cpack'):
                (extracted / 'cmake/data/bin' / tool).chmod(0o755)
            verify_tools(extracted / 'cmake/data/bin', lock['version'])
            (extracted / stamp.name).write_text(artifact['sha256'])
            if prefix.exists():
                shutil.rmtree(prefix)
            extracted.rename(prefix)
    verify_tools(binaries, lock['version'])
    if os.environ.get('GITHUB_PATH'):
        with open(os.environ['GITHUB_PATH'], 'a') as path_file:
            path_file.write(str(binaries) + '\n')
    print(f'CMake/CTest/CPack {lock["version"]} ready: {binaries}', flush=True)


if __name__ == '__main__':
    main()
