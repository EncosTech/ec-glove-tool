#!/usr/bin/env python3
"""Build and verify the paired native Ubuntu SDK/tool packages."""
import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, default=ROOT / 'out')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--offline', action='store_true', help='Use cached dependency archives only')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    work = args.work.resolve()
    deps, build, packages = work / 'deps', work / 'release', work / 'packages'

    def run(*command):
        subprocess.run(list(map(str, command)), cwd=ROOT, check=True)

    run(sys.executable, ROOT / 'scripts/build-static-deps.py', '--work', deps,
        '--jobs', args.jobs, *(['--offline'] if args.offline else []))
    run('cmake', '-S', ROOT, '-B', build, '-DCMAKE_BUILD_TYPE=Release',
        '-DEC_GLOVE_PACKAGE_BUILD=ON', f'-DEC_GLOVE_DEPS_PREFIX={deps / "install"}',
        '-DEC_GLOVE_BUILD_TESTING=ON', '-DEC_GLOVE_BUILD_EXAMPLES=ON')
    run('cmake', '--build', build, '-j', args.jobs)
    run('ctest', '--test-dir', build, '--output-on-failure')
    run('cpack', '--config', build / 'CPackConfig.cmake', '-B', packages)
    run(sys.executable, ROOT / 'tests/check_packages.py', packages, '--jobs', args.jobs)
    for package in sorted(packages.glob('*.deb')):
        print(package)


if __name__ == '__main__':
    main()
