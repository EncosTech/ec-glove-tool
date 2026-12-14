#!/usr/bin/env python3
"""Check DEB boundaries, ELF dependencies and an extracted SDK consumer.

No root, hardware, or third-party developer packages are needed by the consumer.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SYSTEM_LIBS = {'libc.so.6', 'libstdc++.so.6', 'libgcc_s.so.1', 'libm.so.6',
               'libpthread.so.0', 'librt.so.1', 'libdl.so.2', 'libatomic.so.1',
               'ld-linux-x86-64.so.2', 'ld-linux-aarch64.so.1'}


def run(*command, **kwargs):
    return subprocess.check_output(list(map(str, command)), text=True, **kwargs)


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def audit_elf(path, sdk_major, core=False):
    dynamic = run('readelf', '-d', path)
    needed = set(re.findall(r'\(NEEDED\).*?\[(.*?)\]', dynamic))
    soname = f'libec_glove_core.so.{sdk_major}'
    allowed = SYSTEM_LIBS | (set() if core else {soname})
    check(needed <= allowed, f'{path.name}: unexpected dynamic dependencies: {needed - allowed}')
    check('RPATH' not in dynamic and 'RUNPATH' not in dynamic, f'{path}: installed RPATH leaked')
    if not core:
        check(soname in needed, f'{path}: must use {soname}')
    print(f'{path.name}: DT_NEEDED={sorted(needed)}')
    if core:
        check(any('(SONAME)' in line and f'[{soname}]' in line for line in dynamic.splitlines()),
              f'{path}: expected SONAME {soname}')
        symbols = run('nm', '-DC', '--defined-only', path)
        version_node = f'EC_GLOVE_{sdk_major}.0'
        check(f'@@{version_node}' in symbols, f'{path}: missing versioned SDK exports')
        for line in symbols.splitlines():
            symbol = line.split(maxsplit=2)[-1].split('@@')[0]
            check(symbol == version_node or symbol.startswith(('ec_glove::',
                  'typeinfo for ec_glove::PdoDevice', 'typeinfo name for ec_glove::PdoDevice',
                  'vtable for ec_glove::PdoDevice')), f'non-SDK export: {symbol}')
            check('::Impl' not in symbol, f'private implementation export: {symbol}')
            check(not any(name in symbol for name in ('Eigen::', 'YAML::', 'pinocchio::', 'boost::')),
                  f'third-party type leaked in public export: {symbol}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('packages', type=Path)
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    arch = run('dpkg', '--print-architecture').strip()
    triplet = run('dpkg-architecture', '-qDEB_HOST_MULTIARCH').strip()
    selected = {}
    for package in args.packages.resolve().glob('*.deb'):
        name = run('dpkg-deb', '-f', package, 'Package').strip()
        if run('dpkg-deb', '-f', package, 'Architecture').strip() == arch:
            check(name not in selected, f'Multiple {name} packages; use a clean output directory')
            selected[name] = package
    check(set(selected) == {'libecglovecore', 'ec-glove-tool'}, 'Expected one core and one tool package')
    with tempfile.TemporaryDirectory(prefix='ec-glove-packages-') as temporary:
        work = Path(temporary)
        stage = work / 'root'
        core = selected['libecglovecore']
        tool = selected['ec-glove-tool']
        run('dpkg-deb', '-x', core, stage)
        run('dpkg-deb', '-e', core, work / 'core-control')
        check((work / 'core-control/conffiles').read_text().strip() == '/etc/ec-glove/calibration/v2.yaml',
              'V2 defaults must be a conffile')
        core_files = run('dpkg-deb', '-c', core)
        check('soem' not in core_files.lower(), 'SOEM belongs only in tool')
        check('/var/lib/ec-glove' not in core_files, 'Personal calibration must not be packaged')
        lib = stage / f'usr/lib/{triplet}'
        version_file = lib / 'cmake/ec_glove_core/ec_glove_coreConfigVersion.cmake'
        sdk_version = re.search(r'set\(PACKAGE_VERSION "([^"]+)"\)', version_file.read_text()).group(1)
        sdk_major = int(sdk_version.split('.')[0])
        sdk_library = lib / f'libec_glove_core.so.{sdk_major}'
        check(sdk_library.is_symlink(), 'SDK SONAME symlink missing')
        audit_elf(sdk_library.resolve(), sdk_major, core=True)
        env = dict(os.environ, LD_LIBRARY_PATH=str(lib),
                   EC_GLOVE_RESOURCE_DIR=str(stage / 'usr/share/ec_glove/resources'),
                   EC_GLOVE_CONFIG_DIR=str(work / 'empty-config'))
        # First build with only core extracted. Forbidden find calls are fatal
        # even on a workstation where ROS/Pinocchio happen to be installed.
        run('cmake', '-S', ROOT / 'tests/sdk_consumer', '-B', work / 'consumer',
            f'-DCMAKE_PREFIX_PATH={stage / "usr"}', '-DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF',
            '-DCMAKE_DISABLE_FIND_PACKAGE_pinocchio=ON', '-DCMAKE_DISABLE_FIND_PACKAGE_Eigen3=ON',
            '-DCMAKE_DISABLE_FIND_PACKAGE_yaml-cpp=ON')
        run('cmake', '--build', work / 'consumer', '-j', args.jobs)
        print(run(work / 'consumer/sdk_consumer', env=env), end='')
        resources = stage / 'usr/share/ec_glove/resources'
        check(not (resources / 'robot_description/v2_medium').exists(), 'Retired model must not be packaged')
        for model, side in [('v2', 'left'), ('v2', 'right')]:
            urdf = resources / f'robot_description/{model}/{side}.urdf'
            tree = ET.parse(urdf)
            joints = [joint for joint in tree.findall('joint') if joint.get('type') != 'fixed']
            names = [joint.get('name') for joint in joints]
            check(len(names) == len(set(names)) == 50, f'{side}: expected 50 unique active joints')
            for mesh in tree.findall('.//mesh'):
                check((urdf.parent / mesh.get('filename')).is_file(), f'Missing mesh {mesh.attrib}')
        run('dpkg-deb', '-x', tool, stage)
        run('dpkg-deb', '-e', tool, work / 'tool-control')
        depends = run('dpkg-deb', '-f', tool, 'Depends')
        release = run('dpkg-deb', '-f', tool, 'Version').strip()
        check(run('dpkg-deb', '-f', core, 'Version').strip() == release, 'DEB release versions differ')
        major, minor, _ = map(int, release.split('.'))
        check(f'libecglovecore (>= {release})' in depends and
              f'libecglovecore (<< {major}.{minor + 1}.0)' in depends,
              f'Missing core package release range: {depends}')
        check('libcap2-bin' in depends and 'adduser' not in depends, 'Unexpected installation helper dependencies')
        for name in selected:
            depends = run('dpkg-deb', '-f', selected[name], 'Depends')
            check(not any(dep in depends.lower() for dep in ('pinocchio', 'boost', 'yaml-cpp', 'urdfdom', 'coal', 'soem', 'ftxui')),
                  f'{name}: third-party runtime package dependency leaked: {depends}')
            check(all(line.startswith(('drwx', '-rw', '-rwx', 'lrwx')) and 'root/root' in line
                      for line in run('dpkg-deb', '-c', selected[name]).splitlines()
                      if '/usr/bin/' not in line), f'{name}: unexpected archive ownership/mode')
        for name in ('ec-glove-tool', 'ec-glove-demo-read-angles', 'ec-glove-demo-landmarks'):
            binary = stage / 'usr/bin' / name
            audit_elf(binary, sdk_major)
            check('usage:' in run(binary, '--help', env=env, stderr=subprocess.STDOUT).lower(), f'{name}: help failed')
        examples = stage / 'usr/share/doc/ec-glove-tool/examples'
        stream_help = run(stage / 'usr/bin/ec-glove-tool', 'stream', '--help', env=env)
        check('1–1000 Hz' in stream_help, 'Stream command or frequency limit missing')
        check((examples / 'receive_stream.py').is_file(), 'Python TCP/UDP receiver missing')
        stream_sources = examples / 'stream_server'
        for name in ('tcp_server.cpp', 'udp_server.cpp', 'stream_protocol.h', 'CMakeLists.txt', 'README.md'):
            check((stream_sources / name).is_file(), f'C++ stream receiver source missing: {name}')
        check({path.name for path in (stage / 'usr/bin').iterdir()} ==
              {'ec-glove-tool', 'ec-glove-demo-read-angles', 'ec-glove-demo-landmarks'},
              'Stream receivers must be distributed as source only')
        for name in ('tcp_server', 'udp_server'):
            check(not any(path.name == name for path in stage.rglob('*')), f'{name} executable must not be packaged')
        run('cmake', '-S', stream_sources, '-B', work / 'stream-servers', '-DBUILD_TESTING=OFF')
        run('cmake', '--build', work / 'stream-servers', '-j', args.jobs)
        run('python3', ROOT / 'tests/stream_server_test.py',
            work / 'stream-servers/tcp_server', work / 'stream-servers/udp_server')
        tool_docs = stage / 'usr/share/doc/ec-glove-tool'
        check((tool_docs / 'stream-client.md').is_file(), 'Stream protocol documentation missing')
        check((tool_docs / 'third-party/ftxui/LICENSE').is_file(), 'FTXUI license missing')
        run('cmake', '-S', examples, '-B', work / 'examples', f'-DCMAKE_PREFIX_PATH={stage / "usr"}')
        run('cmake', '--build', work / 'examples', '-j', args.jobs)
        for name in ('read_angles', 'landmarks'):
            run(work / f'examples/ec_glove_example_{name}', '--help', env=env)
    print('DEB contents, ELF boundaries, core-only SDK and standalone examples passed')


if __name__ == '__main__':
    main()
