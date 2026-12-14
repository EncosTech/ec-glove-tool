#!/usr/bin/env python3
"""Build the locked, PIC static dependencies used by release packages."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import tarfile
import tempfile
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work', type=Path, default=ROOT / 'out/deps')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--offline', action='store_true', help='Only use verified cached downloads')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    started = time.monotonic()
    work = args.work.resolve()
    prefix = work / 'install'
    cache = work / 'downloads'
    logs = work / 'logs'
    for path in [prefix, cache, logs]:
        path.mkdir(parents=True, exist_ok=True)
    lock = ROOT / 'packaging/deps.lock.json'
    manifest = json.loads(lock.read_text())
    compiler = subprocess.check_output([os.environ.get('CXX', 'c++'), '--version'])
    triplet = subprocess.check_output([os.environ.get('CXX', 'c++'), '-dumpmachine'])
    windows = b'mingw' in triplet
    lock_data = lock.read_bytes()
    if windows:
        windows_lock = ROOT / 'packaging/windows-deps.lock.json'
        manifest += json.loads(windows_lock.read_text())
        lock_data += windows_lock.read_bytes()
    fingerprint = hashlib.sha256(lock_data + triplet + Path(__file__).read_bytes() + compiler +
                                 platform.machine().encode()).hexdigest()
    common = ['-DCMAKE_BUILD_TYPE=Release', f'-DCMAKE_INSTALL_PREFIX={prefix}', '-DCMAKE_INSTALL_LIBDIR=lib',
              f'-DCMAKE_PREFIX_PATH={prefix}', '-DBUILD_SHARED_LIBS=OFF', '-DCMAKE_POSITION_INDEPENDENT_CODE=ON',
              '-DBUILD_TESTING=OFF', '-DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF',
              '-DCMAKE_IGNORE_PREFIX_PATH=/opt/openrobots;/opt/ros/jazzy', '-DCMAKE_POLICY_VERSION_MINIMUM=3.5']
    if windows:
        common += ['-G', 'Ninja', '-DCMAKE_EXE_LINKER_FLAGS=-static',
                   '-DCMAKE_CXX_FLAGS=-Wa,-mbig-obj -DURDFDOM_STATIC -DNOMINMAX -D_WIN32_WINNT=0x0A00']
    env = dict(os.environ)
    env.pop('LD_LIBRARY_PATH', None)
    env['PKG_CONFIG_PATH'] = str(prefix / 'lib/pkgconfig')
    for item in manifest:
        name = item['name']
        archive = cache / item['archive']
        cached_source = archive.exists()
        download_start = time.monotonic()
        if not cached_source:
            if args.offline:
                raise RuntimeError(f'Missing cached source: {archive}')
            print(f'Download {name} {item["version"]}', flush=True)
            partial = archive.with_suffix(archive.suffix + '.partial')
            with urllib.request.urlopen(item['url'], timeout=120) as source, partial.open('wb') as output:
                shutil.copyfileobj(source, output)
            partial.replace(archive)
        verify_start = time.monotonic()
        download = "cached" if cached_source else f"{verify_start - download_start:.2f}s"
        if hashlib.sha256(archive.read_bytes()).hexdigest() != item['sha256']:
            raise RuntimeError(f'SHA256 mismatch: {archive}')
        build_start = time.monotonic()
        timing = f'{name}: download={download}, sha256={build_start - verify_start:.2f}s'
        source = work / 'src' / name
        stamp = work / 'stamps' / name
        if stamp.is_file() and stamp.read_text() == fingerprint:
            print(f'{timing}, build/install=skipped (local stamp)', flush=True)
            continue
        print(f'Build {name} {item["version"]}; log: {logs / (name + ".log")}', flush=True)
        unpacked = source / '.unpacked-sha256'
        if not unpacked.is_file() or unpacked.read_text() != item['sha256']:
            if source.exists():
                shutil.rmtree(source)
            source.mkdir(parents=True, exist_ok=True)
            if os.name == 'nt':
                # tarfile can materialize archive links on hosts without symlink privileges.
                with tempfile.TemporaryDirectory(dir=source.parent) as extracted, tarfile.open(archive) as tar:
                    tar.extractall(extracted, filter='data')
                    top, = Path(extracted).iterdir()
                    for path in top.iterdir():
                        path.rename(source / path.name)
            else:
                subprocess.run(['tar', '-xf', str(archive), '-C', str(source), '--strip-components=1'], check=True)
            unpacked.write_text(item['sha256'])
        install_start = None
        if name == 'jrl-cmakemodules':
            # Header/CMake-only dependency; copied into Pinocchio after extraction.
            pass
        else:
            with (logs / (name + '.log')).open('w') as log:
                def run(command, cwd=source):
                    log.write(' '.join(map(str, command)) + '\n')
                    log.flush()
                    try:
                        subprocess.run(list(map(str, command)), cwd=cwd, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, check=True)
                    except subprocess.CalledProcessError:
                        log.flush()
                        print((logs / (name + '.log')).read_text()[-16000:], file=sys.stderr)
                        raise
                if name == 'boost' and windows:
                    options = ['toolset=gcc', 'target-os=windows', 'address-model=64', 'link=static',
                               'runtime-link=static', '--layout=system', '--with-filesystem', '--with-serialization']
                    if os.name == 'nt':
                        run(['cmd.exe', '/d', '/c', 'bootstrap.bat', 'gcc'])
                        engine = source / 'b2.exe'
                    else:
                        # Bootstrap the build engine for the host, then select the target compiler.
                        run(['sh', 'bootstrap.sh', '--with-toolset=gcc'])
                        (source / 'project-config.jam').write_text('using gcc : : ' + env['CXX'] + ' ;\n')
                        engine = source / 'b2'
                    run([engine, f'-j{args.jobs}', 'variant=release', *options, f'--prefix={prefix}', 'install'])
                elif name == 'boost':
                    run(['sh', 'bootstrap.sh', '--with-libraries=filesystem,serialization'])
                    run(['./b2', f'-j{args.jobs}', 'variant=release', 'link=static', 'runtime-link=shared',
                         'cxxflags=-fPIC -fvisibility=hidden', f'--prefix={prefix}', 'install'])
                else:
                    extra = []
                    if name == 'eigen':
                        extra += ['-DEIGEN_BUILD_DOC=OFF', '-DEIGEN_BUILD_PKGCONFIG=ON']
                    elif name == 'tinyxml2':
                        extra += ['-Dtinyxml2_BUILD_TESTING=OFF']
                    elif name == 'console_bridge':
                        extra += ['-DCONSOLE_BRIDGE_TESTS=OFF']
                    elif name == 'yaml-cpp':
                        extra += ['-DYAML_CPP_BUILD_TESTS=OFF', '-DYAML_CPP_BUILD_TOOLS=OFF',
                                  '-DYAML_BUILD_SHARED_LIBS=OFF']
                    elif name == 'nlohmann_json':
                        extra += ['-DJSON_BuildTests=OFF']
                    elif name == 'ftxui':
                        extra += ['-DFTXUI_BUILD_TESTS=OFF', '-DFTXUI_BUILD_EXAMPLES=OFF',
                                  '-DFTXUI_BUILD_DOCS=OFF', '-DFTXUI_ENABLE_CCACHE=OFF']
                    elif name == 'urdfdom':
                        # 4.0.1 hard-codes SHARED; preserve a small reproducible patch.
                        cmake = source / 'urdf_parser/CMakeLists.txt'
                        text = cmake.read_text()
                        text = text.replace('add_library(${add_urdfdom_library_LIBNAME} SHARED',
                                            'add_library(${add_urdfdom_library_LIBNAME} STATIC')
                        cmake.write_text(text)
                        config = source / 'cmake/urdfdom-config.cmake.in'
                        text = config.read_text()
                        marker = 'foreach(exp @PKG_EXPORTS@)'
                        if 'find_package(console_bridge REQUIRED)' not in text:
                            text = text.replace(marker, 'find_package(console_bridge REQUIRED)\nfind_package(tinyxml2 CONFIG REQUIRED)\n\n' + marker)
                        config.write_text(text)
                    elif name == 'pinocchio':
                        # Supply the exact gitlink contents without fetching HEAD.
                        shutil.copytree(work / 'src/jrl-cmakemodules', source / 'cmake', dirs_exist_ok=True)
                        # 4.1.0 explicitly creates SHARED libraries, ignoring
                        # BUILD_SHARED_LIBS. Keep the pinned source patch local.
                        cmake = source / 'src/CMakeLists.txt'
                        text = cmake.read_text().replace('set(LIBRARY_TYPE SHARED)',
                                                        'set(LIBRARY_TYPE STATIC)')
                        cmake.write_text(text)
                        if windows:
                            boost_config = source / 'cmake/boost.cmake'
                            boost_config.write_text(boost_config.read_text().replace(
                                'Boost_USE_STATIC_LIBS OFF', 'Boost_USE_STATIC_LIBS ON'))
                            macros = source / 'include/pinocchio/src/macros.hxx'
                            macros.write_text(macros.read_text().replace(
                                '#ifdef _WIN32\n  #define PINOCCHIO_PRETTY_FUNCTION',
                                '#ifdef _MSC_VER\n  #define PINOCCHIO_PRETTY_FUNCTION'))
                            # JRL's static branch omits the two explicit-instantiation annotations.
                            config = source / 'cmake/config.hh.cmake'
                            marker = '# ifdef @LIBRARY_NAME@_STATIC'
                            text = config.read_text().replace(marker + '\n', marker + '\n'
                                '#  define @LIBRARY_NAME@_EXPLICIT_INSTANTIATION_DECLARATION_DLLAPI\n'
                                '#  define @LIBRARY_NAME@_EXPLICIT_INSTANTIATION_DEFINITION_DLLAPI\n', 1)
                            config.write_text(text)
                            cmake.write_text(cmake.read_text().replace(
                                'INTERFACE ${PUBLIC_DEFINITIONS}\n', 'INTERFACE ${PUBLIC_DEFINITIONS} PINOCCHIO_STATIC '
                                'PINOCCHIO_PARSERS_STATIC PINOCCHIO_VISUALIZERS_STATIC\n'))
                            extra += ['-DBoost_USE_STATIC_LIBS=ON', '-DBoost_USE_STATIC_RUNTIME=ON']
                        extra += ['-DBUILD_PYTHON_INTERFACE=OFF', '-DBUILD_WITH_COLLISION_SUPPORT=OFF',
                                  '-DBUILD_WITH_CASADI_SUPPORT=OFF', '-DBUILD_WITH_AUTODIFF_SUPPORT=OFF',
                                  '-DBUILD_WITH_CODEGEN_SUPPORT=OFF', '-DBUILD_WITH_OPENMP_SUPPORT=OFF',
                                  '-DBUILD_WITH_EXTRA_SUPPORT=OFF', '-DBUILD_WITH_SDF_SUPPORT=OFF',
                                  '-DBUILD_WITH_URDF_SUPPORT=ON', '-DBUILD_EXAMPLES=OFF',
                                  '-DBUILD_BENCHMARK=OFF', '-DINSTALL_DOCUMENTATION=OFF',
                                  '-DBUILD_WITH_COMMIT_VERSION=OFF', '-DPINOCCHIO_BUILD_WITH_TRACY=OFF',
                                  '-DBUILD_WITH_LIBPYTHON=OFF']
                    build = work / 'build' / name
                    run(['cmake', '-S', source, '-B', build, *common, *extra])
                    run(['cmake', '--build', build, '-j', args.jobs])
                    install_start = time.monotonic()
                    run(['cmake', '--install', build])
        finished = time.monotonic()
        if install_start is None:
            # Boost's b2 performs build and install together; JRL only needs extraction.
            print(f'{timing}, build/install={finished - build_start:.2f}s', flush=True)
        else:
            print(f'{timing}, prepare/build={install_start - build_start:.2f}s, '
                  f'install={finished - install_start:.2f}s', flush=True)
        stamp.parent.mkdir(parents=True, exist_ok=True)
        stamp.write_text(fingerprint)
    notices = prefix / 'share/ec-glove-third-party'
    notices.mkdir(parents=True, exist_ok=True)
    shutil.copy2(lock, notices / lock.name)
    if windows:
        shutil.copy2(windows_lock, notices / windows_lock.name)
    for item in manifest:
        destination = notices / item['name']
        destination.mkdir(exist_ok=True)
        for path in (work / 'src' / item['name']).iterdir():
            if path.is_file() and path.name.upper().startswith(('LICENSE', 'COPYING', 'COPYRIGHT')):
                shutil.copy2(path, destination / path.name)
    print(f'Static dependencies ready in {time.monotonic() - started:.2f}s: {prefix}', flush=True)


if __name__ == '__main__':
    main()
