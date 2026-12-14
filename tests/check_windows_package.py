"""Audit release imports and exercise the extracted tool on the native runner."""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import socket
import subprocess
import tempfile
import time
from urllib.request import Request, urlopen
import zipfile

from process_control import creation_flags, interrupt

# Eager imports must be Windows components. In particular, loading even the
# command dispatcher must work on machines without Npcap or MinGW installed.
SYSTEM = {'advapi32', 'bcrypt', 'comdlg32', 'crypt32', 'gdi32', 'iphlpapi', 'kernel32',
          'msvcrt', 'ntdll', 'ole32', 'oleaut32', 'shell32', 'shlwapi', 'ucrtbase',
          'user32', 'userenv', 'version', 'winmm', 'ws2_32'}


def audit(binary, objdump):
    headers = subprocess.check_output([objdump, '-p', binary], text=True)
    assert 'pei-x86-64' in headers, 'Expected Windows AMD64 PE'
    imports = re.findall(r'DLL Name:\s*(\S+)', headers)
    assert imports, 'Missing PE import table'
    for name in imports:
        assert Path(name.lower()).stem in SYSTEM or name.lower().startswith(('api-ms-win-', 'ext-ms-win-')), name
    return imports


def loaded_modules(process):
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    process_handle = wintypes.HANDLE(int(process._handle))
    modules = (wintypes.HMODULE * 1024)()
    needed = wintypes.DWORD()
    if not kernel.K32EnumProcessModules(process_handle, modules, ctypes.sizeof(modules), ctypes.byref(needed)):
        raise ctypes.WinError(ctypes.get_last_error())
    assert needed.value <= ctypes.sizeof(modules)
    paths = []
    for module in modules[:needed.value // ctypes.sizeof(wintypes.HMODULE)]:
        path = ctypes.create_unicode_buffer(32768)
        if not kernel.K32GetModuleFileNameExW(process_handle, wintypes.HMODULE(module), path, len(path)):
            raise ctypes.WinError(ctypes.get_last_error())
        paths.append(path.value)
    return paths


def smoke(binary, work):
    system = Path(os.environ['SystemRoot']) / 'System32'
    env = dict(os.environ, PATH=str(system), LOCALAPPDATA=str(work / '用户 配置'))
    for name in ('EC_GLOVE_RESOURCE_DIR', 'EC_GLOVE_CONFIG_DIR'):
        env.pop(name, None)

    def run(*args, expected=0):
        result = subprocess.run([binary, *args], cwd=work, env=env, capture_output=True, timeout=10)
        assert result.returncode == expected, (args, result.returncode, result.stderr)
        return result.stdout + result.stderr

    for command in ('scan', 'monitor', 'calibrate-encoder', 'calibrate-pose', 'stream', 'check'):
        assert b'usage' in run(command, '--help').lower()
        run(command, '--unknown', expected=1)
    assert b'unknown network adapter' in run('scan', 'ec-glove-invalid-adapter', expected=2)
    run('scan', '--interfaces')
    # This nonexistent GUID exercises the capture loader without opening a real NIC.
    diagnostic = run('scan', r'\Device\NPF_{00000000-0000-0000-0000-000000000000}', expected=2)
    assert b'Npcap' in diagnostic, diagnostic

    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    return exercise_web(binary, work, env, port, 1.0), exercise_web(binary, work, env, port, 1.25)


def exercise_web(binary, work, env, port, scale):
    if scale != 1.0:
        personal = Path(env['LOCALAPPDATA']) / 'ec-glove/calibration/v2/left.yaml'
        personal.parent.mkdir(parents=True, exist_ok=True)
        personal.write_text(json.dumps({'glove_type': 'v2', 'angle_units': 'degrees',
                                        'left': {'hand_scale': scale}}), encoding='utf-8')
    process = subprocess.Popen([binary, 'calibrate-pose', '--port', str(port)], cwd=work, env=env,
                               creationflags=creation_flags())
    try:
        base = f'http://127.0.0.1:{port}'
        deadline = time.monotonic() + 10
        while True:
            try:
                with urlopen(base + '/', timeout=1) as response:
                    assert b'<html' in response.read().lower()
                break
            except OSError:
                if time.monotonic() >= deadline or process.poll() is not None:
                    raise
                time.sleep(.1)
        for side in ('left', 'right'):
            for model in ('v1', 'v2'):
                with urlopen(f'{base}/api/viz/model?side={side}&glove_type={model}', timeout=3) as response:
                    url = json.load(response)['urdf_url']
                with urlopen(base + url, timeout=3) as response:
                    assert b'<robot' in response.read()
        setup = Request(base + '/api/pose/setup', data=b'{"side":"left","glove_type":"v2"}',
                        headers={'Content-Type': 'application/json'})
        with urlopen(setup, timeout=3) as response:
            assert response.status == 200
        with urlopen(base + '/api/status', timeout=3) as response:
            assert json.load(response)['hand_scale'] == scale
        modules = loaded_modules(process)
        assert modules
        for module in map(Path, modules):
            assert module == binary or module.is_relative_to(Path(env['SystemRoot'])), module
        interrupt(process)
        assert process.wait(timeout=5) == 0
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
    return modules


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--objdump', default='objdump')
    parser.add_argument('--imports-only', action='store_true')
    args = parser.parse_args()
    archive, = args.directory.glob('*.zip')
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    assert digest == Path(str(archive) + '.sha256').read_text().split()[0]
    with tempfile.TemporaryDirectory(prefix='ec-glove-') as temp:
        root = Path(temp) / '中文 Windows ZIP'
        with zipfile.ZipFile(archive) as package:
            package.extractall(root)
        binary = root / 'ec-glove-tool.exe'
        assert list(root.rglob('*.exe')) == [binary]
        for suffix in ('*.dll', '*.a', '*.lib', '*.sys'):
            assert not list(root.rglob(suffix)), suffix
        for name in ('resources/calibration/v2.yaml', 'resources/web/pose/index.html',
                     'licenses/SOEM/LICENSE.md', 'licenses/ftxui/LICENSE'):
            assert (root / name).is_file(), name
        report = dict(archive=archive.name, sha256=digest, host=platform.platform(), imports=audit(binary, args.objdump))
        if not args.imports_only:
            report['loaded_modules'] = smoke(binary, Path(temp))
    archive.with_name(archive.stem + '-audit.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
