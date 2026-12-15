# Windows 11 x64

Extract the complete ZIP to a local directory. Run `ec-glove-tool.exe --help` in Windows Terminal or PowerShell. Keep the `resources` directory beside the executable. Personal calibration files are stored under `%LOCALAPPDATA%\ec-glove\calibration`. Override the roots with `EC_GLOVE_CONFIG_DIR` and `EC_GLOVE_RESOURCE_DIR` when needed.

On startup, `calibrate-pose` creates missing V2 left and right calibration files from the bundled hand geometry. The page opens with a V2 skeleton preview. Connect the glove and record the four thumb contacts in any order, then save your calibration. You can repeat a contact without resetting the other three.

Install the x64 Npcap runtime separately and select **WinPcap API-compatible Mode** during installation. If capture is restricted to administrators, use an elevated terminal to access the adapter. Run `ec-glove-tool.exe scan --interfaces` to see friendly names and Npcap device paths. Quote names containing spaces. For example, `ec-glove-tool.exe scan "Ethernet 2"` discovers the slaves on that adapter. The calibration pages allow the same interface selection. The stream TUI needs an interactive terminal.

## Native build

Use a 64-bit Windows Python with pip, MinGW-w64 GCC with C++17 threads, Ninja, Git, clang-format and CMake 3.28 or later.
The Core SDK submodule requires a GitHub account with read access to [EncosTech/lib-ec-glove-core](https://github.com/EncosTech/lib-ec-glove-core).

Run the following commands from the repository root in PowerShell.

```powershell
git submodule update --init --recursive
$env:CC = 'x86_64-w64-mingw32-gcc'
$env:CXX = 'x86_64-w64-mingw32-g++'
$env:PYTHONUTF8 = '1'
python -m venv out/test-env
$python = (Resolve-Path out/test-env/Scripts/python.exe).Path
& $python -m pip install pywinpty==3.0.2
& $python scripts/build-static-deps.py --work out/windows-deps --jobs 4
$deps = (Resolve-Path out/windows-deps/install).Path
cmake -S . -B out/windows -G Ninja -DCMAKE_BUILD_TYPE=Release -DEC_GLOVE_PACKAGE_BUILD=ON "-DEC_GLOVE_DEPS_PREFIX=$deps" "-DPython3_EXECUTABLE=$python"
cmake --build out/windows --parallel 4
ctest --test-dir out/windows --output-on-failure
cpack --config out/windows/CPackConfig.cmake -B out/windows-packages
```

## Release verification

The ZIP archive contains the tool, models, calibration templates, web assets and third-party notices. SOEM licensing terms are in `licenses/SOEM/LICENSE.md`.

For physical acceptance, record the Windows 11 build, Npcap version, adapter, glove models, hands and slave IDs. Check enumeration and discovery, dual-hand monitor/stream acquisition, both calibration pages, and static and dynamic encoder checks. Capture the elapsed time, cycles, missing frames and short working counters for a 1000 Hz run. Report the measured cycle period and losses. Exercise Ctrl+C and reconnect with the receiver. Check missing Npcap, restricted capture under a standard account, and an invalid adapter. Hardware calibration and persistence require separate operator authorization.
