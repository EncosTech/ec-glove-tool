#!/bin/bash
# Run as root in a disposable Ubuntu container, never on a developer host.
set -euo pipefail
if [[ ! -f /.dockerenv || $(id -u) != 0 ]]; then
  echo 'Run this script as root in a disposable Docker container.' >&2
  exit 1
fi
package_dir=${1:-/packages}
source_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
core_packages=("$package_dir"/libecglovecore_*.deb)
tool_packages=("$package_dir"/ec-glove-tool_*.deb)
[[ ${#core_packages[@]} == 1 && -f ${core_packages[0]} ]]
[[ ${#tool_packages[@]} == 1 && -f ${tool_packages[0]} ]]
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends build-essential cmake python3 libcap2-bin adduser ca-certificates
adduser --disabled-password --gecos '' ecglove-test
adduser --disabled-password --gecos '' ecglove-other
# The core alone is enough for an SDK consumer, without third-party -dev packages.
apt-get install -y --no-install-recommends "${core_packages[0]}"
cmake -S "$source_dir/tests/sdk_consumer" -B /tmp/sdk-consumer \
  -DCMAKE_DISABLE_FIND_PACKAGE_Eigen3=ON -DCMAKE_DISABLE_FIND_PACKAGE_pinocchio=ON \
  -DCMAKE_DISABLE_FIND_PACKAGE_yaml-cpp=ON
cmake --build /tmp/sdk-consumer -j2
/tmp/sdk-consumer/sdk_consumer
SUDO_USER=ecglove-test apt-get install -y --no-install-recommends "${tool_packages[0]}"
python3 - <<'PY'
import pathlib
import subprocess
capabilities = subprocess.check_output(['getcap', '/usr/bin/ec-glove-tool'], text=True).split()
assert len(capabilities) == 2 and capabilities[1].endswith('=ep'), capabilities
assert set(capabilities[1][:-3].split(',')) == {'cap_net_raw', 'cap_net_admin'}, capabilities
assert subprocess.check_output(['stat', '-c', '%U:%G:%a', '/usr/bin/ec-glove-tool'], text=True).strip() == 'root:root:755'
assert not pathlib.Path('/var/lib/ec-glove').exists()
for name in ('ec-glove-demo-read-angles', 'ec-glove-demo-landmarks'):
    assert not subprocess.check_output(['getcap', '/usr/bin/' + name], text=True).strip()
assert subprocess.run(['getent', 'group', 'ecglove'], capture_output=True).returncode != 0
assert pathlib.Path('/etc/ec-glove/calibration/v2.yaml').is_file()
PY
runuser -u ecglove-test -- ec-glove-tool --help
runuser -u ecglove-other -- ec-glove-tool --help
runuser -u ecglove-test -- ec-glove-demo-read-angles --help
runuser -u ecglove-test -- ec-glove-demo-landmarks --help
runuser -u ecglove-test -- python3 "$source_dir/tests/pose_setup_test.py" \
  /usr/bin/ec-glove-tool /usr/share/ec_glove/resources
cmake -S /usr/share/doc/ec-glove-tool/examples -B /tmp/sdk-examples
cmake --build /tmp/sdk-examples -j2
runuser -u ecglove-test -- /tmp/sdk-consumer/sdk_consumer
runuser -u ecglove-other -- /tmp/sdk-consumer/sdk_consumer
runuser -u ecglove-test -- sh -c 'mkdir -p ~/.config/ec-glove/calibration/v2; printf "personal calibration\n" > ~/.config/ec-glove/calibration/v2/right.yaml'
test ! -e /home/ecglove-other/.config/ec-glove/calibration/v2/right.yaml
personal=/home/ecglove-test/.config/ec-glove/calibration/v2/right.yaml
printf '\n# administrator edit\n' >> /etc/ec-glove/calibration/v2.yaml
cp /etc/ec-glove/calibration/v2.yaml /tmp/expected-defaults.yaml
# Exercise an actual dpkg version upgrade, with unchanged upstream conffiles.
mkdir /tmp/upgrade
for package in "${core_packages[0]}" "${tool_packages[0]}"; do
  unpacked=$(mktemp -d /tmp/repack.XXXXXX)
  dpkg-deb -R "$package" "$unpacked"
  sed -i 's/^Version: \(.*\)$/Version: \1+ci1/' "$unpacked/DEBIAN/control"
  dpkg-deb --root-owner-group -b "$unpacked" "/tmp/upgrade/$(basename -- "$package")"
done
apt-get install -y --no-install-recommends /tmp/upgrade/*.deb
cmp /tmp/expected-defaults.yaml /etc/ec-glove/calibration/v2.yaml
grep -qx 'personal calibration' "$personal"
getcap /usr/bin/ec-glove-tool
runuser -u ecglove-test -- ec-glove-tool --help
apt-get remove -y ec-glove-tool libecglovecore
cmp /tmp/expected-defaults.yaml /etc/ec-glove/calibration/v2.yaml
grep -qx 'personal calibration' "$personal"
apt-get purge -y ec-glove-tool libecglovecore
test ! -e /etc/ec-glove/calibration/v2.yaml
grep -qx 'personal calibration' "$personal"
echo 'Clean install, non-root offline UI, SDK, upgrade, remove and purge passed.'
