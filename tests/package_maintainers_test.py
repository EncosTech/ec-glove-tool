"""Run DEB maintainer scripts against fake commands/paths, without host changes."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class MaintainerScriptsTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='ec-glove-postinst-')
        self.root = Path(self.temp.name)
        self.state = self.root / 'var/lib/ec-glove'
        self.binary = self.root / 'usr/bin/ec-glove-tool'
        self.binary.parent.mkdir(parents=True)
        self.binary.write_text('test executable')
        commands = self.root / 'commands'
        commands.mkdir()
        mock = commands / 'mock'
        mock.write_text('''#!/bin/sh
name=${0##*/}
printf '%s %s\\n' "$name" "$*" >> "$MOCK_LOG"
case "$name" in
  getent|addgroup|adduser|usermod|groupadd|id) exit 97 ;;
  setcap) [ "${MOCK_CAP_FAILURE:-0}" = 0 ] ;;
  *) exit 0 ;;
esac
''')
        mock.chmod(0o755)
        for name in ('getent', 'addgroup', 'adduser', 'usermod', 'groupadd', 'id', 'chown', 'setcap', 'ldconfig'):
            (commands / name).symlink_to(mock.name)
        self.log = self.root / 'commands.log'
        self.env = dict(os.environ, PATH=str(commands) + ':' + os.environ['PATH'],
                        MOCK_LOG=str(self.log))
        self.env.pop('SUDO_USER', None)

    def tearDown(self):
        self.temp.cleanup()

    def script(self, name, argument='configure', **environment):
        text = (ROOT / 'packaging' / name).read_text()
        text = text.replace('/var/lib/ec-glove', str(self.state))
        text = text.replace('/usr/bin/ec-glove-tool', str(self.binary))
        script = self.root / name
        script.write_text(text)
        return subprocess.run(['sh', str(script), argument], env=dict(self.env, **environment),
                              text=True, capture_output=True)

    def test_install_upgrade_and_only_tool_capabilities(self):
        for name in ('core-postinst.in', 'tool-postinst.in'):
            result = self.script(name, SUDO_USER='installer')
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.state.exists())
        saved = self.state / 'calibration/v2/right.yaml'
        saved.parent.mkdir(parents=True)
        for directory in (self.state, saved.parent, saved.parent.parent):
            directory.chmod(0o2775)
        saved.write_text('personal calibration\n')
        saved.chmod(0o640)
        result = self.script('tool-postinst.in', SUDO_USER='installer')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(saved.read_text(), 'personal calibration\n')
        self.assertEqual(saved.stat().st_mode & 0o777, 0o640)
        for directory in (self.state, saved.parent, saved.parent.parent):
            self.assertEqual(directory.stat().st_mode & 0o7777, 0o2775)
        self.assertEqual(self.binary.stat().st_mode & 0o7777, 0o755)
        lines = self.log.read_text().splitlines()
        capabilities = [line for line in lines if line.startswith('setcap ')]
        self.assertEqual(len(capabilities), 2)
        self.assertTrue(all(line == f'setcap cap_net_raw,cap_net_admin=ep {self.binary}' for line in capabilities))
        self.assertEqual(lines.count(f'chown root:root {self.binary}'), 2)
        self.assertFalse(any(line.split()[0] in ('getent', 'addgroup', 'adduser', 'usermod', 'groupadd', 'id')
                             for line in lines))
        for argument in ('remove', 'purge'):
            self.assertEqual(self.script('core-postrm.in', argument).returncode, 0)
            self.assertTrue(saved.exists())

    def test_capability_failure_is_repairable_and_nonfatal(self):
        result = self.script('tool-postinst.in', MOCK_CAP_FAILURE='1')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('sudo setcap cap_net_raw,cap_net_admin=ep', result.stderr)
        self.assertNotIn('adduser', result.stdout + result.stderr)

    def test_no_user_or_group_changes_for_any_installer(self):
        for user in ('', 'installer', 'root', 'not-present'):
            self.assertEqual(self.script('tool-postinst.in', SUDO_USER=user).returncode, 0)
        lines = self.log.read_text().splitlines()
        self.assertTrue(all(line.startswith(('chown root:root ', 'setcap ')) for line in lines))

    def test_legacy_state_is_never_modified(self):
        target = self.root / 'protected'
        target.mkdir()
        self.state.parent.mkdir(parents=True)
        self.state.symlink_to(target, target_is_directory=True)
        for name in ('core-postinst.in', 'tool-postinst.in'):
            result = self.script(name)
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(list(target.iterdir()), [])


if __name__ == '__main__':
    unittest.main()
