"""Exercise pose setup without opening a raw socket or sending calibration commands."""
import json
import os
from pathlib import Path
from process_control import creation_flags, interrupt
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

BINARY, RESOURCES = sys.argv[1:3]
del sys.argv[1:3]


class PoseSetupTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(prefix='ec-glove-pose-setup-')
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        cls.base = f'http://127.0.0.1:{port}'
        cls.output = Path(cls.directory.name) / 'result.yaml'
        env = dict(os.environ, EC_GLOVE_RESOURCE_DIR=RESOURCES,
                   EC_GLOVE_CONFIG_DIR=cls.directory.name)
        cls.process = subprocess.Popen([BINARY, 'calibrate-pose', '--port', str(port),
                                        '--output', str(cls.output)], env=env, creationflags=creation_flags(),
                                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        for _ in range(150):
            try:
                with urlopen(cls.base + '/v1/status', timeout=1):
                    return
            except (URLError, TimeoutError):
                if cls.process.poll() is not None:
                    raise RuntimeError(cls.process.stderr.read().decode())
                time.sleep(.05)
        cls.tearDownClass()
        raise RuntimeError('pose server did not start')

    @classmethod
    def tearDownClass(cls):
        if cls.process.poll() is None:
            interrupt(cls.process)
            try:
                cls.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                cls.process.kill()
                cls.process.wait()
        cls.process.stderr.close()
        cls.directory.cleanup()

    def api(self, path, body=None, status=200):
        data = None if body is None else json.dumps(body).encode()
        request = Request(self.base + path, data=data,
                          headers={'Content-Type': 'application/json'})
        try:
            response = urlopen(request, timeout=5)
        except HTTPError as error:
            response = error
        with response:
            self.assertEqual(response.code, status)
            return json.load(response)

    def test_closure_cannot_be_enabled(self):
        with urlopen(self.base + '/', timeout=2) as response:
            page = response.read().decode()
        self.assertNotIn('closure-enabled', page)
        self.assertNotIn('set_contact_closure', page)
        self.assertIn('tip-distances', page)
        status = self.api('/v1/status')
        self.assertNotIn('closure_enabled', status)
        self.assertFalse(any(k.endswith('angle_deg') for k in status))
        self.api('/v1/action', {'action': 'set_contact_closure', 'closure_enabled': True}, status=409)
        self.assertFalse(self.api('/v1/status')['has_progress'])

    def test_selection_preview_and_progress_guards(self):
        initial = self.api('/v1/status')
        self.assertEqual((initial['side'], initial['glove_type'], initial['slave_id']), ('left', 'v2', 0))
        self.assertFalse(initial['linked'])
        self.assertFalse(initial['equal_length_finger_antidistortion_enabled'])
        self.assertTrue(initial['can_enable_equal_length_finger_antidistortion'])
        self.assertTrue(initial['calibration_supported'])
        contacts = ['contact_index', 'contact_middle', 'contact_ring', 'contact_little']
        self.assertEqual(initial['missing'], contacts)
        self.assertTrue(self.api('/api/interfaces')['ok'])
        for side in ('left', 'right'):
            for version in ('v1', 'v2'):
                model = self.api(f'/api/viz/model?side={side}&glove_type={version}')
                self.assertEqual(model['side'], side)
                self.assertIn(side + '.urdf', model['urdf_url'])
                self.assertTrue(model['skeleton'])
        for side in ('left', 'right'):
            self.api(f'/api/viz/model?side={side}&glove_type=v2_medium', status=400)
            self.api(f'/api/viz/state?side={side}&glove_type=v2_medium', status=400)
            self.api('/api/pose/setup', {'side': side, 'glove_type': 'v2_medium'}, status=400)
        self.api('/api/slaves/scan', {}, status=400)
        self.api('/api/pose/setup', {'glove_type': 'invalid'}, status=400)
        self.api('/api/pose/setup', {'side': 'invalid'}, status=400)
        self.api('/api/pose/setup', {'side': 'right', 'glove_type': 'v2'})
        preview = self.api('/v1/status')
        self.assertTrue(preview['calibration_supported'])
        self.assertTrue(preview['skeleton_ready'])
        for side in ('left', 'right'):
            path = Path(self.directory.name) / 'calibration' / 'v2' / f'{side}.yaml'
            self.assertTrue(path.is_file())
            self.api('/api/pose/setup', {'side': side, 'glove_type': 'v2'})
            pose = self.api(f'/api/viz/model?side={side}&glove_type=v2')['initial_pose']
            self.assertEqual(len(pose), 63)
            self.assertGreater(max(pose) - min(pose), .04)
        self.assertEqual(preview['missing'], contacts)
        self.assertFalse(preview['can_exit'])
        self.assertEqual(preview['side'], 'right')
        self.assertTrue(preview['can_enable_equal_length_finger_antidistortion'])
        self.assertFalse(self.api('/api/status')['equal_length_finger_antidistortion_enabled'])
        failure = self.api('/v1/action', {'action': 'record_pose', 'pose': 'thumb_fist'}, status=409)
        self.assertIn('未连接', failure['message'])
        self.api('/v1/exit', {}, status=409)
        self.assertFalse(self.output.exists())
        self.api('/api/pose/setup', {'side': 'left', 'glove_type': 'v1'})
        self.assertEqual(len(self.api('/v1/status')['missing']), 11)
        # A software-only option creates progress without touching a glove.
        self.api('/v1/action', {'action': 'set_equal_length_finger_antidistortion', 'enabled': True})
        self.assertTrue(self.api('/api/status')['equal_length_finger_antidistortion_enabled'])
        for value in (False, 'false', 0):
            self.api('/api/master/disconnect', {'persist': value}, status=400)
        for body in ({}, {'persist': True}):
            self.assertTrue(self.api('/api/master/disconnect', body)['ok'])
        self.assertFalse(self.output.exists())
        self.assertTrue(self.api('/v1/status')['has_progress'])
        self.api('/api/pose/setup', {'side': 'right', 'glove_type': 'v1'}, status=409)
        self.assertEqual(self.api('/v1/status')['side'], 'left')
        self.api('/api/pose/setup', {'side': 'right', 'glove_type': 'v1', 'reset_progress': True})
        current = self.api('/v1/status')
        self.assertEqual(current['side'], 'right')
        self.assertFalse(current['has_progress'])
        self.api('/v1/action', {'action': 'record_pose', 'pose': 'thumb_fist', 'side': 'left'}, status=409)
        self.api('/v1/exit', {}, status=409)
        self.api('/api/master/connect', {'interface': '', 'slave_id': 0}, status=400)
        self.api('/api/master/connect', {'side': 'unknown'}, status=400)
        self.api('/api/master/connect', {}, status=409)
        self.assertFalse(self.api('/v1/status')['linked'])
        self.assertFalse(self.output.exists())

    def test_toggle_personal_state_and_motion_guard(self):
        # JSON is a YAML subset, so no Python YAML dependency is needed.
        root = Path(self.directory.name) / 'calibration'
        root.mkdir(exist_ok=True)
        for version in ('v1', 'v2'):
            for side in ('left', 'right'):
                hand = {'offsets': [[0] * 10 for _ in range(5)], 'fit_results': {
                    'equal_length_finger_antidistortion_enabled': side == 'left'}}
                for finger in ('thumb', 'index', 'middle', 'ring', 'little'):
                    hand['fit_results'][finger] = {
                        'mcp_point': [0, 0, 0], 'pip_point': [.02, 0, 0], 'dip_point': [.04, 0, 0],
                        'long_segment_length': .02, 'middle_segment_length': .02, 'short_segment_length': .01,
                        'mcp_long_back_axis_offset': 0, 'tip_in_short_back_bone': [.01, 0, 0]}
                document = {side: hand}
                if version != 'v1':
                    document.update(glove_type=version, angle_units='degrees')
                path = (root / version if version != 'v1' else root) / f'{side}.yaml'
                path.parent.mkdir(exist_ok=True)
                original = json.dumps(document)
                path.write_text(original)
                selected = {'side': side, 'glove_type': version}
                self.api('/api/pose/setup', {**selected, 'reset_progress': True})
                status = self.api('/api/status')
                self.assertEqual(status['equal_length_finger_antidistortion_enabled'], side == 'left')
                self.assertEqual(status['hand_scale'], 1.0)
                self.api('/v1/action', {**selected, 'action': 'set_hand_scale', 'hand_scale': 1.2})
                self.assertEqual(self.api('/v1/status')['hand_scale'], 1.2)
                for value in (0, -1, '1.5'):
                    self.api('/v1/action', {**selected, 'action': 'set_hand_scale', 'hand_scale': value}, status=409)
                self.assertEqual(self.api('/v1/status')['hand_scale'], 1.2)
                self.assertTrue(status['can_enable_equal_length_finger_antidistortion'])
                for enabled in (False, True):
                    self.api('/v1/action', {**selected, 'action': 'set_equal_length_finger_antidistortion',
                                            'enabled': enabled})
                    self.assertEqual(self.api('/v1/status')['equal_length_finger_antidistortion_enabled'], enabled)
                self.api('/v1/action', {**selected, 'action': 'start_motion', 'motion': 'thumb_mcp_motion'})
                self.api('/v1/action', {**selected, 'action': 'set_equal_length_finger_antidistortion',
                                        'enabled': False}, status=409)
                self.assertTrue(self.api('/v1/status')['equal_length_finger_antidistortion_enabled'])
                self.api('/v1/action', {**selected, 'action': 'finish_motion', 'motion': 'thumb_mcp_motion'}, status=409)
                self.api('/v1/action', {**selected, 'action': 'set_equal_length_finger_antidistortion',
                                        'enabled': 'false'}, status=409)
                self.assertEqual(path.read_text(), original, 'toggle must not write personal calibration')
                self.assertFalse(self.api('/api/status')['can_exit'])
                self.assertFalse(self.output.exists())


if __name__ == '__main__':
    unittest.main()
