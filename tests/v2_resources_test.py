"""Validate the shipped V2 model without ROS, xacro, or third-party modules."""
import json
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1] / 'resources/robot_description/v2'


class V2ResourcesTest(unittest.TestCase):
    def test_both_hands(self):
        for side in ('left', 'right'):
            with self.subTest(side=side):
                self.check_hand(side)

    def check_hand(self, side):
        robot = ET.parse(ROOT / f'{side}.urdf').getroot()
        joints = robot.findall('joint')
        movable = [joint for joint in joints if joint.get('type') != 'fixed']
        names = [joint.get('name') for joint in movable]
        expected = {finger + suffix for finger in ('thumb', 'fore', 'middle', 'ring', 'pinky')
                    for suffix in ('', '2', '3', '4', '5', '6', '7', '8', '9', '10')}
        self.assertEqual(len(names), 50)
        self.assertEqual(set(names), expected)
        self.assertEqual(len(robot.findall('link')), 72)
        self.assertEqual(len(joints), 71)
        self.assertEqual(len([link for link in robot.findall('link') if link.get('name').endswith('_back_bone')]), 15)
        by_name = {joint.get('name'): joint for joint in joints}
        wrist = by_name['mediapipe_wrist_joint']
        self.assertEqual(wrist.get('type'), 'fixed')
        self.assertEqual(wrist.find('parent').get('link'), f'{side}_glove_wrist_link')
        self.assertEqual(wrist.find('child').get('link'), 'mediapipe_wrist')
        self.assertEqual(list(map(float, wrist.find('origin').get('xyz').split())),
                         [0, 0, -.040 if side == 'left' else -.038])
        for actual, expected in zip(map(float, wrist.find('origin').get('rpy').split()),
                                    [0, 0, 0 if side == 'left' else math.pi / 2]):
            self.assertAlmostEqual(actual, expected, places=12)
        for finger in ('thumb', 'fore', 'middle', 'ring', 'pinky'):
            # Each backplate has exactly one fixed Backbone child.
            for plate, parent, segment, number in (('4', '3', 'long', 0), ('7', '6', 'middle', 1), ('10', '9', 'short', 2)):
                joint = by_name[finger + plate]
                self.assertEqual(joint.find('parent').get('link'), finger + parent + '_Link')
                child = joint.find('child').get('link')
                branches = [j for j in joints if j.find('parent').get('link') == child]
                self.assertEqual(len(branches), 1)
                bone = branches[0]
                self.assertEqual(bone.get('type'), 'fixed')
                self.assertEqual(bone.find('child').get('link'), f'{finger}_{segment}_back_bone')
                expected = (.016, .017, .016)[number]
                xyz = list(map(float, bone.find('origin').get('xyz').split()))
                self.assertEqual(xyz, [expected, 0, -.004])
                rpy = list(map(float, bone.find('origin').get('rpy').split()))
                for actual, target in zip(rpy, [-math.pi/2, 0, math.pi/2]):
                    self.assertAlmostEqual(actual, target, places=12)
        links = {link.get('name') for link in robot.findall('link')}
        children = [joint.find('child').get('link') for joint in joints]
        self.assertEqual(len(children), len(set(children)))
        self.assertEqual(links - set(children), {f'{side}_glove_wrist_link'})

        self.check_zero_pose(robot, side)
        self.check_meshes(robot)

    def check_meshes(self, robot):
        refs = {mesh.get('filename') for mesh in robot.iter('mesh')}
        self.assertEqual(len(refs), 21)  # One wrist plus two active templates.
        for ref in refs:
            self.assertFalse(Path(ref).is_absolute())
            self.assertNotIn('..', Path(ref).parts)
            self.assertTrue((ROOT / ref).is_file(), ref)
        links = {link.get('name'): link for link in robot.findall('link')}
        joints = {joint.get('name'): joint for joint in robot.findall('joint')}
        for finger in ('thumb', 'fore', 'middle', 'ring', 'pinky'):
            template = 'pinky' if finger == 'pinky' else 'fore'
            for suffix in ('', '2', '3', '4', '5', '6', '7', '8', '9', '10'):
                link = links[f'{finger}{suffix}_Link']
                expected = f'meshes/glove_finger_description/{template}{suffix}_Link.STL'
                for geometry in ('visual', 'collision'):
                    self.assertEqual(link.find(f'{geometry}/geometry/mesh').get('filename'), expected)
                if finger in ('thumb', 'middle', 'ring'):
                    # All four index-template instances share the same joint
                    # geometry, while their mounting transforms remain distinct.
                    for tag in ('origin', 'axis', 'limit'):
                        self.assertEqual(joints[finger + suffix].find(tag).attrib,
                                         joints['fore' + suffix].find(tag).attrib)

    def test_original_thumb_is_preserved_but_inactive(self):
        original = ET.parse(ROOT / 'templates/thumb.xacro').getroot()
        joint = original.find(".//joint[@name='${finger}3']")
        self.assertEqual(joint.find('origin').get('xyz'), '0.025 0 0')
        meshes = {m.get('filename') for m in original.iter('mesh')}
        self.assertEqual(len(meshes), 10)
        for uri in meshes:
            package, relative = uri.removeprefix('package://').split('/', 1)
            self.assertTrue((ROOT / 'meshes' / package / Path(relative).name).is_file(), uri)
        for side in ('left', 'right'):
            current = ET.parse(ROOT / f'{side}.urdf').getroot()
            refs = {m.get('filename') for m in current.iter('mesh')}
            self.assertFalse(any('/thumb' in ref for ref in refs))

    def check_zero_pose(self, robot, side):
        alignment = json.loads((ROOT / f'{side}_zero_pose_alignment.json').read_text())
        frames = {f'{side}_glove_wrist_link': [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}
        pending = list(robot.findall('joint'))
        while pending:
            count = len(pending)
            for joint in pending[:]:
                parent = joint.find('parent').get('link')
                if parent not in frames:
                    continue
                r, p, y = map(float, joint.find('origin').get('rpy', '0 0 0').split())
                cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
                rotation = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
                frames[joint.find('child').get('link')] = [
                    [sum(frames[parent][i][k]*rotation[k][j] for k in range(3)) for j in range(3)]
                    for i in range(3)]
                pending.remove(joint)
            self.assertLess(len(pending), count, 'Disconnected or cyclic tree')
        joints = {j.get('name'): j for j in robot.findall('joint')}
        for finger, spec in alignment['fingers'].items():
            origin = joints[spec['joint']].find('origin')
            for actual, expected in zip(map(float, origin.get('rpy').split()), spec['new_rpy_rad']):
                self.assertAlmostEqual(actual, expected, places=12)
            # Pin the corrected wrist-relative axes, independently of the metadata.
            target = [0, 0, 1] if finger == 'thumb' else ([1, 0, 0] if side == 'right' else [0, -1, 0])
            suffixes = ('4', '7', '10') if finger == 'thumb' else tuple(map(str, range(2, 11)))
            for suffix in suffixes:
                frame = f'{finger}{suffix}_Link'
                dot = abs(sum(frames[frame][i][2]*target[i] for i in range(3)))
                error = math.degrees(math.acos(max(-1, min(1, dot))))
                self.assertLess(error, 0.005, (side, frame, error))


if __name__ == '__main__':
    unittest.main()
