"""Export current V2 source xacros into standalone tool resources (requires xacro)."""
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import xacro


def export(workspace, output):
    source = workspace / 'src'
    shared = source / 'glove_finger_description/urdf/finger.xacro'
    # Keep the inactive original thumb parameters alongside the standalone
    # models. Runtime still loads only the expanded URDFs, without xacro/ROS.
    templates = output / 'templates'
    templates.mkdir(parents=True, exist_ok=True)
    for template in shared.parent.glob('*.xacro'):
        shutil.copy2(template, templates / template.name)
    copied = set()

    def copy_mesh(uri):
        package_name, relative = uri.removeprefix('package://').split('/', 1)
        destination = Path('meshes') / package_name / Path(relative).name
        (output / destination).parent.mkdir(parents=True, exist_ok=True)
        if destination not in copied:
            shutil.copy2(source / package_name / relative, output / destination)
            copied.add(destination)
        return destination.as_posix()

    # Preserve all meshes needed to restore the original thumb template.
    for mesh in ET.parse(shared.parent / 'thumb.xacro').iter('mesh'):
        copy_mesh(mesh.get('filename'))
    for side in ('left', 'right'):
        package = source / f'{side}_hand_urdf_v2'
        document = xacro.parse(None, str(package / f'urdf/{side}_glove.urdf.xacro'))
        # Resolve the entry point from source, avoiding an older installed ROS
        # package. Xacro expands its relative thumb/index/pinky includes there.
        for include in document.getElementsByTagName('xacro:include'):
            if include.getAttribute('filename') == '$(find glove_finger_description)/urdf/finger.xacro':
                include.setAttribute('filename', str(shared))
        xacro.process_doc(document)
        robot = ET.fromstring(document.toxml())
        for mesh in robot.iter('mesh'):
            mesh.set('filename', copy_mesh(mesh.get('filename')))
        ET.indent(robot, space='  ')
        ET.ElementTree(robot).write(output / f'{side}.urdf', encoding='utf-8', xml_declaration=True)
        shutil.copy2(package / 'config/zero_pose_alignment.json', output / f'{side}_zero_pose_alignment.json')
        meshes = {mesh.get('filename') for mesh in robot.iter('mesh')}
        print(f'Exported {side}: {len(robot.findall("joint"))} joints, {len(meshes)} meshes')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workspace', type=Path, nargs='?', default=Path.home() / 'glove_v2_ws')
    args = parser.parse_args()
    export(args.workspace.resolve(), Path(__file__).resolve().parents[1] / 'resources/robot_description/v2')
