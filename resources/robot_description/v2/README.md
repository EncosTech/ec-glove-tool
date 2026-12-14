# V2 left and right glove models

The V2 models use `index.xacro` for the thumb, index, middle and ring fingers
and `pinky.xacro` for the little finger. The expanded URDF files can be loaded
directly without running xacro.

The standalone URDFs retain the original branches, joint origins, axes, limits,
and the corrected base rotations. Mesh references are relative and grouped by
source package: two distinct wrist meshes and 30 finger meshes, shared by both
hands. Each hand references 21 distinct meshes; the ten original thumb meshes
are retained but inactive. `templates/` preserves all four source xacros,
including the original thumb's joint parameters, for future restoration.
Each hand has 72 links, 50 revolute joints, five fixed mounting joints, 15
fixed Backbone joints and one fixed MediaPipe wrist joint. The Backbone parents are finger4/finger7/finger10;
their translations are along parent +X (16/17/16 mm for every active finger),
with a total parent-local Z offset of -4 mm for every Backbone
(XYZ = [X offset, 0, -0.004] m). RPY is (-pi/2, 0, +pi/2). MediaPipe fitting uses these transforms directly.
The inactive original thumb retains its +X offsets of 22/15/14 mm in the
source dispatcher. The thumb's per-hand mounting transforms are preserved.
`mediapipe_wrist` is fixed to the hand's root wrist link: left XYZ is
(0, 0, -0.040) m with zero RPY; right XYZ is (0, 0, -0.038) m with RPY
(0, 0, +pi/2). Its origin defines landmark 0, and its axes define the V2
contact-angle and equal-length correction references. Both V2 hands' equal-length
correction projects wrist-to-MCP onto local XZ, discarding lateral Y. V1
retains the original YZ projection; the 20/45-degree fade is unchanged.
Right-hand thumb-position
fading instead uses `right_glove_wrist_link` X (the lateral direction), both when
recording contact positions and during detection. Left-hand fading uses
`left_glove_wrist_link` local Y in both paths. Right-hand calibration YAML records
`thumb_position_reference_frame: right_glove_wrist_link`; new left-hand YAML records
`thumb_position_reference_frame: left_glove_wrist_link` and
`thumb_position_reference_axis: y`. Left-hand contact scalars use
`index_thumb_contact_thumb_tip_wrist_y` and `thumb_contact_thumb_tip_wrist_y`.
Old left-hand X scalars are ignored, with no automatic conversion; all four
contact poses must be sampled again. Offsets, MCP and finger-length fits are
preserved. The position fade remains zero at index contact and one at the target
finger contact, clamped outside the interval for either coordinate ordering.
Landmarks and
fitted geometry remain expressed in the URDF root frame for model overlays.
The left hand uses the shared finger geometry directly, without mirroring.

`left_zero_pose_alignment.json` and `right_zero_pose_alignment.json` preserve the
source correction metadata. Zero-pose tests check wrist-relative backplate Z axes: thumb
backplates parallel wrist Z, other fingers parallel wrist X on the right and
negative wrist Y on the left (antiparallel axes count as parallel).

To refresh from source, with xacro available:

```sh
python3 tools/update_v2_resources.py /path/to/workspace
python3 tests/v2_resources_test.py
```

The exporter reads the current source files directly rather than installed ROS
packages. Runtime use requires neither ROS nor the source workspace. Existing
build and install resource copy rules include this directory automatically.
SPI/CS mapping belongs to `src/web/viz_routes.cc`, independently of XML order.
V2 hand side is selected in the encoder page, like V1. The optional
`--side left|right` argument sets the initial selection. Disconnect before
changing the hand side of an active session.
