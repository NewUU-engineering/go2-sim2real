"""Make two copies of Unitree's Go2 model for the joint tests (the originals stay unchanged):

- go2_fixed.xml / scene_fixed.xml: the body fixed in the air, like the robot on a rigid support;
- go2_hung.xml / scene_hung.xml: the body hanging from a hook on its back handle by a cable,
  as on robot day (30 Nov 2026: G1 frame, hook in the handle), so the body can swing.

  python3 make_fixed_scene.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2
"""
import pathlib
import re
import sys

HEIGHT = 0.6  # m; high enough that the feet never touch the floor
# Hanging: hook point on the handle, above the robot's centre of mass at the home pose (x = -0.004 m).
# The handle height (0.13 m above the body origin) is estimated from photos; the cable length barely
# matters above 0.6 m (checked 1.0 and 1.5 m).
HOOK_X, HOOK_Z, CABLE, HOOK_MASS = -0.004, 0.13, 0.6, 0.5

folder = pathlib.Path(sys.argv[1]).expanduser()
model = (folder / "go2.xml").read_text()
assert model.count("<freejoint />") == 1 and model.count('<body name="base_link" pos="0 0 0.445"') == 1, \
    "go2.xml is not the version this script expects"
model = model.replace("<freejoint />", "")  # no free joint: the body is welded to the world
model = model.replace('<body name="base_link" pos="0 0 0.445"', f'<body name="base_link" pos="0 0 {HEIGHT}"')
model = re.sub(r"<keyframe>.*?</keyframe>", "", model, flags=re.S)  # its poses include the removed free joint
(folder / "go2_fixed.xml").write_text(model)

base = f'<body name="base_link" pos="0 0 {HEIGHT}"'
hung = model.replace(base, (
    f'<body name="cable" pos="{HOOK_X} 0 {HEIGHT + HOOK_Z + CABLE}">'
    f'<joint name="pulley" type="ball" damping="0.002"/>'
    f'<geom type="sphere" size="0.03" pos="0 0 {-CABLE}" mass="{HOOK_MASS}" contype="0" conaffinity="0"/>'
    f'<body name="base_link" pos="{-HOOK_X} 0 {-(HOOK_Z + CABLE)}"'), 1)
hung = hung.replace('childclass="go2">', f'childclass="go2"><joint name="hook" type="ball" pos="{HOOK_X} 0 {HOOK_Z}" damping="0.002"/>', 1)
i = hung.rindex("</worldbody>")
(folder / "go2_hung.xml").write_text(hung[:i] + "</body>\n" + hung[i:])

scene = (folder / "scene.xml").read_text()
(folder / "scene_fixed.xml").write_text(scene.replace('file="go2.xml"', 'file="go2_fixed.xml"'))
(folder / "scene_hung.xml").write_text(scene.replace('file="go2.xml"', 'file="go2_hung.xml"'))
print(f"Wrote go2_fixed.xml, scene_fixed.xml, go2_hung.xml and scene_hung.xml in {folder}")
