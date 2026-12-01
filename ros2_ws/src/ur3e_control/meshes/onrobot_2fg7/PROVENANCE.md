# OnRobot 2FG7 collision meshes: provenance

- **Files:** `base_link.stl`, `left_finger_link.stl`, `right_finger_link.stl` (binary STL, millimetres).
- **Copied from:** `onrobot_2FG7_gripper_description` (ROS 2 port of an OnRobot 2FG7 description), as found in a local
  workspace on 01/12/2026. Not the group's own work.
- **Licence:** the package's `LICENSE` file is MIT (Copyright (c) 2018 Toshinori Kitamura), copied here; its
  `package.xml` says BSD. Both permit redistribution with the notice.
- **Checked against the official datasheet** ([OnRobot 2FG7 v2.0](https://onrobot.com/storage/datasheets/2fg7/datasheet_2fg7_v2.0_en.pdf):
  144 x 90 x 71 mm, 1.1 kg): the body mesh is 90 x 71 x 117.3 mm; the stock fingers reach 162.2 mm from the mounting face.
- **Use:** collision geometry only (MoveIt attached object on `tool0`, `ur3e_control/core/tool_collision.py`).
  Mesh frame = `tool0` (fingers open along x, parallel to the camera's long side, user 01/12/2026; body along +z).
- **Differences from our tool (not modelled):** our custom fingertips (18 x 11 x 39 mm) instead of the stock fingers
  (19.2 x 32 x 45 mm in the mesh, i.e. larger: conservative); finger opening fixed at the mesh pose; any adapter plate
  between flange and gripper (TO MEASURE, assumed 0 mm); cables.
