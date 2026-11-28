# dobot_visualization_tools_v2

A forward-kinematics monitor for the Dobot Magician and a translucent green **reachable region** for RViz.
It works with the Gazebo simulation (`dobot_gazebo`) and with the real robot (`dobot_state_updater`), because it only
needs `/joint_states` and `/robot_description`.

## Run

Start the simulation (or the real robot) first, then in another terminal:

```bash
cd ~/Projects/magician_ros2
colcon build --packages-select dobot_visualization_tools_v2     # once
source install/setup.bash
ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py
```

This opens the monitor window, publishes the reachable region and opens an RViz that shows the robot and the region.

| Argument | Default | Meaning |
|---|---|---|
| `rviz:=false` | `true` | do not open a new RViz (see below to add the region to an RViz you already have) |
| `region:=false` | `true` | do not publish the reachable region |
| `use_sim_time:=true` | `false` | make RViz follow `/clock` (Gazebo) |
| `joint_topic:=dobot_joint_states` | `joint_states` | joint topic; the real driver also publishes the Dobot-API convention here |
| `tcp_topic:=...` | `dobot_TCP` | TCP reported by the real driver (used by the cross-check) |

Without the launch file: `ros2 run dobot_visualization_tools_v2 dobot_fk_monitor` and
`ros2 run dobot_visualization_tools_v2 dobot_reachable_region`.

`sim.launch.py` does not open an RViz, so this launch file provides it. If you prefer your own RViz: run with
`rviz:=false`, then in that RViz *Add → By topic → /dobot_reachable_region → Marker* and set *Durability Policy* to
*Transient Local* (or *By display type → Marker*, topic `/dobot_reachable_region`).

## visualization_v3: the robot with the gripper

```bash
ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py
```

Same arguments as v2, plus `ground_margin:=<mm>` (extra clearance above the table, default 0). It changes two things:

* **The TCP is the tip of the gripper**, not the flange. The tip is measured on the URDF meshes of the tool (the flange
  link and everything below it): the lowest point of the gripper, **104.8 mm below the flange**, on the flange axis (the
  centre of the lowest points is 0.1 mm off axis, which is ignored). So `dz` becomes −104.80 mm and X, Y, Z, the matrix,
  the formulas and the cross-check all refer to the fingertip. The *URDF chain* row of the cross-check uses the same tip
  point, so it still reads 0.00 mm.
* **The reachable region is the region of that tip, cut at the table plane** (`z ≥ table`, the table being the plane
  of `magician_root_link`, −131.3 mm in `magician_base_link`). The tip is the lowest point of the gripper and the arm
  keeps it upright, so keeping the tip above the table keeps the whole gripper above the table. Without the cut, about
  half of the tip's volume would lie below the table. The cut region reaches from ρ ≈ 103 mm to ρ ≈ 284 mm. It is
  drawn in RViz and in the monitor (side view: ρ–z cross-section; top view: footprint over the J1 range); the *Show
  reachable region* check box hides it in the monitor.

The opening of the jaws does not change the height of the tip, so it does not change the region. The region does not take
the base column into account (the gripper extends 38 mm towards the arm, which could touch the base column at low
heights close to it); only the table is considered.

Validated in Gazebo: with the arm commanded far below the table, the tip stops at z = −131.1 mm, 0.2 mm above the
cutting plane. v3 has its own node names, region topic (`/dobot_reachable_region_v3`) and RViz config
(`rviz/dobot_v3.rviz`), so it can run next to v2.

## The monitor window

Read-only: it only subscribes to topics and never sends a command, so it is safe to run next to the control panel.

* **Joints** – angles in degrees (and radians), difference from a reference, speed, and a bar showing the position
  within the limits. The limits come from `/robot_description`; a *Dobot manual* preset is available.
* **TCP position** – X, Y, Z, r with difference from the reference and speed.
* **Homogeneous transformation matrix** – `T = Rz(J1)·Tx(ρ)·Tz(z)·Rz(J4)`, translation in mm.
* **Formulas** – the derivation with the live values substituted. Orange = a value that just changed (fades in ≈1 s).
* **Cross-check** – the model against (a) the TCP published by the driver on `/dobot_TCP` (real robot only) and
  (b) the pose of the TCP frame in the URDF kinematic chain (always). *Align TCP offset to driver* fits `dx`, `dz` so that
  the model reproduces the driver's TCP at the current posture.
* **Side view / top view** – the robot drawn from the **real URDF meshes** (read from `/robot_description`, so the
  attached tool is whatever the URDF says), with angle arcs, the TCP, its trail and, in the top view, the tool yaw.
* **Freeze** holds all numbers; **Set reference** makes the "Δ from reference" columns count from now.
* **Parameters & connection** – arm lengths, TCP offset, J3 convention, joint units, limits preset, topics and joint
  names. *Apply topics* re-subscribes.

### Model and conventions

```
ρ = L1·sin(J2) + L2·cos(θ3) + dx          z = H + L1·cos(J2) − L2·sin(θ3) + dz
x = ρ·cos(J1)      y = ρ·sin(J1)          r = J1 + J4
```

J2 is measured from the vertical and θ3 from the horizontal (+ downward). The *URDF* convention (`/joint_states`) reports
J3 relative to the rear arm (θ3 = J2 + J3); the *Dobot API* convention (`/dobot_joint_states`) reports θ3 directly.
Choose it with **Mode J3**; the default is relative because the default topic is `/joint_states`.

Defaults of v2: `L1 = 135`, `L2 = 147`, `H = 0`, `dx = 60`, `dz = 0` mm. They are the values for which the model equals the
URDF chain to 1e-6 mm for the flange `magician_link_gripper_core` in the frame `magician_base_link` (origin on the J1 axis
at shoulder height, 131.3 mm above the base plate). So in v2 the TCP of the monitor is the gripper flange, with no
fingertip offset; v3 sets `dz = −104.8` (the fingertip). Change `dx`/`dz` (or use *Align TCP offset to driver*) if you want
another point.

## Reachable region

`dobot_reachable_region` publishes a `visualization_msgs/Marker` (`TRIANGLE_LIST`) on `/dobot_reachable_region`
(latched; re-sent when a new subscriber appears), green with alpha 0.28, in the frame `magician_base_link`.

The joint limits are read from `/robot_description` (J1 ±125°, J2 −5…90°, J3 −15…70° relative), so the region is what the
simulation / URDF lets the arm reach. In the arm plane the reachable set is the image of the (J2, J3) limit rectangle under
the planar equations above. Its Jacobian determinant is `−L1·L2·cos(J3)`, which cannot vanish for |J3| < 90°, so the
boundary of the region is exactly the image of the rectangle's boundary; sweeping that region about the z axis over the J1
range gives a closed solid (the node warns if |J3| reaches 90°). `test/test_workspace.py` checks that the mesh is closed
and outward-facing, that its volume matches Pappus' theorem, and that every reachable point is inside it and vice versa.

Parameters of the node: `frame_id`, `topic`, `rgba`, `joint_names`, `l1 l2 h dx dz`, `angle_step_deg` (3),
`ring_step_deg` (5), and for the gripper (what `visualization_v3.launch.py` sets): `tip_from_urdf` (TCP = lowest point
of the tool meshes below `tool_frame`), `clip_to_ground` (cut at the table plane, read from the URDF),
`tool_frame` (`magician_link_gripper_core`), `ground_margin_mm`. By default (v2) the region is the region of the **flange**;
the gripper hangs about 0.1 m below it, which is why some poses inside the v2 region touch the table. The monitor takes
`tcp_from_gripper`, `show_region` and `ground_margin_mm` for the same purpose.

With a cut, the region is not convex and could even fall apart into pieces, so the solid is built from the 2D mesh itself:
the end caps are the mesh triangles at the two J1 limits, and the side is every boundary edge of the mesh (including the
cut) swept through the J1 range. `test/test_workspace.py` also checks the cut solid (closed, outward-facing, nothing below
the plane, volume against an independent integration).

## Tests

```bash
cd ~/Projects/magician_ros2
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 -m pytest dobot_visualization_tools_v2/test -q
```

They cover the closed-form model against the URDF chain of `dobot_description`, the region mesh, and the state logic of the
monitor (conventions, units, joint-name detection, reference, speed, freeze, driver alignment).

## Notes

* Needs `python3-opengl` and PyQt5 (`sudo apt install python3-opengl python3-pyqt5`); the robot views use OpenGL 2.1
  (compatibility profile). The meshes are loaded in a background thread (about 0.3 s).
* The monitor never publishes anything; its subscriptions are best-effort and never slow a publisher down.
* Running two simulations on one machine: `ROS_DOMAIN_ID` does not isolate Gazebo itself, use a different
  `IGN_PARTITION` in each terminal.
* RViz draws overlapping translucent surfaces with a fine screen-door pattern; that is a property of RViz's transparency,
  not of the data.
