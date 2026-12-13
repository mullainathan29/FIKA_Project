# FIKA Robot Project — Ubuntu Session Handoff

Use this document as the source of truth when continuing work in the Ubuntu
`fika_ws` workspace. Inspect the actual Ubuntu files before changing anything;
package names and paths in `fika_ws/src` may differ from the examples below.

## Objective

Build a two-robot coffee-serving workcell with:

- a Nuxt HMI for customer orders and technician status;
- a Python asynchronous supervisory controller;
- a ROS 2 dual-robot workcell description, drivers and controllers;
- a collision-aware digital twin/planning environment (RViz/MoveIt first,
  MuJoCo later if useful);
- validated robot-side programs and completion handshakes before physical motion.

The immediate objective is a **read-only live digital twin**: both physical
robots' measured joint positions must drive the correctly calibrated URDF while
the workcell collision geometry remains fixed. Do not enable physical motion as
part of this milestone.

## Repositories and workspace

The Ubuntu machine has equivalents of these folders inside or alongside
`fika_ws`:

- `Collaborative-robotic-coffee-serving-system`
  - Python 3.11+ asyncio supervisor and robot/device adapters.
  - The existing `AGENTS.md` must be read before editing.
  - `UniversalRobotController` is deliberately read-only.
- `fika-robot-hmi-main`
  - Nuxt 4 single-page kiosk and technician HMI.
  - The TypeScript protocol is authoritative for HMI message shapes.
- `fika_ws`
  - ROS 2 workspace created on Ubuntu.
  - Contains the workcell URDF/Xacro, UR10 and UR10e descriptions, driver and
    controller setup, and collision geometry.

Before editing:

1. Locate all `AGENTS.md` files and read the applicable instructions.
2. Run `git status --short` in every repository.
3. Preserve all existing and uncommitted user changes.
4. Inventory `fika_ws/src`, ROS distribution, package names, launch files,
   Xacro entry point, controller YAML files and MoveIt packages.
5. Do not assume that Windows paths are valid on Ubuntu.

## Physical workcell mapping

| Logical role | Physical robot | Address | Controller family | Responsibility |
|---|---|---:|---|---|
| Robot A | UR10e | `192.168.50.101` | e-Series / PolyScope 5 | kettle: weigh, position, pour, return |
| Robot B | UR10 | `192.168.50.102` | CB-series / PolyScope 3 | mug: pick, position, hold, serve |
| Ubuntu/laptop host | development PC | currently `192.168.50.7/24` on Windows | — | supervisor/HMI/ROS tools |

Verified from the Windows environment on 2026-11-06:

- UR10e Dashboard port 29999 responded with PolyScope 5.25.2.130406,
  `RUNNING`, safety `NORMAL`, no program running, Local mode.
- UR10 Dashboard port 29999 responded with PolyScope 3.15.8.106339,
  `RUNNING`, safety `NORMAL`, no program running.

Recheck the Ubuntu host IP, routing, ping, Dashboard and RTDE connectivity from
Ubuntu rather than assuming the Windows result applies.

## Workcell geometry and frames

The workcell is an aluminium-extrusion table with a fixed extension for the
kettle/mug stations, two robot mounting plates and a camera structure.

Expected TF hierarchy:

```text
world
└── workcell_link
    ├── camera_link
    ├── scale_link
    ├── kettle_pickup_frame
    ├── kettle_pour_frame
    ├── mug_pickup_frame
    ├── mug_pour_frame
    ├── serving_frame
    ├── robot_a_mount
    │   └── robot_a_base_link ... robot_a_tool0
    └── robot_b_mount
        └── robot_b_base_link ... robot_b_tool0
```

Frame conventions:

- metres and radians in URDF/Xacro;
- right-handed frames;
- `+Z` upward for the workcell and mounting frames;
- UR `base_link` follows REP-103: `+X` forward, `+Y` left, `+Z` up;
- the official UR description provides the controller `base` frame rotation;
  do not add an extra correction without checking TF;
- both robots need unique prefixes such as `robot_a_` and `robot_b_`;
- use the official `ur_description` Xacro macro rather than CAD robot meshes.

The detailed table mesh is visual geometry. Collision geometry should be
simplified boxes/cylinders or low-complexity meshes. Robots, grippers, kettle and
mug must not be fused into the static table mesh.

## Required calibration

Do not rely on default UR kinematics for real-world alignment.

1. Extract the calibration/kinematics YAML from each physical controller using
   the official UR ROS 2 driver procedure.
2. Store them separately, for example:
   - `config/robot_a_ur10e_kinematics.yaml`
   - `config/robot_b_ur10_kinematics.yaml`
3. Pass each file to the correct `xacro:ur_robot` instance.
4. Record and verify the measured transforms:
   - `workcell_link -> robot_a_mount`
   - `workcell_link -> robot_b_mount`
5. Define actual TCPs and payloads for both tools; `tool0` is not automatically
   the working TCP of a gripper/kettle tool.

## Intended preparation sequence

The order flow is strictly sequential unless a later safety assessment approves
parallel motion:

1. Robot A weighs the kettle.
2. Robot A moves the kettle to the pouring position and holds.
3. Robot B picks up the mug.
4. Robot B moves the mug to the pouring location and holds.
5. Robot A pours coffee into the mug.
6. Robot A returns the kettle and leaves the shared zone.
7. Robot B serves the coffee and retreats.

The current demo uses HMI stage names:

```text
queued
weigh_pot
kettle_to_pour
pick_mug
place_glass
pour_coffee
return_kettle
deliver
ready
completed
```

Weighing, gripper actuation and liquid pouring were placeholders in URSim. Do
not claim they are physically implemented until scale, gripper and pouring I/O
are integrated and tested.

## Existing HMI/supervisor protocol

The HMI runs in live mode and connects by WebSocket:

```env
NUXT_PUBLIC_BACKEND_MODE=live
NUXT_PUBLIC_BACKEND_WS_URL=ws://localhost:8765
```

The Python supervisor emits:

- `robot_state`: robot plus `READY | BUSY | DONE | FAULT`;
- `order_update`: complete authoritative order object;
- `log`: level, source and message.

The HMI sends:

- `submit_order`;
- `command` for technician/manual commands;
- `mark_picked_up`;
- `trigger_fault` / `clear_fault`;
- `update_params`.

Do not silently change this protocol. Inspect
`fika-robot-hmi-main/app/services/backend/liveBackend.ts` and
`app/types/index.ts` before any protocol work.

## Current safety boundary

- Physical Dashboard status connectivity is implemented and verified.
- The Python `UniversalRobotController` intentionally refuses motion.
- Real-mode HMI robot states remain `FAULT` as a deliberate physical-motion
  interlock; this does not mean network connectivity is lost.
- The URSim movement demo is separate from physical hardware control.
- Do not copy the URSim internal-loopback motion adapter to physical addresses.
- Do not send URScript, trajectories, `play`, `power on`, `brake release`, or I/O
  writes to physical robots without a reviewed robot-side program and explicit
  physical test procedure.

## Next milestone: read-only dual-robot validation

Complete these steps in order:

### 1. Validate generated robot description

- Expand the top-level Xacro into URDF without errors.
- Run `check_urdf`.
- Ensure every link/joint/frame name is unique.
- Confirm Robot A uses UR10e configuration and Robot B uses UR10 configuration.
- Confirm all mesh resources resolve after `colcon build` and sourcing.
- Confirm no robot CAD mesh is duplicated over the official robot description.

### 2. Validate TF and geometry in RViz

- Display TF, robot model and collision geometry.
- Check both mounting origins against measured table dimensions.
- Check robot zero configurations and axis directions.
- Check camera, scale, pickup, pour and serving frames.
- Visually inspect table/robot penetration and incorrect millimetre-to-metre
  scaling.

### 3. Validate collision configuration

- Inspect collision geometry independently from visual geometry.
- Check self-collision for each arm.
- Check robot-to-table and robot-to-camera collisions.
- Check robot-to-robot collisions in the shared pouring zone.
- Create an Allowed Collision Matrix only for physically justified adjacent
  links; do not broadly disable collisions to make planning succeed.

### 4. Connect measured state without command authority

- Start with one physical robot at a time.
- Stream/read measured joint states and safety status.
- Drive `robot_state_publisher`/RViz with measured positions.
- Compare RViz pose with the pendant at several manually reached, low-risk poses.
- Repeat for the second robot, then show both together.
- Keep trajectory controllers inactive and send no motion commands.

### 5. Record validation evidence

Record:

- ROS distribution and package versions;
- exact launch commands;
- calibration file hashes/paths;
- workcell-to-base transforms;
- TF tree output;
- screenshots of several matched real/virtual poses;
- maximum observed TCP/frame discrepancy;
- any collision false positives or missing geometry.

## Later milestones — do not skip ahead

1. Create a custom dual-arm MoveIt configuration/SRDF with prefixed groups.
2. Add named poses and task frames.
3. Plan motions offline only and validate collision results.
4. Run shadow mode: compare planned/simulated and measured state without sending
   commands.
5. Define robot-side programs, high-level operation IDs, acknowledgement,
   completion, timeout, abort and restart semantics.
6. Validate one unloaded robot at reduced speed with a written test procedure.
7. Validate the other robot independently.
8. Add shared-zone interlocks and only then consider coordinated motion.

MuJoCo can be added after the calibrated URDF/TF and collision scene are correct.
Its first role should be visualization and offline planning, not bypassing the UR
controllers or their safety functions.

## Definition of done for the immediate milestone

The read-only milestone is complete only when:

- both calibrated robots appear in the correct measured table locations;
- live measured joint motion is mirrored correctly for both arms;
- TCP values agree with each pendant within a documented tolerance;
- collision geometry is visible and plausibly aligned;
- no command capable of causing physical motion is sent;
- the commands and evidence needed to reproduce the result are documented.

## Paste this into the Ubuntu Codex session

```text
Read FIKA_UBUNTU_HANDOFF.md completely, then inspect the actual Ubuntu workspace.
Do not assume package names or paths: locate AGENTS.md files, inventory fika_ws/src,
and run git status in every repository before editing. Preserve all user changes.

Our immediate goal is the read-only dual-robot validation milestone described in
the handoff: validate the combined URDF/Xacro, controller-specific calibration,
TF frames and collision model, then mirror measured joint states from the physical
UR10e (Robot A, kettle, 192.168.50.101) and UR10 CB-series (Robot B, mug,
192.168.50.102) in RViz without sending motion commands.

First report the workspace/package inventory, ROS distribution, current launch
files, Xacro entry point, prefixes, calibration inputs, controller configuration,
and any concrete blockers. Then implement and verify the safest next missing step.
Do not enable physical motion, do not send URScript or trajectories, and do not
weaken collision checking. The existing Python UniversalRobotController must
remain read-only. Keep the Nuxt HMI WebSocket protocol unchanged.
```

