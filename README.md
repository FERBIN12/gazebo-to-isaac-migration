# gazebo-to-isaac-migration

Migrating a working ROS 2 differential-drive rover from Gazebo Harmonic to
NVIDIA Isaac Sim 6.0.1 without silently changing its behavior, with every claim
about "the same robot" backed by a measurement instead of a screenshot.

## The problem this addresses

Porting a robot from one physics engine to another is usually done by eye:
import the URDF, drive it around, and if it looks right, ship it. That process
hides exactly the defects that matter, because a robot that looks fine on
camera can have a joint limit two simulators disagree on, an inertia tensor
with its axes permuted, or a drive controller that has been silently retuned.

This repository is a from-scratch ROS 2 package (a diff-drive rover with a
lidar mast and depth camera) carrying **four deliberately planted defects**,
plus the instrumentation used to migrate it to Isaac Sim and measure exactly
what changed, what stayed the same, and why.

## What's actually here

**`sim-workspace/src/rover_description/`** — the ROS 2 package. URDF/xacro
description, a `ros2_control` controller stack (`diff_drive_controller`), a
Gazebo Harmonic world and launch file, and the meshes. Runs under ROS 2 Jazzy.

**`sim-workspace/isaac/rover.usd/`** — the same robot as an Isaac Sim USD
stage, imported from the URDF via `isaacsim.asset.importer.urdf` and composed
across payload layers (geometry, materials, physics/PhysX overrides).

**`scripts/`** — the migration and measurement tooling:
- `baseline_gz.py` / `baseline_isaac.py` — the same commanded-velocity
  maneuver (a timed straight-line run and a timed spin), run through each
  engine's own control path, integrating odometry and comparing against a
  closed-form diff-drive prediction stated *before* the run.
- `diff_ab.py` — diffs the two baselines field by field against tolerances
  declared in the script itself, before either baseline exists, so what counts
  as "close enough" is a decision on record rather than a post-hoc judgment
  call.
- `import_rover.py` — imports the URDF into Isaac Sim from a script (not the
  GUI dialog), because the GUI importer remembers your last settings across
  runs and a script does not: every import prints the parameters it used.
- `readback_isaac.py` — reads the imported USD stage back and diffs it against
  the source URDF (mass, inertia, link origin, collision shape and dimensions)
  to catch defects the importer introduces silently.
- `check_units.py`, `check_meshes.py`, `check_com.py` — narrower transfer
  checks: stage units/up-axis metadata, mesh resolution, and centre-of-mass
  placement, each catching a class of importer defect the readback diff alone
  cannot see.
- `check_inertia_plausible.py` — the one check that isn't a transfer check: it
  computes what each link's inertia *should* be from its geometry and stated
  mass, and flags when the URDF's own numbers are physically implausible
  (a transfer check can prove Gazebo and Isaac agree while both are wrong).
- `check_flaws.py` — a regression guard: proves the four deliberately planted
  defects are still present in the source robot, so a well-meaning cleanup
  pass can't silently delete the thing being demonstrated.
- `divergence_shapes.py` — deliberately breaks one thing at a time in the
  Isaac simulation (a start-pose offset, an under-scaled wheel radius, weak
  drive damping, a faceted wheel collision mesh, a mid-run velocity clamp) and
  records the resulting yaw-error curve against an *unperturbed* Isaac run,
  producing five distinct, causally-known error signatures (offset / ramp /
  saturating / periodic / step) for reading real divergence plots in the wild.

**`data/`** — the actual measured outputs of the scripts above: baseline runs
from both engines, the A/B diff, the five divergence-shape time series, and
sensitivity sweeps (inertia and drive-damping cost curves) — all real,
regenerable numbers, not illustrations.

**`docs/ACCEPTED_APPROXIMATIONS.md`** — three defects that were found, bounded,
and deliberately *not* fixed, each with the measured cost of leaving it alone
and the regime the measurement was taken in.

## What the measurements found

- **The rover's real joint velocity limit (8 rad/s / 0.6 m/s) is below what
  the tuned Nav2 controller asks for (0.8 m/s).** Gazebo silently ignores the
  limit and gives Nav2 what it asked for; PhysX enforces it exactly, clamping
  every command above 0.6 m/s. Same config, same robot, a 25% travel shortfall
  that only appears on one side of the migration.
- **A chassis inertia authored as a solid box** (the real part is a hollow
  shell with a battery and boards inside) costs 0.51% of a spin's rotation
  under the robot's real drive gain — and **8x that (4.2%)** under a
  deliberately weaker gain, which is why the bound is stated as a function of
  control regime, not a single number.
- **The Isaac URDF importer permutes a link's principal inertia axes** in a
  way that a naive diagonal or magnitude-sorted comparison would miss entirely
  — same three numbers, wrong axes — measured at 0.33% of a spin, real but
  small, and explicitly flagged as unmeasured for a mast carrying a lidar
  during a rotating scan.
- **Five distinct root causes can produce a Gazebo/Isaac divergence**, and
  three of them can produce the *same final error magnitude* while needing
  three different fixes — which is the entire argument for reading a
  divergence plot's shape over time rather than just its endpoint.

## Requirements

- ROS 2 Jazzy, Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`,
  `gz_ros2_control`, `diff_drive_controller`)
- NVIDIA Isaac Sim 6.0.1 (`isaacsim` Python package on the bundled
  interpreter) with a CUDA-capable GPU
- `ROS_DOMAIN_ID` and `GZ_PARTITION` should be set to non-default values if
  other ROS 2 / Gazebo stacks run on the same machine — sharing either the DDS
  graph or the Gazebo transport bus with another project causes cross-talk
  between unrelated `cmd_vel` publishers and `/clock`/`/stats` collisions.

```bash
cd sim-workspace
colcon build --packages-select rover_description
source install/setup.bash
ros2 launch rover_description gz.launch.py       # with GUI
ros2 launch rover_description gz.launch.py gui:="-s -v4"   # headless

# in another shell
python3 scripts/baseline_gz.py       # writes data/baseline_gz.json
```

The Isaac-side scripts run under Isaac Sim's bundled Python interpreter
(`python.sh` in a standard install).
