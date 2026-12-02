# silvanus_bt — Silvanus behaviour tree (py_trees_ros)

The robot explores on its own (SLAM + explore_lite). When it sees a stable bottle it pauses
exploration, drives up to it in two steps facing it, decides whether the bottle is **standing or
lying**, puts the arm in the matching grasp view (`standing` or `near`), picks the bottle
automatically (`/pick_bottle`: grasp, lift, drop in the box on its back) and goes back
to exploring. **No operator input is needed once everything is running.**

## Status (26 Nov 2026)

| Phase | What | Status |
|---|---|---|
| 1 | Tree skeleton: explore + react to bottles | Done, tested on the robot |
| 2 | Drive to the bottle (two-step approach, facing it) | Done, tested on the robot |
| 3 | Automatic pick (`pick_bottle server:=true`, action `/pick_bottle`) | Done, **not yet tested on the robot** |
| 4 | Two grasp views: `standing` pose for standing bottles, `near` for lying ones (branch `BT_2_exploration`) | Done, **not yet tested on the robot** |

## Terminals

Five terminals: two on the robot (over SSH), three on the laptop. Start them **in this order**.

### Laptop — build (once, and after every code change)

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash
cd ~/workspaces/silvanus_bottle_picker
colcon build --packages-select silvanus_interfaces bottle_perception grasp_pipeline silvanus_bt
chmod +x sim/*.sh
```

First time only: `sudo apt install ros-jazzy-py-trees ros-jazzy-py-trees-ros ros-jazzy-py-trees-ros-viewer`

### Laptop — network (once per session, any terminal)

```bash
sudo ip route add 192.168.1.0/24 via 10.42.0.1 dev enp2s0
ping -c 3 192.168.1.102
```

### Robot T1 — hardware (base, sensors, arm, MoveIt)

```bash
ssh agilex@192.168.1.102
cd /opt/silvanus
AG95_MOUNT_RPY="0 0 1.5708" ./silvanus-up.sh --arm=192.168.1.219
```

Wait for `Configured and activated`. No `--no-base`: the base must be able to move.

### Laptop A — perception + automatic pick server

```bash
cd ~/workspaces/silvanus_bottle_picker
VENV=~/venvs/yolo ROBOT=1 PICK=server ./sim/grasp_demo.sh
```

Opens tabs: detector, localizer, grasp, image, pick. Wait for `Ready: serving /pick_bottle`
in the **pick** tab. Optional: `CONF=0.30 VENV=... ./sim/grasp_demo.sh` changes the detector
confidence (default 0.35).

### Laptop B — the behaviour tree

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash
source ~/workspaces/silvanus_bottle_picker/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_STATIC_PEERS=192.168.1.102 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 launch silvanus_bt bt_robot.launch.py
```

It logs which action servers it needs and waits for them (`waiting for action server ...`)
until Nav2 is up. Then it logs `Tree ready`.

### Robot T2 — Nav2 + SLAM + exploration

```bash
ssh agilex@192.168.1.102
sudo docker exec -it silvanus bash
source /opt/ros/jazzy/setup.bash
source /opt/robot/setup.bash
ros2 launch /opt/bringup/navigation_hardware.launch.py explore:=true
```

About 10 s later the robot starts exploring **on its own. Keep the e-stop in hand.**

### Laptop C — checks and tree viewer

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash
source ~/workspaces/silvanus_bottle_picker/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_STATIC_PEERS=192.168.1.102 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 action list                                  # must list /navigate_to_pose, /move_action, /pick_bottle
ros2 run tf2_ros tf2_echo map base_footprint      # must print Translation; Ctrl-C
py-trees-tree-viewer                              # or: py-trees-tree-watcher -b
```

In the viewer pick the namespace `/silvanus_bt/snapshot_streams` and zoom out with the mouse
wheel. If it does not close: `pkill -f py-trees-tree-viewer`.

### Stop (in this order)

1. Laptop B: `Ctrl-C`
2. Laptop (any): `~/workspaces/silvanus_bottle_picker/sim/grasp_demo.sh stop`
3. Robot T2: `Ctrl-C`, then `exit`, `exit`
4. Robot T1: `Ctrl-C` (wait until it finishes), then `exit`

### Test modes (Laptop B, last line)

| What | Command |
|---|---|
| Navigation only (Robot T2 without `explore:=true`) | `ros2 launch silvanus_bt bt_robot.launch.py use_arm:=false use_explore:=false pick_mode:=skip` |
| Everything but the pick | `ros2 launch silvanus_bt bt_robot.launch.py pick_mode:=skip` |
| Manual pick (Laptop A with `PICK=1`, press Enter in the pick tab) | `ros2 launch silvanus_bt bt_robot.launch.py pick_mode:=wait`, then `ros2 topic pub --once /bt/pick_result std_msgs/msg/Bool "{data: true}"` |
| Nearest bottle instead of the most confident | add `selection:=nearest` |

## Tuning: which bottles are accepted

A bottle must pass **both** filters:

| Where | Parameter | Default | Meaning |
|---|---|---|---|
| `sim/grasp_demo.sh` (detector) | `CONF=...` env var | 0.35 | YOLO box confidence |
| `config/bt_robot.yaml` (tree) | `min_confidence` | 0.35 | detections below are ignored by the tree |
| `config/bt_robot.yaml` | `min_hits` | 3 | consistent sightings before committing |
| `config/bt_robot.yaml` | `max_bottle_distance` | 2.5 m | farther bottles are not chosen |
| `src/grasp_pipeline/config/pick_robot.yaml` | `server_bottle_timeout` | 20 s | pick gives up if no stable bottle |
| `config/bt_robot.yaml` | `standing_joints_deg` / `near_joints_deg` | see file | grasp views for standing / lying bottles |
| `config/bt_robot.yaml` | `default_standing` | false | view used when there are no shape votes |

Try a grasp view by hand: `ros2 run grasp_pipeline arm_pose --ros-args -p pose:=standing` (or
`near`, `survey`).

Rebuild `silvanus_bt` / `grasp_pipeline` after editing their yaml files.

## The tree

```
=> Silvanus                        Parallel: both children every tick
   Bottles2BB                      sensors -> blackboard (always SUCCESS)
   Shapes2BB                       standing/lying votes from /grasp/bottle -> blackboard
   ? Tasks                         Selector WITHOUT memory: priorities, re-checked every tick
      -> CollectBottle             PRIORITY 1
         BottleToCollect?          stable bottle? picks the most confident one
         ? Handle
            -> Attempt
               PauseExplore        False -> /explore/resume
               LetExploreStop      wait 1 s (explore_lite cancels all Nav2 goals on pause)
               ? Approach          step 1: stop 1.2 m from the bottle, measure again
               ? Standoff          step 2: stop 0.55 m from the bottle, facing it
                                   (a Nav2 failure is OK if the robot is within 0.90 m)
               ? FaceBottle        turn on the spot if more than 15 deg off (never fails)
               StandingOrLying     majority of the votes near the bottle (no votes: lying)
               -> ArmGrasp         MoveIt -> standing pose (standing) or near pose (lying)
               -> Pick             action /pick_bottle with that pose as its home:
                                   grasp, lift, drop, back to that pose
               MarkCollected       blacklisted forever
            -> Recover             if anything in Attempt fails
               MarkFailed          blacklisted for 60 s
      -> Explore                   PRIORITY 2 (what it does by default)
         -> ArmSurvey              MoveIt -> survey pose (camera looking far)
         ResumeExplore             True -> /explore/resume
         Exploring                 RUNNING (when explore_lite finishes, the robot stays put)
```

- **Bottles2BB** reads `/bottles/detections_3d`, transforms the bottles to `map`, tracks them
  (same bottle = one track with mean confidence) and writes them to the blackboard with the
  robot pose and the map size.
- **Tasks** asks every tick, in order: "is there a bottle to collect?" If not, it explores.
- **Shapes2BB** reads grasp_inference's cylinder fits (`/grasp/bottle`). Each one is a vote:
  axis near vertical = standing, otherwise lying. While the robot approaches a bottle (arm in
  survey) it collects many votes for it.
- **StandingOrLying** counts the votes near the target. A standing bottle is hard for YOLOE to
  see from above, so it gets the more frontal `standing` view; a lying one gets `near`
  (camera looking down). The pick waits for, retries from and returns to that same pose.
- **PauseExplore + LetExploreStop**: when explore_lite is paused it cancels every Nav2 goal,
  so the tree waits 1 s before sending its own. (Do not re-send the pause while collecting:
  each pause would cancel the tree's goal again.)
- **Standoff / FaceBottle**: the last goal is short and needs a turn; Nav2 often reports
  "Failed to make progress" while it turns in place. If the robot is already close enough the
  tree carries on, and turns on the spot to face the bottle (a `navigate_to_pose` goal at its
  own position). The tree only needs `navigate_to_pose`, `/move_action` and `/pick_bottle`.
- **CollectBottle** runs from start to end once it has chosen a bottle (memory). If any step
  fails, **Recover** blacklists that bottle for a while so the robot does not get stuck on it.
- **Explore** puts the arm in survey and lets explore_lite drive. It is interrupted as soon as
  `BottleToCollect?` succeeds.

## Files

| File | Content |
|---|---|
| `silvanus_bt/tracking.py` | Pure logic, no ROS: bottle tracking, target choice, approach pose (tested) |
| `silvanus_bt/behaviours.py` | The tree's leaves |
| `silvanus_bt/tree.py` | Tree assembly and `main` |
| `silvanus_bt/config.py` | All parameters and their defaults |
| `config/bt_robot.yaml` | Values for the real robot |

Inputs: `/bottles/detections_3d` (bottle_localizer: positions + YOLO confidence), TF, `/map`.
Outputs: `navigate_to_pose` (Nav2), `/move_action` (MoveIt), `/pick_bottle`
(`silvanus_interfaces/action/PickBottle`), `/explore/resume` (explore_lite).
