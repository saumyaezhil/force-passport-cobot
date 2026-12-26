# Force Passport for safe cobot disassembly

Simulation code for the research proposal *Force Passport for Safe Cobot Disassembly: Reinforcement-Learning Recovery and VLA Task Selection under a Joint-Specific Force Limit* (Saumya Ezhil, VIT Chennai).

A one-axis pull-out model: each joint has a random tightness, and some joints are seized. A "passport" limit is computed from the assembly force of that joint and compared with a single fixed limit.

## Layout
| Folder | Contents | Needs |
|---|---|---|
| `matlab/` | pull-out plant, passport limit, rule-based controllers (`study_passport`), behaviour cloning + REINFORCE (`train_reinforce`, `eval_policy`) | MATLAB R2021b+, no toolboxes (`train_ppo_toolbox` needs the Reinforcement Learning Toolbox and is untested) |
| `ros2_ws/src/force_passport_sim` | ROS 2 Humble + Gazebo classic peg pull-out with the passport limit | Ubuntu 22.04, ROS 2 Humble, `gazebo_ros_pkgs` |

## Quick start (MATLAB)
```matlab
cd matlab
study_passport                     % fixed vs passport limit, 500 joints, force traces figure
net = train_reinforce('passport'); % imitation, then REINFORCE
eval_policy(net, 'passport', 500);
```
Gazebo steps are in `ros2_ws/README.md`.

## Status and limits
- Simulation only; nothing was run on hardware. SAC and VLA task selection are not implemented.
- MATLAB learned policy (500 held-out joints): passport limit removed 97.9% of healthy joints, 2.1% over the limit, no damage; fixed limit damaged 20.6% of seized joints, passport limit none. The network never chose the abort action, and REINFORCE added at most a small gain over the cloned start.
- Gazebo uses constant Coulomb friction, so it tests the ramp controller and limit logic, not the learned policy; only 3 of 40 joints were seized in the reported run.

## License
MIT, see `LICENSE`.
