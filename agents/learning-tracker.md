# Learning tracker (for agents)

Private context for agents working on this repo. It is **not** part of the website (it lives outside
`docs/`), but anyone can read it if the repository is public.

## Who I am and why this exists

I spent ten years in robotics, then two years in the autopilot ecosystem, away from ROS and the robotics
stack. I'm using Kritikadhi to catch up on what changed and to write it up so others can learn too.
When I pick a topic to learn, file it with `scripts/kb.py`, write the lesson, then update this file.

## How agents should use this file

- Before suggesting what to learn next, read the tracks below and pick the next unchecked step.
- When I finish a lesson or a resource, tick it (`[x]`) and add a dated line to the log.
- Resource ids refer to `resources.yml`; topic ids to lessons (written or planned in `taxonomy.yml`).

## Tracks

### Back on ROS 2
Goal: get fluent with the current ROS 2 ecosystem and its main stacks.
- [ ] topic `ros-2-basics`
- [ ] resource `ros2-docs`
- [ ] topic `navigation-and-manipulation-stacks`
- [ ] resource `nav2-docs`
- [ ] resource `moveit2-docs`

### Simulation and synthetic data
Goal: use modern simulators to build, test and generate training data.
- [ ] topic `simulation`
- [ ] resource `nvidia-physical-ai-learning` (start with the Isaac Sim getting-started courses)
- [ ] topic `synthetic-data-for-perception`
- [ ] topic `accelerated-robotics-with-gpus`

### Robot learning and physical AI
Goal: understand how robots learn skills today, from RL to vision-language-action models.
- [ ] topic `reinforcement-learning`
- [ ] resource `isaac-lab-docs`
- [ ] topic `imitation-learning`
- [ ] resource `lerobot`
- [ ] topic `sim-to-real-transfer`
- [ ] topic `vision-language-action-models`

### Refresh the classics
- [ ] topic `pid-control` (lesson drafted 2026-12-20)
- [ ] topic `kalman-filter` (lesson written 2026-12-20)
- [ ] topic `model-predictive-control` (lesson written 2026-12-20)

## Log

- 2026-12-20: Site set up. First lesson drafted: PID control.
- 2026-12-20: 44 more lessons drafted: 39 adapted from PythonRobotics across all three pillars, plus 5 sensor lessons (IMU, encoders, GNSS, cameras, lidar and radar). Not yet reviewed by the owner.
