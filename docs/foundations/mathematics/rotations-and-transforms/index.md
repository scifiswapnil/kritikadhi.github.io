---
id: rotations-and-transforms
title: "Rotations and transforms"
summary: "Coordinate frames, rotation matrices, Euler angles and gimbal lock, axis-angle, quaternions, homogeneous transforms and a first look at Lie groups: how a robot keeps track of where everything is and which way it faces."
difficulty: intermediate
status: draft
order: 4
prerequisites: ["linear-algebra-essentials"]
also_in: []
tags: [coordinate frames, rotation matrix, so3, se3, euler angles, gimbal lock, quaternion, axis angle, rodrigues, homogeneous transform, tf, lie group, ecef, enu, ned]
resources: [modern-robotics, micro-lie-theory, ros-rep-103]
added: 2026-12-20
---

# Rotations and transforms

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Linear algebra essentials](../linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Scan matching: ICP and NDT](../../../sensing/localization-and-mapping/scan-matching/index.md), [Poses on manifolds: Lie groups for SLAM](../../../sensing/localization-and-mapping/poses-on-manifolds/index.md), [Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md), [GNSS](../../../sensing/sensors/gnss/index.md), [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md), [Cameras](../../../sensing/sensors/cameras/index.md), [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md)</p>

<!-- /kb:meta -->

## The idea

"The cup is 40 cm in front of the camera." Fine, but the arm needs to know where the cup is relative to its
base, the planner needs it in the map, and the camera is bolted to a wrist that is moving. Every sensor and
every joint has its own **coordinate frame**, and a robot spends a surprising amount of its time converting
between them.

A conversion has two parts: a **rotation** (which way is each frame facing?) and a **translation** (where is
its origin?). Translation is just adding a vector. Rotation is the hard part, because 3D orientation has
several common descriptions, each with a trap. This page builds them up from a 2D turn to quaternions and
4×4 transforms, then shows the small Lie-group toolkit modern estimators use.

| Part | You will be able to… |
|---|---|
| [1. Frames](#1-coordinate-frames-and-conventions) | name the frames on a robot and the conventions they follow |
| [2. Rotation in 2D](#2-rotation-in-2d) | rotate a point and a frame, and know the difference |
| [3. Rotation matrices in 3D](#3-rotation-matrices-in-3d) | build, combine and invert 3D rotations |
| [4. Euler angles](#4-euler-angles-and-gimbal-lock) | use roll, pitch, yaw and avoid gimbal lock |
| [5. Axis-angle](#5-axis-angle-and-rodrigues-formula) | describe any rotation as one turn about one axis |
| [6. Quaternions](#6-quaternions) | multiply, rotate with and interpolate quaternions |
| [7. Homogeneous transforms](#7-homogeneous-transforms) | chain and invert full poses |
| [8. Angular velocity](#8-angular-velocity-and-integrating-orientation) | integrate a gyro into an orientation |
| [9. Lie groups, gently](#9-lie-groups-gently) | perturb and average poses correctly |
| [10. Frames on Earth](#10-frames-on-earth) | convert GPS coordinates into a local map |
| [11. On the robot](#11-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Coordinate frames and conventions

A **frame** is an origin plus three perpendicular unit axes. Write ${}^A\mathbf p$ for "point $\mathbf p$
expressed in frame $A$". A typical mobile robot has `map` → `odom` → `base_link` → `laser`, `camera`, `imu`;
an arm has one frame per link ([Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md)).

Conventions differ between fields, and mixing them up is a classic source of bugs:

| Frame family | x | y | z | Used by |
|---|---|---|---|---|
| ROS body (REP 103) | forward | left | up | ground robots, ROS |
| Aerospace body | forward | right | down | autopilots (PX4, ArduPilot) |
| ENU world | east | north | up | ROS maps |
| NED world | north | east | down | aircraft, marine |
| Camera optical | right | down | forward (into the scene) | OpenCV, [Cameras](../../../sensing/sensors/cameras/index.md) |

All of these are **right-handed**: curl the fingers of your right hand from $x$ to $y$ and your thumb points
along $z$. Positive rotation about an axis is counter-clockwise when looking down that axis toward the origin.

## 2. Rotation in 2D

Turn a point by angle $\theta$ about the origin:

$$
R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}, \qquad \mathbf p' = R(\theta)\,\mathbf p
$$

The columns are where the $x$ and $y$ axes land ([Linear algebra, part 2](../linear-algebra-essentials/index.md#2-matrices-as-machines)).
Two readings of the same matrix, and you must know which one you mean:

- **Active**: move the point, keep the frame. "Rotate this scan by 10°."
- **Passive**: keep the point, describe it from a rotated frame. If frame $B$ is turned $\theta$ relative to
  frame $A$, then ${}^A\mathbf p = R(\theta)\,{}^B\mathbf p$. "This lidar point, seen from the map."

2D rotations commute ($R(\alpha)R(\beta) = R(\alpha+\beta)$), so heading is just an angle. Remember to wrap
it to $(-\pi, \pi]$ with `atan2(sin θ, cos θ)`, or a robot at 179° that turns 2° will think it turned 358°.

## 3. Rotation matrices in 3D

A 3D rotation is a $3\times3$ matrix with orthonormal columns and determinant +1. The set of all of them is
called $SO(3)$, the **special orthogonal group**:

$$
R^\top R = I, \qquad \det R = +1, \qquad R^{-1} = R^\top
$$

Inverting is free (a transpose), lengths and angles are preserved, and composing two rotations gives another.
The three **elementary rotations**:

$$
R_x(\phi) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & c_\phi & -s_\phi \\ 0 & s_\phi & c_\phi \end{bmatrix},\quad
R_y(\theta) = \begin{bmatrix} c_\theta & 0 & s_\theta \\ 0 & 1 & 0 \\ -s_\theta & 0 & c_\theta \end{bmatrix},\quad
R_z(\psi) = \begin{bmatrix} c_\psi & -s_\psi & 0 \\ s_\psi & c_\psi & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

**Order matters.** Unlike 2D, $R_xR_y \ne R_yR_x$. Hold a book, turn it 90° about $x$ then 90° about $y$; start
again and do $y$ first. It ends up differently. The notation ${}^A R_B$ ("orientation of $B$ in $A$") makes
chains readable because inner labels cancel: ${}^A R_C = {}^A R_B\,{}^B R_C$.

**Intrinsic vs extrinsic.** Multiplying new rotations on the **right** turns about the *body's* current axes
(intrinsic); multiplying on the **left** turns about the *fixed world* axes (extrinsic). Yaw-then-pitch-then-roll
about the body's axes equals roll-then-pitch-then-yaw about the world's axes. Same matrix, two stories.

Nine numbers for three degrees of freedom is redundant but safe: no singularities, easy to apply. The cost is
that after thousands of multiplications rounding errors make $R$ slightly non-orthogonal; re-orthonormalise
it now and then (via the SVD or Gram–Schmidt).

## 4. Euler angles and gimbal lock

Three angles, three successive turns about named axes. The most common in robotics and aircraft is
**ZYX** (yaw $\psi$, pitch $\theta$, roll $\phi$):

$$
R = R_z(\psi)\,R_y(\theta)\,R_x(\phi)
$$

They are intuitive and great for **display and for humans** ("pitch up 5°"). But every three-angle
description has a **singularity**: at pitch $= \pm90°$ the first and last rotations turn about the same
axis, so yaw and roll can no longer be told apart. That is **gimbal lock**. Near it, tiny orientation
changes need huge, jumpy angle changes, which is poison for a filter or a controller. There are also 12
possible axis orders (ZYX, XYZ, ZXZ…), and libraries silently disagree on which one they use.

### See it

<div class="kb-widget" data-widget="rotation-3d"></div>

Push pitch to 90° and try yaw and roll. The box turns about the same axis for both: one degree of freedom
has vanished. The matrix and the quaternion in the panel are unaffected; only the angles broke.

## 5. Axis-angle and Rodrigues' formula

**Euler's rotation theorem:** any rotation, however it was built, is a single turn by angle $\alpha$ about
one unit axis $\mathbf n$. The purple dashed line in the widget is that axis. Pack both into a
**rotation vector** $\boldsymbol\theta = \alpha\,\mathbf n$ (three numbers). Converting to a matrix is
**Rodrigues' formula**:

$$
R = I + \sin\alpha\,[\mathbf n]_\times + (1 - \cos\alpha)\,[\mathbf n]_\times^2, \qquad
[\mathbf n]_\times = \begin{bmatrix} 0 & -n_z & n_y \\ n_z & 0 & -n_x \\ -n_y & n_x & 0 \end{bmatrix}
$$

$[\mathbf n]_\times$ is the **skew-symmetric** matrix that does a cross product: $[\mathbf n]_\times\mathbf v = \mathbf n\times\mathbf v$.
Rotation vectors are what a gyro gives you after one sample ($\boldsymbol\omega\,\Delta t$), what OpenCV's
`solvePnP` returns, and what optimisers use as the small correction step (part 9).

## 6. Quaternions

A unit quaternion stores axis-angle in four numbers in a way that multiplies cleanly:

$$
q = \begin{bmatrix} w \\ \mathbf v \end{bmatrix} = \begin{bmatrix} \cos(\alpha/2) \\ \sin(\alpha/2)\,\mathbf n \end{bmatrix}, \qquad w^2 + \lVert\mathbf v\rVert^2 = 1
$$

<div class="kb-terms" markdown>

| Operation | Formula | In plain words |
|---|---|---|
| compose | $q_1 \otimes q_2 = \begin{bmatrix} w_1w_2 - \mathbf v_1\cdot\mathbf v_2 \\ w_1\mathbf v_2 + w_2\mathbf v_1 + \mathbf v_1\times\mathbf v_2 \end{bmatrix}$ | do $q_2$, then $q_1$ (same order as matrices); 16 multiplications instead of 27 |
| inverse | $q^{-1} = [w,\ -\mathbf v]$ | turn the same amount the other way |
| rotate a vector | $\mathbf p' = q\otimes[0,\ \mathbf p]\otimes q^{-1}$ | or convert to $R$ once and multiply many points |
| double cover | $q$ and $-q$ are the same rotation | compare with $\lvert q_1\cdot q_2\rvert$, and keep $w \ge 0$ if you want a unique form |
| interpolate (slerp) | $q(t) = \frac{\sin((1-t)\Omega)}{\sin\Omega}q_0 + \frac{\sin(t\Omega)}{\sin\Omega}q_1$, $\cos\Omega = q_0\cdot q_1$ | turn smoothly at constant rate between two orientations |

</div>

Why robotics loves them: no gimbal lock, compact, cheap to compose, easy to renormalise (divide by the norm),
and smooth to interpolate. ROS messages (`geometry_msgs/Quaternion`) and most estimators store attitude this
way. The catch is a **convention war**: Eigen and the maths literature write $[w, x, y, z]$, ROS and SciPy
write $[x, y, z, w]$. Always check which one an API expects.

**Which representation, when?**

| Representation | Numbers | Good for | Watch out for |
|---|---|---|---|
| Rotation matrix | 9 | applying to many points, chaining, Jacobians | drift from orthogonality |
| Euler angles | 3 | humans, logs, joystick commands | gimbal lock, order confusion |
| Axis-angle / rotation vector | 3 (or 4) | small updates, optimisation steps, gyro increments | ambiguous near 180° |
| Quaternion | 4 | storing and integrating attitude, interpolation | sign ambiguity, $[w,x,y,z]$ vs $[x,y,z,w]$ |

## 7. Homogeneous transforms

A full **pose** is a rotation plus a translation. Put both into one $4\times4$ matrix by appending a 1 to
every point:

$$
{}^A T_B = \begin{bmatrix} {}^A R_B & {}^A\mathbf t_B \\ \mathbf 0^\top & 1 \end{bmatrix},\qquad
\begin{bmatrix} {}^A\mathbf p \\ 1 \end{bmatrix} = {}^A T_B \begin{bmatrix} {}^B\mathbf p \\ 1 \end{bmatrix}
\;\Longleftrightarrow\; {}^A\mathbf p = {}^A R_B\,{}^B\mathbf p + {}^A\mathbf t_B
$$

The set of these is $SE(3)$, the **special Euclidean group** ($SE(2)$ in the plane, with a $3\times3$ matrix).
Now rotation and translation chain as one multiplication:

$$
{}^{\text{map}}T_{\text{laser}} = {}^{\text{map}}T_{\text{odom}}\;{}^{\text{odom}}T_{\text{base}}\;{}^{\text{base}}T_{\text{laser}}
$$

and the inverse has a closed form (do not call a general $4\times4$ inverse):

$$
T^{-1} = \begin{bmatrix} R^\top & -R^\top\mathbf t \\ \mathbf 0^\top & 1 \end{bmatrix}
$$

Directions (normals, velocities) get a 0 instead of a 1 in the last slot, so translation does not move them.
In ROS, the `tf2` library keeps a tree of these transforms with timestamps and answers "where was the laser in
the map at time $t$?" ([ROS 2 basics](../../robot-software/ros-2-basics/index.md)). Denavit–Hartenberg
parameters are just a recipe for writing each joint's $T$ with four numbers.

## 8. Angular velocity and integrating orientation

A gyro reports body angular velocity $\boldsymbol\omega$ (rad/s). Orientation changes as

$$
\dot R = R\,[\boldsymbol\omega]_\times, \qquad \dot q = \tfrac12\,q \otimes \begin{bmatrix} 0 \\ \boldsymbol\omega \end{bmatrix}
$$

Over one sample, assume $\boldsymbol\omega$ is constant and apply the exact turn:
$R_{k+1} = R_k\,\exp([\boldsymbol\omega\Delta t]_\times)$, using Rodrigues for the exponential. Integrating the
three Euler angle rates directly instead is a trap: their equations divide by $\cos\theta$ and explode at
gimbal lock. This integration is the attitude half of every [IMU](../../../sensing/sensors/imu/index.md) pipeline
and of [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md).

## 9. Lie groups, gently

Rotations and poses are not vectors: you cannot add two orientations, and averaging two quaternions entry by
entry is wrong. But near any rotation, the set of rotations looks flat, like the Earth looks flat from a
field. That flat neighbourhood is the **tangent space**, and in it small rotations *are* ordinary 3-vectors.

$$
\exp: \boldsymbol\theta \in \mathbb R^3 \mapsto R \in SO(3), \qquad \log: R \mapsto \boldsymbol\theta
$$

$\exp$ is Rodrigues' formula; $\log$ goes back to the rotation vector. The same pair exists for $SE(3)$ with 6-vectors
(rotation plus translation, a "twist"). With them:

- **Perturbations**: write an uncertain orientation as $R = \hat R\exp([\delta\boldsymbol\theta]_\times)$ with
  $\delta\boldsymbol\theta \sim \mathcal N(0, \Sigma)$. The covariance lives on a plain 3-vector, which is what
  "error-state" Kalman filters and IMU preintegration do.
- **Optimisation**: Gauss–Newton solves for a small $\delta\boldsymbol\theta$, then applies it with $\exp$ so the
  result is still a valid rotation. This is how [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md)
  and [Scan matching](../../../sensing/localization-and-mapping/scan-matching/index.md) update poses.
- **Differences and averages**: the error between two poses is $\log(T_1^{-1}T_2)$; average by iterating in the tangent space.

## 10. Frames on Earth

[GNSS](../../../sensing/sensors/gnss/index.md) gives latitude, longitude and height on the **WGS 84** ellipsoid.
To use it on a robot:

1. **Geodetic → ECEF**: Earth-centred, Earth-fixed Cartesian coordinates in metres (origin at Earth's centre,
   $z$ through the North Pole).
2. **ECEF → local ENU** (or NED): pick a reference point near the robot; rotate and subtract so $x$ points east,
   $y$ north, $z$ up. Within a few kilometres the Earth's curvature is negligible and the map is flat.
3. Fuse in that local frame. ROS packages such as `robot_localization`'s navsat transform do exactly these steps.

A [magnetometer](../../../sensing/sensors/magnetometers/index.md) heading is relative to *magnetic* north; add
the local declination to get true north before mixing it with GNSS.

## 11. Where it shows up on the robot

| Idea | Lesson | What it does there |
|---|---|---|
| frame chains, $4\times4$ transforms | [Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md) | place every link and the tool |
| 2D rotation, heading wrap | [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md), [Bicycle model](../../../acting/dynamics/bicycle-model/index.md) | move the robot in the world frame |
| rotation + translation estimate | [Scan matching: ICP and NDT](../../../sensing/localization-and-mapping/scan-matching/index.md) | align two scans |
| camera extrinsics, optical frame | [Cameras](../../../sensing/sensors/cameras/index.md), [Depth cameras](../../../sensing/sensors/depth-cameras/index.md) | project 3D points into pixels |
| quaternion integration, gravity in body frame | [IMU](../../../sensing/sensors/imu/index.md), [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md) | attitude from gyros |
| attitude dynamics | [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md) | thrust direction from orientation |
| tilt compensation, declination | [Magnetometers](../../../sensing/sensors/magnetometers/index.md) | heading from a 3-axis field |
| ECEF, ENU | [GNSS](../../../sensing/sensors/gnss/index.md) | satellites to a local map |
| $SE(2)$/$SE(3)$ on manifolds | [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) | pose-graph optimisation |
| configuration of a rigid body | [Configuration space](../../../thinking/motion-planning/configuration-space/index.md) | $SE(2)$ is the C-space of a car |

## Worked example

A lidar is mounted 0.2 m in front of a robot's centre, facing forward. The robot is at $(3, 1)$ m in the map
with heading 90° (facing north, "up"). The lidar sees an obstacle 2 m straight ahead. Where is it in the map?

1. In the lidar frame: ${}^L\mathbf p = (2, 0)$.
2. Lidar to base: no rotation, translation $(0.2, 0)$, so ${}^B\mathbf p = (2.2, 0)$.
3. Base to map: $R(90°) = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}$, $\mathbf t = (3, 1)$. So
   ${}^M\mathbf p = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}\begin{bmatrix} 2.2 \\ 0 \end{bmatrix} + \begin{bmatrix} 3 \\ 1 \end{bmatrix} = \begin{bmatrix} 3 \\ 3.2 \end{bmatrix}$.
4. Sanity check: the robot faces north, so "2.2 m ahead" should add 2.2 to $y$ only. It does.
5. As one homogeneous chain: ${}^M T_L = {}^M T_B\,{}^B T_L$, then ${}^M T_L\,[2, 0, 1]^\top = [3, 3.2, 1]^\top$.

## Try it yourself

1. In the widget set yaw 90°, then pitch 90°. Now set yaw 0° and roll −90° with pitch still 90°. Do the two look the same?
2. Find the quaternion for a 180° turn about $z$. (Answer: $[0, 0, 0, 1]$ in $[w, x, y, z]$.) What is $-q$?
3. Show that ${}^A T_B^{-1}$ from the formula above, multiplied by ${}^A T_B$, gives the identity.
4. A camera's optical frame has $z$ forward, $x$ right, $y$ down. Write the rotation from optical to ROS body
   (x forward, y left, z up). (Answer: the columns are $(0,-1,0)$, $(0,0,-1)$, $(1,0,0)$.)
5. Why is averaging the quaternions $[1, 0, 0, 0]$ and $[-1, 0, 0, 0]$ entry by entry a disaster?

## Key takeaways

- Every sensor and joint has a frame; keep the labels (${}^A T_B$) and chains read themselves.
- Rotation matrices are safe and composable; Euler angles are for humans and break at gimbal lock.
- Any rotation is one turn about one axis; quaternions store that turn in four numbers without singularities.
- Homogeneous $4\times4$ transforms chain rotation and translation in one multiplication, and invert with a transpose.
- Integrate gyros with the exponential map, and do estimation and optimisation in the tangent space (Lie groups).
- Check conventions every time: ENU vs NED, FLU vs camera optical, $[w,x,y,z]$ vs $[x,y,z,w]$.

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Modern Robotics: Mechanics, Planning, and Control](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) <span class="kb-summary">· Kevin Lynch and Frank Park · book · free</span><br><span class="kb-summary">Rigid-body motion with screw theory and exponential coordinates; free book and videos.</span>
- :material-file-document-outline: [A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537) <span class="kb-summary">· Joan Solà, Jérémie Deray and Dinesh Atchuthan · paper · free</span><br><span class="kb-summary">The short, practical guide to SO(3), SE(3), exp/log maps and Jacobians on manifolds.</span>
- :material-book-open-variant: [REP 103: Standard units of measure and coordinate conventions](https://www.ros.org/reps/rep-0103.html) <span class="kb-summary">· Open Robotics · docs · free</span><br><span class="kb-summary">SI units and the x-forward, y-left, z-up convention used across ROS.</span>

<!-- /kb:resources -->
