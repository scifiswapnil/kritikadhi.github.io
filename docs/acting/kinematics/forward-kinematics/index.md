---
id: forward-kinematics
title: "Forward kinematics"
summary: "Given the joint angles, where is the hand? Chain one homogeneous transform per joint, written compactly with Denavit-Hartenberg parameters, and multiply them out."
difficulty: beginner
status: draft
prerequisites: ["rotations-and-transforms"]
also_in: []
tags: [kinematics, arm, dh-parameters, homogeneous-transform, pythonrobotics]
resources: []
added: 2026-12-20
---

# Forward kinematics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md) &nbsp;·&nbsp; **Leads to:** [Configuration space](../../../thinking/motion-planning/configuration-space/index.md), [Inverse kinematics](../inverse-kinematics/index.md), [Jacobians](../jacobians/index.md)</p>

<!-- /kb:meta -->

## The idea

Hold your arm out and bend your shoulder, elbow and wrist. Where your fingertip ends up is completely
determined by those angles and the lengths of your bones. Forward kinematics (FK) is that calculation for a robot.

Each joint carries a little coordinate frame. Going from one frame to the next is "turn by the joint angle,
then slide along the link": one **homogeneous transform**, a 4×4 matrix that holds a rotation and a
translation. Multiply the transforms from the base to the tip and you get the hand's position *and* orientation.

The **Denavit-Hartenberg (DH) convention** describes each step with just four numbers, so a whole robot fits
in a small table. Industrial robot datasheets and URDF files carry the same information.

## The equation

Per joint $i$, with DH parameters $(\theta_i, d_i, a_i, \alpha_i)$:

$$
{}^{i-1}T_i = \mathrm{Rot}_z(\theta_i)\,\mathrm{Trans}_z(d_i)\,\mathrm{Trans}_x(a_i)\,\mathrm{Rot}_x(\alpha_i) =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

$$
{}^{0}T_n = {}^{0}T_1\,{}^{1}T_2 \cdots {}^{n-1}T_n = \begin{bmatrix} R & \mathbf p \\ \mathbf 0^\top & 1 \end{bmatrix}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\theta_i$ | joint angle | how far joint $i$ is turned (the variable for a revolute joint) |
| $d_i$ | link offset | how far to slide along the joint's own axis |
| $a_i$ | link length | how far to the next joint, measured along the new $x$ axis |
| $\alpha_i$ | link twist | how much the next joint's axis is tilted relative to this one |
| ${}^{i-1}T_i$ | homogeneous transform | "from frame $i-1$, turn and slide like this to reach frame $i$" |
| $R,\ \mathbf p$ | orientation and position | which way the hand points, and where it is |

</div>

The arm in the widget uses this table:

| Joint | $d$ [m] | $a$ [m] | $\alpha$ |
|---|---|---|---|
| 1 (base yaw) | 0.35 | 0 | 90° |
| 2 (shoulder) | 0 | 0.45 | 0 |
| 3 (elbow) | 0 | 0.40 | 0 |
| 4 (wrist) | 0 | 0.15 | 0 |

## See it

<div class="kb-widget" data-widget="fk-arm"></div>

## Worked example

Set $\theta_1 = 0$, $\theta_2 = 90°$, $\theta_3 = \theta_4 = 0$. Joint 1 lifts the frame 0.35 m and twists it so the
shoulder axis is horizontal. Joint 2 points the arm straight up, so links 2-4 stack vertically: the hand is at
$z = 0.35 + 0.45 + 0.40 + 0.15 = 1.35$ m, directly above the base. Check it in the widget.

## Try it yourself

1. Find joint angles that put the hand on the floor ($z \approx 0$) in front of the robot.
2. Change only $\theta_1$. Why does the hand trace a horizontal circle?
3. Multiply ${}^0T_1\,{}^1T_2$ by hand for $\theta_1 = 90°$, $\theta_2 = 0$ and check the elbow position.
4. Why is it impossible to change the tool's roll with this arm? (Count the joints and the hand's degrees of freedom.)

## Key takeaways

- Forward kinematics maps joint values to the end-effector pose; it always has exactly one answer.
- Each joint is a homogeneous transform; the pose is their product.
- DH parameters describe a serial robot with four numbers per joint.
- The reverse question is [inverse kinematics](../inverse-kinematics/index.md), which is much harder.

<p class="kb-credit">Based on <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/ArmNavigation/n_joint_arm_3d">PythonRobotics · ArmNavigation/n_joint_arm_3d</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
