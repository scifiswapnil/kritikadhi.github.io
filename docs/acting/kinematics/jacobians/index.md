---
id: jacobians
title: "Jacobians"
summary: "The Jacobian tells you how fast the hand moves when each joint turns a little. Invert it (carefully) and you can steer any arm's hand toward a target step by step, and see where it gets stuck at singularities."
difficulty: intermediate
status: draft
prerequisites: ["forward-kinematics", "inverse-kinematics", "linear-algebra-essentials", "calculus-essentials"]
also_in: []
tags: [kinematics, jacobian, inverse-kinematics, singularity, manipulability, pythonrobotics]
resources: []
added: 2026-12-20
---

# Jacobians

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Forward kinematics](../forward-kinematics/index.md), [Inverse kinematics](../inverse-kinematics/index.md), [Linear algebra essentials](../../../foundations/mathematics/linear-algebra-essentials/index.md), [Calculus essentials](../../../foundations/mathematics/calculus-essentials/index.md)</p>

<!-- /kb:meta -->

## The idea

Closed-form [IK](../inverse-kinematics/index.md) runs out quickly: a 7-joint arm or a snake has no neat formula.
But there is always a local question we can answer: *if I nudge each joint a tiny bit, which way does the hand move?*

The answers form the **Jacobian** matrix $J$: one column per joint, each column the hand's velocity when that
joint turns at unit speed. Then:

- **Forward:** joint speeds → hand speed, $\dot{\mathbf p} = J\dot{\mathbf q}$.
- **Backward (IK):** to move the hand by $\mathbf e$, pick $\Delta\mathbf q$ with $J\Delta\mathbf q \approx \mathbf e$, take a small step, recompute, repeat.

$J$ is rarely square or invertible, so there are three classic update rules: the **transpose** (cheap, slow),
the **pseudo-inverse** (fast, but explodes near singularities) and **damped least squares** (pseudo-inverse with a
safety cushion $\lambda$). The same Jacobian also gives joint torques for a hand force, $\boldsymbol\tau = J^\top \mathbf F$.

A **singularity** is a pose where $J$ loses rank: the hand cannot move in some direction however the joints
turn (a fully stretched arm can't move outward). The **manipulability ellipse** shows this: it squashes flat.

## The equation

For a planar arm with joint positions $\mathbf p_i$ and hand position $\mathbf p_e$, column $i$ of $J$ is

$$
J_i = \begin{bmatrix} -(p_{e,y} - p_{i,y}) \\ p_{e,x} - p_{i,x} \end{bmatrix}
$$

and with error $\mathbf e = \mathbf p_\text{target} - \mathbf p_e$:

$$
\Delta\mathbf q_\text{T} = \alpha J^\top \mathbf e,\qquad
\Delta\mathbf q_\text{pinv} = J^\top (J J^\top)^{-1} \mathbf e,\qquad
\Delta\mathbf q_\text{DLS} = J^\top (J J^\top + \lambda^2 I)^{-1} \mathbf e
$$

Manipulability: $w = \sqrt{\det(J J^\top)}$, zero at a singularity.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $J_i$ | Jacobian column | the direction the hand moves when only joint $i$ turns: perpendicular to the line from that joint to the hand |
| $J\dot{\mathbf q}$ | forward velocity map | add up every joint's contribution to get the hand's velocity |
| $\mathbf e$ | hand error | the arrow from where the hand is to where it should be |
| $J^\top$ | transpose rule | push each joint in proportion to how much it helps |
| $J^\top(JJ^\top)^{-1}$ | pseudo-inverse | the smallest joint motion that exactly produces $\mathbf e$ (if possible) |
| $\lambda$ | damping | trades a little accuracy for not going wild near singularities |
| $\det(JJ^\top)$ | manipulability | how freely the hand can move; shrinks to zero at a singularity |

</div>

## See it

<div class="kb-widget" data-widget="jacobian-ik"></div>

## Worked example

Two links of length 1, $\theta_1 = 0$, $\theta_2 = 90°$: joints at $(0,0)$ and $(1,0)$, hand at $(1,1)$.
Columns: $J_1 = (-(1-0), 1-0) = (-1, 1)$, $J_2 = (-(1-0), 1-1) = (-1, 0)$. $\det J = 0\cdot(-1) - (1)(-1) = 1 \ne 0$: not singular.
Stretch the arm straight ($\theta_2 = 0$): hand at $(2, 0)$, $J_1 = (0, 2)$, $J_2 = (0, 1)$, both vertical, $\det J = 0$: the hand cannot move along $x$.

## Try it yourself

1. Put the target outside the reach circle. Watch the ellipse flatten as the arm stretches. Which update rule behaves worst?
2. Use 8 links. Many joint solutions exist (redundancy). Which one does the pseudo-inverse pick, and why?
3. Set damping $\lambda = 1$. It converges more slowly but more calmly. Why?
4. Show that the transpose rule always moves the hand "downhill": $\mathbf e^\top J J^\top \mathbf e \ge 0$.

## Key takeaways

- The Jacobian maps joint velocities to end-effector velocities, $\dot{\mathbf p} = J\dot{\mathbf q}$.
- Iterative IK repeatedly solves $J\Delta\mathbf q \approx \mathbf e$; damped least squares is the robust default.
- Singularities are where $J$ loses rank; manipulability measures how close you are.
- $J^\top$ also maps hand forces to joint torques, which is the basis of force control.

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/ArmNavigation/n_joint_arm_to_point_control">PythonRobotics · ArmNavigation/n_joint_arm_to_point_control</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
