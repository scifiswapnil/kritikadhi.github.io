---
id: inverse-kinematics
title: "Inverse kinematics"
summary: "Given where the hand should be, find the joint angles. For a two-link arm there is a neat closed form with two answers (elbow up and elbow down), or none if the target is out of reach."
difficulty: intermediate
status: draft
prerequisites: ["forward-kinematics"]
also_in: []
tags: [kinematics, arm, inverse-kinematics, law-of-cosines, pythonrobotics]
resources: []
added: 2026-12-20
---

# Inverse kinematics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Forward kinematics](../forward-kinematics/index.md) &nbsp;·&nbsp; **Leads to:** [Jacobians](../jacobians/index.md)</p>

<!-- /kb:meta -->

## The idea

You want to pick up a cup. You know where the cup is; your brain works out the shoulder and elbow angles.
That is inverse kinematics (IK): from a desired hand position back to joint angles.

[Forward kinematics](../forward-kinematics/index.md) always has one answer. IK can have:

- **two** answers (reach a point with your elbow up or elbow down),
- **infinitely many** (a redundant arm with more joints than needed),
- or **none** (the cup is out of reach).

For a two-link planar arm the answer comes from the triangle formed by the shoulder, elbow and target:
the **law of cosines** gives the elbow angle, then a little trigonometry gives the shoulder. Bigger arms use
geometric decomposition (a spherical wrist splits position from orientation) or numerical methods with
[Jacobians](../jacobians/index.md).

Once you have target angles, joints are driven there by a controller; the demo uses simple proportional
control, $\dot\theta = K_p(\theta^* - \theta)$.

## The equation

For links $l_1, l_2$ and target $(x, y)$:

$$
\cos\theta_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2\,l_1 l_2},\qquad
\theta_2 = \pm\arccos(\cos\theta_2)
$$

$$
\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}\big(l_2 \sin\theta_2,\ l_1 + l_2\cos\theta_2\big)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $x^2 + y^2$ | squared reach | how far the target is from the shoulder, squared |
| $\cos\theta_2$ | law of cosines | how much the elbow must bend so the two links span exactly that distance |
| $\pm$ | two solutions | elbow down ($+$) or elbow up ($-$); both reach the same point |
| $\operatorname{atan2}(y, x)$ | direction to target | point the shoulder at the target... |
| $\operatorname{atan2}(l_2\sin\theta_2, \dots)$ | correction | ...then turn back by the angle the bent elbow adds |
| $\lvert\cos\theta_2\rvert > 1$ | unreachable | no triangle exists: too far or too close |

</div>

## See it

Click to move the target. The dashed arm is the other elbow solution; the shaded ring is everything the hand can reach.

<div class="kb-widget" data-widget="ik-2link"></div>

## Worked example

$l_1 = l_2 = 1$, target $(1, 1)$. $\cos\theta_2 = (2 - 2)/2 = 0$, so $\theta_2 = \pm 90°$. For $+90°$:
$\theta_1 = 45° - \operatorname{atan2}(1, 1) = 45° - 45° = 0°$. Check with FK: elbow at $(1, 0)$, hand at $(1, 0) + (\cos 90°, \sin 90°) = (1, 1)$. ✓
For $-90°$: $\theta_1 = 45° + 45° = 90°$, elbow at $(0, 1)$, hand at $(1, 1)$. ✓

## Try it yourself

1. Drag the target to the outer edge of the ring. What happens to the two solutions?
2. Set $l_1 \ne l_2$. Why does a hole appear in the middle of the workspace?
3. Switch between elbow up and down. Which path does the hand take while the joints move? Why is it curved?
4. Derive $\theta_1$ yourself by drawing the triangle and using $\operatorname{atan2}$.

## Key takeaways

- IK maps a desired pose to joint values; it may have several, infinitely many, or no solutions.
- A 2-link arm has a closed form from the law of cosines, with elbow-up and elbow-down branches.
- Workspace limits show up as $\lvert\cos\theta_2\rvert > 1$.
- General arms use decomposition or iterative [Jacobian](../jacobians/index.md) methods.

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/ArmNavigation/two_joint_arm_to_point_control">PythonRobotics · ArmNavigation/two_joint_arm_to_point_control</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
