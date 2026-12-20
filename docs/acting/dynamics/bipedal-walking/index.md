---
id: bipedal-walking
title: "Bipedal walking with the inverted pendulum"
summary: "Model a walking robot as a point mass on a telescoping leg kept at constant height: the linear inverted pendulum. Its simple exponential motion tells you where to put each foot, and the capture point tells you where to step to stop."
difficulty: intermediate
status: draft
prerequisites: ["differential-equations"]
also_in: []
tags: [dynamics, legged, bipedal, lipm, capture-point, zmp, pythonrobotics]
resources: []
added: 2026-12-20
---

# Bipedal walking with the inverted pendulum

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Differential equations](../../../foundations/mathematics/differential-equations/index.md)</p>

<!-- /kb:meta -->

## The idea

Walking is controlled falling. With one foot on the ground, your body is an upside-down pendulum pivoting
over that foot, tipping forward. Before you fall, you put the other foot down ahead, and the next pendulum
catches you.

The **linear inverted pendulum model (LIPM)** makes this precise: treat the robot as a point mass (the centre
of mass, CoM) on a massless leg that changes length to keep the CoM at a **constant height** $z_c$. Then the
horizontal motion becomes a simple linear equation with exponential solutions. Two consequences:

- Given a footstep plan, you can compute the CoM trajectory in closed form, and vice versa choose footsteps for a desired walk.
- The **capture point** $\xi = x + T_c\dot x$ is where you must step to come to a stop. After a push, stepping
  relative to the capture point is how humanoids keep their balance.

## The equation

With the stance foot at $p$ and $T_c = \sqrt{z_c / g}$:

$$
\ddot x = \frac{g}{z_c}\,(x - p),\qquad
x(t) = p + (x_0 - p)\cosh\frac{t}{T_c} + T_c\,\dot x_0 \sinh\frac{t}{T_c}
$$

$$
\xi = x + T_c\,\dot x \qquad (\text{capture point}),\qquad
p_\text{next} = \xi - \left(T_c\,\dot x_\text{nom} - \tfrac{s}{2}\right)\ \text{(step relative to the capture point)}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $x$ | CoM position | where the body is, horizontally |
| $p$ | stance foot | the pivot point on the ground |
| $g / z_c$ | pendulum constant | how quickly you tip: lower body, faster fall |
| $T_c$ | time constant | about 0.29 s for $z_c = 0.8$ m; the natural timescale of balance |
| $\cosh, \sinh$ | exponential growth | once past the foot, the body speeds up away from it exponentially |
| $\xi$ | capture point | step exactly here and you will stop over your foot |
| $s$ | step length | distance between footprints |

</div>

## See it

The stick figure walks with periodic steps. Give it a push at step 4, with and without capture-point foot placement.

<div class="kb-widget" data-widget="lipm-walk"></div>

## Worked example

$z_c = 0.8$ m → $T_c = \sqrt{0.8 / 9.81} = 0.286$ s. CoM 0.1 m behind the foot moving forward at 0.5 m/s:
$\xi = -0.1 + 0.286 \times 0.5 = 0.043$ m, just ahead of the foot. The CoM will roll over the foot and keep going;
to stop you would need to step 4.3 cm ahead. If $\xi$ were exactly 0 the CoM would come to rest balanced on the foot.

## Try it yourself

1. Lower the CoM height. Does the walk get faster or slower for the same step time? Why ($T_c$)?
2. Push the robot with foot re-placement off. How many steps until it falls?
3. Turn re-placement on and push harder. What is the biggest push it survives?
4. Real robots use the zero-moment point (ZMP), the point where the ground reaction acts. For the LIPM, show the ZMP is just $p$.

## Key takeaways

- The LIPM keeps the CoM at constant height, so its horizontal motion is linear and exponential.
- Footstep positions and CoM motion are tied together in closed form.
- The capture point says where to step to stop, which is key for push recovery.
- Full humanoids add the ZMP, swing-leg dynamics and whole-body control on top.

<p class="kb-credit">Based on <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Bipedal/bipedal_planner">PythonRobotics · Bipedal/bipedal_planner</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation with an added capture-point step adjustment.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
