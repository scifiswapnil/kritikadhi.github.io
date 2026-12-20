---
id: bicycle-model
title: "Bicycle model"
summary: "Squash a four-wheeled car into a bicycle with one front and one rear wheel. Three lines of equations then predict how steering and speed move the car, which is all most planners and controllers need."
difficulty: beginner
status: draft
prerequisites: ["mobile-robot-kinematics", "differential-equations"]
also_in: []
tags: [vehicle, kinematics, ackermann, steering, bicycle-model, pythonrobotics]
resources: []
added: 2026-12-20
---

# Bicycle model

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Mobile robot kinematics](../../kinematics/mobile-robot-kinematics/index.md), [Differential equations](../../../foundations/mathematics/differential-equations/index.md) &nbsp;·&nbsp; **Leads to:** [Path tracking](../../control/path-tracking/index.md), [Hybrid A* and state lattices](../../../thinking/motion-planning/hybrid-a-star/index.md)</p>

<!-- /kb:meta -->

## The idea

A car has four wheels, but at low speed (no skidding) the two wheels on each axle do nearly the same thing.
Merge each pair into one wheel on the centre line and you have a **bicycle**: a rear wheel that always
rolls straight, and a front wheel steered by angle $\delta$.

Neither wheel can slide sideways, so both must roll around the same point: the **instantaneous centre of
rotation (ICR)**. Draw a line through the rear axle and another perpendicular to the front wheel: they meet at
the ICR. The car turns around it with radius $R = L / \tan\delta$. (Real cars use *Ackermann* steering so the
two front wheels each point at that same centre.)

Which point you track matters. At the **rear axle**, velocity points straight along the car. At the **centre
of gravity**, the body also slips sideways by an angle $\beta$, which matters for dynamics.

## The equation

Rear-axle reference, wheelbase $L$, speed $v$, steering $\delta$:

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta = \frac{v}{L}\tan\delta,\qquad R = \frac{L}{\tan\delta}
$$

Centre-of-gravity reference, with the centre of gravity a distance $l_r$ ahead of the rear axle:

$$
\beta = \arctan\!\left(\frac{l_r \tan\delta}{L}\right),\qquad
\dot x = v\cos(\theta + \beta),\quad \dot y = v\sin(\theta + \beta),\quad \dot\theta = \frac{v\cos\beta}{L}\tan\delta
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $(x, y, \theta)$ | pose | where the reference point is and which way the car points |
| $\delta$ | steering angle | how far the front wheel is turned |
| $L$ | wheelbase | distance between the axles; longer cars turn wider |
| $\tan\delta / L$ | curvature | one over the turning radius |
| ICR | instantaneous centre of rotation | the point the whole car is circling right now |
| $\beta$ | body slip angle | at the centre of gravity, the car moves slightly sideways relative to where it points |

</div>

## See it

The red dot is the ICR; the dotted red circle is the path the rear axle follows. The orange arrow is the
velocity at the centre of gravity.

<div class="kb-widget" data-widget="bicycle-model"></div>

## Worked example

$L = 2.7$ m, $\delta = 20°$: $\tan 20° = 0.364$, so $R = 7.42$ m. At $v = 4$ m/s the yaw rate is $4 \times 0.364 / 2.7 = 0.54$ rad/s
$= 30.9$°/s, and a full circle takes $2\pi R / v = 11.7$ s. With $l_r = 1.3$ m, $\beta = \arctan(1.3 \times 0.364 / 2.7) = 9.9°$.

## Try it yourself

1. Double the wheelbase. What happens to the turning radius at the same steering angle?
2. Set negative speed (reverse). Which way does the car turn for positive steering?
3. Move $l_r$ from 0 to $L$. When is $\beta$ zero, and when is it largest?
4. At high speed tyres slip and this model breaks. What extra state would a *dynamic* bicycle model need?

## Key takeaways

- The kinematic bicycle model treats each axle as one wheel; no-slip rolling defines an ICR.
- $\dot\theta = v\tan\delta / L$, and the turning radius is $L / \tan\delta$.
- Choose the reference point deliberately: rear axle (no slip angle) or centre of gravity (slip angle $\beta$).
- It underlies [Hybrid A\*](../../../thinking/motion-planning/hybrid-a-star/index.md), [path tracking](../../control/path-tracking/index.md) and [MPC](../../control/model-predictive-control/index.md) for cars.

<p class="kb-credit">Based on the steering motion model notes in <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/docs/modules/12_appendix">PythonRobotics · appendix</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
