---
id: dynamic-movement-primitives
title: "Dynamic movement primitives"
summary: "Learn a motion from one demonstration and replay it toward a new goal or at a new speed: a spring that is guaranteed to reach the goal, plus a learned push that fades out and carries the shape."
difficulty: intermediate
status: draft
prerequisites: ["imitation-learning", "differential-equations"]
also_in: ["acting", "intelligence"]
tags: [learning-from-demonstration, dmp, imitation, trajectory, pythonrobotics]
resources: []
added: 2026-12-20
---

# Dynamic movement primitives

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** <span class="kb-missing" title="not written yet">imitation learning</span>, [Differential equations](../../../foundations/mathematics/differential-equations/index.md) &nbsp;·&nbsp; **Also in:** [Acting](../../../acting/index.md), [Intelligence](../../../intelligence/index.md)</p>

<!-- /kb:meta -->

## The idea

Show a robot arm once how to draw a swoosh, then ask it to draw the same swoosh ending somewhere else, or
twice as slowly. Recording and replaying the points can't do that. A **dynamic movement primitive** (DMP) can.

Each joint (or each coordinate) is a **spring and damper** pulled toward the goal. On its own that gives a
dull, straight approach, but it is guaranteed to arrive. On top, add a **forcing term** $f$ that pushes the
spring around to make the shape. The forcing term depends on a **phase** $s$ that decays from 1 to 0, so the
push fades and the spring always wins at the end.

Learning is one line of regression: from the demonstration, compute the push that *would* have produced it,
and fit it with a weighted sum of bumps (radial basis functions). Change the goal: the shape stretches.
Change $\tau$: it plays slower or faster. Shove it mid-motion: it recovers, because it is a dynamical system, not a recording.

## The equation

$$
\tau\,\dot z = \alpha_z\big(\beta_z (g - y) - z\big) + f(s)\,(g - y_0),\qquad
\tau\,\dot y = z,\qquad
\tau\,\dot s = -\alpha_s\, s
$$

$$
f(s) = \frac{\sum_i \psi_i(s)\, w_i}{\sum_i \psi_i(s)}\; s,\qquad
\psi_i(s) = \exp\!\big(-h_i (s - c_i)^2\big)
$$

Learning: $f_\text{target}(t) = \dfrac{\tau^2 \ddot y_\text{demo} - \alpha_z(\beta_z(g - y_\text{demo}) - \tau \dot y_\text{demo})}{g - y_0}$, then $w_i = \dfrac{\sum_t s\,\psi_i\, f_\text{target}}{\sum_t s^2\,\psi_i}$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $y,\ z$ | position and scaled velocity | where this coordinate is, and how fast it moves |
| $\alpha_z(\beta_z(g - y) - z)$ | spring-damper | pulls toward the goal $g$ without overshooting (critically damped when $\beta_z = \alpha_z/4$) |
| $f(s)$ | forcing term | the learned "style" push that bends the motion into the demonstrated shape |
| $(g - y_0)$ | scaling | stretches the push when start and goal are further apart |
| $s$ | phase | a clock running from 1 to 0; replaces time so the motion can be sped up or slowed down |
| $\psi_i,\ w_i$ | basis functions and weights | bumps spread along the phase; the weights are what gets learned |
| $\tau$ | time constant | bigger is slower |

</div>

## See it

Drag the red goal. Increase $\tau$ to slow down; give it a push mid-motion. The inset shows the forcing terms fading to zero.

<div class="kb-widget" data-widget="dmp"></div>

## Worked example

With $\alpha_z = 25$, $\beta_z = \alpha_z/4 = 6.25$ and $\tau = 1$, the spring alone obeys
$\ddot y = 156.25\,(g - y) - 25\,\dot y$. Its characteristic equation $\lambda^2 + 25\lambda + 156.25 = (\lambda + 12.5)^2 = 0$ has a
double root, so it is critically damped and settles in about $4/12.5 = 0.3$ s with no overshoot. All the interesting shape comes from $f$.

## Try it yourself

1. Use 2 basis functions. How much of the demonstrated shape survives? What about 50?
2. Drag the goal to the other side of the start. What happens to the shape, and why (look at $g - y_0$)?
3. Push it at $t = 0.4$ s. Does it still end at the goal?
4. Why does the phase variable $s$ let you change the speed without relearning anything?

## Key takeaways

- A DMP is a stable spring-damper toward the goal plus a learned, fading forcing term.
- Learning the forcing term from one demonstration is a linear regression.
- Goal and speed can change at run time; perturbations are rejected naturally.
- DMPs are a classic building block of learning from demonstration, alongside newer imitation learning methods.

<p class="kb-credit">Algorithm adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DynamicMovementPrimitives">PythonRobotics · PathPlanning/DynamicMovementPrimitives</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
