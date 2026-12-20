---
id: lqr
title: "LQR"
summary: "The linear quadratic regulator picks the feedback gains that best trade off state error against control effort, by solving one Riccati equation. It balances an inverted pendulum and steers cars along paths."
difficulty: intermediate
status: draft
prerequisites: ["state-space-models", "linear-algebra-essentials"]
also_in: []
tags: [control, optimal-control, lqr, riccati, inverted-pendulum, pythonrobotics]
resources: []
added: 2026-12-20
---

# LQR

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** <span class="kb-missing" title="not written yet">state space models</span>, [Linear algebra essentials](../../../foundations/mathematics/linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Model predictive control](../model-predictive-control/index.md)</p>

<!-- /kb:meta -->

## The idea

Balancing a broom on your palm: if it tilts right, move your hand right, more if it's tilting fast, and keep an
eye on where your hand has wandered. That's state feedback, $u = -K\mathbf x$: every state variable gets a gain.

How do you choose $K$? [PID](../pid-control/index.md) tuning by hand gets painful with four states. LQR turns
it into a question of priorities: **how much do I hate error in each state ($Q$), and how much do I hate using
force ($R$)?** Given a linear model and those weights, there is one best $K$, found by solving the
**Riccati equation**. No trial and error, and the closed loop is guaranteed stable (for a controllable system).

PythonRobotics uses LQR to balance a cart-pole, to steer a car along a path (with an error model for
lateral offset and heading), to control speed and steering together, and even as a planner that drives a
linear system to a goal.

## The equation

Discrete system $\mathbf x_{k+1} = A\mathbf x_k + B\mathbf u_k$. Minimise

$$
J = \sum_{k=0}^{\infty} \mathbf x_k^\top Q\,\mathbf x_k + \mathbf u_k^\top R\,\mathbf u_k
$$

The optimal control is $\mathbf u_k = -K\mathbf x_k$ with

$$
P = Q + A^\top P A - A^\top P B\,(R + B^\top P B)^{-1} B^\top P A,\qquad
K = (R + B^\top P B)^{-1} B^\top P A
$$

Cart-pole, linearised about upright ($\mathbf x = [x, \dot x, \theta, \dot\theta]$, cart mass $M$, pole mass $m$ at length $l$):

$$
\ddot x \approx \frac{u - m g\,\theta}{M},\qquad \ddot\theta \approx \frac{(M + m)\,g\,\theta - u}{M l}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf x$ | state | cart position and speed, pole angle and spin rate |
| $\mathbf u$ | input | the force on the cart |
| $Q$ | state weight | how much each kind of error hurts; big on angle means "never let the pole lean" |
| $R$ | input weight | how expensive force is; big means gentle, small means aggressive |
| $P$ | cost-to-go matrix | how much future cost a given state will cause, under the best controller |
| $K$ | optimal gain | four numbers: how hard to push per metre, per m/s, per radian, per rad/s |

</div>

## See it

The simulation uses the full nonlinear cart-pole; the gains come from the linear model. Change the weights and
watch the gains (readout) and behaviour change. "Push" kicks the pole.

<div class="kb-widget" data-widget="cartpole-lqr"></div>

LQR also works as a **planner**: simulate the closed loop from start to goal and keep the path it drives.
PythonRobotics' LQR planner does exactly that, and LQR-RRT\* uses it to connect tree nodes; try the "LQR-RRT\*"
mode in the [RRT lesson](../../../thinking/motion-planning/rrt/index.md#see-it).

## Worked example

Scalar system $x_{k+1} = x_k + u_k$ ($A = B = 1$) with $Q = 1$, $R = 1$. The Riccati equation becomes
$P = 1 + P - P^2/(1 + P)$, so $P^2 = 1 + P$ and $P = (1 + \sqrt5)/2 = 1.618$. Then $K = P/(1 + P) = 0.618$: each step,
remove 62 % of the error. With $R = 0.01$, $P \approx 1.01$ and $K \approx 0.99$: almost deadbeat, because force is cheap.

## Try it yourself

1. Raise the angle weight to 500. What happens to the gains and the cart's motion?
2. Raise $R$ to 10. The controller gets lazy. Does it still balance from a 10° start?
3. Lower the force limit to 3 N and push. LQR doesn't know about limits; see what clipping does. ([MPC](../model-predictive-control/index.md) does.)
4. Why does the cart first move *away* from where it ends up? (Look at the sign of the position gain.)

## Key takeaways

- LQR gives the optimal linear state feedback for a quadratic cost on state and input.
- You tune priorities ($Q$, $R$), not gains directly; the Riccati equation does the rest.
- It needs a linear(ised) model and the full state (in practice from an estimator, giving LQG).
- It ignores input and state limits; MPC adds them.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/InvertedPendulum">InvertedPendulum/inverted_pendulum_lqr_control</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/lqr_steer_control">lqr_steer_control</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/lqr_speed_steer_control">lqr_speed_steer_control</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/LQRPlanner">LQRPlanner</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Underactuated Robotics](https://underactuated.csail.mit.edu/) <span class="kb-summary">· Russ Tedrake, MIT · book · free</span><br><span class="kb-summary">Dynamics, optimal control and learning for robots, with live simulations.</span>
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
