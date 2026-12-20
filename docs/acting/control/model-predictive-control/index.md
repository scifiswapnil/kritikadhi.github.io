---
id: model-predictive-control
title: "Model predictive control"
summary: "At every step, predict the next few seconds with a model, optimise the whole input sequence subject to limits, apply only the first input, and repeat. MPC handles constraints that LQR and PID simply ignore."
difficulty: advanced
status: draft
prerequisites: ["lqr", "optimization-basics"]
also_in: []
tags: [control, mpc, optimisation, constraints, receding-horizon, nmpc, pythonrobotics]
resources: []
added: 2026-12-20
---

# Model predictive control

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [LQR](../lqr/index.md), [Optimization basics](../../../foundations/mathematics/optimization-basics/index.md) &nbsp;·&nbsp; **Leads to:** [Rocket landing with trajectory optimisation](../rocket-powered-landing/index.md)</p>

<!-- /kb:meta -->

## The idea

A chess player thinks a few moves ahead, picks the best line, makes *one* move, then thinks again after the
opponent replies. **Model predictive control (MPC)** does the same:

1. Measure the current state.
2. Use the model to predict the next $N$ steps for a candidate input sequence.
3. Optimise that sequence: minimise error and effort, **subject to limits** (max force, max steering, lane boundaries).
4. Apply only the first input. Throw the rest away. Repeat next step (the *receding horizon*).

Because limits are part of the optimisation, MPC *plans* around them: it starts pushing earlier, or swings the
cart further, instead of hitting the limit and hoping. That's why it is everywhere from chemical plants to
self-driving cars and legged robots.

For linear models with quadratic costs, each step is a small **quadratic program (QP)**. For nonlinear
models you get **nonlinear MPC**; PythonRobotics shows a fast NMPC solver (C/GMRES, continuation with
GMRES) that tracks the optimum over time instead of re-solving from scratch, and a linearised MPC that
controls a car's speed and steering together.

## The equation

$$
\min_{\mathbf u_0, \dots, \mathbf u_{N-1}} \ \sum_{k=1}^{N} \mathbf x_k^\top Q\,\mathbf x_k + \sum_{k=0}^{N-1} \mathbf u_k^\top R\,\mathbf u_k
\quad \text{s.t.} \quad
\mathbf x_{k+1} = A\mathbf x_k + B\mathbf u_k,\quad \mathbf x_0 = \mathbf x(t),\quad \lvert \mathbf u_k \rvert \le u_{\max}
$$

Stacking the predictions, $\mathbf X = \Phi\,\mathbf x_0 + \Gamma\,\mathbf U$, gives a QP in $\mathbf U$ alone:

$$
\min_{\lvert \mathbf U\rvert \le u_{\max}} \ \tfrac12\,\mathbf U^\top H\,\mathbf U + \mathbf f^\top \mathbf U,\qquad
H = \Gamma^\top \bar Q\,\Gamma + \bar R,\quad \mathbf f = \Gamma^\top \bar Q\,\Phi\,\mathbf x_0
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $N$ | horizon | how many steps ahead we look |
| $\mathbf x_k$ | predicted state | where the model says we'll be after $k$ steps |
| $\mathbf u_k$ | planned input | the whole sequence of pushes we're considering |
| $\lvert \mathbf u_k \rvert \le u_{\max}$ | constraint | the motor can only push so hard; the optimiser knows this |
| $\Phi,\ \Gamma$ | prediction matrices | how the start state and each future input affect each future state |
| $H,\ \mathbf f$ | QP data | the cost written as a bowl in terms of the inputs alone |
| receding horizon | re-planning | use only $\mathbf u_0$, then solve again with the new measurement |

</div>

## See it

The same cart-pole as the [LQR](../lqr/index.md) lesson, now with a tight force limit. The green dashed line is
MPC's predicted pole angle over its horizon. Switch to "LQR with clipping" to compare.

<div class="kb-widget" data-widget="cartpole-mpc"></div>

**MPC on a car.** "Path tracking MPC" follows a course with a kinematic bicycle model, re-linearised along its
own prediction three times per step, with acceleration, steering and steering-rate limits (red dots are the
predicted horizon). "Nonlinear MPC, growing horizon" drives a robot to a goal pose the way C/GMRES does: the
horizon grows from zero as $T(t) = T_f(1 - e^{-\alpha t})$, and the input plan is *updated once* per control step
from the previous one instead of being solved from scratch.

<div class="kb-widget" data-widget="car-mpc"></div>

## Worked example

Scalar $x_{k+1} = x_k + u_k$, $x_0 = 5$, $N = 2$, $Q = 1$, $R = 0$, $\lvert u\rvert \le 2$. Unconstrained, $u_0 = -5$ reaches 0 in one step.
With the limit, the best is $u_0 = -2$ ($x_1 = 3$), $u_1 = -2$ ($x_2 = 1$), cost $9 + 1 = 10$. Apply $u_0 = -2$, measure $x_1 = 3$, solve again.
Clipping the unconstrained answer happens to give the same first move here; on unstable systems like the cart-pole it doesn't, which is exactly what the demo shows.

## Try it yourself

1. With a 4 N limit and a 15° start, compare MPC and clipped LQR. Why does clipping fail?
2. Shorten the horizon to 5 steps. Does MPC still save the pole? What does a short horizon miss?
3. Lengthen it to 60. Is the behaviour much better than 30? (The computation is 4× bigger.)
4. Add a constraint on cart position (on paper). Where does it go in the QP?

## Key takeaways

- MPC solves a finite-horizon optimal control problem at every step and applies the first input.
- Constraints on inputs and states are handled explicitly, which is its main advantage.
- Linear MPC is a QP per step; nonlinear MPC needs faster tricks (warm starts, continuation, real-time iterations).
- Horizon length trades foresight against computation.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/InvertedPendulum">InvertedPendulum/inverted_pendulum_mpc_control</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/model_predictive_speed_and_steer_control">model_predictive_speed_and_steer_control</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/cgmres_nmpc">cgmres_nmpc</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation with a projected-gradient QP solver.</p>

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Underactuated Robotics](https://underactuated.csail.mit.edu/) <span class="kb-summary">· Russ Tedrake, MIT · book · free</span><br><span class="kb-summary">Dynamics, optimal control and learning for robots, with live simulations.</span>
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
