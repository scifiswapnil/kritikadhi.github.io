---
id: differential-equations
title: "Differential equations"
summary: "Equations that describe how things change: first and second order systems, state-space form, stability from eigenvalues, discretisation, and the numerical solvers (Euler, RK4) that every simulator, filter and controller runs underneath."
difficulty: intermediate
status: draft
order: 5
prerequisites: ["calculus-essentials", "linear-algebra-essentials"]
also_in: []
tags: [ode, differential equation, time constant, natural frequency, damping ratio, state space, equilibrium, stability, matrix exponential, discretization, euler method, runge kutta, phase portrait, stiffness]
resources: [mit-1803, feedback-systems, underactuated]
added: 2026-12-20
---

# Differential equations

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Calculus essentials](../calculus-essentials/index.md), [Linear algebra essentials](../linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Simulation](../../robot-software/simulation/index.md), [Fourier and filtering](../fourier-and-filtering/index.md), [Bicycle model](../../../acting/dynamics/bicycle-model/index.md), [PID control](../../../acting/control/pid-control/index.md), [Bipedal walking with the inverted pendulum](../../../acting/dynamics/bipedal-walking/index.md), [Dynamic movement primitives](../../../thinking/robot-learning/dynamic-movement-primitives/index.md)</p>

<!-- /kb:meta -->

## The idea

Physics rarely tells you where something *will be*. It tells you how fast it is changing right now: a force
sets the acceleration, a voltage sets how fast a capacitor charges, a steering angle sets how fast the heading
turns. An equation that relates a quantity to its own rate of change is a **differential equation**, and
solving it means rolling the present forward into the future.

Every robot model on this site is one: the [bicycle model](../../../acting/dynamics/bicycle-model/index.md),
[quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md), the
[inverted pendulum](../../../acting/dynamics/bipedal-walking/index.md) of a walking robot, the spring that pulls a
[movement primitive](../../../thinking/robot-learning/dynamic-movement-primitives/index.md) to its goal. Filters
use them to predict, controllers to plan, simulators to pretend. This page covers the handful of patterns
that explain almost all of them, and how a computer actually solves them.

| Part | You will be able to… |
|---|---|
| [1. What a differential equation is](#1-what-a-differential-equation-is) | read order, linearity and initial conditions |
| [2. First order](#2-first-order-systems-and-the-time-constant) | solve exponential decay and read a time constant |
| [3. Second order](#3-second-order-systems-springs-and-damping) | read natural frequency and damping ratio |
| [4. State-space form](#4-state-space-form) | turn any model into $\dot{\mathbf x} = f(\mathbf x, \mathbf u)$ |
| [5. Equilibria and stability](#5-equilibria-linearisation-and-stability) | linearise and judge stability from eigenvalues |
| [6. Exact solution of linear systems](#6-the-matrix-exponential-and-discretisation) | use the matrix exponential and discretise for a computer |
| [7. Numerical solvers](#7-numerical-solvers) | choose Euler, semi-implicit Euler or RK4, and a step size |
| [8. Beyond ODEs](#8-beyond-odes) | know what Laplace transforms and PDEs add |
| [9. On the robot](#9-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. What a differential equation is

An **ordinary differential equation** (ODE) relates an unknown function of time to its derivatives:

$$
\dot x = -2x, \qquad m\ddot x + c\dot x + kx = F(t), \qquad \ddot\theta = -\frac gL\sin\theta
$$

- **Order** is the highest derivative: 1, 2 and 2 above.
- **Linear** if $x$ and its derivatives appear only to the first power, not inside $\sin$ or multiplied
  together. The pendulum is nonlinear; for small angles $\sin\theta\approx\theta$ makes it linear.
- **Time-invariant** if the coefficients do not change with time.
- **Initial conditions** pick one solution out of a family. A second-order ODE needs two (position and velocity),
  an $n$th-order one needs $n$. "Where is it and how fast is it going?" is the whole state.

## 2. First-order systems and the time constant

The simplest and most common:

$$
\dot x = -\frac{1}{\tau}\,x + \frac{1}{\tau}\,u \qquad\Longrightarrow\qquad x(t) = u + (x_0 - u)\,e^{-t/\tau} \text{ for constant } u
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\tau$ | time constant [s] | how sluggish the system is: after $\tau$ it has covered 63% of the way, after $3\tau$ 95%, after $5\tau$ 99% |
| $u$ | input, the target it settles to | where it would end up if you waited forever |
| $e^{-t/\tau}$ | exponential decay | the gap shrinks by the same fraction every second |

</div>

This is a capacitor charging through a resistor ($\tau = RC$, [Circuit basics](../../electronics-and-embedded/circuit-basics/index.md)),
a motor's speed approaching its no-load value, a thermistor warming to the air temperature
([Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md)), and the
first-order low-pass filter that smooths a noisy signal ([Fourier and filtering](../fourier-and-filtering/index.md)).
A negative $1/\tau$ (a positive coefficient on $x$) means exponential *growth*: unstable.

## 3. Second-order systems: springs and damping

A mass on a spring with a damper, or anything that can overshoot:

$$
\ddot x + 2\zeta\omega_n\,\dot x + \omega_n^2\,x = \omega_n^2\,u
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\omega_n = \sqrt{k/m}$ | natural frequency [rad/s] | how fast it would ring with no damping |
| $\zeta = \frac{c}{2\sqrt{km}}$ | damping ratio | how quickly the ringing dies |
| $\zeta < 1$ | underdamped | overshoots and oscillates, decaying |
| $\zeta = 1$ | critically damped | fastest return with no overshoot |
| $\zeta > 1$ | overdamped | slow, creeping, no overshoot |

</div>

The solution of the underdamped case is a decaying sine, $e^{-\zeta\omega_n t}\cos(\omega_d t)$ with
$\omega_d = \omega_n\sqrt{1-\zeta^2}$. Overshoot depends only on $\zeta$ (about 16% at $\zeta = 0.5$, 5% at
0.7), and settling time is about $4/(\zeta\omega_n)$. These numbers are the vocabulary of controller tuning:
a well-tuned [PID](../../../acting/control/pid-control/index.md) loop usually behaves like a second-order system
with $\zeta$ around 0.7. [Dynamic movement primitives](../../../thinking/robot-learning/dynamic-movement-primitives/index.md)
deliberately use a critically damped spring so the arm glides to the goal without overshoot.

## 4. State-space form

Any ODE of any order can be rewritten as a set of **first-order** equations by naming each derivative a
state. For the spring, let $\mathbf x = [x,\ \dot x]^\top$:

$$
\dot{\mathbf x} = \begin{bmatrix} \dot x \\ \ddot x \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ -\omega_n^2 & -2\zeta\omega_n \end{bmatrix}\mathbf x + \begin{bmatrix} 0 \\ \omega_n^2 \end{bmatrix}u
$$

In general:

$$
\dot{\mathbf x} = f(\mathbf x, \mathbf u) \quad\text{(nonlinear)}, \qquad \dot{\mathbf x} = A\mathbf x + B\mathbf u,\ \ \mathbf y = C\mathbf x + D\mathbf u \quad\text{(linear)}
$$

This one shape is what every tool expects: simulators integrate $f$, the Kalman filter predicts with it,
[LQR](../../../acting/control/lqr/index.md) and [MPC](../../../acting/control/model-predictive-control/index.md)
optimise over it. For example the unicycle robot is
$\dot x = v\cos\theta,\ \dot y = v\sin\theta,\ \dot\theta = \omega$, with state $(x, y, \theta)$ and input $(v, \omega)$
([Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md)).

## 5. Equilibria, linearisation and stability

An **equilibrium** is a state where nothing changes: $f(\mathbf x^*, \mathbf u^*) = \mathbf 0$. A pendulum has two,
hanging down and balanced straight up. Near an equilibrium, linearise with the Jacobians
([Calculus, part 5](../calculus-essentials/index.md#5-taylor-series-and-linearisation)):

$$
\delta\dot{\mathbf x} \approx A\,\delta\mathbf x + B\,\delta\mathbf u, \qquad A = \left.\frac{\partial f}{\partial\mathbf x}\right|_{*},\ B = \left.\frac{\partial f}{\partial\mathbf u}\right|_{*}
$$

The **eigenvalues** of $A$ decide what happens to small disturbances
([Linear algebra, part 5](../linear-algebra-essentials/index.md#5-eigenvalues-and-eigenvectors)):

| Eigenvalues of $A$ | Behaviour |
|---|---|
| all real parts $< 0$ | stable: disturbances die out (pendulum hanging down, with friction) |
| any real part $> 0$ | unstable: disturbances grow (pendulum balanced up, a cart-pole, a walking robot's centre of mass) |
| imaginary parts $\ne 0$ | oscillation, at frequency equal to the imaginary part |
| real part $= 0$ | marginal: rings forever (an ideal undamped spring) |

Controllers exist to move unstable eigenvalues into the left half of the plane. The
[inverted pendulum](../../../acting/dynamics/bipedal-walking/index.md) model of walking has one eigenvalue at
$+\sqrt{g/z}$, which is why a biped is always falling and must keep placing its feet.

A **phase portrait** plots velocity against position. Each solution is a curve; stable equilibria attract
curves, unstable ones repel them, and an undamped oscillator traces closed loops. The right panel of the
widget below is one.

## 6. The matrix exponential and discretisation

For a linear system with constant input over a step, the exact solution is

$$
\mathbf x(t) = e^{At}\mathbf x_0 + \int_0^t e^{A(t-s)}B\,\mathbf u(s)\,ds, \qquad e^{At} = I + At + \frac{(At)^2}{2!} + \cdots
$$

A computer samples every $\Delta t$, so we want $\mathbf x_{k+1}$ from $\mathbf x_k$. Holding $\mathbf u$ constant
over the step (zero-order hold) gives the **discrete-time model**:

$$
\mathbf x_{k+1} = \Phi\,\mathbf x_k + \Gamma\,\mathbf u_k, \qquad \Phi = e^{A\Delta t}, \quad \Gamma = \int_0^{\Delta t}e^{As}\,ds\;B
$$

This is the $F$ and $B$ of the [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md)
and of every discrete controller. When $\Delta t$ is small, $\Phi \approx I + A\Delta t$ and $\Gamma\approx B\Delta t$,
which is just Euler's method. Continuous noise is discretised the same way: process noise of spectral density $q$
on a random-walk state becomes variance $q\,\Delta t$ per step (as in the [IMU](../../../sensing/sensors/imu/index.md) lesson).

## 7. Numerical solvers

Nonlinear models usually have no formula, so we step forward numerically. Three methods cover most robotics code:

$$
\textbf{Euler: } \mathbf x_{k+1} = \mathbf x_k + \Delta t\,f(\mathbf x_k)
$$

$$
\textbf{semi-implicit Euler: } \mathbf v_{k+1} = \mathbf v_k + \Delta t\,\mathbf a(\mathbf x_k, \mathbf v_k),\quad \mathbf x_{k+1} = \mathbf x_k + \Delta t\,\mathbf v_{k+1}
$$

$$
\textbf{RK4: } \mathbf k_1 = f(\mathbf x_k),\ \mathbf k_2 = f(\mathbf x_k + \tfrac{\Delta t}{2}\mathbf k_1),\ \mathbf k_3 = f(\mathbf x_k + \tfrac{\Delta t}{2}\mathbf k_2),\ \mathbf k_4 = f(\mathbf x_k + \Delta t\,\mathbf k_3),\quad
\mathbf x_{k+1} = \mathbf x_k + \tfrac{\Delta t}{6}(\mathbf k_1 + 2\mathbf k_2 + 2\mathbf k_3 + \mathbf k_4)
$$

### See it

<div class="kb-widget" data-widget="ode-solver"></div>

With damping at zero, the true spring rings forever at the same height. **Euler spirals outward**: it adds
energy every step, at any step size, so a simulator built on it slowly explodes. **Semi-implicit Euler**
(update velocity first, then position with the new velocity) keeps the energy bounded: that is why game and
robot physics engines use it. **RK4** is accurate enough to sit on the reference curve until the step gets
large. Switch to the pendulum and raise the start angle: the swing slows down at large angles, something the
linear $\sin\theta\approx\theta$ model would miss.

| Method | Error per unit time | Cost per step | Use it for |
|---|---|---|---|
| Euler | $\propto\Delta t$ | 1 evaluation | quick prototypes, very small steps, filter prediction at high rate |
| semi-implicit Euler | $\propto\Delta t$, but energy-stable | 1 | physics engines, [simulation](../../robot-software/simulation/index.md) |
| RK4 | $\propto\Delta t^4$ | 4 | accurate trajectories, MPC models, offline studies |
| adaptive (RK45, `solve_ivp`) | chosen by a tolerance | varies | offline analysis |
| implicit (backward Euler, BDF) | stable for stiff systems | needs a solve | stiff contact, circuits, chemistry |

**Stiffness.** A system with both very fast and very slow parts (a stiff contact spring on a slow arm) forces
explicit methods to take tiny steps just to stay stable. Implicit methods solve an equation each step but can
take big ones. This is why contact simulation is hard and why physics engines soften contacts.

## 8. Beyond ODEs

- **Laplace transform.** For linear time-invariant systems, replacing $d/dt$ by $s$ turns ODEs into algebra and
  gives **transfer functions** such as $\frac{1}{\tau s + 1}$, the classic language of control (frequency
  response, Bode plots, poles = eigenvalues). It is the backbone of the planned Transfer functions lesson in
  [Control](../../../acting/control/index.md).
- **Partial differential equations** involve derivatives in space too: heat spreading through a motor,
  vibration of a flexible link, the Hamilton–Jacobi–Bellman equation behind optimal control. They are mostly
  solved on grids.
- **Stochastic differential equations** add noise as an input, $d\mathbf x = f\,dt + G\,d\mathbf w$: the continuous-time
  view behind process noise in filters.

## 9. Where it shows up on the robot

| Model | Lesson | Order and kind |
|---|---|---|
| unicycle, differential drive | [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md) | first order, nonlinear |
| kinematic and dynamic bicycle | [Bicycle model](../../../acting/dynamics/bicycle-model/index.md) | first/second order, nonlinear |
| quadrotor | [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md) | second order, 12 states |
| linear inverted pendulum | [Bipedal walking](../../../acting/dynamics/bipedal-walking/index.md) | second order, unstable |
| spring-damper attractor | [Dynamic movement primitives](../../../thinking/robot-learning/dynamic-movement-primitives/index.md) | second order, critically damped |
| closed loop with a controller | [PID control](../../../acting/control/pid-control/index.md), [LQR](../../../acting/control/lqr/index.md) | the controller changes $A$ |
| prediction step | [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md), [EKF](../../../sensing/state-estimation/extended-kalman-filter/index.md) | discretised $\Phi$, $Q$ |
| rocket descent | [Rocket landing](../../../acting/control/rocket-powered-landing/index.md) | second order, discretised for optimisation |
| attitude from gyros | [IMU](../../../sensing/sensors/imu/index.md), [Rotations and transforms](../rotations-and-transforms/index.md#8-angular-velocity-and-integrating-orientation) | first order on $SO(3)$ |
| thermal and RC behaviour | [Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md), [Circuit basics](../../electronics-and-embedded/circuit-basics/index.md) | first order |

## Worked example

A robot joint behaves like $\ddot x + 2\dot x + 25x = 25u$ (position in radians, command $u$).

1. Read off $\omega_n^2 = 25$, so $\omega_n = 5$ rad/s, and $2\zeta\omega_n = 2$, so $\zeta = 0.2$. Underdamped.
2. Step to $u = 1$: it rings at $\omega_d = 5\sqrt{1 - 0.04} \approx 4.9$ rad/s (about 0.78 Hz), overshoots by
   $e^{-\pi\zeta/\sqrt{1-\zeta^2}} = e^{-0.64} \approx 53\%$, and settles in about $4/(0.2\times5) = 4$ s.
3. State space with $\mathbf x = [x, \dot x]$: $A = \begin{bmatrix} 0 & 1 \\ -25 & -2 \end{bmatrix}$, eigenvalues
   $-1 \pm 4.9i$. Real part $-1$: stable, decaying with time constant 1 s. Imaginary part 4.9: the ringing.
4. Simulate with Euler at $\Delta t = 0.1$: $\Phi\approx I + A\Delta t = \begin{bmatrix} 1 & 0.1 \\ -2.5 & 0.8 \end{bmatrix}$.
   Its eigenvalues have magnitude $\sqrt{\det\Phi} = \sqrt{0.8 + 0.25} = 1.02 > 1$: the *simulation* grows even though
   the real joint is stable. Halve the step to 0.05 and the magnitude drops to $\sqrt{0.9 + 0.0625} = 0.98$: stable again.

## Try it yourself

1. In the widget, pick Euler with $\Delta t = 0.05$ and then 0.2. How much energy does it gain in 10 s each time?
2. Switch to semi-implicit Euler at $\Delta t = 0.2$. The energy wobbles but does not run away. Why is that the
   property a physics engine wants?
3. Add damping $c = 0.7$ and compare all three methods at $\Delta t = 0.3$. Which ones still look right?
4. Pendulum, start position 3 rad (nearly upside down). Why does the period get so long?
5. Write the pendulum $\ddot\theta = -(g/L)\sin\theta$ in state-space form and linearise it at $\theta = \pi$
   (upright). (Answer: $A = \begin{bmatrix} 0 & 1 \\ g/L & 0 \end{bmatrix}$, eigenvalues $\pm\sqrt{g/L}$, one unstable.)

## Key takeaways

- A differential equation says how a state changes; solving it rolls the present into the future.
- First-order systems have a time constant; second-order systems have a natural frequency and a damping ratio.
- Any model can be written as $\dot{\mathbf x} = f(\mathbf x, \mathbf u)$, the shape filters, controllers and simulators all expect.
- Linearise at an equilibrium; the eigenvalues of $A$ say stable, unstable or oscillating.
- Computers use the discrete model $\mathbf x_{k+1} = \Phi\mathbf x_k + \Gamma\mathbf u_k$, or step forward with Euler, semi-implicit Euler or RK4.
- Step size matters: a stable robot can have an unstable simulation.

## Learn more

<!-- kb:resources -->
- :material-school-outline: [MIT 18.03SC: Differential Equations](https://ocw.mit.edu/courses/18-03sc-differential-equations-fall-2011/) <span class="kb-summary">· MIT OpenCourseWare · course · free</span><br><span class="kb-summary">First- and second-order ODEs, linear systems and Laplace transforms.</span>
- :material-bookshelf: [Feedback Systems](https://fbswiki.org/wiki/index.php/Main_Page) <span class="kb-summary">· Åström and Murray · book · free</span>
- :material-bookshelf: [Underactuated Robotics](https://underactuated.csail.mit.edu/) <span class="kb-summary">· Russ Tedrake, MIT · book · free</span><br><span class="kb-summary">Dynamics, optimal control and learning for robots, with live simulations.</span>

<!-- /kb:resources -->
