---
id: calculus-essentials
title: "Calculus essentials"
summary: "Derivatives, integrals, partial derivatives, gradients, Jacobians and Taylor series: the maths of change that lets a robot turn rates into positions and curves into straight lines it can compute with."
difficulty: beginner
status: draft
order: 2
prerequisites: ["linear-algebra-essentials"]
also_in: []
tags: [derivative, integral, chain rule, partial derivative, gradient, jacobian, hessian, taylor series, linearization, numerical integration, numerical differentiation]
resources: [essence-of-calculus, mit-1801]
added: 2026-12-20
---

# Calculus essentials

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Linear algebra essentials](../linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Probability and Gaussians](../probability-and-gaussians/index.md), [Differential equations](../differential-equations/index.md), [Optimization basics](../optimization-basics/index.md), [Fourier and filtering](../fourier-and-filtering/index.md), [IMU](../../../sensing/sensors/imu/index.md), [Extended Kalman filter](../../../sensing/state-estimation/extended-kalman-filter/index.md), [Jacobians](../../../acting/kinematics/jacobians/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot almost never measures the thing it wants. A gyro measures how fast it is turning, not which way it
faces. A wheel encoder counts ticks, not speed. A controller wants to know not just the error, but whether
the error is shrinking. **Calculus is the bookkeeping of change.** The derivative turns "where" into "how
fast"; the integral turns "how fast" back into "where". Together they connect every sensor reading to every
state a robot cares about.

Calculus has a second job in robotics that matters just as much: **linearisation**. Real robots are
curved (trigonometry everywhere), but the fast, reliable tools (the Kalman filter, least squares, LQR) need
straight lines. A derivative is the best straight-line stand-in for a curve near a point, and that single
trick is how an extended Kalman filter, Gauss–Newton and Jacobian inverse kinematics all work.

| Part | You will be able to… |
|---|---|
| [1. Functions and limits](#1-functions-and-limits) | say what "approaches" means |
| [2. The derivative](#2-the-derivative) | find slopes and rates, and use the rules |
| [3. The integral](#3-the-integral) | accumulate rates into totals, and see why sensors drift |
| [4. Many variables](#4-many-variables-partial-derivatives-gradients-jacobians) | use partial derivatives, gradients, Jacobians and Hessians |
| [5. Taylor series and linearisation](#5-taylor-series-and-linearisation) | replace a curve by a line or a parabola near a point |
| [6. Calculus on a computer](#6-calculus-on-a-computer) | differentiate and integrate sampled data safely |
| [7. On the robot](#7-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Functions and limits

A **function** $f$ takes an input and gives exactly one output: $y = f(x)$. A robot's position over time
$p(t)$ is a function; so is the range a lidar beam returns as a function of the beam angle.

The **limit** $\lim_{h\to0} g(h) = L$ means: you can make $g(h)$ as close to $L$ as you like by taking $h$
small enough. You never need $h$ to *equal* zero, which matters because the next formula divides by $h$.
A function is **continuous** if it has no jumps (small change in input, small change in output). Real
signals are continuous; sampled ones are not, and part 6 is about living with that.

## 2. The derivative

**Definition.** The derivative is the slope of the curve at a point: the limit of the slope of a short chord.

$$
f'(x) = \frac{df}{dx} = \lim_{h\to0}\frac{f(x+h) - f(x)}{h}
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $f(x+h) - f(x)$ | rise | how much the output changes |
| $h$ | run | a small step in the input |
| ratio, $h\to 0$ | slope of the tangent | the instantaneous rate of change at exactly $x$ |

</div>

If $p(t)$ is position, $\dot p = dp/dt$ is velocity, $\ddot p$ is acceleration, and the third derivative
is **jerk** (what makes passengers spill coffee; [trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md)
minimises it). The dot notation $\dot x$ always means "derivative with respect to time".

### See it

<div class="kb-widget" data-widget="taylor-approx" data-n="1"></div>

The amber line is a chord between $x_0$ and $x_0 + h$. Shrink $h$ and it swings onto the purple tangent:
that is the limit, live. Try the **range** and **bearing** functions; they are the measurement models of a
lidar or a radar, and their slopes are what the [EKF](../../../sensing/state-estimation/extended-kalman-filter/index.md) uses.

**The rules** (so you never have to take a limit by hand):

| Rule | Formula | Robotics example |
|---|---|---|
| power | $\frac{d}{dx}x^n = n\,x^{n-1}$ | velocity of a polynomial trajectory |
| sum, constant | $(af + bg)' = af' + bg'$ | derivative of a weighted cost |
| product | $(fg)' = f'g + fg'$ | moment arm times force when both change |
| quotient | $(f/g)' = (f'g - fg')/g^2$ | pinhole projection $u = f\,X/Z$ in [Cameras](../../../sensing/sensors/cameras/index.md) |
| **chain** | $\frac{d}{dx}f(g(x)) = f'(g(x))\,g'(x)$ | how a joint angle change moves the tool; backpropagation in a neural net |
| trig | $\sin' = \cos$, $\cos' = -\sin$ | every rotation and wheel model |
| exponential | $\frac{d}{dx}e^{ax} = a\,e^{ax}$ | decay of a stable system, RC circuits |

The **chain rule** deserves a sentence of its own: rates multiply through a chain. If the wheel turns at
$\dot\phi$ rad/s and moves the robot $r$ metres per radian, the robot moves at $r\dot\phi$ m/s. Every
Jacobian in robotics is the chain rule written as a matrix.

**What the derivative tells you about a curve.** $f' = 0$ at peaks, valleys and flat spots (where
[optimisation](../optimization-basics/index.md) looks for answers). $f'' > 0$ means curving up (a valley,
a minimum), $f'' < 0$ curving down (a peak). The curvature of a path, $\kappa = \frac{x'y'' - y'x''}{(x'^2 + y'^2)^{3/2}}$,
is built from first and second derivatives and decides how hard a car must steer
([Splines and smooth curves](../../../thinking/motion-planning/splines-and-curves/index.md)).

## 3. The integral

**Definition.** The definite integral adds up infinitely many thin slices: the area under the curve.

$$
\int_a^b f(t)\,dt = \lim_{\Delta t\to0}\sum_k f(t_k)\,\Delta t
$$

**The fundamental theorem of calculus** says integration undoes differentiation:

$$
\frac{d}{dt}\int_0^t f(s)\,ds = f(t), \qquad \int_a^b f'(t)\,dt = f(b) - f(a)
$$

So velocity is the integral of acceleration plus a starting value, and position is the integral of velocity:

$$
v(t) = v_0 + \int_0^t a(s)\,ds, \qquad p(t) = p_0 + \int_0^t v(s)\,ds
$$

That is **dead reckoning**: wheel odometry and inertial navigation. It has one big weakness, which the next
widget shows.

### See it: why integrating sensors drift

<div class="kb-widget" data-widget="integration-drift"></div>

An accelerometer that sits still should integrate to zero forever. But a constant **bias** $b$ integrates to
$bt$ in velocity and $\tfrac12bt^2$ in position, and random **noise** integrates to a random walk that grows
like $\sqrt t$. Ten milli-g of bias becomes 18 metres in a minute. That is the whole reason robots fuse an
[IMU](../../../sensing/sensors/imu/index.md) with something absolute, like [GNSS](../../../sensing/sensors/gnss/index.md),
in [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md).

**Antiderivatives** you will meet: $\int t^n dt = \frac{t^{n+1}}{n+1}$, $\int e^{at}dt = \frac1a e^{at}$,
$\int\cos t\,dt = \sin t$. The **I** in [PID control](../../../acting/control/pid-control/index.md) is an
integral of the error: it keeps growing until a steady error is gone.

## 4. Many variables: partial derivatives, gradients, Jacobians

Robot functions take many inputs. The range from a robot at $(x, y)$ to a landmark at $(l_x, l_y)$ is
$r(x, y) = \sqrt{(l_x - x)^2 + (l_y - y)^2}$.

**Partial derivative.** Wiggle one input, hold the rest still: $\partial r/\partial x$. Here
$\partial r/\partial x = -(l_x - x)/r$: moving toward the landmark shortens the range.

**Gradient.** Stack all partial derivatives of a scalar function into a vector:

$$
\nabla f = \begin{bmatrix} \partial f/\partial x_1 \\ \vdots \\ \partial f/\partial x_n \end{bmatrix}
$$

It points uphill, steepest first, and its length is the steepness. Gradient descent walks the other way
([Optimization basics](../optimization-basics/index.md)); a [potential field](../../../thinking/motion-planning/potential-fields/index.md)
planner rolls the robot down the gradient of an artificial landscape.

**Jacobian.** For a function with many outputs, stack one gradient per output as rows:

$$
J = \frac{\partial \mathbf f}{\partial \mathbf x} = \begin{bmatrix} \frac{\partial f_1}{\partial x_1} & \cdots & \frac{\partial f_1}{\partial x_n} \\ \vdots & \ddots & \vdots \\ \frac{\partial f_m}{\partial x_1} & \cdots & \frac{\partial f_m}{\partial x_n} \end{bmatrix}
\qquad\Longrightarrow\qquad \Delta\mathbf f \approx J\,\Delta\mathbf x
$$

The Jacobian is the best **matrix** that maps a small input change to a small output change. On an arm,
$\dot{\mathbf x}_{\text{tool}} = J(\mathbf q)\,\dot{\mathbf q}$ ([Jacobians](../../../acting/kinematics/jacobians/index.md)).
In a filter, $F = \partial f/\partial\mathbf x$ and $H = \partial h/\partial\mathbf x$ are Jacobians of the motion
and measurement models. The multivariable chain rule is just matrix multiplication: $J_{f\circ g} = J_f\,J_g$.

**Hessian.** The matrix of second partial derivatives, $H_{ij} = \partial^2 f/\partial x_i\partial x_j$. It
describes the curvature of a cost surface: positive definite at a bowl-shaped minimum. Newton's method uses
it; Gauss–Newton approximates it as $J^\top J$.

## 5. Taylor series and linearisation

Any smooth function looks like a polynomial if you zoom in far enough:

$$
f(x_0 + h) = f(x_0) + f'(x_0)\,h + \frac{f''(x_0)}{2!}h^2 + \frac{f'''(x_0)}{3!}h^3 + \cdots
$$

In many variables, to first order:

$$
\mathbf f(\mathbf x_0 + \Delta\mathbf x) \approx \mathbf f(\mathbf x_0) + J(\mathbf x_0)\,\Delta\mathbf x
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf f(\mathbf x_0)$ | value at the operating point | where you are now |
| $J(\mathbf x_0)\,\Delta\mathbf x$ | first-order (linear) term | the tangent plane: the straight-line guess for a small step |
| dropped terms | higher order, size $\sim\lVert\Delta\mathbf x\rVert^2$ | the error you accept; small when the step is small or the curve is gentle |

</div>

Set the widget's order to 0, 1, 2, 3 and watch the approximation hug the curve for longer. Order 1 is the
**linearisation**. Where it is good and where it breaks is the story of several lessons:

- The **EKF** linearises its motion and measurement models at the current estimate. If the uncertainty is
  wide compared with the curvature, the linearisation lies and the filter can diverge. The
  [unscented and cubature filters](../../../sensing/state-estimation/sigma-point-kalman-filters/index.md) avoid
  derivatives by pushing sample points through the real curve instead.
- **LQR** and **MPC** linearise a vehicle or a cart-pole around an operating point to get $\dot{\mathbf x} \approx A\mathbf x + B\mathbf u$.
- **Small-angle approximations** are first-order Taylor series: $\sin\theta\approx\theta$, $\cos\theta\approx1$.
  They are used in the [inverted pendulum](../../../acting/dynamics/bipedal-walking/index.md) and in IMU
  error models, and are good to about 1% up to 14°.
- **Gauss–Newton** linearises a least-squares cost at every iteration, solves the linear problem, and repeats.

## 6. Calculus on a computer

Robots work with samples every $\Delta t$, not smooth curves, so derivatives and integrals become differences and sums.

**Numerical derivative.**

$$
\text{forward: } f'(x) \approx \frac{f(x+h) - f(x)}{h}, \qquad \text{central: } f'(x) \approx \frac{f(x+h) - f(x-h)}{2h}
$$

Central differences are much more accurate (error $\sim h^2$ instead of $h$). But differentiating
measurements **amplifies noise**: noise of size $\sigma$ divided by a small $\Delta t$ becomes huge. That is
why speed from [encoders](../../../sensing/sensors/encoders/index.md) is noisy at low speed, and why the D term of a
PID is usually low-pass filtered ([Fourier and filtering](../fourier-and-filtering/index.md)).

**Numerical integral.** The rectangle rule $\sum f_k\Delta t$ is what dead reckoning does; the trapezoid
rule $\sum \tfrac12(f_k + f_{k+1})\Delta t$ is better for the same cost. Integrating a whole *differential
equation* forward in time (Euler, Runge–Kutta) is covered in [Differential equations](../differential-equations/index.md).

**Automatic differentiation.** Instead of deriving Jacobians by hand (error-prone) or with finite differences
(inaccurate), modern tools apply the chain rule to your code, operation by operation. Ceres, GTSAM, CasADi,
JAX and PyTorch all do this, which is why you can write a cost function and get exact gradients for free.

## 7. Where it shows up on the robot

| Idea | Lesson | What it does there |
|---|---|---|
| integration, drift | [IMU](../../../sensing/sensors/imu/index.md), [Encoders](../../../sensing/sensors/encoders/index.md) | rates become angles and distances, and errors pile up |
| differentiation of samples | [Encoders](../../../sensing/sensors/encoders/index.md), [PID control](../../../acting/control/pid-control/index.md) | velocity estimates, the D term |
| Jacobians, linearisation | [Extended Kalman filter](../../../sensing/state-estimation/extended-kalman-filter/index.md) | $F$ and $H$ matrices |
| Jacobians | [Jacobians](../../../acting/kinematics/jacobians/index.md), [Inverse kinematics](../../../acting/kinematics/inverse-kinematics/index.md) | joint speeds to tool speeds |
| gradient | [Potential fields](../../../thinking/motion-planning/potential-fields/index.md), [Optimization basics](../optimization-basics/index.md) | which way is downhill |
| higher derivatives | [Trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md), [Splines](../../../thinking/motion-planning/splines-and-curves/index.md) | smooth jerk and curvature |
| integral of error | [PID control](../../../acting/control/pid-control/index.md) | remove steady-state error |
| linearisation of dynamics | [LQR](../../../acting/control/lqr/index.md), [Model predictive control](../../../acting/control/model-predictive-control/index.md) | build $A$ and $B$ |

## Worked example

A robot at $(x, y) = (1, 2)$ measures the range to a landmark at $(4, 6)$. Linearise the range model.

1. $r = \sqrt{(4-1)^2 + (6-2)^2} = \sqrt{9 + 16} = 5$ m.
2. Partial derivatives: $\partial r/\partial x = -(4-1)/5 = -0.6$, $\partial r/\partial y = -(6-2)/5 = -0.8$.
   So $H = [-0.6,\ -0.8]$: the gradient points away from the landmark, length 1 (range changes 1 m per metre
   moved straight toward or away from it).
3. Predict the range after moving to $(1.1, 2.1)$: $r \approx 5 + (-0.6)(0.1) + (-0.8)(0.1) = 4.86$ m.
   The exact value is $\sqrt{2.9^2 + 3.9^2} = 4.860$ m. The linearisation is excellent for small steps.
4. Try a big step to $(3, 5)$: linear says $5 - 1.2 - 2.4 = 1.4$ m, exact is $\sqrt{1 + 1} = 1.41$ m. Still
   close, because range is gently curved far from the landmark. Next to the landmark it would fail badly.

## Try it yourself

1. In the Taylor widget pick **atan x**. Where on the curve does the order-1 line stay good the longest?
   Where does it go wrong fastest? (Hint: where is $f''$ largest?)
2. Set $h = 2$ and slowly shrink it to 0.05. How does the secant slope approach $f'(x_0)$?
3. In the drift widget, set noise to zero and bias to 0.02 m/s². Check the position after 60 s against
   $\tfrac12bt^2$. Then set bias to zero and raise the noise. Which grows faster?
4. Write the Jacobian of $(r, \phi) = \big(\sqrt{x^2+y^2},\ \operatorname{atan2}(y, x)\big)$. (Answer:
   $\begin{bmatrix} x/r & y/r \\ -y/r^2 & x/r^2 \end{bmatrix}$.) This is the measurement Jacobian of a radar.

## Key takeaways

- The derivative is a rate and a slope; the integral is an accumulated total. Each undoes the other.
- Integrating sensor rates gives position, but bias and noise integrate too, which is why robots fuse sensors.
- Gradients point uphill; Jacobians map small input changes to small output changes; Hessians describe curvature.
- Linearisation (a first-order Taylor series) turns curved robot models into the straight-line ones that filters, solvers and controllers need.
- On a computer, differentiate carefully (noise grows) and let automatic differentiation build Jacobians for you.

## Learn more

<!-- kb:resources -->
- :material-play-circle-outline: [Essence of calculus](https://www.3blue1brown.com/topics/calculus) <span class="kb-summary">· 3Blue1Brown (Grant Sanderson) · video · free</span><br><span class="kb-summary">Derivatives, integrals and Taylor series explained visually.</span>
- :material-school-outline: [MIT 18.01SC: Single Variable Calculus](https://ocw.mit.edu/courses/18-01sc-single-variable-calculus-fall-2010/) <span class="kb-summary">· MIT OpenCourseWare · course · free</span><br><span class="kb-summary">A complete self-study calculus course.</span>

<!-- /kb:resources -->
