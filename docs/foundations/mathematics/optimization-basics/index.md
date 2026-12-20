---
id: optimization-basics
title: "Optimization basics"
summary: "Costs, constraints and convexity; gradient descent, Newton, Gauss–Newton and Levenberg–Marquardt; robust losses and RANSAC; Lagrange multipliers, KKT and quadratic programs: the solvers behind SLAM, trajectory planning, MPC and calibration."
difficulty: intermediate
status: draft
order: 6
prerequisites: ["calculus-essentials", "linear-algebra-essentials"]
also_in: []
tags: [optimization, cost function, convex, gradient descent, momentum, newton method, gauss newton, levenberg marquardt, robust loss, huber, ransac, lagrange multipliers, kkt, quadratic programming, sqp, ceres, osqp]
resources: [boyd-convex-optimization, nocedal-wright, ceres-solver-docs]
added: 2026-12-20
---

# Optimization basics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Calculus essentials](../calculus-essentials/index.md), [Linear algebra essentials](../linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md), [Factor graphs and MAP estimation](../../../sensing/localization-and-mapping/factor-graphs/index.md), [Clustering and shape fitting for lidar](../../../sensing/computer-vision/lidar-object-fitting/index.md), [Trajectory generation: polynomials and optimisation](../../../thinking/motion-planning/trajectory-generation/index.md), [Model predictive control](../../../acting/control/model-predictive-control/index.md), [Rocket landing with trajectory optimisation](../../../acting/control/rocket-powered-landing/index.md)</p>

<!-- /kb:meta -->

## The idea

A surprising number of robotics problems are the same problem in disguise: **find the numbers that make
something as small as possible, without breaking the rules.**

- SLAM: find the robot poses that best agree with all the measurements.
- Trajectory planning: find the path that is smoothest and fastest without hitting anything.
- MPC: find the next few seconds of steering and throttle that track the path best, within the actuator limits.
- Calibration: find the camera parameters that make the checkerboard corners line up.

Write the "something" as a **cost function**, the rules as **constraints**, and hand both to a solver.
Knowing roughly how the solver walks downhill tells you why it sometimes gets stuck, goes unstable, or
takes forever, and how to write the problem so it does not.

| Part | You will be able to… |
|---|---|
| [1. Anatomy of a problem](#1-anatomy-of-an-optimisation-problem) | write variables, cost and constraints |
| [2. Minima and convexity](#2-minima-and-convexity) | know when a minimum is the minimum |
| [3. Gradient descent](#3-gradient-descent-and-friends) | choose a step size and see why conditioning matters |
| [4. Newton's method](#4-newtons-method) | use curvature to take smarter steps |
| [5. Nonlinear least squares](#5-nonlinear-least-squares-gaussnewton-and-levenbergmarquardt) | run Gauss–Newton and Levenberg–Marquardt |
| [6. Outliers](#6-robust-costs-and-ransac) | use robust losses and RANSAC |
| [7. Constraints](#7-constraints-lagrange-kkt-and-quadratic-programs) | use Lagrange multipliers, KKT and QPs |
| [8. Without gradients](#8-when-there-are-no-useful-gradients) | know the sampling and search alternatives |
| [9. On the robot](#9-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Anatomy of an optimisation problem

$$
\min_{\mathbf x}\ f(\mathbf x) \quad\text{subject to}\quad g_i(\mathbf x) = 0,\quad h_j(\mathbf x) \le 0
$$

<div class="kb-terms" markdown>

| Term | What it is | Robot example |
|---|---|---|
| $\mathbf x$ | decision variables | all poses in a map; spline coefficients; the next 20 steering commands |
| $f(\mathbf x)$ | cost, objective, loss | sum of squared measurement errors; jerk + time; tracking error + effort |
| $g_i(\mathbf x) = 0$ | equality constraints | start and end at the given poses; obey the dynamics $\mathbf x_{k+1} = f(\mathbf x_k, \mathbf u_k)$ |
| $h_j(\mathbf x) \le 0$ | inequality constraints | steering within ±30°; stay 0.5 m from obstacles; thrust between limits |
| feasible set | all $\mathbf x$ that satisfy the constraints | every trajectory you are allowed to fly |

</div>

Choosing the cost is engineering, not maths. Weights between terms ("how much do I care about smoothness
versus speed?") are tuning knobs, and the units matter: squaring metres and radians in one sum means a
weight is silently converting between them. In estimation, the right weights are inverse covariances,
which is what turns least squares into maximum likelihood ([Probability](../probability-and-gaussians/index.md)).

## 2. Minima and convexity

At a smooth minimum the ground is flat and curves up in every direction
([Calculus, part 4](../calculus-essentials/index.md#4-many-variables-partial-derivatives-gradients-jacobians)):

$$
\nabla f(\mathbf x^*) = \mathbf 0 \quad\text{(first-order condition)}, \qquad \nabla^2 f(\mathbf x^*) \succ 0 \quad\text{(Hessian positive definite: a bowl)}
$$

A **local minimum** is lowest in its neighbourhood; the **global minimum** is lowest anywhere. A function is
**convex** if the straight line between any two points on its graph lies above the graph: a single bowl with no
side valleys. Convex problems (convex cost, convex feasible set) have the magic property that **every local
minimum is global**, and solvers find it reliably and fast. Least squares with linear models, linear MPC and
most QPs are convex. SLAM with rotations, obstacle avoidance and anything with $\sin$ and $\cos$ usually are not,
so a good **initial guess** matters: start near the right valley.

## 3. Gradient descent and friends

The gradient points uphill; step the other way:

$$
\mathbf x_{k+1} = \mathbf x_k - \alpha\,\nabla f(\mathbf x_k)
$$

The **step size** (learning rate) $\alpha$ is the whole game. Too small and it crawls; too big and it overshoots
across the valley and diverges. On a quadratic bowl with curvatures $\lambda_{\min}$ to $\lambda_{\max}$, it is
stable only when $\alpha < 2/\lambda_{\max}$, and the number of steps grows with the **condition number**
$\kappa = \lambda_{\max}/\lambda_{\min}$. A long, narrow valley (high $\kappa$) makes gradient descent zig-zag.

### See it

<div class="kb-widget" data-widget="gradient-descent"></div>

On the stretched bowl, raise the stretch and watch the zig-zag grow; push $\alpha$ past the stability limit and
it flies off. **Momentum** remembers the previous step and rolls through the zig-zag like a heavy ball. **Newton**
uses the curvature to reach the bowl's bottom in one step, and needs only a handful on the banana. On the two
valleys, starting points on different sides find different answers: local minima are real.

Variants you will meet: **line search** (try a step, shrink it until the cost actually drops), **stochastic
gradient descent** (estimate the gradient from a random batch of data; the way neural networks and
[robot learning](../../../intelligence/index.md) policies are trained), and **Adam** (momentum plus
a per-variable step size).

## 4. Newton's method

Fit a parabola to the cost at the current point (second-order Taylor) and jump to its bottom:

$$
\mathbf x_{k+1} = \mathbf x_k - \big(\nabla^2 f(\mathbf x_k)\big)^{-1}\nabla f(\mathbf x_k)
$$

Near the minimum it converges **quadratically** (the number of correct digits doubles each step). The costs:
computing and solving with the Hessian ($n\times n$), and the danger that far from a minimum the Hessian is not
positive definite, so the "bottom" of the parabola is actually a top. Practical solvers fix that with damping
or trust regions, and **quasi-Newton** methods (BFGS, L-BFGS) build up a Hessian estimate from gradients.

## 5. Nonlinear least squares: Gauss–Newton and Levenberg–Marquardt

Most estimation problems have a special shape: a sum of squared residuals, each one "prediction minus measurement",
weighted by how much you trust it:

$$
f(\mathbf x) = \tfrac12\sum_i \mathbf r_i(\mathbf x)^\top\,\Omega_i\,\mathbf r_i(\mathbf x), \qquad \Omega_i = \Sigma_i^{-1}
$$

Linearise each residual, $\mathbf r_i(\mathbf x + \delta) \approx \mathbf r_i + J_i\delta$, and the cost becomes a
quadratic in $\delta$ that you can solve exactly ([Linear algebra, part 7](../linear-algebra-essentials/index.md#7-least-squares-and-the-pseudoinverse)):

$$
\textbf{Gauss–Newton: }\ \Big(\sum_i J_i^\top\Omega_iJ_i\Big)\,\delta = -\sum_i J_i^\top\Omega_i\mathbf r_i, \qquad \mathbf x \leftarrow \mathbf x + \delta
$$

$J^\top\Omega J$ is a cheap, always positive semi-definite stand-in for the Hessian. Repeat until $\delta$ is tiny.
**Levenberg–Marquardt** adds damping, $(J^\top\Omega J + \lambda I)\delta = -J^\top\Omega\mathbf r$: large $\lambda$ makes
small, safe gradient-descent-like steps when far away; small $\lambda$ makes fast Gauss–Newton steps when close.
It adapts $\lambda$ each iteration depending on whether the cost went down.

In SLAM each residual touches only a couple of poses, so $J^\top\Omega J$ is **sparse** and huge maps solve in
milliseconds ([Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md)). When
the variables are rotations, the step is applied on the manifold,
$R \leftarrow R\exp([\delta\boldsymbol\theta]_\times)$ ([Rotations, part 9](../rotations-and-transforms/index.md#9-lie-groups-gently)).
An EKF update is one Gauss–Newton step; an iterated EKF takes several.

## 6. Robust costs and RANSAC

Squared error punishes a residual of 10 a hundred times more than a residual of 1, so one bad match (a wrong
loop closure, a lidar point on a passing person) can drag the whole solution. Two standard defences:

**Robust losses** replace $r^2$ with something that grows more slowly for large $r$:

| Loss $\rho(r)$ | Shape | Effect |
|---|---|---|
| squared, $r^2$ | parabola | optimal for Gaussian noise, fragile to outliers |
| Huber | parabola near 0, straight line beyond $\delta$ | outliers still count, but only linearly |
| Cauchy, Geman–McClure | flattens out | big outliers are almost ignored (but the problem becomes less convex) |

They are solved by **iteratively reweighted least squares**: each residual gets a weight $w = \rho'(r)/r$ that
drops for large errors, and Gauss–Newton runs with those weights.

**RANSAC** (random sample consensus) handles data that is *mostly* outliers: pick the smallest random subset
that defines a model (2 points for a line, 3 for a plane), count how many other points agree within a threshold,
repeat, keep the model with the most agreement, then refine on its inliers. Plane and line fitting in
[Clustering and shape fitting for lidar](../../../sensing/computer-vision/lidar-object-fitting/index.md) and
feature matching between images use it.

## 7. Constraints: Lagrange, KKT and quadratic programs

**Equality constraints and Lagrange multipliers.** At a constrained minimum you cannot go downhill without
leaving the constraint, so the cost's gradient must be perpendicular to the constraint surface, parallel to the
constraint's own gradient:

$$
\nabla f(\mathbf x^*) + \sum_i\lambda_i\nabla g_i(\mathbf x^*) = \mathbf 0, \qquad g_i(\mathbf x^*) = 0
$$

Each multiplier $\lambda_i$ has a meaning: how much the optimal cost would improve if that constraint were relaxed
a little (a "price"). Minimum-jerk splines through waypoints solve exactly this
([Trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md)).

**Inequalities and KKT.** For $h_j \le 0$ the **Karush–Kuhn–Tucker** conditions add: each $\mu_j \ge 0$, and
either the constraint is active ($h_j = 0$, it is pushing) or its multiplier is zero (it does not matter right
now): $\mu_j h_j = 0$. Every constrained solver is a strategy for finding a point that satisfies KKT.

**Problem classes and solvers.**

| Class | Shape | Typical solver | Robot use |
|---|---|---|---|
| linear program (LP) | linear cost and constraints | simplex, interior point | allocation, simple planning |
| quadratic program (QP) | quadratic cost, linear constraints | OSQP, qpOASES, HPIPM | linear [MPC](../../../acting/control/model-predictive-control/index.md), whole-body control, smoothing |
| second-order cone (SOCP) | cones such as $\lVert\mathbf a\rVert \le b$ | ECOS, Clarabel, MOSEK | thrust-pointing limits in [Rocket landing](../../../acting/control/rocket-powered-landing/index.md) |
| nonlinear program (NLP) | anything smooth | IPOPT, SNOPT, SQP | trajectory optimisation, nonlinear MPC |
| nonlinear least squares | sum of squares | Ceres, g2o, GTSAM | SLAM, bundle adjustment, calibration |

**Sequential quadratic programming** (SQP) solves an NLP by repeatedly building a QP approximation around the
current guess. **Interior-point** methods replace inequalities with a barrier that blows up near the boundary and
shrink it gradually. Toolkits such as CasADi and acados let you write the problem symbolically and generate fast
solver code for a robot's embedded computer.

## 8. When there are no useful gradients

- **Discrete choices** (which corridor, which order of tasks): graph search such as
  [A*](../../../thinking/motion-planning/a-star-search/index.md) is optimisation over a graph.
- **Sampling-based**: try many random candidates and keep the best, or reshape the sampling distribution toward
  the good ones (cross-entropy method, CMA-ES, MPPI). The [dynamic window approach](../../../thinking/motion-planning/local-planners/index.md)
  scores a grid of velocity commands; [Frenet optimal trajectory](../../../thinking/motion-planning/frenet-optimal-trajectory/index.md)
  scores a family of polynomials.
- **Stochastic search**: particle swarms and simulated annealing ([Potential fields and particle swarms](../../../thinking/motion-planning/potential-fields/index.md)).
- **Dynamic programming**: solve backwards from the goal, one stage at a time. [LQR](../../../acting/control/lqr/index.md)
  is dynamic programming with a quadratic cost, which is why it has a closed form (the Riccati equation).

## 9. Where it shows up on the robot

| Problem | Lesson | Kind |
|---|---|---|
| pose graph | [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) | sparse nonlinear least squares on manifolds |
| scan alignment | [Scan matching: ICP and NDT](../../../sensing/localization-and-mapping/scan-matching/index.md) | iterated least squares (closed-form SVD step for ICP, Newton for NDT) |
| shape fitting | [Clustering and shape fitting for lidar](../../../sensing/computer-vision/lidar-object-fitting/index.md) | least squares, RANSAC |
| sensor calibration | [Magnetometers](../../../sensing/sensors/magnetometers/index.md), [Cameras](../../../sensing/sensors/cameras/index.md) | nonlinear least squares |
| smooth paths | [Trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md), [Splines](../../../thinking/motion-planning/splines-and-curves/index.md) | QP with equality constraints |
| receding-horizon control | [Model predictive control](../../../acting/control/model-predictive-control/index.md) | QP or NLP every cycle |
| powered descent | [Rocket landing](../../../acting/control/rocket-powered-landing/index.md) | convex SOCP |
| optimal feedback | [LQR](../../../acting/control/lqr/index.md) | dynamic programming |
| inverse kinematics | [Inverse kinematics](../../../acting/kinematics/inverse-kinematics/index.md) | damped least squares (Levenberg–Marquardt) |
| local planning | [Dynamic window and elastic bands](../../../thinking/motion-planning/local-planners/index.md) | sampled scoring, gradient-based band smoothing |

## Worked example

Fit the bias $b$ of a gyro from four still readings: 0.11, 0.09, 0.14, 0.10 °/s.

1. Residuals $r_i = b - z_i$, cost $f(b) = \tfrac12\sum(b - z_i)^2$.
2. Gradient $f'(b) = \sum(b - z_i) = 4b - 0.44$; set to zero: $b = 0.11$ °/s, the mean. Least squares with equal weights
   is just averaging.
3. Gradient descent from $b = 0$ with $\alpha = 0.1$: the Hessian is $f'' = 4$, so the step multiplies the error by
   $1 - 0.1\times4 = 0.6$ each time: 0.044, 0.070, 0.086… converging. With $\alpha = 0.6$ the factor is $-1.4$ and it
   diverges (the limit is $2/4 = 0.5$).
4. Newton: $b \leftarrow 0 - (-0.44)/4 = 0.11$ in one step, because the cost is exactly quadratic.
5. Now replace the last reading with 2.0 (someone bumped the table). The mean jumps to 0.585. With a Huber loss
   ($\delta = 0.1$) the bad reading can pull with a force of at most 0.1, and the estimate lands at about 0.15:
   $3b - 0.34 - 0.1 = 0$.

## Try it yourself

1. Stretched bowl, stretch 20: find the largest $\alpha$ that still converges. Compare with the readout's formula.
2. Same bowl, switch to momentum. Can you find an $\alpha$ where it beats plain gradient descent in 40 iterations?
3. On the banana, how many iterations does gradient descent need to get within 0.05 of ★? How many does Newton need?
4. On the two valleys, tap start points along $y = 1$. Where is the dividing line between the two answers?
5. Write a cost for a robot that must reach a goal quickly but keep its acceleration small. Which term would you
   add to keep it 0.5 m from a wall, as a constraint and as a penalty?

## Key takeaways

- An optimisation problem is variables, a cost and constraints; most robotics estimation and planning fits this shape.
- Convex problems have one valley and solve reliably; nonconvex ones need a good initial guess.
- Gradient descent is simple but limited by step size and conditioning; Newton uses curvature and converges fast near the answer.
- Gauss–Newton and Levenberg–Marquardt solve the weighted least-squares problems behind SLAM and calibration.
- Robust losses and RANSAC stop outliers from wrecking the fit.
- Lagrange multipliers and KKT handle constraints; QPs and NLPs are what MPC and trajectory optimisers solve every cycle.

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Convex Optimization](https://web.stanford.edu/~boyd/cvxbook/) <span class="kb-summary">· Stephen Boyd and Lieven Vandenberghe · book · free</span><br><span class="kb-summary">The standard text on convex problems, duality and interior-point methods; free PDF.</span>
- :material-bookshelf: [Numerical Optimization](https://link.springer.com/book/10.1007/978-0-387-40065-5) <span class="kb-summary">· Jorge Nocedal and Stephen Wright · book</span><br><span class="kb-summary">Line search, trust regions, Gauss-Newton, quasi-Newton and constrained solvers in depth.</span>
- :material-wrench-outline: [Ceres Solver](http://ceres-solver.org/) <span class="kb-summary">· Google · tool · free</span><br><span class="kb-summary">The nonlinear least-squares library behind many SLAM and calibration systems; good tutorials.</span>
- :material-bookshelf: [Introduction to Applied Linear Algebra (VMLS)](https://web.stanford.edu/~boyd/vmls/) <span class="kb-summary">· Stephen Boyd and Lieven Vandenberghe · book · free</span><br><span class="kb-summary">Vectors, matrices and least squares with applications; free PDF and Python companion.</span>

<!-- /kb:resources -->
