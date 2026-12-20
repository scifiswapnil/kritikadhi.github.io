---
id: linear-algebra-essentials
title: "Linear algebra essentials"
summary: "Vectors, matrices, linear systems, eigenvalues and the SVD, from first definitions to the places they run inside every filter, planner and controller on a robot."
difficulty: beginner
status: draft
order: 1
prerequisites: []
also_in: []
tags: [vector, matrix, determinant, inverse, rank, eigenvalues, svd, pseudoinverse, least squares, covariance, pca]
resources: [essence-of-linear-algebra, mit-1806, vmls-book]
added: 2026-12-20
---

# Linear algebra essentials

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Leads to:** [Calculus essentials](../calculus-essentials/index.md), [Accelerated robotics with GPUs](../../robot-software/accelerated-robotics-with-gpus/index.md), [Rotations and transforms](../rotations-and-transforms/index.md), [Differential equations](../differential-equations/index.md), [Optimization basics](../optimization-basics/index.md), [Magnetometers](../../../sensing/sensors/magnetometers/index.md), [Splines and smooth curves](../../../thinking/motion-planning/splines-and-curves/index.md), [Force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md), [Jacobians](../../../acting/kinematics/jacobians/index.md), [LQR](../../../acting/control/lqr/index.md), [Point cloud sampling and normals](../../../sensing/computer-vision/point-cloud-processing/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot is mostly lists of numbers. Its pose is a list (x, y, heading). A lidar scan is a list of ranges.
The joint angles of an arm are a list. **Linear algebra is the grammar for those lists**: how to add them,
compare them, and push them through machines that turn one list into another.

The machines are **matrices**. A rotation matrix turns a point seen by the lidar into a point in the map.
A Kalman filter's covariance matrix says how unsure the robot is in every direction at once. A Jacobian
matrix says how much the gripper moves when each joint twitches. Learn what a matrix *does* to space, and
half of robotics stops looking like algebra and starts looking like geometry.

This page reads top to bottom: vectors, then matrices, then solving equations, then the two big ideas
(eigenvectors and the SVD), then where each one shows up on the robot.

| Part | You will be able to… |
|---|---|
| [1. Vectors](#1-vectors) | add, scale, measure and compare lists of numbers |
| [2. Matrices](#2-matrices-as-machines) | read a matrix as a transformation and multiply them |
| [3. Determinant, inverse, rank](#3-determinant-inverse-and-rank) | tell whether a machine can be undone |
| [4. Solving Ax = b](#4-solving-ax-b) | solve, and know when there is no answer or too many |
| [5. Eigenvectors](#5-eigenvalues-and-eigenvectors) | find the directions a matrix only stretches |
| [6. The SVD](#6-the-singular-value-decomposition) | take any matrix apart into rotate, stretch, rotate |
| [7. Least squares](#7-least-squares-and-the-pseudoinverse) | fit models to noisy data |
| [8. Special matrices](#8-a-field-guide-to-special-matrices) | recognise the shapes robotics uses over and over |
| [9. On the robot](#9-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Vectors

**Definition.** A vector is an ordered list of $n$ numbers, written as a column:

$$
\mathbf v = \begin{bmatrix} v_1 \\ v_2 \\ \vdots \\ v_n \end{bmatrix} \in \mathbb R^n
$$

In 2D or 3D you can draw it as an arrow from the origin. In robotics the same object can be a position, a
velocity, a force, a state $(x, y, \theta, v)$, or a whole image flattened into a million entries. The
geometry still works in $n$ dimensions even when you cannot draw it.

**Operations.**

- **Addition** $\mathbf u + \mathbf v$: add entry by entry. Geometrically, put the arrows head to tail.
- **Scaling** $c\,\mathbf v$: multiply every entry by $c$. The arrow stretches, shrinks, or flips if $c<0$.
- A **linear combination** $c_1\mathbf v_1 + c_2\mathbf v_2 + \dots$ mixes vectors with weights. Every
  idea below is built on this one.

**Length (norm).** The Euclidean norm is Pythagoras in $n$ dimensions:

$$
\lVert \mathbf v \rVert = \sqrt{v_1^2 + v_2^2 + \dots + v_n^2}
$$

A **unit vector** has length 1 and only carries a direction: $\hat{\mathbf v} = \mathbf v / \lVert\mathbf v\rVert$.
Other norms exist: $\lVert\mathbf v\rVert_1 = \sum |v_i|$ (Manhattan distance on a grid planner) and
$\lVert\mathbf v\rVert_\infty = \max |v_i|$ (the worst single joint error).

**Dot product.** Multiply matching entries and add:

$$
\mathbf u \cdot \mathbf v = \mathbf u^\top \mathbf v = \sum_i u_i v_i = \lVert\mathbf u\rVert\,\lVert\mathbf v\rVert\cos\theta
$$

It answers "how much do these two point the same way?". Zero means **orthogonal** (perpendicular). The
**projection** of $\mathbf v$ onto a unit direction $\hat{\mathbf u}$ is $(\hat{\mathbf u}\cdot\mathbf v)\,\hat{\mathbf u}$:
the shadow of one arrow on the other. A lane-keeping controller uses exactly this to split the car's
position error into "along the lane" and "across the lane".

**Cross product** (3D only). $\mathbf u \times \mathbf v$ is a vector perpendicular to both, with length
$\lVert\mathbf u\rVert\lVert\mathbf v\rVert\sin\theta$ (the area of the parallelogram they span):

$$
\mathbf u \times \mathbf v = \begin{bmatrix} u_2v_3 - u_3v_2 \\ u_3v_1 - u_1v_3 \\ u_1v_2 - u_2v_1 \end{bmatrix}
$$

Torque is $\boldsymbol\tau = \mathbf r \times \mathbf F$; the velocity of a point on a spinning body is
$\boldsymbol\omega \times \mathbf r$; a surface normal from three lidar points is $(\mathbf p_2-\mathbf p_1)\times(\mathbf p_3-\mathbf p_1)$.

**Span, independence, basis.** The **span** of some vectors is everything you can reach with linear
combinations of them. Vectors are **linearly independent** if none of them is a combination of the others
(no redundancy). A **basis** is an independent set that spans the whole space; its size is the
**dimension**. The usual basis of $\mathbb R^3$ is $\hat{\mathbf x}, \hat{\mathbf y}, \hat{\mathbf z}$, but
a robot's body frame is another, equally good basis. Changing coordinates between frames is changing basis,
which is what [Rotations and transforms](../rotations-and-transforms/index.md) is all about.

## 2. Matrices as machines

**Definition.** A matrix is a rectangular grid of numbers with $m$ rows and $n$ columns, $A \in \mathbb R^{m\times n}$.
Multiplying it by a vector $\mathbf x \in \mathbb R^n$ gives a new vector in $\mathbb R^m$:

$$
A\mathbf x = \begin{bmatrix} a_{11} & a_{12} \\ a_{21} & a_{22} \end{bmatrix}\begin{bmatrix} x_1 \\ x_2 \end{bmatrix}
= x_1\begin{bmatrix} a_{11} \\ a_{21} \end{bmatrix} + x_2\begin{bmatrix} a_{12} \\ a_{22} \end{bmatrix}
$$

Read that second form slowly, because it is the most useful sentence in linear algebra: **$A\mathbf x$ is a
linear combination of the columns of $A$, weighted by the entries of $\mathbf x$.** So the first column is
where the first basis vector lands, the second column is where the second lands, and the whole grid of space
follows along, keeping lines straight and the origin fixed. That is what "linear" means:

$$
A(\mathbf u + \mathbf v) = A\mathbf u + A\mathbf v, \qquad A(c\,\mathbf v) = c\,A\mathbf v
$$

### See it

<div class="kb-widget" data-widget="matrix-transform"></div>

Try the presets. **Rotate** keeps lengths and the unit square's area (det = 1). **Scale** stretches the axes.
**Shear** slides the top of the square sideways. **Project onto x** flattens the plane onto a line, so
information is lost and det = 0. The purple ellipse is the unit circle after the matrix: its long and short
radii are the **singular values** (part 6), and for a symmetric matrix the amber eigenvectors line up with them.

**Matrix times matrix** is doing one machine after another. $AB\mathbf x$ means "apply $B$, then $A$":

$$
(AB)_{ij} = \sum_k a_{ik}\,b_{kj}
$$

The inner sizes must match: $(m\times k)(k\times n) \to (m\times n)$. Order matters, $AB \neq BA$ in general
(rotate then translate is not translate then rotate). It is associative, $(AB)C = A(BC)$, which is why a
chain of joint transforms $T_1T_2T_3T_4$ in [Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md)
can be multiplied in any grouping.

**Transpose** $A^\top$ swaps rows and columns, and $(AB)^\top = B^\top A^\top$. The **identity** $I$ has
ones on the diagonal and does nothing: $I\mathbf x = \mathbf x$.

**Three ways to see one product.** For $\mathbf y = A\mathbf x$: each $y_i$ is a dot product of row $i$
with $\mathbf x$ (the row view, how you compute it); $\mathbf y$ is a mix of columns (the column view, how
you think about it); and $A$ is a transformation of space (the geometric view, how you picture it).

## 3. Determinant, inverse and rank

**Determinant.** $\det A$ is the factor by which the matrix scales area (2D) or volume (3D). For a $2\times2$:

$$
\det\begin{bmatrix} a & b \\ c & d \end{bmatrix} = ad - bc
$$

Negative means space is flipped (a mirror image). **Zero means space is squashed flat**: some direction
collapses to nothing and cannot be recovered. Useful rules: $\det(AB) = \det A\,\det B$, $\det A^\top = \det A$,
and a rotation always has $\det R = +1$.

**Inverse.** If $\det A \ne 0$, there is a machine $A^{-1}$ that undoes $A$: $A^{-1}A = AA^{-1} = I$. For a $2\times2$,

$$
A^{-1} = \frac{1}{ad-bc}\begin{bmatrix} d & -b \\ -c & a \end{bmatrix}
$$

Also $(AB)^{-1} = B^{-1}A^{-1}$ (undo in reverse order, like taking off socks then shoes). In code you almost
never form $A^{-1}$ explicitly; you *solve* $A\mathbf x = \mathbf b$ instead, which is faster and more accurate.

**Rank.** The rank is the number of independent columns, which is the dimension of the output space the
matrix can actually reach (its **column space**). A $3\times3$ matrix of rank 2 squashes 3D onto a plane.
The directions that get squashed to zero form the **null space**: $A\mathbf x = \mathbf 0$ for nonzero
$\mathbf x$. The rank–nullity theorem ties them together: rank + dimension of null space = number of columns.

On a robot, rank loss has a name: a **singularity**. When an arm stretches out straight, its
[Jacobian](../../../acting/kinematics/jacobians/index.md) loses rank and some gripper direction becomes
impossible to move in. When a [SLAM](../../../sensing/localization-and-mapping/slam/index.md) problem
has no fixed anchor, its information matrix has a null space: the whole map can slide without changing any
measurement.

## 4. Solving Ax = b

Many robotics problems end in "find $\mathbf x$ such that $A\mathbf x = \mathbf b$": spline coefficients
that pass through waypoints, joint speeds that give a desired tool speed, the correction step of a filter.
Three things can happen:

| Shape of $A$ ($m$ equations, $n$ unknowns) | What happens | Example |
|---|---|---|
| square, full rank | exactly one answer, $\mathbf x = A^{-1}\mathbf b$ | the four coefficients of a cubic through 2 points and 2 slopes |
| tall ($m > n$), more equations than unknowns | usually no exact answer; find the *best* one | fitting a line to 100 noisy lidar points |
| wide ($m < n$), fewer equations than unknowns | infinitely many answers; pick one you like | a 7-joint arm reaching a 6-D pose (redundancy) |

**Gaussian elimination** is how a computer solves the square case: subtract multiples of rows to turn $A$
into an upper-triangular matrix, then solve from the bottom up. Libraries store the result as an **LU
factorisation** $A = LU$ so they can reuse it for many right-hand sides. For symmetric positive definite
matrices (covariances, information matrices) the faster **Cholesky** factorisation $A = LL^\top$ is used,
and it is what [sigma-point filters](../../../sensing/state-estimation/sigma-point-kalman-filters/index.md)
call to spread their sample points.

**Conditioning.** Even a solvable system can be fragile. If tiny changes in $\mathbf b$ cause huge changes in
$\mathbf x$, the matrix is **ill-conditioned**. The **condition number** $\kappa = \sigma_{\max}/\sigma_{\min}$
(ratio of singular values, part 6) measures it. $\kappa = 1$ is perfect; $\kappa = 10^{8}$ means you lose
about eight digits of accuracy. Near a singularity, $\kappa$ blows up, which is why inverse kinematics goes
wild there.

## 5. Eigenvalues and eigenvectors

Most vectors change direction when a matrix acts on them. A few special ones do not: they only get scaled.

$$
A\mathbf v = \lambda\mathbf v
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf v$ | eigenvector (nonzero) | a direction the matrix does not turn |
| $\lambda$ | eigenvalue | how much that direction is stretched (negative flips it, complex means rotation) |
| $\det(A - \lambda I) = 0$ | characteristic equation | how you find the $\lambda$s: the values that make $A-\lambda I$ squash space |

</div>

For a $2\times2$ matrix, $\lambda^2 - (\operatorname{tr}A)\,\lambda + \det A = 0$, so the eigenvalues add up to
the trace and multiply to the determinant. In the widget, a rotation has no real eigenvectors (every
direction turns), a shear has one, and a symmetric matrix always has two that are perpendicular.

**Why robotics cares.**

- **Stability.** For a system $\dot{\mathbf x} = A\mathbf x$ (see [Differential equations](../differential-equations/index.md)),
  each eigenvalue is a mode: negative real part decays, positive grows, imaginary part oscillates. An
  [LQR](../../../acting/control/lqr/index.md) controller is designed so that the closed-loop eigenvalues all sit in the stable half.
- **Uncertainty shape.** A covariance matrix is symmetric, so its eigenvectors are perpendicular. They are the
  axes of the uncertainty ellipse, and the eigenvalues are the variances along them. That is how the ellipses
  in the [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md) widgets are drawn.
- **Surface normals.** Take the covariance of a small patch of lidar points; the eigenvector with the
  smallest eigenvalue is the direction the patch is thinnest in, which is its normal. This is **PCA**
  (principal component analysis), used in [Point cloud sampling and normals](../../../sensing/computer-vision/point-cloud-processing/index.md).

**Spectral theorem.** Any real symmetric matrix can be written $A = Q\Lambda Q^\top$ with $Q$ a rotation
(its columns are orthonormal eigenvectors) and $\Lambda$ diagonal. Rotate into the eigen-axes, scale each
axis, rotate back.

## 6. The singular value decomposition

Eigenvectors need a square matrix and do not always exist. The SVD works for **every** matrix, any shape:

$$
A = U\,\Sigma\,V^\top
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $V^\top$ | rotation in the input space | turn the input so its special directions line up with the axes |
| $\Sigma$ | diagonal, $\sigma_1 \ge \sigma_2 \ge \dots \ge 0$ | stretch each axis by a singular value (zero ones are squashed) |
| $U$ | rotation in the output space | turn the result to where it belongs |

</div>

So every matrix is **rotate, stretch, rotate**. The unit circle always becomes an ellipse (the purple curve in
the widget) whose radii are the singular values. The number of nonzero $\sigma$ is the rank, $\sigma_1$ is the
most the matrix can stretch any vector, and $\sigma_1/\sigma_n$ is the condition number.

Things the SVD does on a robot:

- **Best rotation between two point sets.** Given matched points, the SVD of their cross-covariance gives
  the rotation that aligns them (the Kabsch method). This is the inner step of ICP in
  [Scan matching](../../../sensing/localization-and-mapping/scan-matching/index.md).
- **Manipulability.** The SVD of an arm's Jacobian gives the "velocity ellipsoid": how easily the gripper
  can move in each direction. A zero singular value is a singularity.
- **Projecting onto rotations.** A rotation matrix that has drifted after many multiplications can be
  cleaned up by replacing $\Sigma$ with $I$.
- **Compression and denoising.** Keep the largest few $\sigma$ and drop the rest.

## 7. Least squares and the pseudoinverse

With more equations than unknowns (a tall $A$), there is usually no exact solution because the data is noisy.
Instead, find the $\mathbf x$ that makes the leftover error as small as possible:

$$
\min_{\mathbf x}\ \lVert A\mathbf x - \mathbf b\rVert^2 \quad\Longrightarrow\quad A^\top A\,\mathbf x = A^\top\mathbf b
$$

Those are the **normal equations**. Geometrically, $A\hat{\mathbf x}$ is the projection of $\mathbf b$ onto
the column space of $A$, and the leftover error is perpendicular to it. With measurement noise of covariance
$R$, weight each row by how much you trust it: $A^\top R^{-1}A\,\mathbf x = A^\top R^{-1}\mathbf b$. That
weighted version is the heart of the Kalman filter update and of [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md).

The **Moore–Penrose pseudoinverse** $A^+ = V\Sigma^+U^\top$ (invert the nonzero singular values, leave zeros as
zeros) handles every case at once: the least-squares answer for tall matrices, the smallest-norm answer for
wide ones. **Damped least squares** adds a small $\lambda^2 I$ so it behaves near singularities:

$$
\mathbf x = A^\top(AA^\top + \lambda^2 I)^{-1}\mathbf b
$$

That one line is how most [inverse kinematics](../../../acting/kinematics/inverse-kinematics/index.md)
solvers stay calm when the arm is stretched out. Calibrating a [magnetometer](../../../sensing/sensors/magnetometers/index.md)
(fitting an ellipsoid) or a [force-torque sensor](../../../sensing/sensors/force-torque-sensors/index.md)
(fitting a 6×6 matrix) is least squares too.

## 8. A field guide to special matrices

| Kind | Definition | Why it matters on a robot |
|---|---|---|
| Diagonal | only the diagonal is nonzero | independent axes: a noise covariance for sensors with uncorrelated channels |
| Symmetric | $A = A^\top$ | covariances, inertia tensors, Hessians. Real eigenvalues, perpendicular eigenvectors |
| Positive definite | $\mathbf x^\top A\mathbf x > 0$ for all $\mathbf x \ne 0$ | a valid covariance, a bowl-shaped cost. Cholesky works. A filter whose $P$ loses this has diverged |
| Orthogonal | $Q^\top Q = I$ | lengths and angles preserved. With $\det = +1$ it is a rotation, and $Q^{-1} = Q^\top$ is free |
| Skew-symmetric | $S^\top = -S$ | turns a cross product into a matrix: $\boldsymbol\omega\times\mathbf r = [\boldsymbol\omega]_\times\mathbf r$. Angular velocity lives here |
| Triangular | zeros above or below the diagonal | solved by simple substitution; the result of LU and Cholesky |
| Sparse | almost all entries zero | SLAM and trajectory optimisation have thousands of unknowns but each measurement touches only a few, so sparse solvers stay fast |
| Block | built from smaller matrices | a state $[\text{pose}; \text{velocity}; \text{bias}]$ gives covariances in blocks; each block is one relationship |

## 9. Where it shows up on the robot

| Idea | Lesson | What it does there |
|---|---|---|
| matrix–vector product | [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md) | predict $\mathbf x_{k+1} = F\mathbf x_k + B\mathbf u_k$, $P \leftarrow FPF^\top + Q$ |
| matrix product, chains | [Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md) | multiply joint transforms to place the tool |
| inverse, pseudoinverse | [Inverse kinematics](../../../acting/kinematics/inverse-kinematics/index.md), [Jacobians](../../../acting/kinematics/jacobians/index.md) | turn a desired tool motion into joint motions |
| linear systems | [Splines and smooth curves](../../../thinking/motion-planning/splines-and-curves/index.md) | solve for coefficients that hit every waypoint smoothly |
| eigenvectors, PCA | [Point cloud sampling and normals](../../../sensing/computer-vision/point-cloud-processing/index.md), [Clustering and shape fitting](../../../sensing/computer-vision/lidar-object-fitting/index.md) | surface normals, box orientation |
| SVD | [Scan matching: ICP and NDT](../../../sensing/localization-and-mapping/scan-matching/index.md) | best rotation between two scans |
| Cholesky | [Unscented and cubature Kalman filters](../../../sensing/state-estimation/sigma-point-kalman-filters/index.md) | matrix square root to place sigma points |
| least squares | [Magnetometers](../../../sensing/sensors/magnetometers/index.md), [Force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md), [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) | calibration, map optimisation |
| eigenvalues | [LQR](../../../acting/control/lqr/index.md), [Model predictive control](../../../acting/control/model-predictive-control/index.md) | stability of the closed loop |
| sparse matrices | [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) | solve maps with thousands of poses in milliseconds |
| skew-symmetric | [IMU](../../../sensing/sensors/imu/index.md), [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md) | integrate angular velocity into attitude |

## Worked example

A robot sees a wall with its lidar at three points (in metres): $(0, 1.1)$, $(1, 1.9)$, $(2, 3.0)$. Fit a
line $y = mx + c$ by least squares.

1. Write one equation per point, unknowns $\mathbf x = [m, c]^\top$:
   $A = \begin{bmatrix} 0 & 1 \\ 1 & 1 \\ 2 & 1 \end{bmatrix}$, $\mathbf b = \begin{bmatrix} 1.1 \\ 1.9 \\ 3.0 \end{bmatrix}$. Three equations, two unknowns: tall.
2. $A^\top A = \begin{bmatrix} 5 & 3 \\ 3 & 3 \end{bmatrix}$, $A^\top\mathbf b = \begin{bmatrix} 7.9 \\ 6.0 \end{bmatrix}$.
3. $\det(A^\top A) = 15 - 9 = 6$, so $(A^\top A)^{-1} = \tfrac16\begin{bmatrix} 3 & -3 \\ -3 & 5 \end{bmatrix}$.
4. $\mathbf x = \tfrac16\begin{bmatrix} 3(7.9) - 3(6.0) \\ -3(7.9) + 5(6.0) \end{bmatrix} = \begin{bmatrix} 0.95 \\ 1.05 \end{bmatrix}$.
5. The wall is $y = 0.95x + 1.05$. Residuals: $1.1 - 1.05 = 0.05$, $1.9 - 2.0 = -0.1$, $3.0 - 2.95 = 0.05$. They add to
   zero and are perpendicular to both columns of $A$, exactly as the geometry promised.

## Try it yourself

1. In the widget, find a matrix with det = 0 that is not all zeros. What does the grid collapse onto? Which
   vectors get sent to zero (the null space)?
2. Set $a = d = \cos 45°$, $b = -c = -\sin 45°$ (about 0.7). Check that det = 1, the singular values are both 1,
   and the eigenvalues are complex. Why does a rotation have no real eigenvector?
3. Choose the symmetric preset. Confirm the amber eigenvectors line up with the purple ellipse's axes.
   Now make it non-symmetric (change $b$ only). What happens to that alignment?
4. Show by hand that the residual vector in the worked example is orthogonal to both columns of $A$.
5. For a 7-joint arm, the Jacobian is $6\times7$. What is the smallest possible dimension of its null space,
   and what does motion in that null space look like on the real arm? (Answer: at least 1; the elbow can
   swing while the hand stays still.)

## Key takeaways

- A vector is a list of numbers you can draw; a matrix is a machine that moves space, and its columns show where the axes land.
- Multiplying matrices chains machines; order matters.
- Determinant zero means information is lost: the matrix cannot be inverted, and on a robot that is a singularity.
- Eigenvectors are directions a matrix only stretches. They decide stability and the shape of uncertainty.
- The SVD says every matrix is rotate, stretch, rotate. It powers ICP, manipulability and the pseudoinverse.
- Least squares finds the best answer when the data disagrees, and weighted least squares is the core of estimation.

## Learn more

<!-- kb:resources -->
- :material-play-circle-outline: [Essence of linear algebra](https://www.3blue1brown.com/topics/linear-algebra) <span class="kb-summary">· 3Blue1Brown (Grant Sanderson) · video · free</span><br><span class="kb-summary">Short animated videos that make matrices, determinants and eigenvectors feel geometric.</span>
- :material-school-outline: [MIT 18.06: Linear Algebra](https://ocw.mit.edu/courses/18-06-linear-algebra-spring-2010/) <span class="kb-summary">· Gilbert Strang, MIT OpenCourseWare · course · free</span><br><span class="kb-summary">The classic full course, with lectures, notes and problem sets.</span>
- :material-bookshelf: [Introduction to Applied Linear Algebra (VMLS)](https://web.stanford.edu/~boyd/vmls/) <span class="kb-summary">· Stephen Boyd and Lieven Vandenberghe · book · free</span><br><span class="kb-summary">Vectors, matrices and least squares with applications; free PDF and Python companion.</span>

<!-- /kb:resources -->
