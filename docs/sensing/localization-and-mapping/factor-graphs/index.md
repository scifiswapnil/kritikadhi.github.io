---
id: factor-graphs
title: "Factor graphs and MAP estimation"
summary: "The language modern SLAM is written in: unknowns are nodes, measurements are factors, and the best map is one sparse least-squares solve. Variable ordering decides how fast that solve is."
difficulty: advanced
status: draft
order: 60
prerequisites: ["graph-based-slam", "probability-and-gaussians", "optimization-basics"]
also_in: []
tags: [slam, factor-graph, map-estimation, least-squares, sparsity, cholesky, isam, slam-handbook]
resources: []
added: 2026-12-20
---

# Factor graphs and MAP estimation

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Graph-based SLAM](../graph-based-slam/index.md), [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md), [Optimization basics](../../../foundations/mathematics/optimization-basics/index.md) &nbsp;·&nbsp; **Leads to:** [Poses on manifolds: Lie groups for SLAM](../poses-on-manifolds/index.md), [Outliers and robust SLAM](../robust-slam/index.md), [Visual SLAM and bundle adjustment](../visual-slam/index.md), [IMU preintegration and visual-inertial odometry](../imu-preintegration/index.md)</p>

<!-- /kb:meta -->

## The idea

Write down everything you want to know as **variables**: robot poses, landmark positions, IMU biases,
calibration. Write down everything you measured as **factors**: small functions that each touch only
the few variables the measurement is about. An odometry reading touches two consecutive poses. A
landmark sighting touches one pose and one landmark. A GPS fix touches one pose.

Draw it and you get a **factor graph**: round nodes for variables, small squares for factors, edges
showing who touches whom. The picture is more than a diagram. Under Gaussian noise, finding the most
probable values of all variables (the **MAP estimate**) turns into a sum of squared, noise-weighted errors,
one term per factor, and the graph's shape tells you exactly where the resulting matrix has non-zeros.

That is why the factor graph became the common language of SLAM: one formulation covers landmarks,
pose graphs, visual bundle adjustment, lidar odometry and inertial preintegration, and the same sparse
solvers (GTSAM, g2o, Ceres) handle all of them. [Graph-based SLAM](../graph-based-slam/index.md) is the
special case where every factor links two poses.

## The equation

$$
\mathbf x^{\text{MAP}} = \arg\max_{\mathbf x} \prod_k \phi_k(\mathbf x_k)
= \arg\min_{\mathbf x} \sum_k \big\lVert h_k(\mathbf x_k) - \mathbf z_k \big\rVert^2_{\Sigma_k}
$$

Linearise every $h_k$ at the current guess, stack the whitened Jacobians into one tall sparse matrix $A$
and right-hand side $\mathbf b$, and each Gauss-Newton step solves

$$
\underbrace{A^\top A}_{\Lambda}\ \boldsymbol\delta = A^\top \mathbf b
\qquad\text{via}\qquad \Lambda = R^\top R \ \ (\text{sparse Cholesky}).
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\phi_k(\mathbf x_k)$ | factor | how well the variables it touches agree with measurement $k$ (a Gaussian bump) |
| $\mathbf x_k$ | the factor's variables | only the two or three unknowns this measurement is about |
| $\lVert e\rVert^2_{\Sigma}$ | Mahalanobis norm, $e^\top\Sigma^{-1}e$ | the error, scaled so precise sensors count more |
| $\Lambda = A^\top A$ | information matrix | non-zero at $(i, j)$ only if some factor touches both $i$ and $j$ |
| $R$ | Cholesky factor | what the solver actually computes; it can have extra non-zeros, called **fill-in** |

</div>

Multiply probabilities, take minus the log, and products become sums of squares. The graph is sparse, so
$\Lambda$ is sparse, so the solve is fast, *as long as you eliminate variables in a good order*.

## See it

Five poses on a line ($x_0 \dots x_4$) and two landmarks ($l_1, l_2$). Each variable is drawn at its
current MAP estimate with an amber ±1σ bar. Below: the information matrix and its Cholesky factor in
the elimination order you pick. Red cells are fill-in.

<div class="kb-widget" data-widget="factor-graph"></div>

## Worked example

Two poses, one landmark, all 1D. A prior says $x_0 = 0$ ($\sigma = 0.1$), odometry says $x_1 - x_0 = 1$
($\sigma = 0.2$), and $x_1$ sees the landmark at $l - x_1 = 0.5$ ($\sigma = 0.1$). The three factors give

$$
A = \begin{bmatrix} 10 & 0 & 0 \\ -5 & 5 & 0 \\ 0 & -10 & 10 \end{bmatrix},\quad
\mathbf b = \begin{bmatrix} 0 \\ 5 \\ 5 \end{bmatrix},\quad
\Lambda = A^\top A = \begin{bmatrix} 125 & -25 & 0 \\ -25 & 125 & -100 \\ 0 & -100 & 100 \end{bmatrix}.
$$

$\Lambda_{0,2} = 0$ because no factor touches both $x_0$ and $l$. Solving gives $x_0 = 0$, $x_1 = 1$,
$l = 1.5$: with only one measurement per link there is nothing to argue about. Add a second, conflicting
landmark sighting and the solution becomes a weighted compromise, exactly as in the widget.

## Try it yourself

1. Turn off the prior. Why does the readout say there is no unique answer, even though every factor is still there?
2. With the prior on, turn off odometry. Which variables still have small error bars, and why?
3. Compare the three elimination orders with the loop closure off, then on. Which order causes the most fill-in, and which the least?
4. Raise odometry noise to 0.5 m. Which variable's error bar grows most? Now add the loop closure.

## Key takeaways

- A factor graph is a bipartite graph of unknowns and measurements; under Gaussian noise its MAP estimate is a nonlinear least-squares problem.
- The sparsity of the information matrix mirrors the graph: a non-zero only where a factor links two variables.
- Solvers factorise that matrix; the elimination order controls fill-in and therefore speed. Libraries pick it with heuristics such as COLAMD.
- Incremental solvers (iSAM2 and its Bayes tree) update only the part of the factorisation that new measurements affect, which is how SLAM runs in real time.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 1, Factor Graphs for SLAM** (Dellaert, Kaess, Barfoot). §1.1–1.2 build the graph and the
    MAP-to-least-squares step, §1.4 compares Gauss-Newton, Levenberg-Marquardt and Dogleg, §1.5–1.6 cover
    sparsity and variable elimination, and §1.7 explains the Bayes tree behind incremental SLAM.
    [Open the book (PDF page 35)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }
    · [Handbook repository](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
