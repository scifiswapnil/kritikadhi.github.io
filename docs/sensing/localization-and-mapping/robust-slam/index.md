---
id: robust-slam
title: "Outliers and robust SLAM"
summary: "One wrong loop closure can fold a whole map. Robust SLAM rejects bad measurements in the front end (RANSAC, consistency checks) and down-weights the rest in the back end with robust losses and graduated non-convexity."
difficulty: advanced
status: draft
order: 80
prerequisites: ["factor-graphs"]
also_in: []
tags: [slam, outliers, robust-estimation, m-estimator, irls, gnc, ransac, pcm, loop-closure, slam-handbook]
resources: []
added: 2026-12-20
---

# Outliers and robust SLAM

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Factor graphs and MAP estimation](../factor-graphs/index.md)</p>

<!-- /kb:meta -->

## The idea

Least squares assumes every measurement is "roughly right". Real front ends are not that polite. A
feature matcher pairs two different windows that look alike. Place recognition decides a corridor on
floor 3 is the same as the one on floor 2. Those **outliers** are not slightly wrong; they are wrong by
metres. Because least squares *squares* the error, one huge residual outweighs hundreds of good ones,
and the optimiser happily bends the whole map to please it.

SLAM systems defend in two layers:

- **Front end: reject before you trust.** RANSAC repeatedly fits a model to a tiny random subset and
  keeps the one most measurements agree with. Pairwise consistency maximisation (PCM) checks loop
  closures *against each other* and keeps the largest mutually consistent set (a maximum clique).
- **Back end: don't let anything shout.** Replace the square with a **robust loss** $\rho$ that grows
  slowly (or stops growing) for large errors. Solve it as a sequence of weighted least-squares problems,
  re-weighting each measurement by how believable it currently looks. Because robust losses are
  non-convex, **graduated non-convexity (GNC)** starts with a smooth, convex version and slowly bends it
  into the real loss, so a bad starting guess is less likely to trap you.

## The equation

$$
\mathbf x^{\star} = \arg\min_{\mathbf x} \sum_i \rho\big(r_i(\mathbf x)\big)
\quad\text{solved by IRLS:}\quad
w_i \leftarrow \frac{\rho'(r_i)}{2\,r_i},\qquad
\mathbf x \leftarrow \arg\min_{\mathbf x} \sum_i w_i\, r_i(\mathbf x)^2
$$

Some common choices, with inlier threshold $c$:

$$
\rho_{\text{Huber}} = \begin{cases} r^2 & |r|\le c \\ 2c|r| - c^2 & \text{else} \end{cases}
\qquad
\rho_{\text{GM}} = \frac{c^2 r^2}{c^2 + r^2}
\qquad
\rho_{\text{TLS}} = \min(r^2, c^2)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $r_i(\mathbf x)$ | residual | how far measurement $i$ disagrees with the current map |
| $\rho$ | robust loss | the penalty; flat or slowly growing for big $r$, so outliers stop pulling |
| $\rho'(r)$ | influence | how hard a measurement pulls on the solution; near zero for robust losses at large $r$ |
| $w_i$ | weight | the measurement's current credibility, between 0 and 1 |
| $c$ | threshold | the largest error you still expect from a good measurement |

</div>

IRLS alternates two easy problems: given the map, decide how much to trust each measurement; given the
trust, fit the map. Huber is convex but never fully ignores an outlier; Geman-McClure and truncated least
squares ignore outliers completely but need a good start, which GNC provides.

## See it

Fit a line through points where a fraction are outliers, a quarter of them in a misleading cluster. Points
fade as their weight drops. The inset shows the loss (blue) and the weight it implies (violet).

<div class="kb-widget" data-widget="robust-fit"></div>

## Worked example

Five range readings of a wall: 2.01, 1.98, 2.02, 1.99 and 5.00 m (a reflection). The least-squares
answer is the mean, **2.60 m**: one bad reading moved it 60 cm. With truncated least squares and
$c = 0.1$ m, starting from the mean fails: every residual is larger than $c$, so every weight is zero and
there is nothing left to fit. That is the bad-start problem GNC exists to solve. Start from the median,
2.01 m, instead. Now the first four residuals are under 0.1 m (weight 1) and the fifth is 2.99 m (weight 0).
The weighted mean is **2.00 m**, and the reflection has no influence at all.

## Try it yourself

1. Set the method to least squares and raise outliers from 0 to 0.3. How quickly does the fit break?
2. Switch to truncated least squares at 50 % outliers, GNC off, and press "New data" a few times. Now tick GNC and repeat. How often does each fail, and why does the starting point matter?
3. Compare Huber and truncated least squares at 60 % outliers. Which still has outliers pulling on it?
4. Try RANSAC at 70 % outliers and press "New data" a few times. When does it fail?

## Key takeaways

- Outliers come mostly from wrong data association: mismatched features and false loop closures.
- Squared losses give outliers unbounded influence; robust losses cap it.
- Front-end rejection (RANSAC for small models, PCM for loop closures) and back-end robust losses are complementary.
- IRLS solves robust problems as repeated weighted least squares; GNC makes non-convex losses work without a good initial guess.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 3, Robustness to Incorrect Data Association and Outliers** (Yang, Mangelson, Chang, Shi,
    Carlone). §3.1 shows how outliers wreck least squares on real datasets, §3.2 covers RANSAC and
    graph-theoretic rejection (PCM, maximum clique), and §3.3 derives IRLS, Black-Rangarajan duality and
    graduated non-convexity.
    [Open the book (PDF page 91)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
