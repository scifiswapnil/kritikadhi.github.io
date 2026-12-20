---
id: visual-slam
title: "Visual SLAM and bundle adjustment"
summary: "Track keypoints across camera frames, then jointly adjust every camera pose and 3D point so their reprojections land on the observed pixels. That joint fit, bundle adjustment, is the back end of most visual SLAM."
difficulty: advanced
status: draft
order: 95
prerequisites: ["cameras", "factor-graphs", "poses-on-manifolds"]
also_in: []
tags: [slam, visual-slam, visual-odometry, bundle-adjustment, reprojection-error, keypoints, orb-slam, slam-handbook]
resources: []
added: 2026-12-20
---

# Visual SLAM and bundle adjustment

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Cameras](../../sensors/cameras/index.md), [Factor graphs and MAP estimation](../factor-graphs/index.md), [Poses on manifolds: Lie groups for SLAM](../poses-on-manifolds/index.md)</p>

<!-- /kb:meta -->

## The idea

A camera gives you directions, not distances. Each pixel says "there is something along this ray".
See the same corner from two places and the two rays cross: now you know where the corner is, *if* you
know where the camera was. Know where enough corners are and you can work out where the camera was.
Visual SLAM solves both at once.

A typical keypoint-based pipeline has three parts:

1. **Visual odometry front end.** Detect keypoints (corners, ORB/SIFT features), match them to the
   previous frames, and get a rough pose with a minimal solver inside RANSAC.
2. **Mapping back end.** Keep a set of **keyframes** and refine every keyframe pose and every 3D point
   together by **bundle adjustment (BA)**: minimise the distance, in pixels, between where each point
   *should* appear and where it was actually observed (the **reprojection error**). The name comes from
   adjusting the bundles of rays until they meet.
3. **Place recognition.** Recognise revisited places (bag-of-words, learned descriptors), add loop
   closures and relocalise after tracking is lost.

**Direct** methods (LSD-SLAM, DSO) skip keypoints and minimise brightness differences of pixels instead
(the *photometric* error); the back end is the same idea. A single camera cannot tell a small nearby scene
from a large distant one, so monocular SLAM has an unknown **scale**, fixed by stereo, depth, an IMU or
wheel odometry.

## The equation

$$
\{\mathbf T_i, \mathbf p_j\}^\star = \arg\min \sum_{(i,j)\,\in\,\text{obs}} \rho\Big(\big\lVert \mathbf u_{ij} - \pi\big(\mathbf T_i^{-1}\mathbf p_j\big)\big\rVert^2_{\Sigma}\Big),
\qquad
\pi\!\left(\begin{bmatrix}X\\Y\\Z\end{bmatrix}\right) = \begin{bmatrix} f_x X/Z + c_x \\ f_y Y/Z + c_y \end{bmatrix}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf T_i$ | camera pose | where keyframe $i$ was and which way it looked |
| $\mathbf p_j$ | 3D point | a landmark in the world |
| $\mathbf T_i^{-1}\mathbf p_j$ | point in camera frame | the landmark as camera $i$ sees it |
| $\pi(\cdot)$ | pinhole projection | divide by depth and scale by focal length: where it lands on the image |
| $\mathbf u_{ij}$ | observed keypoint | the pixel where the matcher actually found it |
| $\rho$ | robust loss | usually Huber, to survive the odd bad match ([robust SLAM](../robust-slam/index.md)) |

</div>

Bundle adjustment is just a [factor graph](../factor-graphs/index.md) with one reprojection factor per
observation. Its special structure (cameras never link to cameras directly) lets solvers eliminate all
points first with the Schur complement, leaving a small camera-only system.

## See it

A top-down 2D world: six 1D cameras (C1 fixed) watch 14 points. Thin rays show each measured
direction; red segments show how far each estimated point is from its ray. The strips at the bottom are
the camera "images": tick = measured pixel, red dot = predicted pixel.

<div class="kb-widget" data-widget="bundle-adjustment"></div>

## Worked example

A camera with focal length $f = 500$ px looks along $+Z$. A point estimated at
$(X, Y, Z) = (0.20, -0.10, 4.0)$ m projects to $u = 500 \cdot 0.20/4.0 = 25$ px and
$v = 500 \cdot (-0.10)/4.0 = -12.5$ px from the image centre. The keypoint was observed at $(28, -12)$, so
the reprojection error is $(3, 0.5)$ px, about 3 px. BA nudges this point, and the camera, to shrink
that error, while doing the same for every other observation. Doubling every distance (point at
$Z = 8$ m, cameras twice as far apart) gives exactly the same pixels, which is the scale ambiguity.

## Try it yourself

1. Press "One LM step" a few times. Which shrinks first, the red segments or the error in the image strips?
2. Untick the odometry factor and solve. The pixels fit, but compare the points with the truth. What happened?
3. Set the initial error to 1.0. Does it still converge? What does a visual SLAM system do to get a good start?
4. Raise keypoint noise to 5 px. How does the final point error scale with pixel noise?

## Key takeaways

- Visual SLAM = front end (keypoints, matching, minimal solvers, RANSAC) + back end (bundle adjustment) + place recognition.
- Bundle adjustment jointly refines camera poses and 3D points by minimising reprojection error.
- Direct methods minimise photometric error instead of keypoint error.
- Monocular vision cannot observe scale; stereo, depth, IMU or odometry fix it.
- Keyframes and the Schur complement keep BA real-time.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 7, Visual SLAM** (Engel, Tardós, Civera, Chli, Leutenegger, Dellaert, Cremers). §7.2 walks
    through the full pipeline, §7.3 covers camera models, keypoints, reprojection and photometric error,
    §7.4 goes deeper into image alignment and solving BA, and §7.8 adds IMUs and GPS. For visual-inertial
    odometry and IMU preintegration see **Chapter 11**; for learned matching, DROID-SLAM and MASt3R see
    **Chapter 13**.
    [Open the book (PDF page 209)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
