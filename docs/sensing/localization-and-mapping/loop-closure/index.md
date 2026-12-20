---
id: loop-closure
title: "Loop closure and place recognition"
summary: "Recognising that you are back somewhere you have been is what stops SLAM drift. Compress each view into a compact descriptor, search the past for a match, then verify it geometrically before trusting it."
difficulty: intermediate
status: draft
order: 55
prerequisites: ["odometry", "scan-matching"]
also_in: []
tags: [slam, loop-closure, place-recognition, bag-of-words, scan-context, perceptual-aliasing, slam-handbook]
resources: []
added: 2026-12-20
---

# Loop closure and place recognition

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Odometry](../odometry/index.md), [Scan matching: ICP and NDT](../scan-matching/index.md)</p>

<!-- /kb:meta -->

## The idea

[Odometry](../odometry/index.md) drifts. The only cure is to notice "I have been here before" and tell the
back end. That is a **loop closure**, an edge between today's pose and an old one, and in a
[pose graph](../graph-based-slam/index.md) it snaps the whole drifted trajectory back into shape.

Finding loop closures has three steps:

1. **Describe.** Squash each camera image or lidar scan into a compact **descriptor**: a bag-of-words
   histogram of visual features (DBoW), a learned global vector (NetVLAD), or for lidar a ring-and-sector
   summary of the scan (Scan Context).
2. **Search.** Compare the current descriptor with all past ones (fast, with an index) and pick the most
   similar, skipping the last few seconds, which trivially look alike.
3. **Verify.** A similar descriptor is only a hint. Check the geometry: match features or run
   [ICP](../scan-matching/index.md), and see if a sensible relative pose fits with enough inliers.
   Check it against odometry and against other loop closures ([robust SLAM](../robust-slam/index.md)).

Step 3 matters because of **perceptual aliasing**: two different places that look the same, such as
identical office corridors, car-park levels or rows in a warehouse. Accepting one false loop closure
can fold the map, so systems prefer to miss a true loop than accept a false one.

## The equation

Descriptor similarity and the decision, for current pose $i$ and older pose $j$:

$$
s_{ij} = \frac{\mathbf d_i^\top \mathbf d_j}{\lVert\mathbf d_i\rVert\,\lVert\mathbf d_j\rVert},
\qquad
j^\star = \arg\max_{j\,<\,i-\Delta} s_{ij},
\qquad
\text{accept if } s_{ij^\star} > \tau \ \text{and the geometric check passes}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf d_i$ | descriptor | a short fingerprint of what the robot sees at pose $i$ |
| $s_{ij}$ | similarity | 1 if two fingerprints are identical, near 0 if unrelated |
| $\Delta$ | exclusion window | ignore the last few poses; of course they look like now |
| $\tau$ | threshold | how similar is similar enough; higher means fewer false alarms and more misses |
| geometric check | verification | does a real rigid motion explain the match, and is it consistent with odometry? |

</div>

High threshold: precise but forgetful. Low threshold: finds every loop and some that are not there.
Verification lets you lower the threshold safely.

## See it

The robot drives round room A, then round room B, then back through room A. Its descriptor is the
sorted list of distances to the nearest landmarks in range (it does not change when the robot turns), and
similarity is $e^{-\lVert\mathbf d_i - \mathbf d_j\rVert^2/\sigma^2}$ rather than the cosine above. On the right, the similarity matrix: bright off-diagonal
streaks are revisits. Room B can be made an exact copy of room A.

<div class="kb-widget" data-widget="place-recognition"></div>

## Worked example

Two descriptors with four bins: $\mathbf d_i = (2, 1, 0, 1)$ and $\mathbf d_j = (2, 1, 1, 0)$. The dot
product is $4 + 1 + 0 + 0 = 5$, each norm is $\sqrt 6$, so $s_{ij} = 5/6 \approx 0.83$. With $\tau = 0.8$
this is a candidate. Geometric verification then aligns the two scans; if ICP converges with a residual
of a few centimetres and the relative pose agrees with what drifted odometry allows, the edge is added.

## Try it yourself

1. Untick the copied room and lower the threshold to 0.5. Where do the false loop closures appear? Raise it until they vanish.
2. Tick the copied room again. Why does no threshold get rid of the false matches now?
3. Turn on the odometry gate. Which loop closures survive? When could the gate itself fail?
4. Shorten the sensor range to 2 m, gate off. Why do false matches multiply?

## Key takeaways

- Loop closures are what keep SLAM error bounded; odometry alone always drifts.
- Place recognition compresses views into descriptors and searches the past for similar ones.
- Perceptual aliasing makes false matches inevitable; verify with geometry and consistency checks.
- A false loop closure is far more harmful than a missed one, so systems tune for precision.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 8, LiDAR SLAM**, §8.3 (lidar place recognition: problem definition and methods such as
    Scan Context); **Chapter 7, Visual SLAM**, §7.2.3 and §7.3.6 (visual place recognition and
    relocalisation); **Chapter 9**, §9.3 (radar place recognition); and **Chapter 3**, §3.2.2, for checking
    loop closures against each other (pairwise consistency maximisation).
    [Open the book (PDF page 252)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
