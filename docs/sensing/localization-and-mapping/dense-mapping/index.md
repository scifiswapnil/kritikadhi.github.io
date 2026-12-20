---
id: dense-mapping
title: "Dense maps: TSDF and distance fields"
summary: "Beyond landmarks: store the whole surface. A truncated signed distance field averages many noisy depth scans into a smooth surface, and a Euclidean distance field built from it tells a planner how far every point is from collision."
difficulty: intermediate
status: draft
order: 90
prerequisites: ["occupancy-grid-mapping", "depth-cameras"]
also_in: []
tags: [mapping, dense-mapping, tsdf, esdf, signed-distance, voxels, surfels, meshes, slam-handbook]
resources: []
added: 2026-12-20
---

# Dense maps: TSDF and distance fields

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Occupancy grid mapping](../occupancy-grid-mapping/index.md), [Depth cameras](../../sensors/depth-cameras/index.md)</p>

<!-- /kb:meta -->

## The idea

A landmark map is a handful of points: enough to localise, useless for not hitting things. Planning,
manipulation and AR need **dense** maps that describe every surface. There are two big families:

- **Occupancy**: every cell holds "how likely is something here" ([occupancy grids](../occupancy-grid-mapping/index.md)).
  Good for "is this space free?".
- **Distance fields**: every cell holds "how far to the nearest surface", negative inside objects. The
  surface is wherever the field crosses zero, so it can be found with sub-cell accuracy.

Computing the true nearest distance from noisy scans is expensive, so mapping systems store the
**projective** distance along each beam instead, and only near the surface (truncated to $\pm\tau$):
a **TSDF**. Each new scan is folded in with a running weighted average, which cancels noise the way
taking many photos and averaging them does. KinectFusion, Voxblox and nvblox all work this way, and
the meshes you see from handheld 3D scanners are extracted from the TSDF's zero crossing.

For planning, a second pass turns the surface into a full **Euclidean signed distance field (ESDF)**, so
"how far is the robot from collision, and which way is away?" is a single lookup plus a gradient.

## The equation

For a beam from the sensor with measured range $z$, a cell at distance $s$ along the beam gets

$$
d = \operatorname{clip}\big(z - s,\ -\tau,\ \tau\big),\qquad
D \leftarrow \frac{W D + w\,d}{W + w},\qquad W \leftarrow W + w
$$

and the surface is the set of points where $D = 0$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $z - s$ | projective signed distance | how far in front of (positive) or behind (negative) the measured surface this cell is, along the beam |
| $\tau$ | truncation distance | only cells within $\tau$ of a hit are updated; far-away cells keep their old values |
| $D$ | fused TSDF value | the average signed distance seen so far |
| $W,\ w$ | accumulated and new weight | how many (and how trustworthy) observations went into $D$ |
| $D = 0$ | zero crossing | the reconstructed surface |

</div>

A cell's value is just the average of what every beam through it said. Noise averages away; the zero
crossing settles onto the true surface.

## See it

A range sensor visits poses on a loop through a room with four objects. Raise the number of fused scans
and watch the extracted surface (black dots) tighten onto the dashed truth. Switch the view to see the
weights or the distance field a planner would use.

<div class="kb-widget" data-widget="tsdf-fusion"></div>

## Worked example

A cell sits 1.00 m along a beam. Three scans measure the wall at 1.06, 0.97 and 1.03 m, with
$\tau = 0.2$ m and weight 1 each. The projective distances are $+0.06$, $-0.03$, $+0.03$ m. The running
average goes $0.06 \to 0.015 \to 0.02$ m. So the fused field says the surface is 2 cm beyond this cell,
at 1.02 m: the mean of the three readings, obtained without ever storing them.

## Try it yourself

1. Fuse one scan with 10 cm noise and note the surface error. Now fuse 24. By roughly what factor does it shrink?
2. Set the truncation to 0.1 m with 15 cm noise. Why does the surface get holes?
3. Set truncation to 0.8 m. What goes wrong near the thin gap between objects?
4. Switch to the ESDF view. Where would a planner find the most clearance?

## Key takeaways

- Dense maps describe whole surfaces; the main families are occupancy, distance fields, points, surfels and meshes.
- A TSDF stores projective signed distance near surfaces and fuses scans with a weighted running average.
- The surface is the zero crossing, recoverable with sub-voxel accuracy and turned into a mesh by marching cubes.
- An ESDF derived from the map gives planners distance and gradient to the nearest obstacle in one lookup.
- Truncation trades noise robustness against thin-structure detail; voxel hashing keeps memory proportional to observed surface.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 5, Dense Map Representations** (Reijgwart, Behley, Vidal-Calleja, Oleynikova, Ott,
    Stachniss, Kim). §5.2 introduces occupancy and distance fields, §5.3 surveys representations and data
    structures (octrees, voxel hashing), §5.4 builds maps from points, surfels, meshes, voxels, Gaussian
    processes and neural networks, and §5.5 helps choose one for your task. For neural fields and Gaussian
    splatting, continue with **Chapter 14**.
    [Open the book (PDF page 135)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
