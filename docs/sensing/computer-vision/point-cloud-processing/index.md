---
id: point-cloud-processing
title: "Point cloud sampling and normals"
summary: "Thin out a huge lidar or depth cloud without losing its shape (voxel grid, random and farthest-point sampling), then estimate a surface normal at each point from the shape of its neighbourhood."
difficulty: intermediate
status: draft
prerequisites: ["lidar-and-radar", "linear-algebra-essentials"]
also_in: []
tags: [point-cloud, lidar, pca, normals, downsampling, pythonrobotics]
resources: []
added: 2026-12-20
---

# Point cloud sampling and normals

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Lidar and radar](../../sensors/lidar-and-radar/index.md), [Linear algebra essentials](../../../foundations/mathematics/linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Clustering and shape fitting for lidar](../lidar-object-fitting/index.md)</p>

<!-- /kb:meta -->

## The idea

A modern lidar produces over a million points a second. Most algorithms ([scan matching](../../localization-and-mapping/scan-matching/index.md),
segmentation, mapping) don't need them all, and they need to know which way each surface **faces**. Two
classic first steps:

**Down-sampling** keeps the shape with fewer points:

- **Voxel grid:** cut space into cubes of size $h$ and replace all points in a cube by their centroid. Even density, fast, the default in PCL and Open3D.
- **Random sampling:** keep each point with probability $p$. Trivial, but dense areas stay dense.
- **Farthest point sampling:** repeatedly add the point farthest from those already picked. Spreads points evenly over the shape; used by PointNet++-style networks.

**Normal estimation** looks at the $k$ nearest neighbours of a point. If they lie on a flat patch, their
spread is wide in two directions and thin in the third. The thin direction is the normal. That is
principal component analysis (PCA) on a tiny neighbourhood.

## The equation

For a point with neighbours $\mathbf p_1..\mathbf p_k$ and centroid $\bar{\mathbf p}$:

$$
C = \frac1k \sum_{i=1}^{k} (\mathbf p_i - \bar{\mathbf p})(\mathbf p_i - \bar{\mathbf p})^\top,\qquad
C\,\mathbf n = \lambda_\text{min}\,\mathbf n,\qquad
\text{surface variation } \sigma = \frac{\lambda_\text{min}}{\lambda_1 + \lambda_2 + \lambda_3}
$$

Voxel grid: $\displaystyle \mathbf p_\text{voxel} = \frac{1}{|V|}\sum_{\mathbf p \in V} \mathbf p$ for each occupied voxel $V$ with key $\lfloor \mathbf p / h \rfloor$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf p_i$ | neighbours | the $k$ points closest to the one we care about |
| $C$ | covariance matrix | the shape of that little cloud: which directions it spreads in |
| $\lambda_\text{min},\ \mathbf n$ | smallest eigenpair | the direction the cloud is thinnest in: the surface normal |
| $\sigma$ | surface variation | near 0 on flat patches, larger on edges, corners and noise |
| $\lfloor \mathbf p / h \rfloor$ | voxel key | which cube of size $h$ a point falls into |

</div>

A normal from PCA has no sign: $\mathbf n$ and $-\mathbf n$ are equally valid. The usual fix is to flip it to
point toward the sensor, as the widget does.

## See it

A 2D slice through a scene: wavy ground, a barrel and a wall. Each kept point shows its normal.

<div class="kb-widget" data-widget="point-cloud"></div>

## Worked example

Neighbours $(0,0), (1,0.1), (2,0), (3,-0.1)$. Centroid $(1.5, 0)$. $C = \frac14\begin{bmatrix} 5 & -0.2 \\ -0.2 & 0.02\end{bmatrix}$
$= \begin{bmatrix} 1.25 & -0.05 \\ -0.05 & 0.005\end{bmatrix}$. Eigenvalues $\approx 1.252$ and $0.003$.
The small one's eigenvector is about $(0.04, 1)$: the normal points almost straight up, as it should for a nearly flat line along $x$.

## Try it yourself

1. With voxel grid, raise the voxel size until the barrel loses its shape. What size is that, compared to the barrel radius?
2. Switch to farthest point with the same number of points. Where does it spend its points compared with random?
3. Set $k = 3$ and add noise. Why do normals flicker? What happens with $k = 40$ near the barrel's edge?
4. Where are the red (high surface variation) normals? How could you use that to find edges and corners?

## Key takeaways

- Voxel grids give even, controllable density and are the standard first step on lidar data.
- Farthest point sampling covers the shape evenly at a fixed point count.
- Normals come from PCA of the $k$-neighbourhood: the eigenvector of the smallest eigenvalue.
- Choosing $k$ (or a radius) trades noise robustness against smoothing over corners.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/point_cloud_sampling">Mapping/point_cloud_sampling</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/normal_vector_estimation">Mapping/normal_vector_estimation</a> by Atsushi Sakai and contributors (MIT License). The widget is a 2D browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
