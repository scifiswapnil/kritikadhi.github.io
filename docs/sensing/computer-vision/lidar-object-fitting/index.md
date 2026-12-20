---
id: lidar-object-fitting
title: "Clustering and shape fitting for lidar"
summary: "Turn a raw lidar scan into objects: group points with k-means, then fit a circle to poles and an L-shaped rectangle to cars to get their size, position and heading."
difficulty: intermediate
status: draft
prerequisites: ["point-cloud-processing", "optimization-basics"]
also_in: []
tags: [lidar, clustering, kmeans, circle-fitting, rectangle-fitting, object-detection, pythonrobotics]
resources: []
added: 2026-12-20
---

# Clustering and shape fitting for lidar

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Point cloud sampling and normals](../point-cloud-processing/index.md), [Optimization basics](../../../foundations/mathematics/optimization-basics/index.md)</p>

<!-- /kb:meta -->

## The idea

A self-driving car's lidar sees thousands of dots, not "a car, a pole, a cyclist". Before any tracking or
planning it needs **objects**. A classical pipeline (still used next to neural detectors, because it is
fast and explainable):

1. **Cluster** the points into groups that belong together. Here, **k-means**: guess $k$ centres, give each
   point to its nearest centre, move each centre to the mean of its points, repeat.
2. **Fit a shape** to each cluster:
    - a **circle** for poles, trunks and pedestrians: a linear least-squares problem;
    - a **rectangle** for vehicles: lidar only sees one or two sides (an "L"), so search over headings and keep
      the one where the points hug the box edges best.

## The equation

k-means minimises the within-cluster spread:

$$
\min_{\{\mathbf c_j\}} \sum_{i} \min_j \lVert \mathbf p_i - \mathbf c_j \rVert^2
$$

Circle fit (algebraic, Kåsa): write the circle as $x^2 + y^2 + Dx + Ey + F = 0$ and solve the **linear** least squares

$$
\begin{bmatrix} x_i & y_i & 1 \end{bmatrix}\begin{bmatrix} D \\ E \\ F\end{bmatrix} \approx -(x_i^2 + y_i^2),
\qquad
\text{centre } \left(-\tfrac D2, -\tfrac E2\right),\quad r = \sqrt{\tfrac{D^2+E^2}{4} - F}
$$

L-shape rectangle fit: for each heading $\theta$, project points onto $\mathbf e_1 = (\cos\theta, \sin\theta)$ and $\mathbf e_2 = (-\sin\theta, \cos\theta)$, and score

$$
\text{closeness}(\theta) = \sum_i \frac{1}{\max\big(\min(d_{1,i},\, d_{2,i}),\ d_0\big)}
$$

where $d_{1,i}, d_{2,i}$ are the distances of point $i$ to the nearest box edge along each axis. Pick the best $\theta$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf c_j$ | cluster centre | the middle of group $j$ |
| $\min_j \lVert \mathbf p_i - \mathbf c_j\rVert^2$ | assignment | each point joins the nearest centre |
| $D, E, F$ | circle coefficients | a trick that turns circle fitting into a straight-line style least-squares problem |
| $\theta$ | box heading | which way the car is pointing; we try every angle from 0 to 90° |
| $d_{1,i}, d_{2,i}$ | edge distances | how far a point is from the box sides along each axis |
| closeness | score | high when every point lies right on a box edge, as the visible sides of a car do |

</div>

## See it

A lidar at the origin sees two cars and a pole. Run k-means, then switch the fit between rectangle and circle.
Turn the near car to see the rectangle heading follow it.

<div class="kb-widget" data-widget="lidar-fitting"></div>

## Worked example

Three points on a circle: $(1,0), (0,1), (-1,0)$. Equations: $D + F = -1$, $E + F = -1$, $-D + F = -1$.
From the first and third, $D = 0$, $F = -1$, so $E = 0$. Centre $(0,0)$, $r = \sqrt{0 - (-1)} = 1$. ✓

## Try it yourself

1. Run k-means with $k = 3$. Does each object get its own cluster? Now try $k = 2$ and $k = 5$.
2. Reset the centres and step one iteration at a time. When do assignments stop changing?
3. Fit circles to the car clusters. Why is the radius meaningless there?
4. Rotate the near car from −90° to 90°. Where does the rectangle fit struggle, and why does seeing only one side make heading ambiguous?

## Key takeaways

- Clustering turns points into object candidates; k-means needs $k$ chosen in advance (density-based methods such as DBSCAN don't).
- The algebraic circle fit is a single linear least-squares solve.
- Rectangle (L-shape) fitting searches headings and scores how well points sit on box edges.
- The fitted shapes feed object tracking, often with a [Kalman filter](../../state-estimation/kalman-filter/index.md) per object.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/kmeans_clustering">kmeans_clustering</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/circle_fitting">circle_fitting</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/rectangle_fitting">rectangle_fitting</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
