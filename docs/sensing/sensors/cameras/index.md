---
id: cameras
title: "Cameras"
summary: "The pinhole model, lens distortion and why we calibrate it with a checkerboard (including the ROS 2 workflow), how to turn a pixel into a ray or a point on the floor, and how a stereo pair gets depth from disparity."
difficulty: intermediate
status: complete
prerequisites: ["rotations-and-transforms"]
also_in: ["sensing/computer-vision"]
tags: [camera, pinhole, intrinsics, extrinsics, distortion, calibration, checkerboard, ros, stereo, disparity, depth]
resources:
  - {title: "camera_calibration: monocular tutorial", url: "https://docs.ros.org/en/rolling/p/camera_calibration/tutorial_mono.html", by: "ROS 2 docs", kind: docs}
  - {title: "camera_calibration: stereo tutorial", url: "https://docs.ros.org/en/jazzy/p/camera_calibration/doc/tutorial_stereo.html", by: "ROS 2 docs", kind: docs}
  - {title: "Camera calibration with OpenCV", url: "https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html", by: "OpenCV", kind: docs}
  - {title: "A flexible new technique for camera calibration", url: "https://www.microsoft.com/en-us/research/publication/a-flexible-new-technique-for-camera-calibration/", by: "Zhengyou Zhang (2000)", kind: paper}
added: 2026-12-20
---

# Cameras

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md) &nbsp;·&nbsp; **Also in:** [Computer Vision](../../computer-vision/index.md) &nbsp;·&nbsp; **Leads to:** [Visual SLAM and bundle adjustment](../../localization-and-mapping/visual-slam/index.md), [Depth cameras](../depth-cameras/index.md), [Image sensors and shutters](../image-sensors/index.md), [Optical flow sensors](../optical-flow-sensors/index.md)</p>

<!-- /kb:meta -->

## The idea

A camera is a box with a small hole. Light from a point in the world travels in a straight line through the
hole and lands on one pixel. So **each pixel is really a direction**, a ray leaving the camera. What a single
image throws away is **how far** along that ray the thing was.

That one picture explains most of camera work in robotics:

- To use pixels as directions, we need the camera's **intrinsics**: focal length and image centre.
- Real lenses bend the rays, so straight lines look curved. We need the **distortion** coefficients too.
  Finding both is **calibration**.
- To know where the camera points on the robot, we need its **extrinsics**: a pose relative to the robot body.
- To get distance back, we add something: a known floor, a known object size, a second camera (**stereo**),
  or a depth sensor.

## The equation

The pinhole model takes a 3D point $\mathbf X_w$ in the world to a pixel $(u, v)$:

$$
s\begin{bmatrix}u\\v\\1\end{bmatrix} =
\underbrace{\begin{bmatrix}f_x & \gamma & c_x\\ 0 & f_y & c_y\\ 0&0&1\end{bmatrix}}_{K}
\,\big[\,R \mid \mathbf t\,\big]
\begin{bmatrix}\mathbf X_w\\1\end{bmatrix}
$$

or, written out for a point $(X, Y, Z)$ already in the camera frame (ROS optical frame: $z$ forward, $x$
right, $y$ down):

$$
u = f_x \frac{X}{Z} + c_x, \qquad v = f_y \frac{Y}{Z} + c_y
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $(u, v)$ | pixel coordinates | column and row in the image, from the top-left corner |
| $f_x, f_y$ | focal length in pixels | how many pixels one unit of $X/Z$ spans; bigger means more zoomed in |
| $c_x, c_y$ | principal point | the pixel the optical axis hits, near the image centre |
| $\gamma$ | skew | almost always 0 for modern sensors |
| $K$ | intrinsic matrix | everything about the camera itself |
| $R, \mathbf t$ | extrinsics | where the camera is and which way it points |
| $s = Z$ | depth | the distance along the optical axis, divided out and lost |
| $X/Z,\ Y/Z$ | normalised coordinates | the tangent of the angle off the axis; the "direction" a pixel stands for |

</div>

Focal length and field of view are tied together: $f_x = \dfrac{W/2}{\tan(\text{HFOV}/2)}$ for an image $W$
pixels wide. A 640-pixel-wide camera with a 90° horizontal field of view has $f_x = 320$ px.

## Lens distortion

A real lens is not a pinhole. Cheap and wide lenses bend rays more near the edges, so straight lines bow.
The model used by OpenCV and ROS (called `plumb_bob`) works on normalised coordinates $x = X/Z,\ y = Y/Z$:

$$
r^2 = x^2 + y^2,\qquad
x_d = x\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + 2p_1 xy + p_2(r^2 + 2x^2)
$$

$$
y_d = y\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + p_1(r^2 + 2y^2) + 2p_2 xy
$$

and then $u = f_x x_d + c_x$, $v = f_y y_d + c_y$.

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $k_1, k_2, k_3$ | radial distortion | stretch or squeeze that grows with distance from the centre. $k_1 < 0$: **barrel** (wide-angle). $k_1 > 0$: **pincushion** (telephoto). |
| $p_1, p_2$ | tangential distortion | a lens slightly tilted relative to the sensor, so one side is stretched more |
| $D = [k_1, k_2, p_1, p_2, k_3]$ | distortion vector | the five numbers ROS stores in `camera_info.d` |

</div>

Fisheye lenses (beyond about 120°) need a different model, `equidistant` (Kannala–Brandt), because the
polynomial above cannot bend rays that far.

<div class="kb-widget" data-widget="lens-distortion"></div>

**Why it matters.** At the corner of a typical wide-angle image, distortion moves pixels by tens of pixels.
If you ignore it, a straight wall looks curved to your line detector, an AprilTag's pose is off by
centimetres, visual odometry drifts, and the two images of a stereo pair cannot be lined up row by row.
Every geometric use of a camera starts by undistorting (or rectifying) the image.

## Calibration with a checkerboard

We cannot measure $f_x$ or $k_1$ with a ruler, but we can show the camera something whose geometry we know
exactly: a flat checkerboard. Its inner corners sit on a perfect grid with a known square size, and they
can be found in an image to a fraction of a pixel.

What the solver does (Zhang's method, used by OpenCV and ROS):

1. For each image, find the inner corners. Because the board is flat, the map from board to image is a
   **homography** (a 3×3 matrix).
2. Each homography gives two equations on the intrinsics. With three or more views at different tilts,
   solve for $K$ in closed form.
3. Recover each board pose $(R_i, \mathbf t_i)$, then refine **everything** (intrinsics, distortion and poses)
   by non-linear least squares, minimising the **reprojection error**: the pixel distance between where
   each corner was detected and where the model says it should be.

$$
\min_{K, D, \{R_i, \mathbf t_i\}} \sum_{i}\sum_{j} \big\lVert \mathbf u_{ij} - \pi(K, D, R_i, \mathbf t_i, \mathbf X_j)\big\rVert^2
$$

A good result has an RMS reprojection error below about 0.5 px.

### The ROS 2 way

The `camera_calibration` package wraps all of this in a GUI. For a board with 9×7 squares (so **8×6 inner
corners**) and 108 mm squares:

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 \
  --ros-args -r image:=/camera/image_raw -p camera:=/camera
```

- `--size` counts **inner corners**, not squares. `--square` is in **metres**.
- Move the board around until the **X**, **Y**, **Size** and **Skew** bars go green: left to right, top to
  bottom, near and far, and tilted in every direction. Get corners of the board into the corners of the
  image, because that is where distortion is strongest.
- Press **Calibrate**, then **Save** (writes a tarball with the images and an `ost.yaml`) or **Commit**
  (sends it to the camera driver, which stores it and publishes it on `camera_info`).
- The result has `K` (intrinsics), `D` (distortion), `R` (rectification rotation, identity for one camera)
  and `P` (the projection matrix of the rectified image). `image_proc` then publishes `image_rect`, an
  undistorted image that downstream nodes can treat as a perfect pinhole.

Tips: keep the board flat and rigid (glue it to glass or aluminium), light it evenly, avoid motion blur,
and **lock focus and zoom**: refocusing changes the intrinsics, so the calibration is no longer valid.
For stereo, use the same tool with left and right image topics; it also finds the baseline.

## From pixel to world

Run the projection backwards. Undistort the pixel, then

$$
\mathbf d_c = K^{-1}\begin{bmatrix}u\\v\\1\end{bmatrix} = \begin{bmatrix}(u - c_x)/f_x\\(v - c_y)/f_y\\1\end{bmatrix},
\qquad \mathbf X_c = \lambda\,\mathbf d_c,\ \ \lambda > 0
$$

That is a ray, not a point. Rotate it into the robot or world frame with the extrinsics, $\mathbf d_w = R\,\mathbf d_c$,
starting at the camera position $\mathbf c$ (in ROS, this is the TF from `base_link` to `camera_optical_frame`).
To pin down $\lambda$, add one more fact:

- **A known plane.** For a point on the floor ($z_w = 0$) and a camera at height $h$: $\lambda = -h / d_{w,z}$.
  This is how lane detectors and line-following robots measure distance with one camera.
- **A known size.** An object $H$ metres tall that spans $h_\text{px}$ pixels is at $Z \approx f_y H / h_\text{px}$.
  AprilTags and ArUco markers use their known square size to get a full 6-DoF pose.
- **A second view or a depth sensor**: stereo, structured light, time of flight, or motion of the same camera.

**Worked example.** A camera is mounted 1.0 m above the floor, looking straight ahead and level. $f_y = 600$ px,
$c_y = 240$. A spot on the floor appears at row $v = 360$, which is 120 px below the centre, so the ray goes
down with slope $120/600 = 0.2$. It hits the floor at $1.0 / 0.2 = 5$ m ahead. One pixel lower ($v = 361$)
is $1.0 / (121/600) = 4.96$ m, so at 5 m each pixel row covers about 4 cm of floor, and far away it gets
coarser fast.

## Stereo: depth from two cameras

Two calibrated cameras side by side, a **baseline** $B$ apart and **rectified** so that a point appears on the
same row in both images. A near object shifts a lot between the two images, a far one barely moves. That
shift is the **disparity** $d = u_\text{left} - u_\text{right}$, and similar triangles give

$$
Z = \frac{f\,B}{d}, \qquad X = \frac{(u_\text{left} - c_x)\,Z}{f}, \qquad Y = \frac{(v - c_y)\,Z}{f}
$$

and, differentiating, the depth error caused by a disparity error $\delta d$:

$$
\delta Z \approx \frac{Z^2}{f\,B}\,\delta d
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $B$ | baseline | distance between the two camera centres; wider sees depth farther |
| $f$ | focal length in pixels | the same for both cameras after rectification |
| $d$ | disparity | how many pixels the point jumped between left and right images |
| $\delta d$ | matching error | how precisely the matcher finds the same point; often 0.1–0.5 px |
| $Z^2$ | the bad news | depth error grows with the **square** of distance |

</div>

<div class="kb-widget" data-widget="stereo-depth"></div>

**Worked example.** $B = 12$ cm, $f = 700$ px, matching good to 0.25 px. At 4 m: $d = 700 \times 0.12 / 4 = 21$ px
and $\delta Z = 4^2 \times 0.25 / (700 \times 0.12) \approx 4.8$ cm. At 10 m: $d = 8.4$ px and $\delta Z \approx 30$ cm.
That is why small stereo cameras are good indoors and short range, and outdoor stereo rigs on cars use
baselines of 30 cm or more.

In ROS, the right camera's projection matrix $P$ carries the baseline: $P_{14} = T_x = -f_x B$. Stereo
matching fails on blank walls and repeating patterns, so many depth cameras add an **IR pattern projector**
(active stereo) to give the matcher texture to lock onto.

## Other camera words you will meet

| Term | What to know |
|---|---|
| Rolling vs global shutter | Rolling shutter reads rows one after another, so fast motion skews the image. Prefer global shutter for fast robots and visual odometry. More in [Image sensors and shutters](../image-sensors/index.md), along with event and thermal cameras. |
| Exposure and motion blur | Long exposure in dim light smears moving scenes. Fix exposure or add light rather than letting auto-exposure wander during calibration. |
| Dynamic range (dB) | How bright and dark a scene can be at once, such as a tunnel exit. HDR sensors help outdoors. |
| Monochrome vs colour (Bayer) | Colour sensors interpolate a filter mosaic; monochrome is sharper and more sensitive, often preferred for SLAM. |
| Hardware trigger and sync | Stereo pairs and camera-IMU rigs need frames captured at the same instant with accurate timestamps. |
| Camera-IMU calibration | For visual-inertial odometry, tools such as Kalibr find the rotation, translation and time offset between camera and [IMU](../imu/index.md). |
| [Depth cameras](../depth-cameras/index.md) | Active stereo, structured light and time of flight output a depth image directly, which is the input to [point cloud processing](../../computer-vision/point-cloud-processing/index.md). |

## Try it yourself

1. In the distortion demo, find values of $k_1$ and $k_2$ that make the edges bow out but the very corners
   bow back in ("moustache" distortion). Which sign does each have?
2. Set the tangential terms only. Why does a tilted lens shift one side of the image more than the other?
3. In the stereo demo, at what distance does a 6 cm baseline reach 10% depth error? What baseline do you
   need to keep 10% error out to 15 m?
4. A 1280-pixel-wide camera has a 70° horizontal field of view. What is $f_x$? (About 914 px.)
5. With the floor example above, how far away is row $v = 250$? Why is one camera bad at measuring far
   distances on the ground?

## Key takeaways

- A pixel is a direction. Intrinsics $K$ turn pixels into rays; extrinsics place those rays on the robot.
- Lenses bend rays (radial $k_i$, tangential $p_i$). Calibrate with a checkerboard, aim for under 0.5 px reprojection error, and never refocus afterwards.
- One image cannot tell distance. Add a known plane, a known size, a second camera or a depth sensor.
- Stereo depth is $Z = fB/d$, and its error grows as $Z^2$: baseline and focal length buy range.
- Camera measurements feed [state estimation](../../state-estimation/extended-kalman-filter/index.md) and [SLAM](../../localization-and-mapping/slam/index.md) through exactly this projection model.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [camera_calibration: monocular tutorial](https://docs.ros.org/en/rolling/p/camera_calibration/tutorial_mono.html) <span class="kb-summary">· ROS 2 docs · docs</span>
- :material-book-open-variant: [camera_calibration: stereo tutorial](https://docs.ros.org/en/jazzy/p/camera_calibration/doc/tutorial_stereo.html) <span class="kb-summary">· ROS 2 docs · docs</span>
- :material-book-open-variant: [Camera calibration with OpenCV](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html) <span class="kb-summary">· OpenCV · docs</span>
- :material-file-document-outline: [A flexible new technique for camera calibration](https://www.microsoft.com/en-us/research/publication/a-flexible-new-technique-for-camera-calibration/) <span class="kb-summary">· Zhengyou Zhang (2000) · paper</span>

<!-- /kb:resources -->
