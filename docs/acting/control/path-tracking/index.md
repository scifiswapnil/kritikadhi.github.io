---
id: path-tracking
title: "Path tracking"
summary: "Keep a car on a planned path by choosing the steering angle from how far off and how misaligned it is. Pure pursuit chases a look-ahead point, Stanley corrects at the front axle, and rear-wheel feedback and LQR use an error model."
difficulty: intermediate
status: draft
prerequisites: ["bicycle-model", "pid-control"]
also_in: []
tags: [control, path-tracking, pure-pursuit, stanley, autonomous-driving, pythonrobotics]
resources: []
added: 2026-12-20
---

# Path tracking

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Bicycle model](../../dynamics/bicycle-model/index.md), [PID control](../pid-control/index.md)</p>

<!-- /kb:meta -->

## The idea

A planner hands over a path; now someone has to steer. Two errors matter:

- **cross-track error** $e$: how far the car is from the path, sideways;
- **heading error** $\theta_e$: how much its heading differs from the path's direction.

The classic steering laws:

| Controller | Idea | Character |
|---|---|---|
| **Pure pursuit** | pick a point on the path a distance $L_d$ ahead; steer on the circle that hits it | simple, smooth; cuts corners if $L_d$ is large |
| **Stanley** (DARPA Grand Challenge winner) | align with the path, plus steer toward it in proportion to the front-axle error | precise; can be twitchy at low speed |
| **Rear-wheel feedback** | a Lyapunov-based law on the rear-axle errors, with path curvature as feed-forward | accurate on curvy paths |
| **LQR steering** | linear model of $e$ and $\theta_e$, optimal gains from [LQR](../lqr/index.md), curvature feed-forward | well damped; easy to tune with $Q$, $R$ |

Speed is usually handled separately by a [PID](../pid-control/index.md) loop (or jointly in LQR speed-and-steer and [MPC](../model-predictive-control/index.md)).

## The equation

Pure pursuit (rear axle, look-ahead point at angle $\alpha$ relative to the heading):

$$
\delta = \arctan\!\left(\frac{2L\sin\alpha}{L_d}\right),\qquad L_d = L_0 + k\,v
$$

Stanley (front axle, cross-track error $e_f$, heading error $\theta_e$, gain $k$):

$$
\delta = \theta_e + \arctan\!\left(\frac{k\,e_f}{v}\right)
$$

Rear-wheel feedback (path curvature $\kappa$) and LQR steering:

$$
\omega = \frac{v\,\kappa\cos\theta_e}{1 - \kappa e} - K_\theta\,\lvert v\rvert\,\theta_e - K_e\,v\,\frac{\sin\theta_e}{\theta_e}\,e,\quad \delta = \arctan\frac{L\omega}{v};
\qquad
\delta = \arctan(L\kappa) - K\,[e,\ \dot e,\ \theta_e,\ \dot\theta_e]^\top
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $L_d$ | look-ahead distance | how far ahead on the path we aim; grows with speed |
| $\alpha$ | angle to look-ahead point | how far left or right that point is from where we're pointing |
| $2L\sin\alpha / L_d$ | pursuit curvature | the arc from the rear axle through the look-ahead point |
| $\theta_e$ | heading error | turn to point the same way as the path |
| $\arctan(k e_f / v)$ | cross-track term | steer back toward the path; less at high speed |
| $\kappa$ | path curvature | feed-forward: steer for the bend you know is there |
| $K$ | LQR gain | optimal weights on offset, its rate, heading error and its rate |

</div>

## See it

The amber dot is the look-ahead point (pure pursuit) or the nearest path point to the front axle (Stanley).

<div class="kb-widget" data-widget="path-tracking"></div>

## Worked example

Pure pursuit, $L = 2.9$ m, $L_d = 6$ m, look-ahead point $10°$ to the left: $\delta = \arctan(2 \times 2.9 \times \sin 10° / 6) = \arctan(0.168) = 9.5°$.
Stanley at $v = 8$ m/s, aligned with the path ($\theta_e = 0$) but 1 m to its left, $k = 1$: $\delta = \arctan(-1/8) = -7.1°$, steering right toward the path.

## Try it yourself

1. Pure pursuit at 16 m/s: where is the cross-track error largest? Raise the gain (longer look-ahead). Better or worse?
2. Stanley with a 5 m start offset: how quickly does it rejoin? Now set speed to 1 m/s. Why does it get twitchy?
3. Compare the RMS error of all four controllers at 16 m/s. Why do the curvature-aware ones win on this course?
4. Which controllers would work in reverse with small changes?

## Key takeaways

- Path tracking turns path errors (cross-track, heading) into steering commands.
- Pure pursuit is geometric and robust; look-ahead length trades smoothness against corner cutting.
- Stanley corrects at the front axle with a speed-scaled cross-track term.
- Error-model controllers (rear-wheel feedback, LQR) use curvature feed-forward and track curvy paths more tightly.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/pure_pursuit">pure_pursuit</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/stanley_control">stanley_control</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/rear_wheel_feedback_control">rear_wheel_feedback_control</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/lqr_steer_control">lqr_steer_control</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/lqr_speed_steer_control">lqr_speed_steer_control</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
