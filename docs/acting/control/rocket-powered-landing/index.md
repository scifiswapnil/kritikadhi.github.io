---
id: rocket-powered-landing
title: "Rocket landing with trajectory optimisation"
summary: "Land a rocket on a pad with as little fuel as possible by writing the descent as a convex optimisation problem: dynamics as linear equalities, the thrust limit as a cone, fuel as the cost. Successive convexification extends it to the full 6-DoF vehicle."
difficulty: advanced
status: draft
prerequisites: ["model-predictive-control", "optimization-basics"]
also_in: ["thinking"]
tags: [control, trajectory-optimisation, convex-optimisation, rocket, scvx, powered-descent, pythonrobotics]
resources: []
added: 2026-12-20
---

# Rocket landing with trajectory optimisation

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Model predictive control](../model-predictive-control/index.md), [Optimization basics](../../../foundations/mathematics/optimization-basics/index.md) &nbsp;·&nbsp; **Also in:** [Thinking](../../../thinking/index.md)</p>

<!-- /kb:meta -->

## The idea

A landing rocket has a few seconds and a tank of fuel. It must arrive at the pad at zero speed, never exceed
its engine's thrust, never dip below the ground, and burn as little propellant as possible. Too short a burn
and the engine can't stop it; too long and gravity eats fuel the whole time (gravity losses).

Instead of designing a controller, **optimise the whole trajectory**: chop time into $N$ steps, make the thrust
at each step a decision variable, write the dynamics as equations linking them, and ask a solver for the
cheapest sequence that satisfies everything. When the problem is **convex** a solver finds the global optimum
reliably in milliseconds, fast enough to run on board. That is how Mars landers divert (G-FOLD) and how
reusable boosters land.

The real problem has two non-convex parts: a minimum thrust (engines can't throttle to zero) and the 3D
attitude. *Lossless convexification* handles the first exactly; **successive convexification (SCvx)**, which
PythonRobotics implements for a 6-DoF rocket, linearises around the last solution, solves a convex
sub-problem with a trust region, and repeats until it converges.

## The equation

Point-mass descent (thrust acceleration $\mathbf T_k$, time step $\Delta t$, gravity $\mathbf g$):

$$
\min_{\mathbf T_0..\mathbf T_{N-1}} \ \sum_{k=0}^{N-1} \lVert \mathbf T_k \rVert\,\Delta t
\quad\text{s.t.}\quad
\mathbf v_{k+1} = \mathbf v_k + (\mathbf T_k + \mathbf g)\,\Delta t,\quad
\mathbf p_{k+1} = \mathbf p_k + \mathbf v_{k+1}\,\Delta t
$$

$$
\lVert \mathbf T_k \rVert \le T_{\max},\qquad p_{z,k} \ge 0,\qquad \mathbf p_N = \mathbf 0,\quad \mathbf v_N = \mathbf 0
$$

The widget solves it with accelerated proximal gradient: penalties for the landing and ground conditions,
and for each $\mathbf T_k$ a "shrink, then clip to $T_{\max}$" step that handles the fuel term and the thrust cone together.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf T_k$ | thrust (per unit mass) | how hard and in which direction the engine pushes during step $k$ |
| $\sum \lVert \mathbf T_k\rVert \Delta t$ | fuel ($\Delta v$) | total velocity change bought with propellant; proportional to fuel for a constant exhaust speed |
| dynamics equations | linear equalities | gravity plus thrust change velocity; velocity changes position |
| $\lVert \mathbf T_k\rVert \le T_{\max}$ | second-order cone | the engine's maximum thrust, in any direction |
| $\mathbf p_N = \mathbf v_N = 0$ | boundary conditions | end on the pad, stopped |
| $t_f = N\Delta t$ | time of flight | fixed here; real planners also search over it |

</div>

## See it

Orange arrows are thrust (drawn as exhaust); the inset shows thrust over time against the limit (red). Watch
the fuel figure as you change the time of flight: it has a sweet spot.

<div class="kb-widget" data-widget="rocket-landing"></div>

## Worked example

Pure vertical drop from 500 m at −40 m/s with thrust-to-weight 2.5 (net upward acceleration $1.5g = 14.7$ m/s²
at full throttle). The shortest stop is a "suicide burn" at full thrust: it needs
$v^2/(2a) = 40^2/(2 \times 14.7) = 54$ m once it starts. Falling freely first makes $v$ larger at ignition, so the
optimiser balances coasting (cheap now, more to brake later) against early burning (fighting gravity longer).

## Try it yourself

1. Find the time of flight that uses the least fuel. Why do both very short and very long flights cost more?
2. Lower thrust-to-weight to 1.3. Which flight times become impossible?
3. Start 400 m downrange with a horizontal speed pointing away from the pad. How does the thrust direction change over the burn?
4. Add a glide-slope constraint (stay inside a cone above the pad). Is it convex? Write it down.

## Key takeaways

- Trajectory optimisation chooses the whole input history at once, subject to dynamics and limits.
- With linear dynamics and cone constraints the landing problem is convex: fast, reliable, globally optimal.
- Time of flight trades gravity losses (long burns) against thrust limits (short burns). With a fixed flight time
  many thrust profiles can cost the same fuel, so real planners also optimise the flight time; the free-time optimum is typically bang-off-bang (full thrust, coast, full thrust).
- Non-convex details (minimum thrust, 6-DoF attitude) are handled by lossless convexification and successive convexification.

<p class="kb-credit">Inspired by <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/AerialNavigation/rocket_powered_landing">PythonRobotics · AerialNavigation/rocket_powered_landing</a> (6-DoF successive convexification) by Atsushi Sakai and contributors (MIT License). The widget is a simplified 2D point-mass version written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
