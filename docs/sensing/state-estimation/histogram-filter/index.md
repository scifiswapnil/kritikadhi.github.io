---
id: histogram-filter
title: "Histogram filter"
summary: "Chop the world into cells and keep a probability for each one; moving shifts and blurs the histogram, sensing multiplies and renormalises it. The Bayes filter in its simplest form."
difficulty: beginner
status: draft
prerequisites: ["probability-and-gaussians"]
also_in: []
tags: [estimation, bayes-filter, grid, localization, pythonrobotics]
resources: []
added: 2026-12-20
---

# Histogram filter

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot in a long corridor knows the map (where the doors are) but not where it is. It can do two things:

- **Sense** whether it is next to a door. Every cell that has a door becomes more likely, every wall cell less.
- **Move** one cell to the right. The whole belief slides right, and blurs a little because wheels slip.

Start with "equally likely everywhere". After a couple of move-and-sense rounds the pattern of doors it
has seen only matches one place, and one tall bar appears. This is the
[Bayes filter](https://en.wikipedia.org/wiki/Recursive_Bayesian_estimation) with the belief stored as a histogram, and it is the easiest way to *see*
what every other filter on this site is doing.

## The equation

$$
\underbrace{\overline{bel}(x_k) = \sum_{x'} p(x_k \mid x', u_k)\, bel(x')}_{\text{move: convolve}}
\qquad
\underbrace{bel(x_k) = \eta\; p(z_k \mid x_k)\; \overline{bel}(x_k)}_{\text{sense: multiply and normalise}}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $bel(x)$ | belief | the height of the bar for cell $x$: how likely the robot is there |
| $p(x_k \mid x', u_k)$ | motion model | if I was in $x'$ and tried to move $u$, the chance I ended up in $x_k$ (mostly one cell over, sometimes slipping) |
| $\sum_{x'}$ | total probability | add up every way of arriving at $x_k$ |
| $p(z_k \mid x_k)$ | sensor model | how likely the reading "door" is if the robot is in cell $x_k$ |
| $\eta$ | normaliser | rescale so all bars add to 1 |

</div>

Moving **loses** information (blur), sensing **gains** it (sharpen). Localization is a tug of war between the two.

## See it

<div class="kb-widget" data-widget="histogram-filter"></div>

## Worked example

Five cells, doors at cells 0 and 3, uniform belief 0.2 each. Sensor right with probability 0.8.
Reading "door": door cells get $0.8 \times 0.2 = 0.16$, wall cells $0.2 \times 0.2 = 0.04$. Sum $= 2(0.16) + 3(0.04) = 0.44$.
Normalised: doors 0.36 each, walls 0.09 each. One reading cannot tell the two doors apart; a move and a second reading can.

## Try it yourself

1. Press "Move + sense ×5" twice from a fresh start. How many readings until one bar dominates?
2. Set the sensor accuracy to 0.5. Why does the belief never sharpen?
3. Set motion blur to 0.4 and only press "Move". What does the belief turn into, and why?
4. The 2D version in PythonRobotics uses a 2D grid and Gaussian blur. How many cells does a 100 m × 100 m map at 0.1 m need? What does that say about grids in high dimensions?

## Key takeaways

- The histogram filter is the Bayes filter on a grid: convolve to predict, multiply to update.
- It can represent any belief shape, including several peaks.
- Memory and compute grow with the number of cells, so it suits low-dimensional problems.
- The [Kalman filter](../kalman-filter/index.md) is the same two steps for Gaussians; the [particle filter](../particle-filter/index.md) is the same two steps with samples.

<p class="kb-credit">Algorithm adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/histogram_filter">PythonRobotics · Localization/histogram_filter</a> by Atsushi Sakai and contributors (MIT License). The widget is a simplified 1D browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [Probabilistic Robotics](http://www.probabilistic-robotics.org/) <span class="kb-summary">· Sebastian Thrun, Wolfram Burgard and Dieter Fox · book</span><br><span class="kb-summary">The standard reference for Bayes filters, localization and mapping.</span>

<!-- /kb:resources -->
