---
id: pid-control
title: "PID control"
summary: "The workhorse feedback controller: push harder the further you are from the goal, remember past error, and brake as you approach."
difficulty: beginner
status: draft
prerequisites: ["transfer-functions", "feedback-and-block-diagrams", "differential-equations"]
also_in: []
tags: [feedback, tuning]
resources:
  - {title: "Control Systems Lectures: PID", by: Brian Douglas, kind: video, url: "https://www.youtube.com/@BrianBDouglas"}
added: 2026-12-20
---

# PID control

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** <span class="kb-missing" title="not written yet">transfer functions</span>, <span class="kb-missing" title="not written yet">feedback and block diagrams</span>, [Differential equations](../../../foundations/mathematics/differential-equations/index.md) &nbsp;·&nbsp; **Leads to:** [Path tracking](../path-tracking/index.md), [Quadrotor dynamics](../../dynamics/quadrotor-dynamics/index.md)</p>

<!-- /kb:meta -->

## The idea

Imagine pushing a heavy cart to a line painted on the floor.

- **P, proportional:** push in proportion to how far you are from the line. Far away, push hard; close, push gently.
  Push too hard and you sail past it.
- **I, integral:** if friction leaves you stuck a little short, your frustration builds up over time and you push a bit
  more until the gap closes. That accumulated error is the integral.
- **D, derivative:** watch how fast the gap is closing and ease off before you arrive. It acts like a brake that
  reduces overshoot.

More than nine in ten industrial control loops are some flavour of this, from motor speed to drone attitude.

## The equation

With error $e(t) = r(t) - y(t)$ between where we want to be ($r$) and where we are ($y$), the controller output is

$$
u(t) = K_p\, e(t) + K_i \int_0^t e(\tau)\, d\tau + K_d \frac{de(t)}{dt}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $u(t)$ | control output | how hard we push the cart right now |
| $e(t)$ | error | how far we still are from the line |
| $K_p\, e(t)$ | proportional term | push in proportion to the gap: big gap, big push |
| $K_i \int_0^t e\, d\tau$ | integral term | the frustration that builds up while a small gap refuses to close |
| $K_d\, \dfrac{de}{dt}$ | derivative term | how fast the gap is shrinking; used to ease off before arriving |
| $K_p, K_i, K_d$ | gains | three dials that set how much each idea counts |

</div>

Put together: **push based on how far you are, how long you have been off, and how fast you are closing in.**

The cart in the demo below is a mass $m$ with friction $c$, pushed by a force $u$:

$$
m\ddot{x} + c\dot{x} = u
$$

In words: force minus friction equals mass times acceleration. Feed the PID output in as $u$ and
the three gains decide whether the cart creeps up on the line, lands on it neatly, or overshoots and wobbles.

??? note "Going deeper: why some gains make it unstable"
    In the Laplace domain the controller is $C(s) = K_p + \frac{K_i}{s} + K_d s$ and the cart is
    $G(s) = \frac{1}{m s^2 + c s}$. Closing the loop gives the characteristic equation

    $$
    m s^3 + (c + K_d) s^2 + K_p s + K_i = 0 .
    $$

    Its roots decide everything: how fast the cart responds, how much it wobbles, and whether it settles at all.
    Turning a gain moves the roots; if any root crosses into the right half of the complex plane, the cart oscillates forever or runs away.

## See it

Drag the sliders. The dashed line is the set point, the shaded band is ±2 % around it.

<div class="kb-widget" data-widget="pid-tuner" data-kp="8" data-ki="2" data-kd="3"></div>

## Try it yourself

1. Set $K_i = K_d = 0$ and raise $K_p$. What happens to rise time and overshoot?
2. Add $K_d$ until the overshoot is below 5 %. What did it cost in rise time?
3. Drop the actuator limit to 5 N with a large $K_i$. The big overshoot you see is **integrator windup**. How would you prevent it?
4. Use the characteristic equation and the Routh-Hurwitz criterion to find the largest $K_i$ that keeps the loop stable for $m=1, c=0.5, K_p=8, K_d=3$. Check it in the widget.

## Key takeaways

- P sets how aggressively you respond, I removes steady-state error, D adds damping.
- Real implementations need anti-windup, a filtered derivative and output limits.
- Gains are plant-specific: a heavier mass needs different gains for the same response.

## Learn more

<!-- kb:resources -->
- :material-play-circle-outline: [Control Systems Lectures: PID](https://www.youtube.com/@BrianBDouglas) <span class="kb-summary">· Brian Douglas · video</span>
- :material-bookshelf: [Feedback Systems](https://fbswiki.org/wiki/index.php/Main_Page) <span class="kb-summary">· Åström and Murray · book · free</span>

<!-- /kb:resources -->
