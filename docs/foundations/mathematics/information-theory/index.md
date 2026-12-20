---
id: information-theory
title: "Information theory"
summary: "Measuring uncertainty in bits: entropy, cross-entropy, KL divergence and mutual information, and how robots use them to explore, choose sensors, detect outliers, compress data and train learned models."
difficulty: intermediate
status: draft
order: 8
prerequisites: ["probability-and-gaussians"]
also_in: []
tags: [entropy, bits, surprise, cross-entropy, kl divergence, mutual information, information gain, active perception, exploration, fisher information, differential entropy, compression, loss functions]
resources: [visual-information-theory, mackay-information-theory]
added: 2026-12-20
---

# Information theory

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Probability and Gaussians](../probability-and-gaussians/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot's belief is a probability distribution. [Probability and Gaussians](../probability-and-gaussians/index.md) told us how to
update it. Information theory tells us **how uncertain** the belief is, as a single number in bits, and **how much a measurement
will reduce that uncertainty** before we even take it. That turns vague questions into calculations:

- Where should the robot look next to learn the most about the map? (exploration, active perception)
- Which sensor is worth its cost and power? (sensor selection)
- Is this measurement too surprising to be true? (outlier rejection)
- How do we train a classifier or a policy? (cross-entropy and KL losses)
- How small can a map or a log be compressed? (coding)

| Part | You will be able to… |
|---|---|
| [1. Surprise and entropy](#1-surprise-and-entropy) | compute the uncertainty of a belief in bits |
| [2. Entropy of a Gaussian](#2-entropy-of-continuous-beliefs) | relate entropy to the covariance matrix |
| [3. Joint and conditional entropy](#3-joint-and-conditional-entropy) | reason about several variables |
| [4. Mutual information](#4-mutual-information-and-information-gain) | measure how much a sensor tells you |
| [5. KL divergence and cross-entropy](#5-kl-divergence-and-cross-entropy) | compare distributions and read ML losses |
| [6. Active perception](#6-choosing-actions-to-learn-the-most) | pick actions that reduce uncertainty |
| [7. Fisher information](#7-fisher-information-and-the-best-you-can-do) | know the best accuracy any estimator can reach |
| [8. Compression and channels](#8-compression-and-channels) | relate entropy to bits on disk and on the wire |

## 1. Surprise and entropy

An outcome with probability $p$ carries **surprise** (self-information) $-\log_2 p$ bits: a sure thing carries 0 bits, a fair coin
flip 1 bit, one face of a die 2.58 bits. **Entropy** is the expected surprise:

$$
H(X) = -\sum_x p(x)\,\log_2 p(x) \quad \text{[bits]}
$$

| Term | Meaning |
|---|---|
| bit | the information in one fair yes/no answer (use $\ln$ instead of $\log_2$ and the unit is the nat; 1 nat = 1.44 bits) |
| $H = 0$ | the robot is certain |
| $H = \log_2 N$ | the largest possible: uniform over $N$ outcomes (total ignorance) |
| $2^{H}$ | the "effective number of places" the robot could be |

A robot uniformly unsure over 40 corridor cells has $H = \log_2 40 = 5.32$ bits; when it is sure it is in one of 2 cells, 1 bit.

### See it

<div class="kb-widget" data-widget="entropy-belief"></div>

Press **Sense** a few times, then **Move**. Sensing (Bayes' rule) usually lowers entropy; moving (with slip) always raises it. This is
the [histogram filter](../../../sensing/state-estimation/histogram-filter/index.md) seen through bits. A "door" reading early on
can even raise entropy for a moment, because it splits belief between three doors: information is gained *on average*, not on every reading.
Lower the detector accuracy and each reading is worth fewer bits.

## 2. Entropy of continuous beliefs

For a density, the sum becomes an integral, the **differential entropy** $h(X) = -\int p(x)\ln p(x)\,dx$. For a Gaussian in $n$ dimensions:

$$
h(\mathcal N(\mu,\Sigma)) = \tfrac12 \ln\!\big((2\pi e)^n \det\Sigma\big)
$$

So the entropy of a Gaussian belief depends only on $\det\Sigma$, the volume of its
[covariance ellipse](../probability-and-gaussians/index.md). Halving the standard deviation along one axis removes 1 bit.
Differential entropy can be negative (it is relative to the unit of length), so only *differences* in it are meaningful.
Among all distributions with a given covariance the Gaussian has the **largest** entropy, which is one reason it is the honest
default when you only know a mean and a covariance.

In a [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md) the information gained by an update is
$\tfrac12\log_2(\det P^- / \det P^+)$ bits, computed from covariances alone, before the measurement value arrives.

## 3. Joint and conditional entropy

| Quantity | Formula | Meaning |
|---|---|---|
| joint entropy | $H(X,Y) = -\sum p(x,y)\log p(x,y)$ | uncertainty of the pair |
| conditional entropy | $H(X\mid Y) = H(X,Y) - H(Y)$ | uncertainty left in $X$ once $Y$ is known |
| chain rule | $H(X,Y) = H(Y) + H(X\mid Y)$ | uncertainty adds up in stages |
| independence | $H(X,Y) = H(X)+H(Y)$ | knowing one tells nothing about the other |

Conditioning never increases entropy on average: $H(X\mid Y) \le H(X)$. Knowing more cannot, in expectation, make you more confused.

For an [occupancy grid](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md) whose cells are treated as independent,
map entropy is just the sum of cell entropies $-p\log p-(1-p)\log(1-p)$: 1 bit per unknown cell, near 0 for cells known to be free or occupied.

## 4. Mutual information and information gain

**Mutual information** is how much knowing $Z$ (a measurement) reduces uncertainty about $X$ (the state):

$$
I(X;Z) = H(X) - H(X\mid Z) = \sum_{x,z} p(x,z)\log\frac{p(x,z)}{p(x)\,p(z)}
$$

- It is symmetric, $I(X;Z)=I(Z;X)$, never negative, and 0 exactly when $X$ and $Z$ are independent.
- It needs only the sensor model $p(z\mid x)$ and the current belief, so it can be computed **before** taking the measurement.
- For linear-Gaussian sensors $z = Hx + v$, $v\sim\mathcal N(0,R)$: $I = \tfrac12\log_2\det(I + R^{-1}H\Sigma H^\top)$. A precise sensor (small $R$)
  pointed along an uncertain direction (large $H\Sigma H^\top$) is worth the most.
- **Information gain** of one actual reading is $H(\text{prior}) - H(\text{posterior})$; mutual information is its average over all readings
  the sensor might return.

## 5. KL divergence and cross-entropy

**Kullback–Leibler divergence** measures how badly a distribution $q$ approximates the true $p$, in extra bits per sample:

$$
D_{\mathrm{KL}}(p\,\|\,q) = \sum_x p(x)\log\frac{p(x)}{q(x)} \;\ge 0, \qquad
H(p,q) = -\sum_x p(x)\log q(x) = H(p) + D_{\mathrm{KL}}(p\,\|\,q)
$$

| Where | How KL or cross-entropy appears |
|---|---|
| classification networks ([Intelligence](../../../intelligence/index.md)) | the cross-entropy loss $-\log q(\text{true class})$ is KL to the one-hot label |
| policies and imitation learning | KL between new and old policy keeps updates small (TRPO, PPO); behaviour cloning minimises cross-entropy |
| variational autoencoders and variational inference | a KL term pulls the learned distribution toward a prior |
| [particle filter](../../../sensing/state-estimation/particle-filter/index.md) | KLD-sampling picks how many particles keep the KL error small |
| maximum likelihood | fitting a model $q_\theta$ to data is the same as minimising $D_{\mathrm{KL}}(p_{\text{data}}\|q_\theta)$ |
| two Gaussians | $D_{\mathrm{KL}} = \tfrac12\big[\operatorname{tr}(\Sigma_q^{-1}\Sigma_p) + (\mu_q-\mu_p)^\top\Sigma_q^{-1}(\mu_q-\mu_p) - n + \ln\tfrac{\det\Sigma_q}{\det\Sigma_p}\big]$ |

KL is **not symmetric**. $D_{\mathrm{KL}}(p\|q)$ punishes $q$ for missing places where $p$ has mass (so $q$ spreads out); $D_{\mathrm{KL}}(q\|p)$
punishes $q$ for putting mass where $p$ has none (so $q$ locks onto one mode). Which one an algorithm minimises explains much of its behaviour.

The middle term of the Gaussian KL is a Mahalanobis distance. Its cousin, the **normalised innovation squared**, is the surprise of a
measurement under the filter's prediction; gating on it rejects outliers in the
[EKF](../../../sensing/state-estimation/extended-kalman-filter/index.md) and in [robust SLAM](../../../sensing/localization-and-mapping/robust-slam/index.md).

## 6. Choosing actions to learn the most

Pick the action whose expected measurement has the largest mutual information with what you care about, minus a cost:

$$
a^{\star} = \arg\max_a \; I\big(X; Z \mid a\big) - \lambda\,\text{cost}(a)
$$

- **Frontier exploration**: drive to the boundary between known free space and unknown cells, where the expected entropy drop of the
  [occupancy grid](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md) is largest.
- **Active SLAM**: trade off exploring new areas (map entropy) against revisiting known places to close loops and shrink pose uncertainty
  ([Loop closure](../../../sensing/localization-and-mapping/loop-closure/index.md)).
- **Next-best view**: choose the camera pose that sees the most unknown voxels of an object for grasping or inspection.
- **Sensor selection and placement**: choose which landmarks to track, or where to mount a sensor, to maximise information per watt or per dollar.
- **Exploration in reinforcement learning**: curiosity bonuses reward states that surprise the robot's own model.

## 7. Fisher information and the best you can do

**Fisher information** measures how sharply the likelihood $p(z\mid\theta)$ changes with the parameter $\theta$:
$\mathcal I(\theta) = \mathbb E\big[(\partial_\theta \ln p(z\mid\theta))^2\big]$. For a Gaussian measurement with Jacobian $H$ and noise $R$ it is
$H^\top R^{-1}H$: the **information matrix**, the inverse of covariance.

- The **Cramér–Rao bound**: no unbiased estimator can have covariance smaller than $\mathcal I(\theta)^{-1}$. It tells you, before building
  anything, the best accuracy a sensor layout allows (for example GNSS dilution of precision in [GNSS](../../../sensing/sensors/gnss/index.md)).
- Information matrices from independent measurements **add**. That is why the
  [information filter](../../../sensing/state-estimation/kalman-filter/index.md) and the normal equations $J^\top W J$ of
  [factor graphs](../../../sensing/localization-and-mapping/factor-graphs/index.md) are sums, and why their sparsity mirrors which variables
  share measurements.
- A singular information matrix means some direction is **unobservable**: no amount of data along it helps (yaw from accelerometers alone, scale
  from one camera).

## 8. Compression and channels

- **Source coding**: a stream with entropy $H$ bits per symbol cannot be losslessly compressed below $H$ bits per symbol on average, and good codes
  (Huffman, arithmetic coding) get close. A map that is mostly free space has low entropy and compresses well (OctoMap's octree pruning exploits this).
- **Lossy compression** (JPEG, point-cloud codecs, quantised neural network weights) trades bits for distortion; the rate–distortion curve says
  how few bits a given error allows.
- **Channel capacity**: a link with bandwidth $B$ and signal-to-noise ratio $S/N$ carries at most $C = B\log_2(1+S/N)$ bits per second
  (Shannon–Hartley). It sets the ceiling for telemetry radios and is why
  [buses and radios](../../electronics-and-embedded/communication-buses/index.md) use error-detecting codes such as CRCs.
- **Quantisation** in an [ADC](../../electronics-and-embedded/circuit-basics/index.md) is information theory too: each extra bit of resolution halves
  the step size and adds about 6 dB of signal-to-noise ratio.

## Worked example

A robot is equally likely to be in any of 8 rooms: $H = 3$ bits. A sensor reports which floor it is on (rooms 1–4 on floor 1, 5–8 on floor 2),
always correctly.

1. After the reading, 4 rooms remain equally likely: $H(X\mid Z) = 2$ bits. So $I(X;Z) = 3 - 2 = 1$ bit, as expected for one perfect yes/no answer.
2. Now suppose the sensor is wrong 10% of the time. The floor reading has entropy $H(Z) = 1$ bit, and given the room the reading's entropy is
   $H(Z\mid X) = -0.9\log_2 0.9 - 0.1\log_2 0.1 = 0.47$ bits. So $I = H(Z) - H(Z\mid X) = 0.53$ bits: the noisy sensor is worth about half the perfect one.
3. A second sensor that reports "corner room or not" (rooms 1, 4, 5, 8) perfectly is also worth 1 bit, and because it is independent of the floor,
   using both gives 2 bits: from 8 candidate rooms down to 2.
4. If the robot can only afford one reading, it picks the perfect floor sensor (1 bit) over the noisy one (0.53 bits), unless the noisy one is much cheaper.

## Try it yourself

1. In the widget, press **Reset**, then **Sense** repeatedly without moving. Why does entropy stop falling at about $\log_2 3 \approx 1.6$ bits?
2. Now alternate **Move** and **Sense**. How many steps until entropy is below 1 bit? Repeat with the false alarm rate at 0.4.
3. Compute the entropy of a 1-D Gaussian with $\sigma = 1$ m and with $\sigma = 0.5$ m. Confirm the difference is exactly 1 bit.
4. Two independent Gaussian sensors measure a position with $\sigma_1 = 1$ and $\sigma_2 = 2$. Add their information ($1/\sigma^2$) to get the
   fused $\sigma$ and compare with the [Gaussian fusion](../probability-and-gaussians/index.md) widget.
5. Implement $D_{\mathrm{KL}}(p\|q)$ for two discrete distributions in NumPy and show that swapping $p$ and $q$ changes the answer.

## Key takeaways

- Entropy measures uncertainty in bits; for a Gaussian it depends only on $\det\Sigma$.
- Measurements reduce entropy on average; motion with noise increases it.
- Mutual information says how much a sensor or an action will teach you, before you use it: the basis of exploration and active perception.
- KL divergence and cross-entropy compare distributions and are the loss functions behind most learned models.
- Fisher information is inverse covariance; information from independent measurements adds, and it bounds the best achievable accuracy.
- Entropy also sets the limits of compression and of communication links.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [Visual Information Theory](https://colah.github.io/posts/2015-09-Visual-Information/) <span class="kb-summary">· Christopher Olah · docs · free</span><br><span class="kb-summary">Entropy, cross-entropy, KL divergence and mutual information drawn as pictures.</span>
- :material-bookshelf: [Information Theory, Inference, and Learning Algorithms](https://www.inference.org.uk/itprnn/book.html) <span class="kb-summary">· David MacKay · book · free</span><br><span class="kb-summary">The classic that ties information theory to Bayesian inference and learning; free PDF.</span>
- :material-bookshelf: [Probabilistic Robotics](http://www.probabilistic-robotics.org/) <span class="kb-summary">· Sebastian Thrun, Wolfram Burgard and Dieter Fox · book</span><br><span class="kb-summary">The standard reference for Bayes filters, localization and mapping.</span>

<!-- /kb:resources -->
