---
id: fourier-and-filtering
title: "Fourier and filtering"
summary: "Signals as sums of sine waves: sampling and aliasing, the Fourier transform and FFT, spectra and noise density, convolution, and the low-pass, high-pass, notch and complementary filters that clean up every sensor stream on a robot."
difficulty: intermediate
status: draft
order: 7
prerequisites: ["calculus-essentials", "differential-equations"]
also_in: []
tags: [signal processing, sampling, nyquist, aliasing, fourier transform, fft, spectrum, power spectral density, convolution, low-pass filter, high-pass filter, complementary filter, notch filter, fir, iir, butterworth, phase lag]
resources: [dsp-guide, but-what-is-fourier]
added: 2026-12-20
---

# Fourier and filtering

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Calculus essentials](../calculus-essentials/index.md), [Differential equations](../differential-equations/index.md) &nbsp;·&nbsp; **Leads to:** [Lidar and radar](../../../sensing/sensors/lidar-and-radar/index.md), [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md)</p>

<!-- /kb:meta -->

## The idea

Put your hand on a running drone and you feel two things at once: the slow tilt as it moves, and the fast
buzz of the propellers. The IMU feels both too, added together in one stream of numbers. The controller wants
the tilt and nothing else.

**Fourier's idea** is that any signal can be written as a sum of sine waves of different frequencies. Once you
see a signal as "how much of each frequency", the tilt and the buzz sit in different places, and a **filter**
can keep one and throw away the other. The same view explains why sampling too slowly creates phantom signals,
why every filter adds delay, and how radar measures distance with an FFT.

| Part | You will be able to… |
|---|---|
| [1. Signals and sinusoids](#1-signals-and-sinusoids) | describe a wave by amplitude, frequency and phase |
| [2. Sampling and aliasing](#2-sampling-and-aliasing) | choose a sample rate and avoid phantom frequencies |
| [3. The Fourier transform](#3-the-fourier-transform) | move between time and frequency |
| [4. DFT and FFT](#4-the-dft-and-the-fft) | compute a spectrum from samples |
| [5. Spectra and noise density](#5-spectra-and-noise-density) | read "per root hertz" on a datasheet |
| [6. Convolution and frequency response](#6-convolution-and-frequency-response) | see what any linear filter does |
| [7. A filter toolbox](#7-a-filter-toolbox) | pick low-pass, high-pass, notch, complementary, FIR or IIR |
| [8. The price of filtering](#8-the-price-of-filtering-delay) | trade smoothness against delay |
| [9. On the robot](#9-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Signals and sinusoids

A **signal** is a quantity that changes over time: a gyro rate, a motor current, a microphone voltage. The
building block is the sinusoid:

$$
x(t) = A\sin(2\pi f t + \varphi) = A\sin(\omega t + \varphi)
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $A$ | amplitude | how big the swing is |
| $f$ | frequency [Hz] | swings per second; period $T = 1/f$ |
| $\omega = 2\pi f$ | angular frequency [rad/s] | the same, in the units differential equations use |
| $\varphi$ | phase [rad] | where in its cycle the wave starts; a delay shows up as a phase shift |

</div>

**Euler's formula** $e^{i\theta} = \cos\theta + i\sin\theta$ lets us write a sinusoid as a rotating arrow in the
complex plane. That makes the maths much shorter: amplitude is the arrow's length, phase is its angle, and
delaying a signal by $t_d$ multiplies it by $e^{-i\omega t_d}$. It is also why the eigenvalues of oscillating
systems are complex ([Differential equations](../differential-equations/index.md#5-equilibria-linearisation-and-stability)).

## 2. Sampling and aliasing

A computer cannot store a continuous signal, so a sensor or an ADC **samples** it every $\Delta t$ seconds,
at rate $f_s = 1/\Delta t$, and rounds each sample to a whole number of steps (**quantisation**, see
[Circuit basics](../../electronics-and-embedded/circuit-basics/index.md)).

The **Nyquist–Shannon theorem** says a signal can be perfectly reconstructed from its samples only if it
contains no frequencies at or above half the sample rate:

$$
f_{\max} < \frac{f_s}{2} \qquad (f_s/2 \text{ is the Nyquist frequency})
$$

Anything above $f_s/2$ does not vanish. It **folds back** and pretends to be a lower frequency, an **alias**:

$$
f_{\text{alias}} = \lvert f - k\,f_s \rvert \quad\text{for the integer } k \text{ that brings it below } f_s/2
$$

### See it

<div class="kb-widget" data-widget="fourier-sampling"></div>

Lower the sample rate below twice the vibration frequency (say $f_s = 60$ Hz with a 45 Hz vibration) and a slow
15 Hz wobble appears that does not exist in reality. A controller would happily try to fight it. Once aliased,
it is indistinguishable from a real 15 Hz motion, so no digital filter can remove it. The fix is an
**anti-aliasing filter** in analogue hardware before the ADC (many IMUs have one built in: that is the
"bandwidth" setting in the [IMU](../../../sensing/sensors/imu/index.md) datasheet table), or simply sampling
much faster and filtering digitally. Wagon wheels that spin backwards in films, and the rolling-shutter
wobble in [Image sensors and shutters](../../../sensing/sensors/image-sensors/index.md), are aliasing too.

## 3. The Fourier transform

The **Fourier series** says any periodic signal is a sum of sinusoids at multiples of its base frequency. The
**Fourier transform** extends that to any signal:

$$
X(f) = \int_{-\infty}^{\infty} x(t)\,e^{-i2\pi ft}\,dt, \qquad x(t) = \int_{-\infty}^{\infty} X(f)\,e^{i2\pi ft}\,df
$$

$X(f)$ is a complex number for every frequency: its magnitude says how much of that frequency is present, its
angle says the phase. You lose nothing going back and forth; it is the same signal seen two ways. Useful pairs:

| Time domain | Frequency domain |
|---|---|
| pure sine at $f_0$ | a spike at $\pm f_0$ |
| a short pulse | a wide, flat spectrum (sharp in time means spread in frequency) |
| a long, slow trend | energy near 0 Hz |
| white noise | flat at all frequencies |
| a delay by $t_d$ | the same magnitudes, phase shifted by $-2\pi f t_d$ |
| convolution $x * h$ | multiplication $X\cdot H$ (part 6) |
| derivative $\dot x$ | multiplication by $i2\pi f$: high frequencies amplified (why differentiating noise is bad) |

## 4. The DFT and the FFT

With $N$ samples, the **discrete Fourier transform** gives $N$ frequency bins:

$$
X_k = \sum_{n=0}^{N-1} x_n\,e^{-i2\pi kn/N}, \qquad f_k = k\,\frac{f_s}{N}
$$

The bin spacing $f_s/N$ is the **frequency resolution**: one second of data gives 1 Hz bins, ten seconds give
0.1 Hz. The **FFT** (fast Fourier transform) computes the same thing in $N\log N$ operations instead of $N^2$,
which is what makes spectra cheap enough to run on a microcontroller.

Practical details: a signal that does not complete a whole number of cycles in the window "leaks" into
neighbouring bins, so you multiply by a **window** (Hann, Hamming) first. Averaging the spectra of many windows
(Welch's method) gives a smooth noise estimate.

FFTs on robots: an **FMCW radar** turns the beat frequency between sent and received chirps into range with
one FFT and into speed with a second ([Lidar and radar](../../../sensing/sensors/lidar-and-radar/index.md));
vibration analysis finds which propeller is unbalanced; motor drives use it to spot bearing faults.

## 5. Spectra and noise density

The **power spectral density** (PSD) $S(f)$ says how a signal's power is spread over frequency. White noise has
a flat PSD. A sensor datasheet quotes the square root of it as **noise density**, in units such as
°/s/√Hz or µg/√Hz. The "per root hertz" exists because noise power adds up over bandwidth:

$$
\sigma_{\text{per sample}} = \text{noise density}\times\sqrt{\text{bandwidth}}
$$

So halving the bandwidth (filtering harder, or the sensor's built-in low-pass) cuts per-sample noise by
$\sqrt2$. This is the link between the IMU datasheet and the per-sample noise $\sigma$ a Kalman filter uses.
Pink ($1/f$) noise and random walks put more power at low frequencies; the
[Allan deviation](../../../sensing/sensors/imu/index.md) plot is a time-domain cousin of the PSD that separates them.

## 6. Convolution and frequency response

A **linear time-invariant** (LTI) filter is completely described by its **impulse response** $h$: what comes out
when you feed in a single tap. Every input is a sum of scaled, shifted taps, so the output is a weighted sum of
shifted impulse responses, a **convolution**:

$$
y[n] = \sum_k h[k]\,x[n-k] \qquad\Longleftrightarrow\qquad Y(f) = H(f)\,X(f)
$$

In the frequency domain convolution becomes multiplication. $H(f)$ is the **frequency response**: $|H(f)|$ is
how much each frequency is let through (gain, often in decibels, $20\log_{10}|H|$), and $\angle H(f)$ is how much
it is delayed. A Bode plot draws both against frequency. The same idea in two dimensions is image filtering:
blurring and edge detection in [Cameras](../../../sensing/sensors/cameras/index.md) are convolutions with small kernels,
and so are the layers of a convolutional neural network.

## 7. A filter toolbox

**Moving average** (FIR): the mean of the last $M$ samples. Simple, smooth, linear phase, but its delay is
$(M-1)/2$ samples and its frequency response has ripples.

**First-order low-pass** (IIR, also called exponential smoothing or an RC filter):

$$
y_k = y_{k-1} + \alpha\,(x_k - y_{k-1}), \qquad \alpha = \frac{\Delta t}{\tau + \Delta t}, \quad \tau = \frac{1}{2\pi f_c}
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $f_c$ | cutoff frequency | below it, signals pass; above it, they shrink by about 10× per decade (−20 dB/decade) |
| $\tau$ | time constant | how sluggish the filter is; it is the RC circuit of [Circuit basics](../../electronics-and-embedded/circuit-basics/index.md) |
| $\alpha$ | blend factor, 0 to 1 | how much of each new sample to trust |

</div>

**High-pass**: the input minus its low-pass, $x - \text{LP}(x)$. Keeps fast changes, removes slow drift and offsets.

**Complementary filter**: two sensors that are good at opposite ends of the spectrum, joined with filters that add up to one.
A gyro is accurate over short times but drifts; an accelerometer's tilt is right on average but noisy and shaken by vibration. So

$$
\hat\theta_k = \beta\,(\hat\theta_{k-1} + \omega_k\Delta t) + (1-\beta)\,\theta_{\text{accel},k}
$$

is a high-pass on the integrated gyro plus a low-pass on the accelerometer. With $\beta\approx0.98$ it is the classic
flight-controller attitude estimator, and it is the steady-state cousin of the Kalman filter in
[Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md).

**Notch filter**: removes one narrow band and leaves the rest. Flight controllers run notches that track the motor
speed to remove propeller vibration before the attitude loop.

**Higher-order designs**: Butterworth (maximally flat passband), Chebyshev (sharper, with ripple), Bessel (best preserved
waveform shape). A second-order Butterworth at $f_c$ rolls off at −40 dB/decade.

| | FIR (finite impulse response) | IIR (infinite impulse response) |
|---|---|---|
| form | weighted sum of past inputs | uses past outputs too (feedback) |
| phase | can be exactly linear (constant delay) | non-linear phase |
| cost | many taps for a sharp cutoff | very few coefficients |
| stability | always stable | can go unstable if designed carelessly |
| robot use | image kernels, offline smoothing | real-time sensor and controller filters |

**Offline**, with the whole log available, you can filter forwards and then backwards (`filtfilt`): the delays cancel
and you get zero-phase smoothing. Real-time filters cannot see the future, so they cannot do this.

## 8. The price of filtering: delay

Every causal filter that smooths also **delays**. The purple curve in the widget lags the grey one, and it lags
more as the cutoff drops. A first-order low-pass delays slow signals by about $\tau = 1/(2\pi f_c)$: a 5 Hz cutoff costs
roughly 32 ms. Inside a feedback loop, delay erodes phase margin and can make a well-tuned controller oscillate. Rules of thumb:

- Filter as little as you can and as close to the source as possible (anti-alias in hardware, then sample fast).
- Put the cutoff well above the control loop's bandwidth (5–10×) and well below the noise you want gone.
- Filter the [PID](../../../acting/control/pid-control/index.md) derivative term, not the measurement feeding P and I.
- If you need smooth *and* timely, use a model: a Kalman filter predicts through the delay instead of averaging over it.

## 9. Where it shows up on the robot

| Idea | Lesson | What it does there |
|---|---|---|
| bandwidth, noise density, anti-aliasing | [IMU](../../../sensing/sensors/imu/index.md) | datasheet numbers to per-sample noise |
| complementary filter | [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md) | gyro + accelerometer attitude |
| FFT of beat frequency, Doppler | [Lidar and radar](../../../sensing/sensors/lidar-and-radar/index.md) | range and speed from FMCW radar |
| phase of a modulated signal | [Depth cameras](../../../sensing/sensors/depth-cameras/index.md) | indirect time-of-flight depth |
| differentiation amplifies noise | [Encoders](../../../sensing/sensors/encoders/index.md) | speed estimation at low speed |
| low-pass on a slow sensor | [Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md) | barometer altitude smoothing |
| derivative filtering, loop delay | [PID control](../../../acting/control/pid-control/index.md) | the D term and phase margin |
| aliasing in space and time | [Image sensors and shutters](../../../sensing/sensors/image-sensors/index.md) | rolling-shutter artefacts |
| 2-D convolution | [Cameras](../../../sensing/sensors/cameras/index.md), [Optical flow sensors](../../../sensing/sensors/optical-flow-sensors/index.md) | edges, gradients, blur |
| the optimal "filter" | [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md) | a time-varying low-pass shaped by noise models |

## Worked example

A quadcopter samples its gyro at 1 kHz. The propellers spin at 9000 rpm with two blades.

1. Blade-pass frequency: $9000/60 \times 2 = 300$ Hz. Nyquist is 500 Hz, so it is captured, not aliased.
2. If the gyro were sampled at 400 Hz instead, Nyquist would be 200 Hz and the 300 Hz buzz would alias to $|300 - 400| = 100$ Hz:
   right where it can upset the attitude loop.
3. The attitude loop has about 20 Hz bandwidth. A first-order low-pass at $f_c = 100$ Hz gives a delay of about
   $1/(2\pi\times100) \approx 1.6$ ms and attenuates 300 Hz by a factor of about $\sqrt{1 + 3^2} \approx 3.2$.
4. A notch at 300 Hz removes the buzz almost completely with far less delay at 20 Hz, which is why flight
   controllers use notches that follow the motor speed.

## Try it yourself

1. Set the vibration to 45 Hz and lower $f_s$ from 200 to 60 Hz. At what sample rate does the alias appear, and
   at what frequency? Check with $|f - kf_s|$.
2. With $f_s = 200$ Hz, try the first-order low-pass with $f_c = 3, 8, 20$ Hz. Measure by eye how far the purple
   peak lags the grey one each time.
3. Compare the moving average and the first-order low-pass at similar smoothness. Which has more lag?
4. Turn the vibration off and raise the white noise. Does the spectrum stay flat? Why does the low-pass help even
   though there is no single frequency to remove?
5. An accelerometer has noise density 150 µg/√Hz and a 50 Hz bandwidth. What is the per-sample noise? (Answer: about 1.06 mg.)

## Key takeaways

- Any signal is a sum of sinusoids; the Fourier transform shows how much of each frequency is present.
- Sample faster than twice the highest frequency present, or filter in analogue first: aliases cannot be removed later.
- The FFT makes spectra cheap; radar, vibration analysis and noise estimation all use it.
- Noise density per √Hz times √bandwidth gives per-sample noise: narrower bandwidth means less noise.
- Linear filters multiply the spectrum by a frequency response; low-pass, high-pass, notch and complementary filters cover most robot needs.
- Smoothing always costs delay, and delay inside a feedback loop costs stability.

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [The Scientist and Engineer's Guide to Digital Signal Processing](https://www.dspguide.com/) <span class="kb-summary">· Steven W. Smith · book · free</span><br><span class="kb-summary">Sampling, convolution, Fourier transforms and digital filters, written for practitioners.</span>
- :material-play-circle-outline: [But what is the Fourier Transform? A visual introduction](https://www.youtube.com/watch?v=spUNpyF58BY) <span class="kb-summary">· 3Blue1Brown (Grant Sanderson) · video · free</span><br><span class="kb-summary">The intuition behind frequency decomposition in twenty minutes.</span>

<!-- /kb:resources -->
