"""PID control of a mass with friction. Same model as the widget on index.md.

Run:  python sim.py            (standard library only; plots if matplotlib is installed)
"""


def simulate(kp=8.0, ki=2.0, kd=3.0, m=1.0, c=0.5, umax=50.0, T=10.0, dt=0.002):
    x = v = integ = 0.0
    prev_e = 1.0
    ts, xs = [], []
    for k in range(int(T / dt) + 1):
        e = 1.0 - x
        integ += e * dt
        deriv = (e - prev_e) / dt
        prev_e = e
        u = max(-umax, min(umax, kp * e + ki * integ + kd * deriv))
        v += (u - c * v) / m * dt
        x += v * dt
        ts.append(k * dt)
        xs.append(x)
    return ts, xs


if __name__ == "__main__":
    ts, xs = simulate()
    print(f"overshoot {max(0.0, (max(xs) - 1) * 100):.1f} %, final value {xs[-1]:.3f}")
    try:
        import matplotlib.pyplot as plt
        plt.plot(ts, xs, label="x(t)")
        plt.axhline(1, ls="--", c="k", label="set point")
        plt.xlabel("time [s]"); plt.legend(); plt.show()
    except ImportError:
        pass
