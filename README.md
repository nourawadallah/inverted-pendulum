# Inverted Pendulum Simulator

A real-time desktop simulation of a pole balancing on a moving cart, controlled by an LQR controller.

![Inverted Pendulum Simulator](assets/inverted-pendulum.png)

---

## How It Works

At every integration step (every 0.002 s), the Linear Quadratic Regulator (LQR) reads the system's current state vector `[x, x_dot, theta, theta_dot]` (cart position, cart velocity, pole angle, and angular velocity) and computes the force that keeps the pole upright, limited to ±500 N:

```
F = -(k_x·x + k_xdot·x_dot + k_theta·theta + k_tdot·theta_dot)
```

The gains were solved via the algebraic Riccati equation:

| Gain | Value |
|------|-------|
| k_x | −22.3607 |
| k_xdot | −34.0726 |
| k_theta | −233.8775 |
| k_tdot | −76.2254 |

k_theta is nearly 10× larger than k_x, so the controller reacts far more strongly to the pole angle than to the cart position, and willingly lets the cart drift laterally to keep the pole upright.

The equations of motion are the standard cart-pole equations, integrated with an RK4-style scheme at 8 substeps per frame (dt = 0.002s), with the following physical parameters:

| Parameter | Value |
|-----------|-------|
| Cart mass (M) | 1.5 kg |
| Pole mass (m) | 0.1 kg |
| Pole half-length (l) | 1.0 m |
| Gravity (g) | 9.81 m/s² |

The pole is modeled as a uniform rod, so `l` is the half-length and the bob marks its center of mass.

A single push, even at 500 N, is recovered, but the strongest pushes send the cart past the edge of the screen (about 2.8 m at 500 N) before the controller brings it back. Reset restores equilibrium.

---

## Controls

- **Push Left / Push Right** — apply a disturbance force for about 0.06 s
- **Force slider** — set disturbance magnitude anywhere from 0 to 500 N
- **Reset** — return to upright equilibrium

The live HUD in the top-left of the canvas shows the current angle (theta), cart position (x), and controller output force (F) updating in real time.

---

## How to Run

Requires Node.js 18+.

```bash
git clone https://github.com/nourawadallah/inverted-pendulum
cd inverted-pendulum
npm install
npm start
```