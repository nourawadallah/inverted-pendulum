# Inverted Pendulum Simulator

A real-time desktop simulation of a pole balancing on a moving cart, controlled by an LQR algorithm, the same principle used in self-balancing robots, Segways, and rocket guidance systems.

![Inverted Pendulum Simulator](assets/inverted-pendulum.png)

---

## How It Works

Every frame, the Linear Quadratic Regulator (LQR) analyzes the system's current state (position, velocity, angle, and angular velocity `[x, x_dot, θ, θ_dot]`) to calculate the exact force required to keep the unstable pole upright. Because the pole is inherently unstable, pushing the cart past its limit will cause the controller to lose its ability to recover, which is the physics working entirely as intended. To guarantee mathematical stability, the engine solves the underlying equations of motion, derived from Lagrangian mechanics, using Runge-Kutta 4 (RK4) integration at 8 substeps per frame.

---

## Run

```bash
git clone https://github.com/nourawadallah/inverted-pendulum
cd inverted-pendulum
npm install
npm start
```
