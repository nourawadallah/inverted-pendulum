# Inverted Pendulum Simulator

A real-time desktop simulation of a pole balancing on a moving cart, controlled by an LQR algorithm — the same principle used in self-balancing robots, Segways, and rocket guidance systems.

![Inverted Pendulum Simulator](assets/inverted-pendulum.png)

---

## How It Works

The equations of motion are derived from Lagrangian mechanics, and every frame an **LQR (Linear Quadratic Regulator)** calculates the optimal force to apply to the cart based on the current state `[x, x_dot, θ, θ_dot]`. The physics runs through **RK4** integration at 8 substeps per frame for stability. Apply too much force and the controller loses its ability to recover, which is the physics working as intended. Built with Electron and vanilla JavaScript, no external physics libraries.

---

## Run

```bash
git clone https://github.com/nourawadallah/inverted-pendulum
cd inverted-pendulum
npm install
npm start
```