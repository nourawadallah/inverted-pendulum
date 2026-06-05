# Inverted Pendulum Simulator

A real-time desktop simulator that keeps a pole balanced upright using an LQR controller, the same control theory behind self-balancing robots and rockets.

![Inverted Pendulum Simulator](assets/inverted-pendulum.png)

---

## Physics

The equations of motion come from Lagrangian mechanics. At every frame, an **LQR (Linear Quadratic Regulator)** computes the optimal force to apply to the cart based on the current state `[x, ẋ, θ, θ̇]`. The physics is integrated using **RK4** at 8 substeps per frame for accuracy.

Built with Electron and vanilla JavaScript, no physics libraries.

---

## Run

```bash
git clone https://github.com/nourawadallah/inverted-pendulum
cd inverted-pendulum
npm install
npm start
```