const canvas = document.getElementById('pendulumCanvas');
const ctx = canvas.getContext('2d');
const rightBtn = document.getElementById('rightBtn');
const leftBtn = document.getElementById('leftBtn');
const resetBtn = document.getElementById('resetBtn');
const forceSlider = document.getElementById('forceSlider');
const forceVal = document.getElementById('forceVal');

// physics constants
const g = 9.81;
const M = 1.5;
const m = 0.1;
const l = 1.0;
const dt = 0.002;

// state variables
let x = 0;
let x_dot = 0;
let theta = 0;
let theta_dot = 0;

// disturbance state
let distForce = 0;
let distFrames = 0;

forceSlider.addEventListener('input', () => {
    forceVal.textContent = `${forceSlider.value} N`;
});

leftBtn.addEventListener('click', () => {
    distForce = -parseFloat(forceSlider.value);
    distFrames = 30;
});

rightBtn.addEventListener('click', () => {
    distForce = parseFloat(forceSlider.value);
    distFrames = 30;
});

resetBtn.addEventListener('click', () => {
    x = 0;
    x_dot = 0;
    theta = 0;
    theta_dot = 0;
    distForce = 0;
    distFrames = 0;
});

// computes cart and pole accelerations from the current state and applied force
// derived from lagrangian mechanics
function equationsOfMotion(x, x_dot, theta, theta_dot, F) {
    const sinT = Math.sin(theta);
    const cosT = Math.cos(theta);
    const denom = l * (4.0/3.0 - m * cosT * cosT / (M + m));
    const theta_ddot = (g * sinT - cosT * (F + m * l * theta_dot ** 2 * sinT) / (M + m)) / denom;
    const x_ddot = (F + m * l * (theta_dot ** 2 * sinT - theta_ddot * cosT)) / (M + m);
    return { x_ddot, theta_ddot };
}

// computes the optimal control force using the LQR gains
// F = -(k_x * x + k_xdot * x_dot + k_theta * theta + k_tdot * theta_dot)
function lqr(x, x_dot, theta, theta_dot) {
    const k_x = -22.3607;
    const k_xdot = -34.0726;
    const k_theta = -233.8775;
    const k_tdot = -76.2254;
    let F = -(k_x * x + k_xdot * x_dot + k_theta * theta + k_tdot * theta_dot);
    F = Math.max(-500, Math.min(500, F));
    return F;
}

// advances the physics by one frame using RK4 integration
// runs 8 substeps per frame for accuracy
function rk4Step() {
    for (let i = 0; i < 8; i++) {
        let extra = 0;
        if (distFrames > 0) { extra = distForce; distFrames--; }
        const F = lqr(x, x_dot, theta, theta_dot) + extra;

        const k1 = equationsOfMotion(x, x_dot, theta, theta_dot, F);
        const k2 = equationsOfMotion(x + x_dot*dt/2, x_dot + k1.x_ddot*dt/2, theta + theta_dot*dt/2, theta_dot + k1.theta_ddot*dt/2, F);
        const k3 = equationsOfMotion(x + x_dot*dt/2, x_dot + k2.x_ddot*dt/2, theta + theta_dot*dt/2, theta_dot + k2.theta_ddot*dt/2, F);
        const k4 = equationsOfMotion(x + x_dot*dt, x_dot + k3.x_ddot*dt, theta + theta_dot*dt, theta_dot + k3.theta_ddot*dt, F);

        x_dot += (dt/6) * (k1.x_ddot + 2*k2.x_ddot + 2*k3.x_ddot + k4.x_ddot);
        x += dt * x_dot;
        theta_dot += (dt/6) * (k1.theta_ddot + 2*k2.theta_ddot + 2*k3.theta_ddot + k4.theta_ddot);
        theta += dt * theta_dot;
    }
}

// draws the current simulation state to the canvas
function draw() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = '#0d0d1a';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    const groundY = canvas.height * 0.75;
    const scale = 200;

    // subtle grid
    ctx.strokeStyle = 'rgba(0,212,255,0.03)';
    ctx.lineWidth = 1;
    for (let gx = 0; gx < canvas.width; gx += 50) {
        ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, canvas.height); ctx.stroke();
    }
    for (let gy = 0; gy < canvas.height; gy += 50) {
        ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(canvas.width, gy); ctx.stroke();
    }

    // ground
    ctx.fillStyle = '#0a0a18';
    ctx.fillRect(0, groundY, canvas.width, canvas.height - groundY);
    ctx.strokeStyle = '#00d4ff22';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(0, groundY);
    ctx.lineTo(canvas.width, groundY);
    ctx.stroke();

    // center marker
    ctx.beginPath();
    ctx.arc(canvas.width / 2, groundY, 4, 0, 2 * Math.PI);
    ctx.fillStyle = '#00d4ff44';
    ctx.fill();

    // cart
    const cartWidth = 90;
    const cartHeight = 28;
    const cartX = canvas.width / 2 + x * scale - cartWidth / 2;
    const cartY = groundY - cartHeight;

    const gradient = ctx.createLinearGradient(cartX, cartY, cartX, cartY + cartHeight);
    gradient.addColorStop(0, '#1a3a4a');
    gradient.addColorStop(1, '#0d1a22');
    ctx.fillStyle = gradient;
    ctx.beginPath();
    ctx.roundRect(cartX, cartY, cartWidth, cartHeight, 6);
    ctx.fill();

    ctx.strokeStyle = '#00d4ff33';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(cartX, cartY, cartWidth, cartHeight, 6);
    ctx.stroke();

    ctx.fillStyle = 'rgba(255,255,255,0.05)';
    ctx.beginPath();
    ctx.roundRect(cartX + 4, cartY + 4, cartWidth - 8, 7, 3);
    ctx.fill();

    // wheels
    const wheelRadius = 10;
    const wheelY = groundY + wheelRadius - 2;
    [cartX + 18, cartX + cartWidth - 18].forEach(wx => {
        ctx.fillStyle = '#0d0d1a';
        ctx.shadowColor = '#00d4ff';
        ctx.shadowBlur = 10;
        ctx.beginPath();
        ctx.arc(wx, wheelY, wheelRadius, 0, 2 * Math.PI);
        ctx.fill();
        ctx.strokeStyle = '#00d4ff';
        ctx.lineWidth = 2;
        ctx.stroke();
        ctx.shadowBlur = 0;
    });

    // pole
    const poleX = canvas.width / 2 + x * scale;
    const poleY = groundY - cartHeight;
    const poleEndX = poleX + l * scale * Math.sin(theta);
    const poleEndY = poleY - l * scale * Math.cos(theta);

    ctx.strokeStyle = '#00d4ff';
    ctx.shadowColor = '#00d4ff';
    ctx.shadowBlur = 12;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(poleX, poleY);
    ctx.lineTo(poleEndX, poleEndY);
    ctx.stroke();

    // bob
    ctx.fillStyle = '#00d4ff';
    ctx.shadowColor = '#00d4ff';
    ctx.shadowBlur = 30;
    ctx.beginPath();
    ctx.arc(poleEndX, poleEndY, 10, 0, 2 * Math.PI);
    ctx.fill();
    ctx.shadowBlur = 0;
    ctx.shadowColor = 'transparent';

    // HUD
    ctx.fillStyle = 'rgba(0,212,255,0.6)';
    ctx.font = '12px monospace';
    ctx.fillText(`θ  ${(theta * 180 / Math.PI).toFixed(2)}°`, 15, 25);
    ctx.fillText(`x  ${x.toFixed(2)} m`, 15, 42);
    ctx.fillText(`F  ${lqr(x, x_dot, theta, theta_dot).toFixed(2)} N`, 15, 59);
}

// main loop - updates physics and redraws every frame
function mainLoop() {
    rk4Step();
    draw();
    requestAnimationFrame(mainLoop);
}

requestAnimationFrame(mainLoop);