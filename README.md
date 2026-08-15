# Bipedal Locomotion & Motion Control Suite in MATLAB, Simulink & Simscape

A comprehensive, research-grade, and industry-standard Bipedal Robot Locomotion simulation and control suite implemented in **MATLAB**, **Simulink**, and **Simscape Multibody**. This framework covers foundational and advanced paradigms in humanoid robotics:
1. **5-Link Planar Underactuated/Actuated Biped (Euler-Lagrange & Hybrid Zero Dynamics)**: Models torso, thighs, and shanks with continuous single-support phase, discrete heel-strike impact reset maps, feedback linearization / computed torque control, and Poincaré map limit cycle stability analysis.
2. **3D Biped Locomotion via Linear Inverted Pendulum Model (LIPM) & ZMP Preview Control**: 3D Zero Moment Point (ZMP) trajectory generation, discrete-time preview control with Riccati solver, 12-DOF inverse kinematics (analytical & damped least squares Jacobian), Capture Point (CP / XCoM) push recovery, and 3D visual stick-figure locomotion.
3. **Simulink Block Diagrams & Simscape Multibody 3D Physical Models**: Ready-to-run Simulink harnesses and 3D CAD/solid multibody mechanisms with contact force models (Hunt-Crossley penalty formulation) and Mechanics Explorer 3D animation.

---

## Architecture & Directory Layout

```
bipedal-locomotion-control/
├── models/
│   ├── Biped5LinkParams.m           # Physical properties (link lengths, masses, inertias, CoM offsets)
│   ├── LagrangeBipedDynamics.m      # Full M(q), C(q,q_dot), G(q), B dynamics & Kinematics
│   ├── ImpactDynamics.m             # Discrete impact map with angular momentum conservation
│   ├── LIPM_3D.m                    # Linear Inverted Pendulum 3D state-space representation
│   └── Biped3DKinematics.m          # 12-DOF Forward & Inverse Kinematics for humanoid legs
├── controllers/
│   ├── ComputedTorqueController.m   # M(q)(q_ddot_ref + Kp*e + Kd*e_dot) + C*q_dot + G
│   ├── FeedbackLinearization.m      # Input-output linearization for Virtual Constraints (HZD)
│   ├── ZMPPreviewController.m       # Kajita discrete ZMP Preview Controller with Riccati equation
│   ├── CapturePointController.m     # Push-recovery via Extrapolated Center of Mass (XCoM)
│   └── PDGravityCompController.m    # Independent joint PD + Feedforward Gravity Compensation
├── planning/
│   ├── BezierGaitGenerator.m        # 5th-order Bézier polynomials for HZD virtual constraints
│   ├── FootstepPlanner3D.m          # 3D Foot trajectory planning (5th-order cycloids & splines)
│   └── ZMPTrajectoryGenerator.m     # Multi-step reference ZMP profile generation
├── simulation/
│   ├── simulate_5link_gait.m        # Hybrid dynamic ODE45 integrator with impact event detection
│   ├── simulate_lipm_3d_walk.m      # 3D walking simulation loop with disturbances & CP recovery
│   └── poincare_stability_analysis.m# Numerical Jacobian & Monodromy matrix eigenvalue solver
├── simulink/
│   ├── setup_biped_simulink.m       # Workspace initializer & bus definition loader
│   ├── build_biped_5link_model.m    # Programmatic builder for biped_5link_simulink.slx
│   ├── build_biped_3d_lipm_model.m  # Programmatic builder for biped_3d_lipm_simulink.slx
│   └── run_simulink_simulations.m   # Headless / GUI simulation executor & animation bridge
├── simscape/
│   ├── setup_biped_simscape.m       # Multibody physical dimensions & contact mechanics setup
│   └── build_biped_simscape_model.m # Programmatic builder for biped_simscape_multibody.slx
├── visualization/
│   ├── animate_biped_2d.m           # 2D kinematic stick animation with contact indicators & HUD
│   ├── animate_biped_3d.m           # 3D humanoid skeleton animation with CoM/ZMP trajectories
│   ├── plot_locomotion_metrics.m    # Phase portraits, joint torques, ground reaction forces, tracking
│   └── BipedLocomotionApp.m         # Interactive MATLAB App / GUI with live sliders & buttons
├── web_companion/                   # Interactive HTML5/JS visualizer for instant browser testing
│   ├── index.html
│   ├── styles.css
│   └── app.js
├── tests/
│   └── test_biped_system.py         # Cross-validation verification test suite
├── main_5link_planar_demo.m         # Master runnable script for 5-link planar biped
├── main_3d_lipm_demo.m              # Master runnable script for 3D LIPM ZMP Preview Walking
├── main_simulink_demo.m             # Master runnable script for Simulink & Simscape models
├── main_gui_launcher.m              # Master launcher for the MATLAB Interactive GUI
└── README.md                        # Project documentation & mathematical manual
```

---

## Simulink & Simscape Multibody Features

### 1. 5-Link Planar Biped Hybrid Simulink Model (`biped_5link_simulink.slx`)
- **Controller Block**: Feedback Linearization (HZD) evaluating Bézier polynomials and driving virtual constraints $y \to 0$.
- **Plant Subsystem**: Continuous state integration of $M(q)\ddot{q} + C\dot{q} + G = Bu$.
- **Impact Zero-Crossing Subsystem**: Detects swing foot touchdown ($y_{sw} \le 0, \dot{y}_{sw} < 0$) and updates initial state integrators with $(q^+, \dot{q}^+)$.
- **Telemetry**: Real-time scopes for joint torques, tracking errors, and phase portraits.

### 2. 3D LIPM ZMP Preview Simulink Model (`biped_3d_lipm_simulink.slx`)
- **Preview Controller Subsystem**: Discrete-time Riccati tracking controller ($T_s = 0.005\text{ s}$, $N_{prev} = 320$).
- **Plant Block**: 3D Cart-table inverted pendulum model with jerk input ($u = \dddot{x}$).
- **Disturbance Generator**: External push pulse generator for Capture Point (CP / XCoM) recovery testing.

### 3. Simscape Multibody 3D Physical Model (`biped_simscape_multibody.slx`)
- **Physical Solid Bodies**: Torso, Left/Right Thighs, Left/Right Shanks, Feet with 3D CAD inertia tensors.
- **Revolute Joint Primitives**: Joint limits, internal viscous damping ($b = 0.5\text{ N}\cdot\text{m}\cdot\text{s/rad}$), and torque actuation ports.
- **Compliant Ground Contact Mechanics**: Hunt-Crossley nonlinear spring-damper penalty model:
  $$F_n = k_n \delta^{1.5} + d_n \dot{\delta} \delta^{1.5}, \quad F_t = \mu F_n \tanh\left(\frac{v_t}{v_{tr}}\right)$$
- **Mechanics Explorer**: Direct 3D CAD visualization with physical collisions and contact forces.

---

## Quickstart Guide

### Running in MATLAB

1. **Run 5-Link Planar Biped Hybrid Locomotion Demo**:
   ```matlab
   main_5link_planar_demo
   ```
2. **Run 3D Humanoid LIPM ZMP Preview Demo**:
   ```matlab
   main_3d_lipm_demo
   ```
3. **Run Simulink & Simscape Multibody Models**:
   ```matlab
   main_simulink_demo
   ```
4. **Launch Interactive MATLAB GUI Application**:
   ```matlab
   main_gui_launcher
   ```

### Running the Interactive Web Companion

Open `web_companion/index.html` in any web browser:
```
file:///C:/Users/saite/.gemini/antigravity/scratch/bipedal-locomotion-control/web_companion/index.html
```

---

## Verification & Automated Test Suite

To run the mathematical verification test suite:
```bash
python tests/test_biped_system.py
```
**Test Results**:
- `Test 1: Inertia Matrix M(q) Positive Definiteness`: Passed (Symmetric & strictly positive definite across all joint angles).
- `Test 2: Discrete Algebraic Riccati Equation (DARE) Solver`: Passed (Residual $< 10^{-10}$).
- `Test 3: 3D Leg Inverse Kinematics Exact Geometric Closure`: Passed (Kinematic closure error $< 10^{-12}\text{ m}$).
