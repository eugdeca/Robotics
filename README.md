# Advanced Dynamic Control of a Non-Holonomic Mobile Manipulator

![MATLAB](https://img.shields.io/badge/MATLAB-Simulation-blue.svg)
![Simulink](https://img.shields.io/badge/Simulink-Control_Systems-orange.svg)
![Control Theory](https://img.shields.io/badge/Control-Backstepping__&__Feedback__Linearization-green.svg)

## Project Overview
This repository contains the design, mathematical analysis, and simulation of advanced dynamic control strategies for a mobile manipulator. The project was developed as part of the Robotics Engineering curriculum at the **University of Pisa**.

The core objective is to achieve precise trajectory tracking for a redundant robotic system composed of a **3R serial manipulator** mounted on a **unicycle-like mobile base**. 
<img width="1206" height="545" alt="image" src="https://github.com/user-attachments/assets/0be2e6de-d1c6-495a-9a52-939e46531ae3" />
The project implements and compares two distinct nonlinear control paradigms:
1. **Adaptive Backstepping Control** (integrated with real-time payload estimation).
2. **Exact Feedback Linearization** (complemented by an energy-dissipative strategy to stabilize the internal zero-dynamics).

---

## System Modeling & Architecture

### Kinematics & Quasi-Velocities
The robot configuration is described by 6 Lagrangian coordinates: $q = [x, y, \theta, q_0, q_1, q_2]^T$. Due to the unicycle base, the system is subject to a non-holonomic kinematic constraint formulated via a Pfaffian matrix $A(q)\dot{q} = 0$. 

To simplify control synthesis and eliminate constraint forces, the system is reformulated using the **quasi-velocities method**. By projecting the dynamics onto the $5$-dimensional kernel of $A(q)$ using a matrix $S(q)$, the system is rewritten in an unconstrained form using pseudo-velocities: 
$$v = [v_{base}, \omega_{base}, \dot{q}_0, \dot{q}_1, \dot{q}_2]^T$$

### System Properties
* **Controllability:** Global kinematic and dynamic controllability are rigorously proven. Applying **Chow's Theorem**, the accessibility algebra spans the entire state-space ($\text{dim}(\Delta_1)=6$), showing that global kinematic accessibility directly transfers to the full dynamic cascade.
* **Parametric Observability:** The end-effector (EE) carries an unknown point mass payload ($m_p$). By utilizing filtration techniques and Lie derivatives, the payload mass is proven to be **locally observable**, justifying the implementation of adaptive estimation schemes.

---

## Redundancy Management & Kinematic Control
The robot manages operational redundancy using a **Soft Task Priority** framework via Closed-Loop Inverse Kinematics (CLIK):
* **Primary Task:** Linear trajectory tracking along the $Z$-axis for the end-effector.
* **Secondary Task:** Circular path tracking for the mobile base.

To overcome the limits of the standard Moore-Penrose pseudo-inverse (which exhibits numerical explosions near kinematic singularities and induces unnecessary base motion), this implementation uses **Damped Least Squares (DLS)** with a **distance-dependent weight matrix $W$**:

$$w_{base} = w_{max} - (w_{max} - w_{min}) \cdot (1 - e^{-\alpha \cdot \text{dist}})$$

This ensures a fluid discoupling: when the end-effector is far from its target, the base actively moves to assist; as the error approaches zero, base movement is dampended to allow the 3R arm to fine-tune the tracking.

---

## Control Strategies

### 1. Adaptive Backstepping Control
When a $5\text{ kg}$ unknown payload is added to the end-effector, standard backstepping fails to maintain zero tracking error. To handle this parametric uncertainty, the dynamic model is rewritten linearly with respect to the unknown mass parameter ($m_p$) using a regressor matrix $Y(q, \dot{q}, v, \alpha)$.

A Lyapunov-based parameter update law is derived:
$$\dot{\hat{\pi}} = R^{-1}Y^T e$$

This guarantees that the closed-loop system is globally asymptotically stable. The tracking errors smoothly converge to zero while the real-time mass estimator accurately identifies the true payload value.

### 2. Feedback Linearization & Zero-Dynamics
To isolate and analyze internal stability, this control scheme evaluates a simplified operational scenario: no additional payload mass is added to the robot, and only the primary end-effector tracking task is executed (omitting the secondary base task). This explicit formulation decouples the tracking problem from parametric uncertainties to specifically expose and address the challenges associated with internal zero-dynamics.

By defining the output vector as the 3D position of the end-effector ($\xi = [x_{ee}, y_{ee}, z_{ee}]^T$) and differentiating twice, the control input $\tau$ appears explicitly. 

However, since the total relative degree of the system is $r = 6$ and the state dimension is $n = 11$, an unmodeled **$5$-dimensional internal zero-dynamics** emerges. Empirically, unforced zero-dynamics ($\tau_0 = 0$) proves to be unstable, causing the internal joint states to drift.

#### Zero-Dynamics Stabilization
Because constructing the exact normal form diffeomorphism for an $11\text{D}$ system is computationally intractable, an elegant **energetic Lyapunov argument** was implemented. By injecting a controlled dissipative torque into the acceleration null-space:
$$\tau_0 = -k_d v, \quad k_d > 0$$

we enforce practical stability. This ensures all internal states remain strictly bounded throughout the task by continuously dissipating unnecessary kinetic energy.

---

## Results & Simulations

### Adaptive Backstepping Control

https://github.com/user-attachments/assets/bbebc07d-9f3e-44f1-b783-4eae0181c36f


### Feedback Linearization Control

https://github.com/user-attachments/assets/b9e2b5b6-c488-4429-b5e6-17a5e2474b65

---

## How to Run
1. Open MATLAB and add the project folders to your path.
2. Run the DynamicControl script.
4. Open and run the **Simulink architecture** (`.slx` file) to execute the simulation.

---

## Author
* **Eugenio Delli Carri** 
