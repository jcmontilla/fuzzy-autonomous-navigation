# Fuzzy Reactive Navigation — MATLAB
Reactive navigation controller for a 2D mobile agent using a Mamdani Fuzzy Inference System.
Final project for the Machine Vision course  
Industrial Automation Engineering — Universidad del Cauca | 2024

## Overview
This project implements a reactive autonomous navigation system where a 2D mobile agent moves from an initial position to a target while avoiding circular obstacles in real time.

No global path planner is used. The controller only reacts to local sensor information at each iteration of the control loop, similar to the reactive layer used in autonomous robotic systems.

At every step, the controller combines two headings:

- `h_goal` → direction toward the target
- `h_evade` → tangential escape direction around the obstacle

The Mamdani Fuzzy Inference System determines how much influence each heading should have according to:

- obstacle distance
- relative obstacle angle
- collision risk level

When the obstacle is far from the trajectory, the correction is minimal. As the obstacle becomes closer and blocks the path, the evasive behavior gains priority.

---

## Why Mamdani Instead of Sugeno

Mamdani inference was selected because the output membership functions have direct physical interpretation:

- `StrongLeftTurn`
- `MaintainHeading`
- `StrongRightTurn`

This makes the controller easier to tune and validate during simulation. Behavioral changes can be adjusted directly from the rule base or membership functions without modifying analytical equations.

Sugeno inference would provide lower computational cost, but Mamdani offers better interpretability for control analysis and system validation.

---

## Why Artificial Potential Fields Were Not Used

An early version of the project used Artificial Potential Fields (APF).

The main issue appeared when multiple obstacles were grouped together. Repulsive and attractive vectors could cancel each other, causing the robot to stop in a local minimum configuration.

The tangent heading blending approach avoids this problem because the controller always generates a valid angular direction independently of the number of nearby obstacles.

Instead of summing forces, the system interpolates between navigation headings.

┌─────────────────────────────────────────────────────────┐
│                  CONTROL LOOP (real-time)                │
│                                                         │
│  ┌──────────┐   range, bearing   ┌────────────────┐     │
│  │  SENSOR  │──────────────────▶ │  MAMDANI FIS   │     │
│  │ (virtual)│                    │  (evalfis)     │     │
│  └──────────┘                    └───────┬────────┘     │
│                                          │ ΔHeading     │
│  ┌──────────────────────────────────────▼────────┐     │
│  │         KINEMATIC MODEL (pos update)           │     │
│  └────────────────────────────────────────────────┘     │
└─────────────────────────────────────────────────────────┘
## Fuzzy System

| Field | Configuration |
|---|---|
| Type | Mamdani Type-1 |
| Input 1 | `ObstacleDistance` — [0, 100] m — 4 trapezoidal membership functions |
| Input 2 | `RelativeAngle` — [−180°, 180°] — 5 Gaussian membership functions |
| Output | `HeadingCorrection` — [−90°, 90°] — 5 triangular membership functions |
| Rules | 16 IF-THEN rules using AND operator |
| Defuzzification | Centroid |

## Architecture
Sensor (virtual)
  │  distance to nearest obstacle
  │  relative obstacle angle
  ▼
Mamdani FIS → blendWeight ∈ [0,1]
  ▼
heading = h_goal + blendW × (h_evade − h_goal)
  ▼
pos += stepSize × [cos(heading), sin(heading)]

## Project Structure
text
fuzzy-reactive-navigation/
├── main.m
├── config/
│   └── getParams.m
├── src/
│   ├── buildFuzzySystem.m
│   ├── runSimulation.m
│   └── plotResults.m
├── docs/
│   ├── images/
│   └── fuzzy_rules.md
└── results/

### Requirements
- MATLAB R2021b or newer
- Fuzzy Logic Toolbox
### Execute
```matlab
>> main

## Obstacle Configuration
Obstacle positions can be modified in:
```matlab
config/getParams.m
```
Each row corresponds to an obstacle position:
```matlab
[X, Y]
```
Example:
```matlab
params.obstacles = [60, 25;
                    22, 52;
                    68, 75];

## Main Parameters

| Parameter | Default | Description |
|---|---|---|
| `fis.detectionRadius` | 40 m | Distance where the FIS becomes active |
| `safetyBuffer` | 6 m | Minimum clearance around obstacles |
| `stepSize` | 1.0 m | Simulation loop resolution |

## Results

| Metric | Value |
|---|---|
| Iterations | ~155 |
| Trajectory Length | ~155 m |
| Direct Distance | 141.4 m |
| Path Efficiency | ~91% |
| Obstacle Collisions | 0 |
| Status | Target reached |

## Known Limitations

- The kinematic model assumes a point-mass agent without inertia.
- Very narrow passages smaller than `2 × safetyBuffer` cannot be crossed.
- The sensor model is ideal and does not include noise or occlusion effects.

These limitations are acceptable for the scope of the project. A natural extension would be connecting the controller to a differential-drive robot model through ROS.

## Author
Juan Camilo Montilla Vargas  
Industrial Automation Engineering — Universidad del Cauca
[LinkedIn](www.linkedin.com/in/juan-camilo-montilla-vargas-925114376)
MIT License