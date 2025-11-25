# Autonomous Missile Guidance Simulation

![Python](https://img.shields.io/badge/Python-3.8%2B-blue)
![License](https://img.shields.io/badge/License-MIT-green)
![Status](https://img.shields.io/badge/Status-Active-success)

A high-fidelity, interactive 3D simulation environment for comparing missile guidance laws. This project features a **Dual Missile Simulation** engine that allows for real-time "Ghost vs. Hero" comparisons between legacy Proportional Navigation (PN) and modern Augmented Proportional Navigation (APN) with Thrust Vector Control (TVC).

## 🚀 Key Features

*   **Dual Missile Physics Engine**: Simultaneously simulates two distinct missile airframes:
    *   **Legacy (Mk1)**: Standard aerodynamic control (25G limit), Pure Proportional Navigation.
    *   **Modern (TVC)**: High-agility Thrust Vectoring (60G limit), Augmented Proportional Navigation.
*   **Interactive 3D Visualization**:
    *   Real-time 3D plotting of trajectories using `matplotlib`.
    *   **Dynamic Camera Views**: Instantly switch between Iso, Side (Y-Z), Front (X-Z), and Top (X-Y) views.
    *   **Cinematic Demo**: A specialized "Ghost vs. Hero" demo script with HUD overlays and dynamic camera tracking.
*   **Live Telemetry Dashboard**:
    *   Real-time tracking of **Mach Number**, **Closing Velocity**, **G-Load**, and **Line-of-Sight (LOS) Rate**.
    *   Side-by-side comparison metrics for both missiles.
    *   Live scrolling graphs for G-Load and LOS Rate analysis.
*   **User-Controlled Targets**:
    *   Take control of the target aircraft using **IJKL** (Lateral) and **U/O** (Vertical) keys.
    *   Test your evasion skills against AI-guided missiles.
*   **Configurable Scenarios**:
    *   Adjust missile and target speeds dynamically.
    *   Select automated target maneuvers (Constant, Sine Wave, Circular).
    *   Time dilation controls (1x, 2x, 4x speed).

## 🛠️ Installation & Usage

### Prerequisites
*   Python 3.8+
*   `numpy`
*   `matplotlib`

### Installation
```bash
git clone https://github.com/DSeahYS/Autonomous-Missile-Guidance-Simulation.git
cd Autonomous-Missile-Guidance-Simulation
pip install numpy matplotlib
```

### Running the Simulation
**1. Interactive Engineering Dashboard:**
Launch the main application to experiment with parameters, control the target, and view live telemetry.
```bash
python Code/Main.py
```

## Constant
<img width="1598" height="964" alt="image" src="https://github.com/user-attachments/assets/dec5c868-ee32-4b4a-8e13-293a3d92e7d0" />

## Sine Wave 
<img width="1595" height="958" alt="image" src="https://github.com/user-attachments/assets/3fe70c0c-854d-4ca9-8778-f7e52326f476" />

## Circular
<img width="1587" height="963" alt="image" src="https://github.com/user-attachments/assets/aa159357-1d1f-4185-837c-be7cf3122756" />

## User Down and right
<img width="1590" height="964" alt="image" src="https://github.com/user-attachments/assets/e48ab649-f73a-4878-9381-d4f3ac633aa9" />


**2. Cinematic "Ghost vs. Hero" Demo:**
Watch a pre-configured high-G engagement scenario with a fighter jet HUD overlay.
```bash
python Code/Demo_Ghost_vs_Hero.py
```

## Ghost Vs Hero
<img width="865" height="861" alt="image" src="https://github.com/user-attachments/assets/a14a7c5a-58f0-4bb3-a2d6-e60b9f85931e" />

## 🎮 Controls (For the 4th Option)

| Key | Action |
| :--- | :--- |
| **I** | Move Target Forward (+Y) |
| **K** | Move Target Backward (-Y) |
| **J** | Move Target Left (-X) |
| **L** | Move Target Right (+X) |
| **O** | Move Target Up (+Z) |
| **U** | Move Target Down (-Z) |
| **View Buttons** | Switch Camera Angle (Iso, Side, Front, Top) |
| **Speed Buttons**| Change Sim Speed (1x, 2x, 4x) |

## 📐 Physics & Guidance Laws

This simulation implements 3D vector-based guidance laws.

<img width="1200" height="800" alt="image" src="https://github.com/user-attachments/assets/d62b9bca-512e-41f1-b749-209d1ee289eb" />

### 1. Kinematics
The simulation uses a 3-DOF point-mass model.
*   **Relative Position ($\vec{R}$)**: $\vec{R} = \vec{P}_{target} - \vec{P}_{missile}$
*   **Relative Velocity ($\vec{V}_{rel}$)**: $\vec{V}_{rel} = \vec{V}_{target} - \vec{V}_{missile}$
*   **Closing Velocity ($V_c$)**: The speed at which the missile approaches the target.
    $$V_c = - \frac{\vec{R} \cdot \vec{V}_{rel}}{|\vec{R}|}$$

These foundational calculations determine the geometry of the engagement at every time step. They transform the raw positions and velocities of the objects into actionable guidance metrics.Formulas:Relative Position: $\vec{R} = \vec{P}_{target} - \vec{P}_{missile}$Relative Velocity: $\vec{V}_{rel} = \vec{V}_{target} - \vec{V}_{missile}$Closing Velocity: $V_c = - \frac{\vec{R} \cdot \vec{V}_{rel}}{|\vec{R}|}$Implementation in Code:These are calculated inside the main simulation loop before any guidance commands are generated. In Simulation.py, specifically within the update_missile helper function, the code computes R_vec and V_vec immediately to check for intercept or miss conditions. The closing velocity ($V_c$) is also computed here to determine if the missile is closing in or falling behind.

### 2. Proportional Navigation (PN)
Used by the **Legacy Missile**. The acceleration command ($\vec{a}_{cmd}$) is proportional to the rotation rate of the Line-of-Sight (LOS) vector. This attempts to keep the LOS angle constant (collision triangle).

*   **LOS Rotation Rate ($\vec{\Omega}$)**:
    $$\vec{\Omega} = \frac{\vec{R} \times \vec{V}_{rel}}{|\vec{R}|^2}$$
*   **Guidance Command**:
    $$\vec{a}_{cmd} = N (\vec{\Omega} \times \vec{V}_{missile})$$
    *Where $N$ is the Navigation Constant (typically 3-5).*

This is the standard guidance law used by the "Legacy" missile. It relies solely on the rotation of the Line-of-Sight (LOS) vector.Formulas:LOS Rotation Rate: $\vec{\Omega} = \frac{\vec{R} \times \vec{V}_{rel}}{|\vec{R}|^2}$Guidance Command: $\vec{a}_{cmd} = N (\vec{\Omega} \times \vec{V}_{missile})$Implementation in Code:This logic resides in Guidance.py. The function proportional_navigation calculates the cross product of the relative position and velocity to find $\vec{\Omega}$ (Omega). It then computes the acceleration command accel_cmd perpendicular to the missile's velocity vector.

### 3. Augmented Proportional Navigation (APN)
Used by the **Modern Missile**. APN improves upon PN by accounting for the target's acceleration ($\vec{a}_{target}$), reducing the guidance lag against maneuvering targets.

*   **Guidance Command**:
    $$\vec{a}_{cmd} = N (\vec{\Omega} \times \vec{V}_{missile}) + \frac{N}{2} \vec{a}_{target}$$

This is the advanced guidance law used by the "Modern" missile (the "Hero"). It adds a term to account for the target's acceleration, allowing the missile to "lead" the target during high-G turns.Formula:Guidance Command: $\vec{a}_{cmd} = N (\vec{\Omega} \times \vec{V}_{missile}) + \frac{N}{2} \vec{a}_{target}$Implementation in Code:This is also in Guidance.py. The proportional_navigation function checks if the optional argument target_accel is provided. If it is not None, the code adds the augmentation term (N / 2.0) * target_accel to the standard PN command. The simulation passes the target's true acceleration to this function only for the modern missile.

### 4. G-Force Limiting
Real missiles have structural and aerodynamic limits. The simulation clamps the commanded acceleration magnitude:
$$|\vec{a}_{cmd}| \le G_{limit} \cdot 9.81 m/s^2$$

*   **Legacy Limit**: 25 Gs (Standard Airframe)
*   **Modern Limit**: 60 Gs (Thrust Vectoring)

This acts as the physical constraint on the missile's airframe, clamping the "ideal" guidance command to what is physically possible.Formula:Constraint: $|\vec{a}_{cmd}| \le G_{limit} \cdot 9.81$Implementation in Code:This is applied in Objects.py within the Missile.update method. After receiving the desired accel_cmd from the guidance law, the code calculates its magnitude (accel_mag). If this magnitude exceeds self.accel_limit, the vector is scaled down (normalized and multiplied by the limit) to ensure the structural limit is respected.

## 📂 File Structure

```
Missile Guidance/
├── Code/
│   ├── Main.py              # Main GUI Application & Entry Point
│   ├── Simulation.py        # Physics Engine & Environment Logic
│   ├── Objects.py           # Missile & Target Classes
│   ├── Guidance.py          # PN & APN Algorithms
│   └── Demo_Ghost_vs_Hero.py # Cinematic Demo Script
├── Papers/                  # Reference Materials
└── README.md                # Documentation
```

## 📝 License
This project is open-source and available under the MIT License.
