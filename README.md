
# Forward Kinematics of a Robot Arm

## 📌 Overview
Forward Kinematics (FK) is the process of calculating the **position** and **orientation** of a robot's end-effector from the given **joint parameters** (angles for revolute joints, displacements for prismatic joints).

Unlike Inverse Kinematics (IK), where we find joint parameters for a desired position, FK **starts from known joint values** and computes the resulting end-effector pose.

---

## 📖 Theory

### 1. Denavit–Hartenberg (DH) Parameters
For each link **i** in a robotic manipulator, we define:
- **αᵢ**: Link twist (rotation about x-axis)
- **aᵢ**: Link length (distance along x-axis)
- **dᵢ**: Link offset (distance along z-axis)
- **θᵢ**: Joint angle (rotation about z-axis)

The transformation from frame \(i-1\) to frame \(i\) is:

\[
A_i =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
\]

The overall transformation is:

\[
T_0^n = A_1 \cdot A_2 \cdot \ldots \cdot A_n
\]

---

### 2. Example: 3-Link Planar Arm (3R)
Given:
- Link lengths: \(l_1, l_2, l_3\)
- Joint angles: \(\theta_1, \theta_2, \theta_3\)

The end-effector position \((x, y)\) is:

\[
\begin{aligned}
x &= l_1\cos\theta_1 + l_2\cos(\theta_1+\theta_2) + l_3\cos(\theta_1+\theta_2+\theta_3) \\
y &= l_1\sin\theta_1 + l_2\sin(\theta_1+\theta_2) + l_3\sin(\theta_1+\theta_2+\theta_3) \\
\phi &= \theta_1 + \theta_2 + \theta_3
\end{aligned}
\]

---

### 3. Steps to Calculate FK
1. **Define DH Table**  
   Create a table with αᵢ, aᵢ, dᵢ, and θᵢ for each link.
   
2. **Build Transformation Matrices**  
   Use the DH formula to find \(A_i\) for each joint.
   
3. **Multiply Matrices**  
   \(T_0^n = A_1 \cdot A_2 \cdot ... \cdot A_n\)
   
4. **Extract Position and Orientation**  
   - Position: \(p = [T_{0n}(0,3), T_{0n}(1,3), T_{0n}(2,3)]^T\)  
   - Orientation: Rotation matrix \(R\) from top-left 3×3 of \(T_0^n\).

---

## 📊 Applications
- Robot motion planning
- Simulation in robotics software (ROS, MATLAB, etc.)
- 3D printing and CNC path control
- Animation and game development for articulated models

---

## 📷 Diagram

Example of 3R Planar Arm FK:
```
Base (θ₁) ---- l₁ ---- (θ₂) ---- l₂ ---- (θ₃) ---- l₃ ---- End-effector
```

---

## 📂 References
- J. Denavit and R.S. Hartenberg, *A Kinematic Notation for Lower-Pair Mechanisms Based on Matrices*, ASME, 1955.
- Robotics Toolbox for MATLAB (Peter Corke)
- [Modern Robotics](http://hades.mech.northwestern.edu/index.php/Modern_Robotics)
