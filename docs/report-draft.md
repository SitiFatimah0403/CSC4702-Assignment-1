# CSC4702-2: Robotic System Development — Group Assignment 1 (report draft)

Universiti Putra Malaysia
Lecturer: Ts. Dr. Nazleen Syahira binti Mohd Suhaimi

## Student details

| # | Name | Matric number |
|---|------|---------------|
| 1 | _TBD_ | |
| 2 | _TBD_ | |
| 3 | _TBD_ | |
| 4 | Nuraina Elyani Khairul Ashwad | 223230 |
| 5 | Mohamad Danial Asyraaf bin Mohd Hamzani | SA00021 |
| 6 | Siti Fatimah binti Saniy Wong | 223846 |

## Table of contents

1. Introduction and overview
2. Part A: Forward kinematics
   - 2.1 Frames and transformation matrices
   - 2.2 Manual calculation vs program (2.2.1 Manual, 2.2.2 Program)
   - 2.3 JavaFX program and reversing the motion
3. Appendices

---

## 1.0 Introduction and overview

This report describes a planar two-link SCARA robot arm implemented in Java. Part A solves the forward kinematics (FK) with homogeneous transformation matrices and draws the arm in a JavaFX program that can also reverse the motion. Part B solves the inverse kinematics (IK) with a genetic algorithm (GA) instead of the closed-form solution. All kinematics and GA code is written from scratch; no robotics library, solver or simulator is used to compute positions or angles.

**Table 1: Java classes and their roles**

| Class / file | Role |
|---|---|
| Transform2D | 3x3 homogeneous matrix: identity, rotation+translation, multiply, apply |
| RobotArm2D | Arm model (a1, a2). `forward(q1,q2)` builds T_B^A, T_C^B and T_C^A; reachability checks |
| Individual, GenerationRecord | GA chromosome [theta1, theta2] with its error; per-generation result record |
| GeneticAlgorithm | Tournament selection, uniform crossover, Gaussian mutation, elitism |
| IKSolverApp | Part B main class: input target, run GA, print angles and end-effector position of every generation |
| FKConsoleDemo | Console version of Part A (prints matrices and result) |
| RobotApp (JavaFX) | GUI: FK input, Draw, Reverse; GA run with animation of every generation |
| ArmRenderer, BatchExperiment, AssetExport | Headless PNG export and the experiments used in this report |

## 2.0 Part A: Forward kinematics

### 2.1 Frames and transformation matrices

The robot has two revolute joints. Joint 1 is fixed at the origin of the base frame {A}. Frame {B} is placed at joint 2 after link a1 and is rotated by q1. Frame {C} is the end-effector frame, reached after link a2 with joint 2 rotated by q2. Using the homogeneous form given in the assignment, each link contributes a rotation by its joint angle followed by a translation of the link length along the rotated x-axis:

- T_B^A = Rot(q1)·Trans(a1, 0) = [R(q1) | a1·(cos q1, sin q1)]
- T_C^B = Rot(q2)·Trans(a2, 0) = [R(q2) | a2·(cos q2, sin q2)]
- T_C^A = T_B^A · T_C^B

Code: [src/Transform2D.java](../src/Transform2D.java), [src/RobotArm2D.java](../src/RobotArm2D.java)

### 2.2 Manual calculation vs program

#### 2.2.1 Manual calculation

_TODO_

#### 2.2.2 Program calculation

Code: [src/FKConsoleDemo.java](../src/FKConsoleDemo.java)

Input: q1 = 30°, q2 = 45°, a1 = 4, a2 = 3

Output: _screenshot to add_ — Figure 1: FKConsoleDemo output for case 1 (q1=30, q2=45, a1=4, a2=3)

### 2.3 JavaFX program and reversing the motion

RobotApp has text fields for q1, q2 (degrees), a1 and a2. Pressing Draw animates the arm from its current pose to the entered pose (smooth interpolation of the two joint angles) and prints the three matrices and the end-effector position. Every Draw pushes the previous pose onto a history stack. Pressing Reverse pops the stack and animates the arm back along the same joint path to the previous pose, so repeated Reverse presses retrace the whole sequence back to the home pose. Reset clears the stack. The canvas resizes with the window so the layout is responsive. The full source code of the JavaFX program is given in Appendix A.

_Screenshot to add_ — Figure 3: JavaFX program after pressing Draw (q1 = 30°, q2 = 45°, a1 = 4, a2 = 3), showing the arm pose, the transformation matrices and the end-effector position.

## Appendices

### Appendix A: RobotApp source code (JavaFX)

RobotApp.java is the JavaFX program. The Part A tab has the Draw and Reverse buttons and shows the matrices. The Part B tab runs the genetic algorithm and animates it. It uses RobotArm2D, GeneticAlgorithm and GenerationRecord.

Code: [src/RobotApp.java](../src/RobotApp.java)
