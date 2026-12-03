# CSC4702 Assignment 1: Forward and Inverse Kinematics (brief)

Universiti Putra Malaysia, Fakulti Sains Komputer dan Teknologi Maklumat
CSC4702 Robotic System Development, Semester I 2026/2027 (Group 2)
**Submission: Friday 1/1/2027** via PutraBlast: source code, report and demo video.

Original: [ASSIGNMENT-KINEMATICS_CSC4702_2026_2027.pdf](ASSIGNMENT-KINEMATICS_CSC4702_2026_2027.pdf)

## Part A (Forward Kinematics)

Draw a **UML diagram** and write a **JavaFX program** that lets the user enter two rotation angles, q1 and q2, and the lengths of two arms, a1 and a2, of a simple 2-D SCARA robot. The program should then draw the robotic arm pose. The program should also be able to **reverse the motion**.

Frames (from the brief's figure): {A} is at joint 1 (rotates by q), {B} is at joint 2 (rotates by q2) after link a1, and {C} is the end-effector after link a2.

The position of the second joint (where q2 rotates) and of the end-effector are found with homogeneous transformation matrices. The first joint (where q1 rotates) stays fixed. A point P in frame {B} is expressed in frame {A} as:

```
P^A = T_B^A . P^B

| x^A |   | cosθ  -sinθ  tx | | x^B |
| y^A | = | sinθ   cosθ  ty | | y^B |
|  1  |   |  0      0     1 | |  1  |
```

With more than two frames, multiply the matrices in order, e.g. T_C^A = T_B^A . T_C^B.

## Part B (Inverse Kinematics)

Find the joint angles θ1 and θ2 that move the end-effector to a target (x_target, y_target), using a **genetic algorithm** instead of the closed-form solution.

1. Implement a GA in Java that searches for the joint angles that minimise the error between the target and the position computed by forward kinematics.
2. Fitness function = **Euclidean distance** between the target and the computed position.
3. Use standard GA operators: selection (roulette wheel or tournament), crossover (single-point or uniform), mutation (random perturbation of joint angles).
4. Use an object-oriented design with classes such as `GeneticAlgorithm`, `2DRobotArm`, etc.
5. **One class** must take a target (x, y), run the GA, and output the joint angles found **in each generation** with the matching end-effector position.
6. Test on **at least three target positions** with **error < 0.01 units**.
7. Write a report explaining the choice of GA parameters and discussing convergence. Include screenshots of the results for all test points. Submit the report and source code.
8. Optional: animate the intermediate arm movements in JavaFX or simulation software.

## Important note on tools

All FK and IK calculations **must be your own Java code**. Do not use built-in kinematics or IK solvers from any robotics software or library (e.g. RoboDK, CoppeliaSim, Webots, MATLAB Robotics Toolbox, ROS MoveIt).

**For animation only**, JavaFX (recommended) or simulation software may be used, provided that:
- the joint angles driving the animation come directly from your own program (FK inputs or the GA output for each generation);
- the software only sets joint angles and displays the arm, and does not compute positions or solve for angles;
- the report explains how the joint angles were passed from your program to the software (exported file, socket or manual input), with screenshots.

## The report must show

1. **Forward kinematics:** the homogeneous transformation matrices, the multiplication steps, and a manual calculation of the end-effector position for at least one input set (q1, q2, a1, a2), compared with the program's output.
2. **Inverse kinematics:** chromosome representation, fitness function, GA operators, and parameter values (population size, crossover rate, mutation rate, number of generations).
3. **Results:** for each test target, the joint angles found, the end-effector position computed by your FK, and the final error.

Using a software's built-in kinematics or IK functions instead of your own implementation gives **zero marks** for the affected part.

The report must include the **UML diagram** and **output screenshots**.
