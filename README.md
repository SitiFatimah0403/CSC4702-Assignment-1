# CSC4702-Assignment-1

UPM CSC4702-2 Robotic System Development, Group Assignment 1: forward and inverse kinematics of a planar 2-link SCARA arm in Java.

- **Part A:** forward kinematics with 3x3 homogeneous transformation matrices, plus a JavaFX program that draws the arm and can reverse the motion.
- **Part B:** inverse kinematics solved with a genetic algorithm.

All kinematics and GA code is written from scratch, with no robotics libraries or IK solvers.

## Repository layout

```
docs/
  assignment-brief.md     assignment requirements (from the lecturer's PDF)
  ASSIGNMENT-KINEMATICS_CSC4702_2026_2027.pdf
  report-draft.md         report draft
src/
  Transform2D.java        3x3 homogeneous transformation matrix
  RobotArm2D.java         arm model and forward kinematics (T_B^A, T_C^B, T_C^A)
  FKConsoleDemo.java      console version of Part A
  RobotApp.java           JavaFX GUI (Part A tab and Part B tab)
  Individual.java         GA chromosome [theta1, theta2] and fitness
  GenerationRecord.java   best result of one generation (+ CSV line)
  GeneticAlgorithm.java   GA inverse kinematics solver
  IKSolverApp.java        console app for Part B (3 targets, CSV export)
test/
  IKSolverTest.java       checks the final error is < 0.01 for the 3 targets
```

Still to add (Part B, other group members): `ArmRenderer` / `BatchExperiment` / `AssetExport`.

## Build and run

Requires JDK 17+ and, for the GUI, the JavaFX SDK.

Part A console demo (no JavaFX needed):

```bash
javac -d out src/Transform2D.java src/RobotArm2D.java src/FKConsoleDemo.java
java -cp out FKConsoleDemo 30 45 4 3      # q1 q2 a1 a2 (degrees, lengths)
```

Part A JavaFX app only (works without the Part B classes):

```bash
javac --module-path $PATH_TO_FX --add-modules javafx.controls -d out src/Transform2D.java src/RobotArm2D.java src/FKApp.java
java  --module-path $PATH_TO_FX --add-modules javafx.controls -cp out FKApp
```
Part B console app (no JavaFX needed). Solves the 3 test targets (5,3), (2,5) and (-4,2) with a1 = 4, a2 = 3, prints the best angles, end-effector position and error for every generation, and saves `results/target1.csv` to `results/target3.csv`:

```bash
javac -d out src/Transform2D.java src/RobotArm2D.java src/Individual.java src/GenerationRecord.java src/GeneticAlgorithm.java src/IKSolverApp.java test/IKSolverTest.java
java -cp out IKSolverApp          # the 3 test targets
java -cp out IKSolverApp 5 3      # or one target of your own: x y
java -cp out IKSolverTest         # test: prints "All 3 tests PASSED" when every error < 0.01
```

Full JavaFX app with Part A and Part B tabs (after the Part B classes are in `src/`):

```bash
javac --module-path $PATH_TO_FX --add-modules javafx.controls -d out src/*.java
java  --module-path $PATH_TO_FX --add-modules javafx.controls -cp out RobotApp
```

`$PATH_TO_FX` is the `lib` folder of the JavaFX SDK.

## Group

| Name | Matric number |
|------|---------------|
| Nuraina Elyani Khairul Ashwad | 223230 |
| Mohamad Danial Asyraaf bin Mohd Hamzani | SA00021 |
| Siti Fatimah binti Saniy Wong | 223846 |
| Qurratun Aina Sakinah Binti Abdul Rahman | 222698 |
| _TBD_ | |
| _TBD_ | |

> **To the other 3 members:** please add your name and matric number in the empty rows above when you push your part.

Lecturer: Ts. Dr. Nazleen Syahira binti Mohd Suhaimi
