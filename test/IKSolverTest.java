import java.util.List;

/**
 * Small plain-Java test for task 3 (no JUnit needed).
 * For each of the 3 test targets it runs the GA and checks that the final error is < 0.01.
 *
 * Build and run (from the project folder):
 *   javac -d out src/Transform2D.java src/RobotArm2D.java src/Individual.java src/GenerationRecord.java src/GeneticAlgorithm.java src/IKSolverApp.java test/IKSolverTest.java
 *   java -cp out IKSolverTest
 */
public class IKSolverTest {

    public static void main(String[] args) {
        RobotArm2D arm = new RobotArm2D(4, 3);
        double[][] targets = { {5, 3}, {2, 5}, {-4, 2} };

        int failures = 0;
        for (double[] t : targets) {
            List<GenerationRecord> history = new GeneticAlgorithm().run(arm, t[0], t[1], null);
            GenerationRecord last = history.get(history.size() - 1);

            // double-check the error with our own forward kinematics, not only the GA's number
            double[] p = arm.endEffector(last.q1(), last.q2());
            double error = Math.hypot(t[0] - p[0], t[1] - p[1]);

            boolean ok = error < 0.01;
            if (!ok) failures++;
            System.out.printf("Target (%5.1f, %4.1f): error = %.2e after %d generations -> %s%n",
                    t[0], t[1], error, last.generation(), ok ? "PASS" : "FAIL");
        }

        if (failures > 0) {
            System.out.println(failures + " test(s) FAILED");
            System.exit(1);
        }
        System.out.println("All 3 tests PASSED");
    }
}