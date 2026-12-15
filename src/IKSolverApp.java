import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.List;

/**
 * Part B main class (task 3).
 * Takes a target (x, y), runs the genetic algorithm, and prints the joint angles
 * and end-effector position of the best individual in EVERY generation.
 * Also saves each run to a CSV file and checks that the final error is < 0.01.
 *
 * Run with no arguments  -> solves the 3 test targets.
 * Run with "x y"         -> solves only that one target, e.g.  java -cp out IKSolverApp 5 3
 */
public class IKSolverApp {

    public static void main(String[] args) throws IOException {
        // 1. The robot arm: link lengths a1 = 4, a2 = 3 (same as RobotApp)
        RobotArm2D arm = new RobotArm2D(4, 3);

        // 2. The targets to solve
        double[][] targets;
        if (args.length == 2) {
            targets = new double[][]{ {Double.parseDouble(args[0]), Double.parseDouble(args[1])} };
        } else {
            targets = new double[][]{ {5, 3}, {2, 5}, {-4, 2} };   // the 3 test targets
        }

        int passed = 0;
        for (int i = 0; i < targets.length; i++) {
            double tx = targets[i][0];
            double ty = targets[i][1];
            System.out.printf("%n===== Target %d: (%.2f, %.2f) =====%n", i + 1, tx, ty);

            // skip targets the arm cannot reach
            if (!arm.isReachable(tx, ty)) {
                System.out.println("Target is out of reach, skipped.");
                continue;
            }

            // 3. Run the GA (person B's class). The last argument prints each generation as soon as it is ready.
            GeneticAlgorithm ga = new GeneticAlgorithm();
            List<GenerationRecord> history = ga.run(arm, tx, ty, record -> System.out.println(record));

            // 4. Save every generation to a CSV file, e.g. results/target1.csv
            String fileName = "results/target" + (i + 1) + ".csv";
            saveCsv(history, fileName);

            // 5. Show the final answer and check the error
            GenerationRecord last = history.get(history.size() - 1);
            boolean ok = last.error() < 0.01;
            if (ok) passed++;
            System.out.printf("RESULT: theta1 = %.4f deg, theta2 = %.4f deg, end-effector = (%.5f, %.5f)%n",
                    last.q1Deg(), last.q2Deg(), last.x(), last.y());
            System.out.printf("Final error = %.7f  ->  %s%n", last.error(), ok ? "PASS (< 0.01)" : "FAIL");
            System.out.println("Saved " + fileName);
        }
        System.out.printf("%n%d of %d targets reached with error < 0.01%n", passed, targets.length);
    }

    /** Write a header line, then one line per generation (uses GenerationRecord.toCsv()). */
    static void saveCsv(List<GenerationRecord> history, String fileName) throws IOException {
        new java.io.File(fileName).getParentFile().mkdirs();   // make the results folder if missing
        try (PrintWriter out = new PrintWriter(new FileWriter(fileName))) {
            out.println(GenerationRecord.csvHeader());
            for (GenerationRecord r : history) out.println(r.toCsv());
        }
    }
}