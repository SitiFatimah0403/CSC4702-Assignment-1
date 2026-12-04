/**
 * Result of one GA generation: the best individual's joint angles,
 * the end-effector position computed by our own forward kinematics,
 * and its error (Euclidean distance to the target).
 *
 * Angles q1, q2 are stored in radians; q1Deg()/q2Deg() give degrees for printing.
 * Being a record, accessors are generation(), q1(), q2(), x(), y(), error().
 */
public record GenerationRecord(int generation, double q1, double q2,
                               double x, double y, double error) {

    public double q1Deg() { return Math.toDegrees(q1); }
    public double q2Deg() { return Math.toDegrees(q2); }

    /** One CSV line: generation,q1Deg,q2Deg,x,y,error */
    public String toCsv() {
        return String.format(java.util.Locale.ROOT, "%d,%.6f,%.6f,%.6f,%.6f,%.8f",
                generation, q1Deg(), q2Deg(), x, y, error);
    }

    public static String csvHeader() { return "generation,q1Deg,q2Deg,x,y,error"; }

    @Override public String toString() {
        return String.format("Gen %4d | th1 = %9.4f deg, th2 = %9.4f deg | (x, y) = (%8.5f, %8.5f) | error = %.7f",
                generation, q1Deg(), q2Deg(), x, y, error);
    }
}
