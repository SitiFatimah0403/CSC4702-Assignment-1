import java.util.Random;

/**
 * One GA individual (chromosome) = a candidate IK solution.
 *
 * Chromosome representation: two real-valued genes [theta1, theta2] in radians,
 * each kept in the range [-pi, pi).
 *
 * Fitness: the Euclidean distance between the target (tx, ty) and the end-effector
 * position computed by our own forward kinematics (RobotArm2D.forward).
 * Smaller error = better individual; error 0 means the target is reached exactly.
 */
public class Individual {
    public static final int GENE_COUNT = 2;

    private final double[] genes = new double[GENE_COUNT];  // [theta1, theta2] radians
    private double x = Double.NaN, y = Double.NaN;           // end-effector from FK
    private double error = Double.POSITIVE_INFINITY;         // not evaluated yet

    public Individual(double q1, double q2) {
        genes[0] = wrap(q1);
        genes[1] = wrap(q2);
    }

    /** Random individual for the initial population: both angles uniform in [-pi, pi). */
    public static Individual random(Random rng) {
        return new Individual(randomAngle(rng), randomAngle(rng));
    }

    public static double randomAngle(Random rng) {
        return -Math.PI + 2 * Math.PI * rng.nextDouble();
    }

    /** Wrap any angle (radians) into [-pi, pi) */
    public static double wrap(double a) {
        double t = (a + Math.PI) % (2 * Math.PI);
        if (t < 0) t += 2 * Math.PI;
        return t - Math.PI;
    }

    /**
     * Fitness evaluation: run forward kinematics for this individual's angles and
     * store the end-effector position and its Euclidean distance to the target.
     */
    public double evaluate(RobotArm2D arm, double tx, double ty) {
        double[] p = arm.endEffector(genes[0], genes[1]);
        x = p[0];
        y = p[1];
        error = Math.hypot(tx - x, ty - y);
        return error;
    }

    // ---- genes (used by crossover / mutation) ----
    public double getGene(int i) { return genes[i]; }
    public void setGene(int i, double value) {
        genes[i] = wrap(value);
        error = Double.POSITIVE_INFINITY;   // angles changed, must evaluate again
        x = y = Double.NaN;
    }

    public double getQ1() { return genes[0]; }
    public double getQ2() { return genes[1]; }
    public double getX() { return x; }
    public double getY() { return y; }
    public double getError() { return error; }
    public boolean isEvaluated() { return !Double.isInfinite(error); }

    /** Independent copy (for elitism and for building children). */
    public Individual copy() {
        Individual c = new Individual(genes[0], genes[1]);
        c.x = x; c.y = y; c.error = error;
        return c;
    }

    /** Snapshot of this individual as the result of a given generation. */
    public GenerationRecord toRecord(int generation) {
        return new GenerationRecord(generation, genes[0], genes[1], x, y, error);
    }

    @Override public String toString() {
        return String.format("[th1 = %.4f deg, th2 = %.4f deg] error = %.7f",
                Math.toDegrees(genes[0]), Math.toDegrees(genes[1]), error);
    }
}
