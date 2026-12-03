/**
 * Planar 2-link SCARA arm. Joint 1 is fixed at the origin of frame {A}.
 *  T_B^A = Rot(q1).Trans(a1,0) = [R(q1) | a1*(cos q1, sin q1)]
 *  T_C^B = Rot(q2).Trans(a2,0) = [R(q2) | a2*(cos q2, sin q2)]
 *  T_C^A = T_B^A . T_C^B
 */
public class RobotArm2D {
    private double a1, a2;

    public RobotArm2D(double a1, double a2) {
        if (a1 <= 0 || a2 <= 0) throw new IllegalArgumentException("Link lengths must be positive");
        this.a1 = a1;
        this.a2 = a2;
    }

    public double getA1() { return a1; }
    public double getA2() { return a2; }
    public void setLengths(double a1, double a2) { this.a1 = a1; this.a2 = a2; }
    public double maxReach() { return a1 + a2; }
    public double minReach() { return Math.abs(a1 - a2); }

    public boolean isReachable(double x, double y) {
        double r = Math.hypot(x, y);
        return r >= minReach() - 1e-12 && r <= maxReach() + 1e-12;
    }

    /** Result of forward kinematics (angles in radians). */
    public static final class Pose {
        public final double q1, q2;
        public final Transform2D tBA, tCB, tCA;
        public final double jointX, jointY, endX, endY;

        Pose(double q1, double q2, Transform2D tBA, Transform2D tCB, Transform2D tCA) {
            this.q1 = q1; this.q2 = q2;
            this.tBA = tBA; this.tCB = tCB; this.tCA = tCA;
            this.jointX = tBA.tx(); this.jointY = tBA.ty();   // position of joint 2
            this.endX = tCA.tx();   this.endY = tCA.ty();     // end-effector
        }
    }

    /** Forward kinematics with homogeneous transformation matrices. */
    public Pose forward(double q1, double q2) {
        Transform2D tBA = Transform2D.of(q1, a1 * Math.cos(q1), a1 * Math.sin(q1));
        Transform2D tCB = Transform2D.of(q2, a2 * Math.cos(q2), a2 * Math.sin(q2));
        return new Pose(q1, q2, tBA, tCB, tBA.multiply(tCB));
    }

    public double[] endEffector(double q1, double q2) {
        Pose p = forward(q1, q2);
        return new double[]{p.endX, p.endY};
    }
}
