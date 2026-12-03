/**
 * 3x3 homogeneous transformation matrix for 2-D frames:
 *   | cos(t) -sin(t) tx |
 *   | sin(t)  cos(t) ty |
 *   |   0       0     1 |
 */
public final class Transform2D {
    private final double[][] m;

    private Transform2D(double[][] m) { this.m = m; }

    public static Transform2D identity() {
        return new Transform2D(new double[][]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}});
    }

    /** Rotation theta (radians) and translation (tx, ty) in the parent frame. */
    public static Transform2D of(double theta, double tx, double ty) {
        double c = Math.cos(theta), s = Math.sin(theta);
        return new Transform2D(new double[][]{{c, -s, tx}, {s, c, ty}, {0, 0, 1}});
    }

    /** Matrix product this * other, e.g. T_C^A = T_B^A . T_C^B */
    public Transform2D multiply(Transform2D o) {
        double[][] r = new double[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < 3; k++)
                    r[i][j] += m[i][k] * o.m[k][j];
        return new Transform2D(r);
    }

    /** P^A = T . P^B */
    public double[] apply(double x, double y) {
        return new double[]{m[0][0] * x + m[0][1] * y + m[0][2],
                            m[1][0] * x + m[1][1] * y + m[1][2]};
    }

    public double tx() { return m[0][2]; }
    public double ty() { return m[1][2]; }

    @Override public String toString() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 3; i++)
            sb.append(String.format("[ %9.5f %9.5f %9.5f ]%n", m[i][0], m[i][1], m[i][2]));
        return sb.toString();
    }
}
