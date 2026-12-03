import java.util.Scanner;

public class FKConsoleDemo {
    public static void main(String[] args) {
        double q1d, q2d, a1, a2;
        if (args.length == 4) {
            q1d = Double.parseDouble(args[0]); q2d = Double.parseDouble(args[1]);
            a1  = Double.parseDouble(args[2]); a2  = Double.parseDouble(args[3]);
        } else {
            Scanner sc = new Scanner(System.in);
            System.out.print("q1 (deg): "); q1d = sc.nextDouble();
            System.out.print("q2 (deg): "); q2d = sc.nextDouble();
            System.out.print("a1: ");       a1  = sc.nextDouble();
            System.out.print("a2: ");       a2  = sc.nextDouble();
        }
        RobotArm2D arm = new RobotArm2D(a1, a2);
        RobotArm2D.Pose p = arm.forward(Math.toRadians(q1d), Math.toRadians(q2d));

        System.out.printf("Input: q1=%.4f deg, q2=%.4f deg, a1=%.4f, a2=%.4f%n%n", q1d, q2d, a1, a2);
        System.out.println("T_B^A = Rot(q1).Trans(a1,0):"); System.out.print(p.tBA);
        System.out.println("T_C^B = Rot(q2).Trans(a2,0):"); System.out.print(p.tCB);
        System.out.println("T_C^A = T_B^A . T_C^B:");       System.out.print(p.tCA);
        System.out.printf("Joint 2 position   : (%.5f, %.5f)%n", p.jointX, p.jointY);
        System.out.printf("End-effector (x,y) : (%.5f, %.5f)%n", p.endX, p.endY);
    }
}
