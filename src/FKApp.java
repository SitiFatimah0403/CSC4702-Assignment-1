import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Scene;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.control.*;
import javafx.scene.layout.*;
import javafx.scene.paint.Color;
import javafx.scene.shape.StrokeLineCap;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Part A only (forward kinematics) JavaFX program.
 * Same Part A tab and drawing as RobotApp, but with no dependency on the Part B GA classes,
 * so it can be compiled and run on its own.
 *  Enter q1, q2, a1, a2 -> Draw (animated forward motion), Reverse (animated backward motion).
 */
public class FKApp extends Application {
    private static final Color PINK = Color.web("#E8A0A0"), PURPLE = Color.web("#8E86C8");
    private final Canvas canvas = new Canvas(680, 680);
    private final RobotArm2D arm = new RobotArm2D(4, 3);

    private double curQ1 = 0, curQ2 = 0;                          // pose currently displayed (radians)
    private final Deque<double[]> history = new ArrayDeque<>();   // previous poses for Reverse
    private AnimationTimer mover;

    private final TextField tfQ1 = new TextField("30"), tfQ2 = new TextField("45"),
            tfA1 = new TextField("4"), tfA2 = new TextField("3");
    private final TextArea fkOut = new TextArea();

    @Override
    public void start(javafx.stage.Stage stage) {
        fkOut.setEditable(false); fkOut.setPrefRowCount(16); fkOut.setStyle("-fx-font-family: monospace;");

        TabPane tabs = new TabPane(new Tab("Part A: Forward kinematics", buildFkPane()));
        tabs.setTabClosingPolicy(TabPane.TabClosingPolicy.UNAVAILABLE);
        tabs.setPrefWidth(430);

        BorderPane root = new BorderPane();
        root.setLeft(tabs);
        root.setCenter(canvas);
        root.setStyle("-fx-background-color: white;");
        // responsive: the canvas follows the available centre area
        canvas.widthProperty().bind(root.widthProperty().subtract(tabs.widthProperty()));
        canvas.heightProperty().bind(root.heightProperty());
        canvas.widthProperty().addListener(o -> redraw());
        canvas.heightProperty().addListener(o -> redraw());

        stage.setTitle("CSC4702 Assignment 1 - 2-link SCARA: Forward Kinematics");
        stage.setScene(new Scene(root, 1150, 720));
        stage.show();
        redraw();
    }

    private VBox buildFkPane() {
        Button draw = new Button("Draw (forward motion)");
        Button rev = new Button("Reverse motion");
        Button reset = new Button("Reset");
        draw.setOnAction(e -> onDraw());
        rev.setOnAction(e -> onReverse());
        reset.setOnAction(e -> {
            if (mover != null) mover.stop();
            history.clear(); curQ1 = curQ2 = 0; fkOut.clear(); redraw();
        });
        GridPane g = new GridPane(); g.setHgap(8); g.setVgap(8);
        g.addRow(0, new Label("q1 (deg)"), tfQ1, new Label("a1"), tfA1);
        g.addRow(1, new Label("q2 (deg)"), tfQ2, new Label("a2"), tfA2);
        for (TextField t : new TextField[]{tfQ1, tfQ2, tfA1, tfA2}) t.setPrefColumnCount(6);
        VBox box = new VBox(10, new Label("Enter rotation angles and arm lengths:"), g,
                new HBox(8, draw, rev, reset), fkOut);
        box.setPadding(new Insets(12));
        return box;
    }

    private void onDraw() {
        try {
            double q1 = Math.toRadians(Double.parseDouble(tfQ1.getText().trim()));
            double q2 = Math.toRadians(Double.parseDouble(tfQ2.getText().trim()));
            double a1 = Double.parseDouble(tfA1.getText().trim());
            double a2 = Double.parseDouble(tfA2.getText().trim());
            if (a1 <= 0 || a2 <= 0) throw new IllegalArgumentException();
            arm.setLengths(a1, a2);
            if (mover != null) mover.stop();
            history.push(new double[]{curQ1, curQ2});
            animateTo(q1, q2);
            RobotArm2D.Pose p = arm.forward(q1, q2);
            fkOut.setText("T_B^A = Rot(q1).Trans(a1,0)\n" + p.tBA + "\nT_C^B = Rot(q2).Trans(a2,0)\n" + p.tCB
                    + "\nT_C^A = T_B^A . T_C^B\n" + p.tCA
                    + String.format("%nJoint 2     : (%.4f, %.4f)%nEnd-effector: (%.4f, %.4f)%n",
                            p.jointX, p.jointY, p.endX, p.endY));
        } catch (RuntimeException ex) {
            new Alert(Alert.AlertType.ERROR, "Please enter valid numbers (lengths must be > 0).").showAndWait();
        }
    }

    /** Reverse the motion: animate back to the previous pose. */
    private void onReverse() {
        if (history.isEmpty()) return;
        if (mover != null) mover.stop();
        double[] prev = history.pop();
        animateTo(prev[0], prev[1]);
        fkOut.appendText("\n<< Reversed to q1=" + String.format("%.2f", Math.toDegrees(prev[0]))
                + " deg, q2=" + String.format("%.2f", Math.toDegrees(prev[1])) + " deg\n");
    }

    private void animateTo(double q1End, double q2End) {
        final double q1s = curQ1, q2s = curQ2;
        final long t0 = System.nanoTime();
        final double dur = 0.9e9;
        mover = new AnimationTimer() {
            @Override
            public void handle(long now) {
                double u = Math.min(1.0, (now - t0) / dur);
                double e = u * u * (3 - 2 * u);   // smooth start and stop
                curQ1 = q1s + (q1End - q1s) * e;
                curQ2 = q2s + (q2End - q2s) * e;
                redraw();
                if (u >= 1.0) stop();
            }
        };
        mover.start();
    }

    private void redraw() {
        GraphicsContext g = canvas.getGraphicsContext2D();
        double W = canvas.getWidth(), H = canvas.getHeight();
        g.setFill(Color.WHITE);
        g.fillRect(0, 0, W, H);
        double R = arm.maxReach() * 1.2;
        double s = Math.min(W, H) / 2.0 / R * 0.95;
        double cx = W / 2, cy = H / 2;

        g.setLineWidth(1);
        for (int v = (int) -Math.ceil(R); v <= Math.ceil(R); v++) {
            g.setStroke(v == 0 ? Color.DARKGRAY : Color.web("#E6E6E6"));
            g.strokeLine(cx + v * s, cy - R * s, cx + v * s, cy + R * s);
            g.strokeLine(cx - R * s, cy - v * s, cx + R * s, cy - v * s);
        }
        g.setStroke(Color.web("#B0B0B0"));
        g.setLineDashes(6, 5);
        for (double r : new double[]{arm.maxReach(), arm.minReach()})
            g.strokeOval(cx - r * s, cy - r * s, 2 * r * s, 2 * r * s);
        g.setLineDashes((double[]) null);

        RobotArm2D.Pose p = arm.forward(curQ1, curQ2);
        g.setLineCap(StrokeLineCap.ROUND);
        g.setLineWidth(14);
        g.setStroke(PINK);
        g.strokeLine(cx, cy, cx + p.jointX * s, cy - p.jointY * s);
        g.setStroke(PURPLE);
        g.strokeLine(cx + p.jointX * s, cy - p.jointY * s, cx + p.endX * s, cy - p.endY * s);
        g.setFill(Color.BLACK);
        g.fillOval(cx - 5, cy - 5, 10, 10);
        g.fillOval(cx + p.jointX * s - 5, cy - p.jointY * s - 5, 10, 10);
        g.setFill(Color.web("#D62728"));
        g.fillOval(cx + p.endX * s - 6, cy - p.endY * s - 6, 12, 12);

        g.setFill(Color.BLACK);
        g.setFont(Font.font("SansSerif", FontWeight.NORMAL, 13));
        g.fillText(String.format("q1=%.2f deg  q2=%.2f deg   end-effector=(%.4f, %.4f)",
                Math.toDegrees(curQ1), Math.toDegrees(curQ2), p.endX, p.endY), 14, 24);
    }

    public static void main(String[] args) { launch(args); }
}
