import javafx.animation.AnimationTimer;
import javafx.animation.KeyFrame;
import javafx.animation.Timeline;
import javafx.application.Application;
import javafx.concurrent.Task;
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
import javafx.util.Duration;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.List;

/**
 * JavaFX front-end.
 *  Tab 1 (Part A): enter q1, q2, a1, a2 -> Draw (animated forward motion), Reverse (animated backward motion).
 *  Tab 2 (Part B): enter target (x,y) + GA parameters -> run GA, log every generation, animate the best arm per generation.
 */
public class RobotApp extends Application {
    private static final Color PINK = Color.web("#E8A0A0"), PURPLE = Color.web("#8E86C8");
    private final Canvas canvas = new Canvas(680, 680);
    private final RobotArm2D arm = new RobotArm2D(4, 3);

    private double curQ1 = 0, curQ2 = 0;               // pose currently displayed (radians)
    private Double targetX = null, targetY = null;     // optional target marker
    private final Deque<double[]> history = new ArrayDeque<>();   // previous poses for Reverse
    private AnimationTimer mover;
    private Timeline playback;

    // Part A controls
    private final TextField tfQ1 = new TextField("30"), tfQ2 = new TextField("45"),
            tfA1 = new TextField("4"), tfA2 = new TextField("3");
    private final TextArea fkOut = new TextArea();
    // Part B controls
    private final TextField tfTx = new TextField("5"), tfTy = new TextField("3"),
            tfPop = new TextField("100"), tfGen = new TextField("200"),
            tfCx = new TextField("0.8"), tfMut = new TextField("0.2"), tfSeed = new TextField("42");
    private final TextArea gaLog = new TextArea();

    @Override
    public void start(javafx.stage.Stage stage) {
        fkOut.setEditable(false); fkOut.setPrefRowCount(16); fkOut.setStyle("-fx-font-family: monospace;");
        gaLog.setEditable(false); gaLog.setPrefRowCount(20); gaLog.setStyle("-fx-font-family: monospace;");

        TabPane tabs = new TabPane(new Tab("Part A: Forward kinematics", buildFkPane()),
                                   new Tab("Part B: GA inverse kinematics", buildIkPane()));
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

        stage.setTitle("CSC4702 Assignment 1 - 2-link SCARA: FK & GA-IK");
        stage.setScene(new Scene(root, 1150, 720));
        stage.show();
        redraw();
    }

    // ------------------------------------------------------------------ Part A
    private VBox buildFkPane() {
        Button draw = new Button("Draw (forward motion)");
        Button rev = new Button("Reverse motion");
        Button reset = new Button("Reset");
        draw.setOnAction(e -> onDraw());
        rev.setOnAction(e -> onReverse());
        reset.setOnAction(e -> {
            stopAll(); history.clear(); targetX = targetY = null; curQ1 = curQ2 = 0; fkOut.clear(); redraw();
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
            arm.setLengths(a1, a2);
            stopAll();
            history.push(new double[]{curQ1, curQ2});
            targetX = targetY = null;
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
        stopAll();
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

    private void stopAll() {
        if (mover != null) mover.stop();
        if (playback != null) playback.stop();
    }

    // ------------------------------------------------------------------ Part B
    private VBox buildIkPane() {
        Button run = new Button("Run GA + animate");
        run.setOnAction(e -> onRunGa(run));
        GridPane g = new GridPane(); g.setHgap(8); g.setVgap(8);
        g.addRow(0, new Label("Target x"), tfTx, new Label("Target y"), tfTy);
        g.addRow(1, new Label("Population"), tfPop, new Label("Generations"), tfGen);
        g.addRow(2, new Label("Crossover rate"), tfCx, new Label("Mutation rate"), tfMut);
        g.addRow(3, new Label("Seed"), tfSeed);
        for (TextField t : new TextField[]{tfTx, tfTy, tfPop, tfGen, tfCx, tfMut, tfSeed}) t.setPrefColumnCount(6);
        Label note = new Label("Link lengths a1, a2 are taken from the Part A fields.");
        VBox box = new VBox(10, new Label("Genetic-algorithm inverse kinematics:"), g, run, note, gaLog);
        box.setPadding(new Insets(12));
        return box;
    }

    private void onRunGa(Button runBtn) {
        double tx, ty, a1, a2;
        GeneticAlgorithm ga = new GeneticAlgorithm();
        try {
            tx = Double.parseDouble(tfTx.getText().trim());
            ty = Double.parseDouble(tfTy.getText().trim());
            a1 = Double.parseDouble(tfA1.getText().trim());
            a2 = Double.parseDouble(tfA2.getText().trim());
            ga.populationSize = Integer.parseInt(tfPop.getText().trim());
            ga.maxGenerations = Integer.parseInt(tfGen.getText().trim());
            ga.crossoverRate = Double.parseDouble(tfCx.getText().trim());
            ga.mutationRate = Double.parseDouble(tfMut.getText().trim());
            ga.seed = Long.parseLong(tfSeed.getText().trim());
            arm.setLengths(a1, a2);
        } catch (RuntimeException ex) {
            new Alert(Alert.AlertType.ERROR, "Please enter valid numbers.").showAndWait();
            return;
        }
        if (!arm.isReachable(tx, ty)) {
            new Alert(Alert.AlertType.WARNING, String.format(
                    "Target unreachable: distance %.3f must be within [%.3f, %.3f].",
                    Math.hypot(tx, ty), arm.minReach(), arm.maxReach())).showAndWait();
            return;
        }
        stopAll();
        targetX = tx; targetY = ty;
        gaLog.clear();
        runBtn.setDisable(true);
        final double fx = tx, fy = ty;
        Task<List<GenerationRecord>> task = new Task<>() {
            @Override
            protected List<GenerationRecord> call() { return ga.run(arm, fx, fy, null); }
        };
        task.setOnSucceeded(ev -> {
            List<GenerationRecord> h = task.getValue();
            StringBuilder sb = new StringBuilder(String.format("%-4s %-10s %-10s %-9s %-9s %-10s%n",
                    "Gen", "th1(deg)", "th2(deg)", "x", "y", "error"));
            for (GenerationRecord r : h)
                sb.append(String.format("%-4d %-10.4f %-10.4f %-9.5f %-9.5f %-10.7f%n",
                        r.generation(), r.q1Deg(), r.q2Deg(), r.x(), r.y(), r.error()));
            GenerationRecord f = h.get(h.size() - 1);
            sb.append(String.format("%nFINAL error = %.7f (%s)%n", f.error(), f.error() < 0.01 ? "PASS < 0.01" : "FAIL"));
            gaLog.setText(sb.toString());
            // animate the best arm of every generation
            final int[] idx = {0};
            playback = new Timeline(new KeyFrame(Duration.millis(40), a -> {
                GenerationRecord r = h.get(idx[0]++);
                curQ1 = r.q1(); curQ2 = r.q2();
                redraw();
            }));
            playback.setCycleCount(h.size());
            playback.setOnFinished(a -> runBtn.setDisable(false));
            playback.play();
        });
        task.setOnFailed(ev -> runBtn.setDisable(false));
        new Thread(task, "ga-worker").start();
    }

    // ------------------------------------------------------------------ drawing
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

        if (targetX != null) {
            double X = cx + targetX * s, Y = cy - targetY * s;
            g.setStroke(Color.web("#1B9E3C"));
            g.setLineWidth(2.5);
            g.strokeLine(X - 9, Y - 9, X + 9, Y + 9);
            g.strokeLine(X - 9, Y + 9, X + 9, Y - 9);
        }
        g.setFill(Color.BLACK);
        g.setFont(Font.font("SansSerif", FontWeight.NORMAL, 13));
        g.fillText(String.format("q1=%.2f deg  q2=%.2f deg   end-effector=(%.4f, %.4f)",
                Math.toDegrees(curQ1), Math.toDegrees(curQ2), p.endX, p.endY), 14, 24);
    }

    public static void main(String[] args) { launch(args); }
}
