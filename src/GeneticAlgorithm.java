import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Random;
import java.util.function.Consumer;

/**
 * Genetic algorithm for the inverse kinematics of the 2-link SCARA arm (Part B).
 *
 * Chromosome : Individual = [theta1, theta2] in radians (see Individual).
 * Fitness    : Euclidean distance between the target and the end-effector given by our
 *              own forward kinematics (Individual.evaluate). Smaller is better.
 *
 * Operators:
 *   - Selection : tournament selection (tournamentSize contestants, lowest error wins)
 *   - Crossover : uniform crossover (each gene taken from either parent with p = 0.5),
 *                 applied to a pair with probability crossoverRate
 *   - Mutation  : Gaussian perturbation of each gene with probability mutationRate;
 *                 the standard deviation (sigma) shrinks from sigmaStart to sigmaEnd
 *                 over the generations (large steps first = exploration, small steps
 *                 later = fine tuning)
 *   - Elitism   : the best eliteCount individuals are copied unchanged into the next
 *                 generation, so the best error never gets worse
 *
 * Usage: set the public parameters (all have defaults), then call run(arm, tx, ty, null).
 * run() returns one GenerationRecord per generation (generation 0 = random initial
 * population) holding the best individual's angles, end-effector position and error.
 */
public class GeneticAlgorithm {

    // ---- parameters (public so RobotApp / IKSolverApp can set them) ----
    public int populationSize = 100;
    public int maxGenerations = 200;
    public double crossoverRate = 0.8;
    public double mutationRate = 0.2;      // probability that a gene is mutated
    public long seed = 42;                 // fixed seed = reproducible results

    public int tournamentSize = 3;
    public int eliteCount = 2;
    public double sigmaStart = 0.5;        // radians (about 28.6 deg) at generation 0
    public double sigmaEnd = 0.001;        // radians at the last generation
    public double stopError = 1e-8;        // stop early once the best error is below this

    /**
     * Run the GA for the target (tx, ty).
     *
     * @param arm      arm model whose forward kinematics gives the fitness
     * @param tx       target x
     * @param ty       target y
     * @param listener optional, called with each generation's record as soon as it is
     *                 ready (may be null)
     * @return best individual of every generation, in order (index = generation number)
     */
    public List<GenerationRecord> run(RobotArm2D arm, double tx, double ty,
                                      Consumer<GenerationRecord> listener) {
        validateParameters();
        Random rng = new Random(seed);
        List<GenerationRecord> history = new ArrayList<>();

        // generation 0: random population
        List<Individual> pop = new ArrayList<>(populationSize);
        for (int i = 0; i < populationSize; i++) {
            Individual ind = Individual.random(rng);
            ind.evaluate(arm, tx, ty);
            pop.add(ind);
        }
        Individual best = bestOf(pop);
        record(history, listener, best, 0);

        for (int gen = 1; gen <= maxGenerations; gen++) {
            if (best.getError() < stopError) break;

            double sigma = sigmaFor(gen);
            List<Individual> next = new ArrayList<>(populationSize);

            // elitism: carry the best individuals over unchanged
            List<Individual> sorted = new ArrayList<>(pop);
            sorted.sort(Comparator.comparingDouble(Individual::getError));
            for (int i = 0; i < eliteCount; i++) next.add(sorted.get(i).copy());

            // fill the rest with children
            while (next.size() < populationSize) {
                Individual p1 = tournament(pop, rng);
                Individual p2 = tournament(pop, rng);
                Individual c1 = p1.copy();
                Individual c2 = p2.copy();

                if (rng.nextDouble() < crossoverRate) uniformCrossover(c1, c2, rng);
                mutate(c1, sigma, rng);
                mutate(c2, sigma, rng);

                c1.evaluate(arm, tx, ty);
                next.add(c1);
                if (next.size() < populationSize) {
                    c2.evaluate(arm, tx, ty);
                    next.add(c2);
                }
            }

            pop = next;
            best = bestOf(pop);
            record(history, listener, best, gen);
        }
        return history;
    }

    // ---------------- operators ----------------

    /** Pick tournamentSize random individuals; the one with the lowest error wins. */
    private Individual tournament(List<Individual> pop, Random rng) {
        Individual winner = pop.get(rng.nextInt(pop.size()));
        for (int i = 1; i < tournamentSize; i++) {
            Individual challenger = pop.get(rng.nextInt(pop.size()));
            if (challenger.getError() < winner.getError()) winner = challenger;
        }
        return winner;
    }

    /** Uniform crossover: for each gene, swap the two children's values with p = 0.5. */
    private void uniformCrossover(Individual a, Individual b, Random rng) {
        for (int i = 0; i < Individual.GENE_COUNT; i++) {
            if (rng.nextBoolean()) {
                double ga = a.getGene(i);
                a.setGene(i, b.getGene(i));
                b.setGene(i, ga);
            }
        }
    }

    /** Gaussian mutation: each gene gets + N(0, sigma) with probability mutationRate. */
    private void mutate(Individual ind, double sigma, Random rng) {
        for (int i = 0; i < Individual.GENE_COUNT; i++) {
            if (rng.nextDouble() < mutationRate) {
                ind.setGene(i, ind.getGene(i) + rng.nextGaussian() * sigma);  // setGene wraps the angle
            }
        }
    }

    /** Geometric shrinking: sigma goes from sigmaStart (gen 1) to sigmaEnd (last gen). */
    double sigmaFor(int gen) {
        if (maxGenerations <= 1) return sigmaEnd;
        double t = (gen - 1) / (double) (maxGenerations - 1);
        return sigmaStart * Math.pow(sigmaEnd / sigmaStart, t);
    }

    // ---------------- helpers ----------------

    private Individual bestOf(List<Individual> pop) {
        Individual best = pop.get(0);
        for (Individual ind : pop) if (ind.getError() < best.getError()) best = ind;
        return best;
    }

    private void record(List<GenerationRecord> history, Consumer<GenerationRecord> listener,
                        Individual best, int gen) {
        GenerationRecord r = best.toRecord(gen);
        history.add(r);
        if (listener != null) listener.accept(r);
    }

    private void validateParameters() {
        if (populationSize < 2) throw new IllegalArgumentException("Population must be at least 2");
        if (maxGenerations < 0) throw new IllegalArgumentException("Generations must be >= 0");
        if (crossoverRate < 0 || crossoverRate > 1) throw new IllegalArgumentException("Crossover rate must be in [0, 1]");
        if (mutationRate < 0 || mutationRate > 1) throw new IllegalArgumentException("Mutation rate must be in [0, 1]");
        if (tournamentSize < 1) throw new IllegalArgumentException("Tournament size must be >= 1");
        if (eliteCount < 0 || eliteCount >= populationSize) throw new IllegalArgumentException("Elite count must be in [0, population)");
    }
}
