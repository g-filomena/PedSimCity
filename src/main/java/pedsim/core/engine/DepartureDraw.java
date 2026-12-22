package pedsim.core.engine;

import ec.util.MersenneTwisterFast;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Draws who sets off by chance, and at what moment.
 *
 * <p>Every agent has a clock of its own: an exponential amount of exposure, used up at the rate the
 * day's demand gives it while it is at home. The agent leaves at the moment its clock runs out. The
 * number of departures therefore varies around the number the demand asks for, as a Poisson count.
 *
 * <p>A clock is set from the model's seed, the day, the agent's ID and how many times it has left
 * today. What one agent does moves the others only through its share of the total weight.
 */
final class DepartureDraw {

  /** An agent leaving: its position in the lists given, and when, as a share of the interval. */
  record Departure(int index, double share) {}

  private static final class Clock {
    private double remaining;
    private int departures;
  }

  private final long seed;
  private final MersenneTwisterFast random;
  private final Map<Integer, Clock> clocks = new HashMap<>();

  /**
   * @param seed the seed of the day
   */
  DepartureDraw(long seed) {
    this.seed = seed;
    this.random = new MersenneTwisterFast(seed);
  }

  /**
   * Runs the clocks of the agents at home over one interval.
   *
   * @param agentIDs the agents at home, in an order that does not vary between runs
   * @param weights how readily each sets off, relative to the others; 0 for never
   * @param expected departures the demand asks for in the interval
   * @return the agents that leave, in the order they do
   */
  List<Departure> over(int[] agentIDs, double[] weights, double expected) {
    double total = 0.0;
    for (double weight : weights) {
      total += weight;
    }
    List<Departure> departures = new ArrayList<>();
    if (!(total > 0.0) || !(expected > 0.0)) {
      return departures;
    }
    for (int i = 0; i < agentIDs.length; i++) {
      double exposure = expected * weights[i] / total;
      if (!(exposure > 0.0)) {
        continue;
      }
      Clock clock = clocks.get(agentIDs[i]);
      if (clock == null) {
        clock = new Clock();
        set(clock, agentIDs[i]);
        clocks.put(agentIDs[i], clock);
      }
      if (exposure < clock.remaining) {
        clock.remaining -= exposure;
        continue;
      }
      departures.add(new Departure(i, clock.remaining / exposure));
      clock.departures++;
      set(clock, agentIDs[i]);
    }
    departures.sort(Comparator.comparingDouble(Departure::share));
    return departures;
  }

  private void set(Clock clock, int agentID) {
    long mixed = mix(mix(mix(seed) + agentID) + clock.departures);
    random.setSeed(mixed);
    clock.remaining = -Math.log(1.0 - random.nextDouble());
  }

  /** Spreads a key over all the bits, the lower 32 above all: the generator takes only those. */
  private static long mix(long key) {
    long z = key + 0x9E3779B97F4A7C15L;
    z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
    z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
    return z ^ (z >>> 31);
  }
}
