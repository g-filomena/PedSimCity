package pedsim.core.engine;

import java.util.HashMap;
import java.util.Map;
import sim.graph.EdgeGraph;

/**
 * This class counts how many agents of a simulation are on each street, and tells which streets are
 * crowded. Each simulation has its own, so that jobs at the same time do not count each other's
 * agents.
 */
public class Crowdness {

  static final double DEFAULT_CROWDEDNESS_PERCENTILE = 80.0;

  private final PedSimCity state;
  // Streets with at least one agent.
  private final Map<EdgeGraph, Integer> agentsByStreet = new HashMap<>();
  private long thresholdStep = -1;
  private int threshold;

  /**
   * @param state the simulation the agents belong to.
   */
  Crowdness(PedSimCity state) {
    this.state = state;
  }

  /** Counts an agent that starts to walk along a street. */
  public void enter(EdgeGraph street) {
    agentsByStreet.merge(street, 1, Integer::sum);
  }

  /** Stops counting an agent that leaves a street. */
  public void leave(EdgeGraph street) {
    agentsByStreet.computeIfPresent(street, (key, agents) -> agents > 1 ? agents - 1 : null);
  }

  /**
   * Checks whether a street is crowded: whether it has as many agents as the street at the
   * percentile {@link PedSimCity#getCrowdednessPercentile()} of the streets with someone on them. The
   * percentile is computed once per step. A street with nobody is never crowded.
   *
   * @param street the street to check.
   * @return true if the street is crowded, false otherwise.
   */
  public boolean isCrowded(EdgeGraph street) {
    int agents = agentsByStreet.getOrDefault(street, 0);
    if (agents == 0) {
      return false;
    }
    long step = state.schedule.getSteps();
    if (step != thresholdStep) {
      threshold = percentile(state.getCrowdednessPercentile());
      thresholdStep = step;
    }
    return agents >= threshold;
  }

  /** The number of agents at a percentile of the streets that have some; at least 1. */
  private int percentile(double percentile) {
    int[] agents = agentsByStreet.values().stream().mapToInt(Integer::intValue).sorted().toArray();
    int index = (int) Math.ceil(percentile / 100.0 * agents.length) - 1;
    return agents[Math.max(0, Math.min(index, agents.length - 1))];
  }
}
