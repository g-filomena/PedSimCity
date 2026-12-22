package pedsim.core.engine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.IntStream;
import org.junit.jupiter.api.Test;

class DepartureDrawTest {

  private static final int INTERVALS = 288;

  /** The first departure of every agent in a day, in intervals from its start. */
  private static Map<Integer, Double> firstDepartures(int[] agentIDs, double perInterval) {
    DepartureDraw draw = new DepartureDraw(7L);
    double[] weights = new double[agentIDs.length];
    Arrays.fill(weights, 1.0);
    Map<Integer, Double> first = new HashMap<>();
    for (int interval = 0; interval < INTERVALS; interval++) {
      for (DepartureDraw.Departure departure : draw.over(agentIDs, weights, perInterval)) {
        first.putIfAbsent(agentIDs[departure.index()], interval + departure.share());
      }
    }
    return first;
  }

  @Test
  void anAgentMoreOrLessAtHomeLeavesTheOthersTheirDepartures() {
    int[] everyone = IntStream.range(0, 2000).toArray();
    int[] oneFewer = IntStream.range(0, 2000).filter(id -> id != 3).toArray();
    Map<Integer, Double> all = firstDepartures(everyone, 8.0);
    Map<Integer, Double> without = firstDepartures(oneFewer, 8.0);
    long moved =
        without.entrySet().stream()
            .filter(e -> Math.abs(all.getOrDefault(e.getKey(), -99.0) - e.getValue()) > 1.0)
            .count();
    assertTrue(without.size() > 1000, "departures: " + without.size());
    assertTrue(moved <= 5, moved + " of " + without.size() + " moved by more than an interval");
  }

  @Test
  void theDayHoldsTheDeparturesAskedForAndWeightsShareThemOut() {
    int agents = 4000;
    int[] ids = IntStream.range(0, agents).toArray();
    double[] weights = new double[agents];
    for (int i = 0; i < agents; i++) {
      weights[i] = i % 4 == 0 ? 0.0 : i % 4 == 1 ? 0.5 : 1.0;
    }
    DepartureDraw draw = new DepartureDraw(11L);
    int[] counts = new int[4];
    for (int interval = 0; interval < INTERVALS; interval++) {
      draw.over(ids, weights, 20.0).forEach(d -> counts[d.index() % 4]++);
    }
    int total = Arrays.stream(counts).sum();
    // Four standard deviations of a Poisson count of 5,760.
    assertEquals(20.0 * INTERVALS, total, 4 * Math.sqrt(20.0 * INTERVALS));
    assertEquals(0, counts[0]);
    assertEquals(0.5, counts[1] / (double) counts[2], 0.08);
  }

  @Test
  void departuresFallAnywhereInTheIntervalAndComeInOrder() {
    int[] ids = IntStream.range(0, 5000).toArray();
    double[] weights = new double[ids.length];
    Arrays.fill(weights, 1.0);
    DepartureDraw draw = new DepartureDraw(3L);
    List<Double> shares = new ArrayList<>();
    for (int interval = 0; interval < 50; interval++) {
      double previous = 0.0;
      for (DepartureDraw.Departure departure : draw.over(ids, weights, 50.0)) {
        assertTrue(departure.share() >= previous && departure.share() <= 1.0);
        previous = departure.share();
        shares.add(previous);
      }
    }
    assertEquals(0.5, shares.stream().mapToDouble(d -> d).average().orElseThrow(), 0.03);
  }

  @Test
  void nobodyLeavesWhenNoneIsAskedForOrNoneCan() {
    DepartureDraw draw = new DepartureDraw(1L);
    assertTrue(draw.over(new int[] {1, 2}, new double[] {1.0, 1.0}, 0.0).isEmpty());
    assertTrue(draw.over(new int[] {1, 2}, new double[] {0.0, 0.0}, 5.0).isEmpty());
    assertTrue(draw.over(new int[0], new double[0], 5.0).isEmpty());
  }
}
