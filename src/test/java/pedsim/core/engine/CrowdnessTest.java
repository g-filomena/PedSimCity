package pedsim.core.engine;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import sim.graph.EdgeGraph;

class CrowdnessTest {

  private final EdgeGraph empty = street(0);
  private final EdgeGraph quiet = street(1);
  private final EdgeGraph busy = street(2);

  @Test
  void onlyTheStreetsWithMostAgentsAreCrowded() {
    Crowdness crowdness = simulation(80.0).crowdness;
    enter(crowdness, quiet, 1);
    enter(crowdness, busy, 5);
    assertTrue(crowdness.isCrowded(busy));
    assertFalse(crowdness.isCrowded(quiet));
    assertFalse(crowdness.isCrowded(empty));
  }

  @Test
  void theModuleDecidesThePercentile() {
    Crowdness crowdness = simulation(20.0).crowdness;
    enter(crowdness, quiet, 1);
    enter(crowdness, busy, 5);
    assertTrue(crowdness.isCrowded(quiet));
    assertFalse(crowdness.isCrowded(empty));
  }

  @Test
  void aStreetEverybodyLeftIsNotCrowded() {
    Crowdness crowdness = simulation(80.0).crowdness;
    enter(crowdness, busy, 2);
    crowdness.leave(busy);
    assertTrue(crowdness.isCrowded(busy));
    crowdness.leave(busy);
    assertFalse(crowdness.isCrowded(busy));
  }

  @Test
  void simulationsDoNotCountEachOthersAgents() {
    PedSimCity one = simulation(80.0);
    PedSimCity other = simulation(80.0);
    enter(one.crowdness, busy, 5);
    assertTrue(one.crowdness.isCrowded(busy));
    assertFalse(other.crowdness.isCrowded(busy));
  }

  private static void enter(Crowdness crowdness, EdgeGraph street, int agents) {
    for (int agent = 0; agent < agents; agent++) {
      crowdness.enter(street);
    }
  }

  private static PedSimCity simulation(double percentile) {
    return new PedSimCity(1, 0, new ScenarioConfig(null, null)) {
      @Override
      public double getCrowdednessPercentile() {
        return percentile;
      }
    };
  }

  private static EdgeGraph street(int x) {
    Coordinate[] ends = {new Coordinate(x, 0), new Coordinate(x, 10)};
    EdgeGraph street = new EdgeGraph(new GeometryFactory().createLineString(ends));
    street.setID(x);
    return street;
  }
}
