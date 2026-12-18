package pedsim.core.routing.routers;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.planargraph.DirectedEdge;
import sim.field.geo.VectorLayer;
import sim.graph.Graph;
import sim.graph.NodeGraph;
import sim.util.geo.MasonGeometry;

/** The walk through a sequence of sub-goals, on small networks of straight streets. */
class SubGoalSequenceTest {

  private static final GeometryFactory FACTORY = new GeometryFactory();

  /** Routes each leg over the fewest streets, none of them walked before. */
  private static final class Walk extends PathFinder {

    private final Map<String, NodeGraph> places = new HashMap<>();
    private final Map<NodeGraph, String> names = new HashMap<>();

    /** Places as {@code "A 0 0"}; streets as {@code "AB"}, drawn from A to B. */
    Walk(String[] places, String... streets) {
      Map<String, Coordinate> at = new HashMap<>();
      for (String place : places) {
        String[] p = place.split(" ");
        at.put(p[0], new Coordinate(Double.parseDouble(p[1]), Double.parseDouble(p[2])));
      }
      List<MasonGeometry> lines = new ArrayList<>();
      for (String street : streets) {
        lines.add(
            new MasonGeometry(
                FACTORY.createLineString(
                    new Coordinate[] {
                      at.get(street.substring(0, 1)), at.get(street.substring(1))
                    })));
      }
      network = new Graph();
      network.fromStreetJunctionsSegments(new VectorLayer(), new VectorLayer(lines));
      at.forEach(
          (name, coordinate) -> {
            NodeGraph node = network.findNode(coordinate);
            this.places.put(name, node);
            names.put(node, name);
          });
    }

    /** The places the walk goes through, by way of the sub-goals given. */
    String through(String subGoals) {
      List<NodeGraph> sequence = new ArrayList<>();
      for (String name : subGoals.split("")) {
        sequence.add(places.get(name));
      }
      routeSequence(sequence, null, this::fewestStreets, this::fewestStreets);
      StringBuilder walked = new StringBuilder();
      NodeGraph here = sequence.get(0);
      walked.append(names.get(here));
      for (DirectedEdge street : completeSequence) {
        if (!street.getFromNode().equals(here)) {
          walked.append('|').append(names.get((NodeGraph) street.getFromNode()));
        }
        here = (NodeGraph) street.getToNode();
        walked.append(names.get(here));
      }
      return walked.toString();
    }

    private List<DirectedEdge> fewestStreets() {
      Map<NodeGraph, DirectedEdge> reachedBy = new HashMap<>();
      Deque<NodeGraph> queue = new ArrayDeque<>(List.of(tmpOrigin));
      while (!queue.isEmpty() && !reachedBy.containsKey(tmpDestination)) {
        for (DirectedEdge street : queue.poll().getOutDirectedEdges()) {
          NodeGraph next = (NodeGraph) street.getToNode();
          if (next.equals(tmpOrigin)
              || reachedBy.containsKey(next)
              || completeSequence.contains(street)
              || completeSequence.contains(street.getSym())) {
            continue;
          }
          reachedBy.put(next, street);
          queue.add(next);
        }
      }
      List<DirectedEdge> leg = new ArrayList<>();
      for (DirectedEdge street = reachedBy.get(tmpDestination);
          street != null;
          street = reachedBy.get((NodeGraph) street.getFromNode())) {
        leg.add(0, street);
      }
      return leg;
    }
  }

  private static final String[] LINE = {"O 0 0", "A 10 0", "B 20 0", "C 30 0", "D 10 10"};

  @Test
  @DisplayName("the walk is cut at a sub-goal it has passed, whichever way its streets are drawn")
  void cutsTheWalkAtASubGoalAlreadyPassed() {
    assertEquals("OAD", new Walk(LINE, "OA", "AB", "BC", "AD").through("OCAD"));
    assertEquals("OAD", new Walk(LINE, "OA", "BA", "BC", "AD").through("OCAD"));
    assertEquals("OAD", new Walk(LINE, "AO", "BA", "CB", "DA").through("OCAD"));
  }

  @Test
  @DisplayName("after backtracking to the origin the walk goes on from where a direct street led")
  void goesOnFromTheDirectStreetFoundAtTheOrigin() {
    String[] places = {"O 0 0", "X 0 10", "A 10 0", "B 20 0", "D 30 0"};
    assertEquals("OABD", new Walk(places, "OX", "OA", "AB", "BD").through("OXAD"));
  }

  @Test
  @DisplayName("a dead end is left out, and the walk goes on from the street before it")
  void leavesOutADeadEnd() {
    assertEquals("OABC", new Walk(LINE, "OA", "AB", "BC", "AD").through("ODC"));
  }

  @Test
  @DisplayName("the origin is not a sub-goal to go back to")
  void skipsTheOriginAsASubGoal() {
    assertEquals("OABC", new Walk(LINE, "OA", "AB", "BC", "AD").through("OAOC"));
  }
}
