package pedsim.core.cognition.network;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;

import java.time.Duration;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import sim.field.geo.VectorLayer;
import sim.graph.EdgeGraph;
import sim.graph.Graph;
import sim.graph.NodeGraph;
import sim.util.geo.MasonGeometry;

class PartsJoinTest {

  private static final GeometryFactory FACTORY = new GeometryFactory();

  /** A street through the given points, x and y in turn. */
  private static MasonGeometry street(double... xy) {
    Coordinate[] points = new Coordinate[xy.length / 2];
    for (int i = 0; i < points.length; i++) {
      points[i] = new Coordinate(xy[2 * i], xy[2 * i + 1]);
    }
    return new MasonGeometry(FACTORY.createLineString(points));
  }

  /** The streets of a city, in the order given and with their position in it as ID. */
  private static List<EdgeGraph> city(MasonGeometry... streets) {
    Graph graph = new Graph();
    graph.fromStreetJunctionsSegments(
        new VectorLayer(), new VectorLayer(new ArrayList<>(List.of(streets))));
    int id = 0;
    for (NodeGraph node : graph.getNodes()) {
      node.setID(id++);
    }
    List<EdgeGraph> edges = graph.getEdges();
    assertEquals(streets.length, edges.size());
    for (int i = 0; i < streets.length; i++) {
      assertEquals(streets[i].getGeometry(), edges.get(i).getLine());
      edges.get(i).setID(i);
    }
    return edges;
  }

  private static Set<EdgeGraph> known(List<EdgeGraph> city, int... positions) {
    Set<EdgeGraph> known = new LinkedHashSet<>();
    for (int position : positions) {
      known.add(city.get(position));
    }
    return known;
  }

  private static Set<Integer> ids(Set<EdgeGraph> streets) {
    return streets.stream().map(EdgeGraph::getID).collect(Collectors.toSet());
  }

  @Test
  @DisplayName("two known streets far apart are joined by the way between them")
  void separatePartsAreJoined() {
    List<EdgeGraph> city =
        city(street(0, 0, 100, 0), street(100, 0, 200, 0), street(200, 0, 300, 0));
    Set<EdgeGraph> known = known(city, 0, 2);

    assertEquals(Set.of(0, 1, 2), ids(PartsJoin.join(known)));
    assertEquals(2, known.size(), "what the agent knows is not changed");
  }

  @Test
  @DisplayName("the way between two parts is the shortest to walk, whatever the number of streets")
  void theShortestWayIsTaken() {
    List<EdgeGraph> city =
        city(
            street(0, 0, 100, 0),
            street(100, 0, 150, 300, 200, 0),
            street(100, 0, 150, 10),
            street(150, 10, 200, 0),
            street(200, 0, 300, 0));

    assertEquals(Set.of(0, 2, 3, 4), ids(PartsJoin.join(known(city, 0, 4))));
  }

  @Test
  @DisplayName("three parts take the two shortest ways, in any order of the streets")
  void threePartsTakeTwoWays() {
    List<EdgeGraph> city =
        city(
            street(0, 0, 100, 0),
            street(100, 0, 200, 0),
            street(200, 0, 300, 0),
            street(300, 0, 400, 0),
            street(400, 0, 500, 0),
            street(500, 0, 500, 900, 0, 900, 0, 0));
    Set<Integer> expected = Set.of(0, 1, 2, 3, 4);

    assertEquals(expected, ids(PartsJoin.join(known(city, 0, 2, 4))));
    assertEquals(expected, ids(PartsJoin.join(known(city, 4, 0, 2))));
  }

  @Test
  @DisplayName("known streets in one piece get nothing more")
  void onePieceIsLeftAsItIs() {
    List<EdgeGraph> city =
        city(street(0, 0, 100, 0), street(100, 0, 200, 0), street(200, 0, 300, 0));

    assertEquals(Set.of(0, 1), ids(PartsJoin.join(known(city, 0, 1))));
  }

  @Test
  @DisplayName("parts with no way between them stay apart, and are counted")
  void partsWithNoWayBetweenThemAreCounted() {
    List<EdgeGraph> city = city(street(0, 0, 100, 0), street(0, 500, 100, 500));
    long before = PartsJoin.leftInPieces();

    assertEquals(Set.of(0, 1), ids(PartsJoin.join(known(city, 0, 1))));
    assertEquals(before + 1, PartsJoin.leftInPieces());
  }

  @Test
  @DisplayName("hundreds of parts are joined in one search")
  void hundredsOfPartsAreJoinedAtOnce() {
    List<MasonGeometry> streets = new ArrayList<>();
    for (int i = 0; i < 4000; i++) {
      streets.add(street(100.0 * i, 0, 100.0 * (i + 1), 0));
    }
    List<EdgeGraph> city = new ArrayList<>(city(streets.toArray(new MasonGeometry[0])));
    Collections.shuffle(city, new java.util.Random(1));
    Set<EdgeGraph> known =
        city.stream()
            .filter(street -> street.getID() % 2 == 0)
            .collect(Collectors.toCollection(LinkedHashSet::new));

    Set<EdgeGraph> joined =
        assertTimeoutPreemptively(Duration.ofSeconds(2), () -> PartsJoin.join(known));
    assertEquals(3999, joined.size());
  }
}
