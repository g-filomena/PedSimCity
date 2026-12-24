package pedsim.core.engine;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import sim.field.geo.VectorLayer;
import sim.graph.EdgeGraph;
import sim.graph.Graph;
import sim.util.geo.AttributeValue;
import sim.util.geo.MasonGeometry;

/** The class agents take a street for, which decides whether the community knows it. */
class StreetClassTest {

  private static EdgeGraph footway() {
    MasonGeometry line =
        new MasonGeometry(
            new GeometryFactory()
                .createLineString(new Coordinate[] {new Coordinate(0, 0), new Coordinate(9, 0)}));
    Graph graph = new Graph();
    graph.fromStreetJunctionsSegments(new VectorLayer(), new VectorLayer(List.of(line)));
    EdgeGraph edge = graph.getEdges().get(0);
    edge.attributes.put("highway", new AttributeValue("footway"));
    return edge;
  }

  @Test
  @DisplayName("the sidewalk of a main road is taken for the main road")
  void aSidewalkHasTheClassOfItsRoad() {
    EdgeGraph sidewalk = footway();
    sidewalk.attributes.put("streetClass", new AttributeValue("primary"));

    assertEquals("primary", Environment.roadType(sidewalk).getString());
  }

  @Test
  @DisplayName("without the column an edge has its own class")
  void anEdgeHasItsOwnClassWithoutTheColumn() {
    assertEquals("footway", Environment.roadType(footway()).getString());
  }
}
