package pedsim.core.cognition.cognitivemap;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Envelope;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.Polygon;
import pedsim.core.agents.Agent;
import pedsim.core.cognition.network.NetworkBuilder;
import pedsim.core.engine.PedSimCity;
import sim.field.geo.VectorLayer;
import sim.graph.EdgeGraph;
import sim.graph.Graph;
import sim.graph.NodeGraph;
import sim.util.geo.AttributeValue;
import sim.util.geo.MasonGeometry;

/**
 * The regions an agent knows after its map is readjusted, on one road: region 1 up to x = 100, then
 * a street between the two, then region 2 from x = 200.
 */
class KnownRegionsTest {

  private static final GeometryFactory FACTORY = new GeometryFactory();

  private final Map<Integer, NodeGraph> nodesBefore = new HashMap<>(PedSimCity.nodesMap);
  private final Map<Integer, EdgeGraph> edgesBefore = new HashMap<>(PedSimCity.edgesMap);
  private final Graph networkBefore = SharedCognitiveMap.communityNetwork;
  private final Set<NodeGraph> knownNodesBefore = SharedCognitiveMap.communityKnownNodes;
  private final Set<EdgeGraph> knownEdgesBefore = SharedCognitiveMap.communityKnownEdges;

  private static MasonGeometry street(double fromX, double toX) {
    return new MasonGeometry(
        FACTORY.createLineString(
            new Coordinate[] {new Coordinate(fromX, 0), new Coordinate(toX, 0)}));
  }

  private static int regionAt(double x) {
    return x <= 100 ? 1 : 2;
  }

  @BeforeEach
  void oneRoadThroughTwoRegions() {
    List<MasonGeometry> streets =
        new ArrayList<>(
            List.of(
                street(0, 50),
                street(50, 100),
                street(100, 200),
                street(200, 300),
                street(300, 400)));
    Graph graph = new Graph();
    graph.fromStreetJunctionsSegments(new VectorLayer(), new VectorLayer(streets));

    PedSimCity.nodesMap.clear();
    PedSimCity.edgesMap.clear();
    int id = 0;
    for (NodeGraph node : graph.getNodes()) {
      node.setID(id++);
      node.setRegionID(regionAt(node.getCoordinate().x));
      PedSimCity.nodesMap.put(node.getID(), node);
    }
    for (EdgeGraph edge : graph.getEdges()) {
      edge.setID(id++);
      int from = regionAt(edge.getFromNode().getCoordinate().x);
      int to = regionAt(edge.getToNode().getCoordinate().x);
      edge.setRegionID(from == to ? from : -1);
      edge.attributes.put("barriers", new AttributeValue(new ArrayList<Integer>()));
      PedSimCity.edgesMap.put(edge.getID(), edge);
    }
    SharedCognitiveMap.communityNetwork = graph;
    SharedCognitiveMap.communityKnownNodes = new HashSet<>();
    SharedCognitiveMap.communityKnownEdges = new HashSet<>();
  }

  @AfterEach
  void restore() {
    PedSimCity.nodesMap.clear();
    PedSimCity.nodesMap.putAll(nodesBefore);
    PedSimCity.edgesMap.clear();
    PedSimCity.edgesMap.putAll(edgesBefore);
    SharedCognitiveMap.communityNetwork = networkBefore;
    SharedCognitiveMap.communityKnownNodes = knownNodesBefore;
    SharedCognitiveMap.communityKnownEdges = knownEdgesBefore;
  }

  private static List<Polygon> remembering(double fromX, double toX) {
    return List.of((Polygon) FACTORY.toGeometry(new Envelope(fromX, toX, -10, 10)));
  }

  @Test
  @DisplayName("a region whose streets the agent has just learnt is known at once")
  void aRegionIsKnownInTheReadjustmentThatLearnsItsStreets() {
    CognitiveMap map = new CognitiveMap(new Agent() {});
    map.networkBuilder = new NetworkBuilder(map);
    map.individualised = true;

    map.readjustCognitiveMap(remembering(-10, 60));
    assertEquals(Set.of(1), map.getAgentKnownRegions());

    map.readjustCognitiveMap(remembering(-10, 410));
    assertEquals(Set.of(1, 2), map.getAgentKnownRegions());
  }
}
