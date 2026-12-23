package pedsim.core.routing.search;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.locationtech.jts.planargraph.DirectedEdge;
import pedsim.core.agents.Agent;
import pedsim.core.cognition.metrics.Landmarkness;
import pedsim.core.parameters.RouteChoicePars;
import sim.graph.EdgeGraph;
import sim.graph.NodeGraph;
import sim.routing.NodeWrapper;

/**
 * The class allows computing the route that maximises global landmarkness between an origin and a
 * destination on a primal graph representation of the street network.
 *
 * <p>Each segment costs its length times {@code 1 - globalLandmarkness} of the node it leads to, to the
 * power of {@link RouteChoicePars#distantLandmarksStrength}: the metres walked, less the more a
 * landmark is in sight. Where none is, the route is the shortest one.
 */
public class DijkstraGlobalLandmarks extends Dijkstra {

  /**
   * Performs the Dijkstra's algorithm to find the path that maximise global landmarkness exposure
   * towards the destination node.
   *
   * @param originNode The starting node for the path.
   * @param destinationNode The destination node to reach.
   * @param finalDestinationNode The final destination node for the path, if different.
   * @param directedEdgesToAvoid A set of directed edges (segments) to avoid during the path calculation.
   * @param agent The agent for which the route is computed.
   *
   * @return An ArrayList of DirectedEdges representing the path.
   */
  public List<DirectedEdge> dijkstraAlgorithm(
      NodeGraph originNode,
      NodeGraph destinationNode,
      NodeGraph finalDestinationNode,
      Set<DirectedEdge> directedEdgesToAvoid,
      Agent agent) {

    initialise(originNode, destinationNode, finalDestinationNode, agent);
    initialisePrimal(directedEdgesToAvoid);
    runDijkstra();
    return reconstructSequence();
  }

  /**
   * Runs the Dijkstra algorithm to find the shortest path.
   *
   * <p>Uses the shared lazy-deletion queue (see {@link Dijkstra.Entry} and
   * {@link #pollFreshNode()}): each node is expanded exactly once at its finalised cost.
   */
  private void runDijkstra() {

    visitedNodes = new HashSet<>();
    initialiseQueue();

    // NodeWrapper = container for the metainformation about a Node
    NodeWrapper nodeWrapper = new NodeWrapper(this.originNode);
    nodeWrapper.gx = 0.0;
    nodeWrappersMap.put(this.originNode, nodeWrapper);
    unvisitedNodes.add(new Entry(this.originNode, 0.0));

    NodeGraph currentNode;
    while ((currentNode = pollFreshNode()) != null) {
      // The destination's cost is final once it is polled; expanding the rest of the
      // network cannot change the reconstructed route.
      if (currentNode.equals(destinationNode)) {
        break;
      }
      findBestLandmarkness(currentNode);
    }
  }

  /**
   * Finds the highest landmarkness for adjacent nodes of the given current node.
   *
   * This method calculates the landmarkness of adjacent nodes and determines if they are better
   * choices for the route based on landmarkness criteria.
   *
   * @param currentNode The current node for which to find adjacent nodes.
   */
  void findBestLandmarkness(NodeGraph currentNode) {
    boolean individualised = restrictToKnownNetwork();

    for (DirectedEdge outEdge : currentNode.getOutDirectedEdges()) {
      NodeGraph targetNode = (NodeGraph) outEdge.getToNode();
      // Through isNodeKnown/isEdgeKnown, which map a subgraph node or edge back to its parent
      // before the lookup. These tested the raw child objects against sets of parent objects, so
      // with region-based navigation active every neighbour was rejected and an individualised
      // agent could find no landmark route at all. Dijkstra has always had the mapped form; this
      // was the second, unmapped copy of the same check.
      if (visitedNodes.contains(targetNode) || (individualised && !isNodeKnown(targetNode))) {
        continue;
      }

      EdgeGraph commonEdge = (EdgeGraph) outEdge.getEdge();
      if (individualised && !isEdgeKnown(commonEdge)) {
        continue;
      }

      if (edgesToAvoid.contains(commonEdge)) {
        continue;
      }

      double globalLandmarkness =
          Landmarkness.globalLandmarknessNode(targetNode, finalDestinationNode);

      // By the metre, so that a street costs the same however many segments it is drawn as.
      double outOfSight =
          Math.pow(1.0 - globalLandmarkness, RouteChoicePars.distantLandmarksStrength);
      tentativeCost = getBest(currentNode) + commonEdge.getLength() * outOfSight;
      isBest(currentNode, targetNode, outEdge);
    }
  }

  /**
   * Reconstructs the sequence of directed edges composing the path.
   *
   * @return An ArrayList of DirectedEdges representing the path sequence.
   */
  List<DirectedEdge> reconstructSequence() {
    ArrayList<DirectedEdge> directedEdgesSequence = new ArrayList<>();
    NodeGraph step = destinationNode;

    // check that the route has been formulated properly
    if (nodeWrappersMap.get(destinationNode) == null || nodeWrappersMap.size() <= 1) {
      return directedEdgesSequence;
    }
    // append then reverse once: repeated head insertion on an ArrayList is O(n^2)
    while (true) {
      NodeWrapper wrapper = nodeWrappersMap.get(step);
      if (wrapper.nodeFrom == null) {
        break;
      }
      directedEdgesSequence.add(wrapper.directedEdgeFrom);
      step = wrapper.nodeFrom;
    }
    Collections.reverse(directedEdgesSequence);

    return directedEdgesSequence;
  }
}
