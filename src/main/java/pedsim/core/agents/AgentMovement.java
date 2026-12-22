package pedsim.core.agents;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.LineString;
import org.locationtech.jts.linearref.LengthIndexedLine;
import org.locationtech.jts.planargraph.DirectedEdge;
import pedsim.core.engine.PedSimCity;
import pedsim.core.parameters.Pars;
import sim.graph.EdgeGraph;
import sim.graph.NodeGraph;
import sim.routing.Route;

public class AgentMovement {

  // How much to move the agent by in each step()
  protected double reach = 0.0;

  /** Steps' worth of walking in the current move, and in the next one. */
  private double stepShare = 1.0;

  private double nextStepShare = 1.0;

  /** Whether the current move is made at the faster pace. */
  private boolean hurrying;

  // start, current, end position along current line
  protected DirectedEdge firstDirectedEdge = null;
  public EdgeGraph currentEdge = null;
  public DirectedEdge currentDirectedEdge = null;
  protected double currentIndex = 0.0;
  protected double endIndex = 0.0;

  // used by agent to walk along line segment
  protected int indexOnSequence = 0;
  protected LengthIndexedLine indexedSegment = null;
  protected List<DirectedEdge> directedEdgesSequence = new ArrayList<>();
  protected Agent agent;
  protected List<DirectedEdge> edgesWalkedSoFar = new ArrayList<>();
  // The simulation scenario (for the time-aware modules, the hour) in force as each edge of
  // edgesWalkedSoFar was entered, index for index.
  protected List<Enum<?>> scenariosAtEntry = new ArrayList<>();
  protected Set<EdgeGraph> edgesToAvoid = new HashSet<>();

  PedSimCity state;

  protected NodeGraph currentNode;

  public AgentMovement(Agent agent) {
    this.agent = agent;
    this.state = agent.getState();
  }

  public AgentMovement() {}

  /**
   * Initialises the directedEdgesSequence (the path) for the agent.
   */
  public void initialisePath(Route route) {

    indexOnSequence = 0;
    // A new path is a new trip, so what has been walked starts empty. It did not: an agent that
    // keeps one AgentMovement across several trips - which is every OdAgent, and so every cityImage
    // and empirical agent - accumulated the edges of all its previous trips here. Two consequences,
    // and the second is worse than the first. updateData() copies this list at the end of every
    // trip, so the allocation grew quadratically and an eight-model subdivision run exhausted the
    // heap on a few dozen trips. And it assigns the accumulated list back to the agent's route, so
    // updateFlowsData re-counted every earlier trip's edges into the current one: the per-edge
    // volumes this module exists to compare were cumulative, not per trip. Core and activity agents
    // never saw it because reinitializeMovementPath() builds a fresh movement handler per trip.
    edgesWalkedSoFar.clear();
    scenariosAtEntry.clear();
    if (route == null
        || route.directedEdgesSequence == null
        || route.directedEdgesSequence.isEmpty()) {
      this.directedEdgesSequence = new ArrayList<>();
      if (agent.destinationNode != null && agent.destinationNode.getCoordinate() != null) {
        agent.updateAgentPosition(agent.destinationNode.getCoordinate());
      }
      agent.reachedDestination.set(true);
      return;
    }
    this.directedEdgesSequence = route.directedEdgesSequence;

    // set up how to traverse this first link
    firstDirectedEdge = directedEdgesSequence.get(indexOnSequence);
    currentNode = (NodeGraph) firstDirectedEdge.getFromNode();
    agent.updateAgentPosition(currentNode.getCoordinate());
    // Sets the Agent up to proceed along an Edge
    setupEdge(firstDirectedEdge);
  }

  /**
   * Sets the agent up to proceed along a specified edge.
   *
   * @param directedEdge The DirectedEdge to traverse next.
   */
  protected void setupEdge(DirectedEdge directedEdge) {

    currentDirectedEdge = directedEdge;
    currentEdge = (EdgeGraph) currentDirectedEdge.getEdge();

    // if (isEdgeCrowded(currentEdge)) {
    // rerouteOrIncreaseSpeed();
    // }
    updateCounts();

    if (PedSimCity.indexedEdgeCache.containsKey(currentDirectedEdge)) {
      indexedSegment = PedSimCity.indexedEdgeCache.get(currentDirectedEdge);
    } else {
      addIndexedSegment(currentEdge);
      indexedSegment = PedSimCity.indexedEdgeCache.get(currentDirectedEdge);
    }

    currentIndex = indexedSegment.getStartIndex();
    endIndex = indexedSegment.getEndIndex();
    return;
  }

  /**
   * The path starts at a moment other than the current step: the first move, at the next step, covers
   * the time between the two.
   *
   * @param steps from the current step to the start, below 1; negative for a start already past
   */
  public void startAfter(double steps) {
    nextStepShare = 1.0 - steps;
  }

  /**
   * Metres the agent covers in a whole step at the pace of the current move.
   */
  private double metresPerStep() {
    return Pars.moveRate * (agent != null ? agent.getSpeedFactor() : 1.0)
        + (hurrying ? Pars.moveRate * Pars.SPEED_INCREMENT_FACTOR : 0.0);
  }

  /**
   * Moves the agent along the current path.
   */
  public void keepWalking() {

    resetReach(); // as the segment might have changed level of crowdness
    // updateReach();
    // move along the current segment
    currentIndex += reach;

    // check to see if the progress has taken the current index beyond its goal
    // If so, proceed to the next edge
    if (currentIndex > endIndex) {
      final Coordinate currentPos = indexedSegment.extractPoint(endIndex);
      agent.updateAgentPosition(currentPos);
      double residualMove = currentIndex - endIndex;
      transitionToNextEdge(residualMove);
    } else {
      // just update the position!
      final Coordinate currentPos = indexedSegment.extractPoint(currentIndex);
      agent.updateAgentPosition(currentPos);
    }
    // updateAgentPosition already pushed the live position to the dashboard state store
  }

  /**
   * Transitions to the next edge in the {@code directedEdgesSequence}.
   *
   * @param residualMove The amount of distance the agent can still travel this step.
   */
  protected void transitionToNextEdge(double residualMove) {

    // update the counter for where the index on the directedEdgesSequence is
    indexOnSequence += 1;
    currentEdge.decrementAgentCount(); // Leave current edge

    // check to make sure the Agent has not reached the end of the
    // directedEdgesSequence already
    if (indexOnSequence >= directedEdgesSequence.size()) {
      agent.reachedDestination.set(true);
      agent.arriveAt(state.schedule.getSteps() - residualMove / metresPerStep());
      indexOnSequence -= 1; // make sure index is correct
      updateData();
      return;
    }

    // prepare to setup to the next edge
    DirectedEdge nextDirectedEdge = directedEdgesSequence.get(indexOnSequence);
    setupEdge(nextDirectedEdge);

    reach = residualMove;
    currentIndex += reach;

    // check to see if the progress has taken the current index beyond its goal
    // given the direction of movement. If so, proceed to the next edge
    if (currentIndex > endIndex) {
      residualMove = currentIndex - endIndex;
      transitionToNextEdge(residualMove);
    }
  }

  /**
   * Adds an indexed segment to the indexed edge cache.
   *
   * @param edge The edge to add to the indexed edge cache.
   */
  protected void addIndexedSegment(EdgeGraph edge) {

    LineString line = edge.getLine();
    double distanceToStart = line.getStartPoint().distance(agent.getLocation().geometry);
    double distanceToEnd = line.getEndPoint().distance(agent.getLocation().geometry);

    if (distanceToEnd < distanceToStart) {
      line = line.reverse();
    }

    final LineString finalLine = line;
    PedSimCity.indexedEdgeCache.put(currentDirectedEdge, new LengthIndexedLine(finalLine));
  }

  /**
   * Resets the agent's movement reach to the base move rate, scaled by the agent's individual
   * speed factor (1.0 unless a module assigns one).
   */
  protected void resetReach() {
    stepShare = nextStepShare;
    nextStepShare = 1.0;
    hurrying = false;
    reach = stepShare * metresPerStep();
  }

  /**
   * Increases the agent's movement reach based on the speed factor for night time.
   */
  protected void increaseReach() {
    hurrying = true;
    reach = stepShare * metresPerStep();
  }

  /**
   * Updates the counts for the current edge the agent is walking on.
   */
  protected void updateCounts() {
    edgesWalkedSoFar.add(currentDirectedEdge);
    scenariosAtEntry.add(agent.getSimulationScenario());
    currentEdge.incrementAgentCount();
    agent.metersWalkedTot += currentEdge.getLength();
    agent.metersWalkedDay += currentEdge.getLength();
  }

  /**
   * Updates the data related to the agent's route to derive pedestrian volumes.
   */
  public void updateData() {
    agent.getRoute().resetRoute(new ArrayList<>(edgesWalkedSoFar));
    // The route now holds what was walked, not what was planned. Recording it here is what lets a
    // day tell the two apart: a leg still under way when the day ends never reaches this line.
    state.trace().recordWalkedRoute(agent.getRoute().getLength());
    // What was walked against how much of it was distinct: a leg that rejoins its own streets
    // reports more traversals than edges. Taken here because this is the only place holding the
    // full list; the route has already been reduced to it above.
    state
        .trace()
        .recordWalkedEdges(edgesWalkedSoFar.size(), new HashSet<>(edgesWalkedSoFar).size());
    state.flowHandler.updateFlowsData(
        agent, agent.getRoute(), agent.getAgentScenario(), scenariosAtEntry);
    agent
        .getState()
        .tripRecorder
        .recordTrip(
            agent, agent.tripStartStep, agent.moment(), edgesWalkedSoFar, agent.isVulnerable());
  }

  /**
   * Resets the path for the agent to follow a new sequence of directed edges.
   *
   * @param directedEdgesSequence The new sequence of directed edges.
   */
  protected void resetPath(List<DirectedEdge> directedEdgesSequence) {

    indexOnSequence = 0;
    this.directedEdgesSequence = directedEdgesSequence;

    // set up how to traverse this first link
    currentDirectedEdge = directedEdgesSequence.get(indexOnSequence);
    currentEdge = (EdgeGraph) currentDirectedEdge.getEdge();
    currentNode = (NodeGraph) currentDirectedEdge.getFromNode();
    edgesToAvoid.clear();
    agent.updateAgentPosition(currentNode.getCoordinate());
  }
}
