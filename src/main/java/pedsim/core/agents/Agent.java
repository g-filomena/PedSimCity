package pedsim.core.agents;

import ec.util.MersenneTwisterFast;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import org.javatuples.Pair;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.Point;
import pedsim.core.cognition.cognitivemap.CognitiveMap;
import pedsim.core.cognition.cognitivemap.SharedCognitiveMap;
import pedsim.core.engine.NetworkCircuity;
import pedsim.core.engine.PedSimCity;
import pedsim.core.parameters.Pars;
import pedsim.core.parameters.TimePars;
import pedsim.core.routing.RoutePlanner;
import pedsim.core.utilities.StringEnum.AgentStatus;
import sim.engine.SimState;
import sim.engine.Steppable;
import sim.engine.Stoppable;
import sim.graph.EdgeGraph;
import sim.graph.Graph;
import sim.graph.GraphUtils;
import sim.graph.NodeGraph;
import sim.graph.NodesLookup;
import sim.routing.Route;
import sim.util.geo.MasonGeometry;

/**
 * This class represents an agent in the pedestrian simulation. Agents move
 * along paths between origin and destination nodes.
 */
public class Agent implements Steppable {

  protected static final long serialVersionUID = 1L;

  // JTS geometry factories are thread-safe; one instance serves every position update.
  protected static final GeometryFactory GEOMETRY_FACTORY = new GeometryFactory();
  protected PedSimCity state;
  public Integer agentID;

  protected AgentStatus status;
  protected double timeAtDestination = Double.MAX_VALUE;

  /** {@link #legRole()} of a leg that is a journey made on foot. */
  public static final String WALK_LEG = "walk";

  /** Step at which an agent that is {@link AgentStatus#AWAY} reappears on the street. */
  protected double awayUntilStep = Double.MAX_VALUE;

  public NodeGraph originNode = null;
  public NodeGraph destinationNode = null;
  public List<Pair<NodeGraph, NodeGraph>> OD = new LinkedList<>();

  // in the community network
  public NodeGraph homeNode;
  public NodeGraph workNode;

  protected AgentProperties agentProperties;
  protected CognitiveMap cognitiveMap;

  protected Stoppable killAgent;
  public MasonGeometry currentLocation;
  protected final AtomicBoolean reachedDestination = new AtomicBoolean(false);

  protected Route route;
  protected NodeGraph lastDestination;

  /**
   * Per-agent RNG, seeded by {@link PedSimCity#nextAgentSeed()} from the model's seed and the
   * order in which this simulation built its agents.
   *
   * <p>One generator per agent rather than one shared: agents step concurrently, and a generator
   * drawn from several threads yields a different sequence for every interleaving. Seeding each
   * agent deterministically at construction keeps a run repeatable under concurrency, because an
   * agent's draws do not depend on what the other agents do.
   */
  protected MersenneTwisterFast random;

  /**
   * The generator route searches draw their perception error from; null when they draw from {@link
   * #random}, as they do for every agent but an A/B twin.
   */
  protected MersenneTwisterFast routeRandom;

  /** Seed for an agent built without a simulation; fixed, so even that path is repeatable. */
  private static final long DETACHED_AGENT_SEED = 0L;

  protected AgentMovement agentMovement;

  private int tripsDone = 0;
  public double metersWalkedTot = 0.0;
  public double metersWalkedDay = 0.0;
  public double tripStartStep = 0.0;

  /**
   * The moment up to which the agent's day is settled, in steps, with a fraction inside a step: when
   * it leaves, arrives, ends a stay or gets off a vehicle. A leg starts then, and its first move
   * makes up the difference with the step.
   */
  private double moment = 0.0;

  public List<Coordinate> spookLocations = new ArrayList<>();

  private Heuristics heuristics;

  /**
   * Constructor Function. Creates a new agent with the specified agent
   * properties.
   *
   * @param state the PedSimCity simulation state.
   */
  public Agent(PedSimCity state) {
    this(state, true);
  }

  public Agent() {
    random = new MersenneTwisterFast(DETACHED_AGENT_SEED);
  }

  public Agent(PedSimCity state, boolean registerSpatial) {
    this.state = state;
    // Before the cognitive map, which draws from it.
    random = new MersenneTwisterFast(state.nextAgentSeed());
    cognitiveMap = new CognitiveMap(this);
    initialiseAgentProperties();
    status = AgentStatus.WAITING;

    // Always initialize currentLocation to prevent NullPointerException
    currentLocation = new MasonGeometry(GEOMETRY_FACTORY.createPoint(new Coordinate(0, 0)));
    currentLocation.isMovable = true;

    if (registerSpatial) {
      placeAgent();
    }
  }

  protected void placeAgent() {
    currentLocation = new MasonGeometry(GEOMETRY_FACTORY.createPoint(new Coordinate(10, 10)));
    currentLocation.isMovable = true;
    if (homeNode != null) {
      updateAgentPosition(homeNode.getCoordinate());
    }
  }

  /**
   * Initialises the agent properties.
   */
  protected void initialiseAgentProperties() {
    agentProperties = new AgentProperties();
  }

  /**
   * This is called every tick by the scheduler. It moves the agent along the
   * path.
   *
   * @param state the simulation state.
   */
  @Override
  public void step(SimState state) {

    if (isWaiting()) {
      return;
    }
    if (isWalkingAlone() && destinationNode == null) {
      if (isDue()) {
        if (!cognitiveMap.formed) getCognitiveMap().formCognitiveMap();
        planTrip();
      }
    } else if (reachedDestination.get()) {
      handleReachedDestination();
    } else if (isAway()) {
      stepAway();
    } else if (isAtDestination() && stayEnds()) {
      goHome();
    } else if (isAtDestination()) {
      ;
    } else {
      agentMovement.keepWalking();
    }
  }

  /**
   * What the leg being walked is part of, for the trip record: {@link #WALK_LEG}, a journey made on
   * foot, unless a module names the walk to or from another mode.
   */
  public String legRole() {
    return WALK_LEG;
  }

  /** Whether the stay ends within the current step; if so, the agent's next leg starts there. */
  protected boolean stayEnds() {
    if (timeAtDestination >= state.schedule.getSteps() + 1) {
      return false;
    }
    moment = Math.max(moment, timeAtDestination);
    return true;
  }

  /**
   * The moment, in steps, at which the agent left, arrived, ended a stay or got off a vehicle,
   * whichever came last.
   */
  protected double moment() {
    return moment;
  }

  /** The walk ends at this moment, in steps. */
  void arriveAt(double step) {
    moment = step;
  }

  /** While away, waits for {@link #awayUntilStep} and then reappears. */
  protected void stepAway() {
    if (awayUntilStep < state.schedule.getSteps() + 1) {
      moment = awayUntilStep;
      awayUntilStep = Double.MAX_VALUE;
      returnFromAway();
    }
  }

  /**
   * Puts the agent back on the street after a stretch {@link AgentStatus#AWAY}. Core never sends an
   * agent away, so it has nothing to resume; a module that does answers here.
   */
  protected void returnFromAway() {
    status = AgentStatus.WAITING;
  }

  /**
   * Not synchronised: the lock would be on the agent itself, and MASON never steps one agent from
   * two threads, so it guarded nothing. It also read as though concurrent planning were a case the
   * model handled, which it is not - {@code NightAgent} had already dropped the modifier.
   */
  protected void planTrip() {
    defineOrigin();
    if (isGoingHome()) {
      destinationNode = homeNode;
    } else {
      defineOutboundDestination();
    }
    // safety check
    if (destinationNode.getID() == (originNode.getID())) {
      reachedDestination.set(true);
      return;
    }
    boolean walked =
        isWalkingAlone()
            ? walksLeg(originNode, destinationNode)
            : walksBack(originNode, destinationNode);
    if (!walked) {
      travelUnwalked();
      return;
    }
    reinitializeMovementPath();
  }

  /**
   * Whether the way home is walked. Core walks it: having walked out, an agent walks back, so the
   * return is part of the same journey rather than a mode decision of its own. A module whose
   * agents can go out by another mode answers for the way back.
   *
   * @param origin where the agent is
   * @param home its home
   * @return whether the agent walks home
   */
  protected boolean walksBack(NodeGraph origin, NodeGraph home) {
    return true;
  }

  /**
   * The leg just planned is not walked. Core leaves it off the street; a module that represents
   * another mode makes the leg by it here, walking whatever part of it is walked.
   */
  protected void travelUnwalked() {
    abandonUnwalkedLeg();
  }

  /**
   * Whether this leg is made on foot, asked once the destination is known and before any route
   * exists. Core walks everything - it models no other mode, so it has no grounds to refuse one -
   * and modules that carry a mode choice answer from the distance the leg turned out to be.
   *
   * @param origin where the leg starts
   * @param destination where it ends
   * @return whether the agent walks it
   */
  protected boolean walksLeg(NodeGraph origin, NodeGraph destination) {
    return true;
  }

  /**
   * The leg is made by some other mode, so the agent does not appear on the street: it stays where
   * it is and waits for its next release. The trip is not lost, it is simply not walked - which is
   * also why no pedestrian metres are produced for it, including the walk to and from a stop.
   */
  protected void abandonUnwalkedLeg() {
    originNode = null;
    destinationNode = null;
    status = AgentStatus.WAITING;
    updateAgentLists(false, true);
  }

  public void reinitializeMovementPath() {
    planRoute();
    spookLocations.clear();
    tripStartStep = moment;
    agentMovement = createMovement();
    agentMovement.initialisePath(getRoute());
    agentMovement.startAfter(moment - state.schedule.getSteps());
  }

  /**
   * Where an agent goes when it is not going home.
   *
   * <p>A bare agent has nothing it has to do, so it goes somewhere it knows. Subclasses that model
   * a reason to leave the house — a workplace to reach, an agenda to work through — decide here
   * whether this particular trip has one, and defer to this when it does not.
   */
  protected void defineOutboundDestination() {
    defineRandomDestination();
  }

  /**
   * Creates the movement handler for a new trip. Modules with specialised movement (e.g. the night
   * module's lighting-aware movement) override this so every trip — including chained trips planned
   * outside {@link #planTrip()} — uses the right handler.
   */
  protected AgentMovement createMovement() {
    return new AgentMovement(this);
  }

  /**
   * Walking-speed multiplier applied to the base move rate each step. Core agents all walk at the
   * average pedestrian speed; activity personas override this (e.g. slower retirees).
   */
  public double getSpeedFactor() {
    return 1.0;
  }

  /**
   * Sends the agent out at a moment that need not be the start of a step.
   *
   * @param step when it leaves, in steps, now or later
   */
  public void leaveAt(double step) {
    moment = step;
    startWalkingAlone();
  }

  /** Whether the agent sent out leaves within the current step rather than in a later one. */
  protected boolean isDue() {
    return moment < state.schedule.getSteps() + 1;
  }

  public void startWalkingAlone() {
    destinationNode = null;
    status = AgentStatus.WALKING_ALONE;
    updateAgentLists(true, false);
  }

  protected void defineOrigin() {

    if (isWalkingAlone()) {
      originNode = homeNode;
    } else if (isGoingHome()) {
      if (currentLocation.getGeometry().getCoordinate() != lastDestination.getCoordinate()) {
        currentLocation.geometry = lastDestination.getMasonGeometry().geometry;
      }
      originNode = lastDestination;
    }
  }

  /** Where the doubling search starts. A metre is below the spacing of any street network. */
  private static final double SEARCH_SEED_METRES = 1.0;

  /** Doublings before the search gives up; 24 of them exceed the diameter of any city. */
  private static final int MAX_SEARCH_DOUBLINGS = 24;

  /**
   * Number of candidates the search aims for before it stops widening.
   *
   * <p>Stopping at the first non-empty interval is not enough. On Torino's 31,401 nodes over
   * 208 km2 - 151 nodes/km2 - a +/-1 m interval at a 1,445 m radius holds about three nodes.
   * Distance would then be honoured almost exactly and nothing else would decide anything:
   * purpose-typed attraction, which the activity module is built on, would be choosing between
   * three nodes, and the radial-shell correction in {@link #selectWeightedDestination} would be
   * dividing every weight by one. Asking for thirty reaches roughly +/-11 m at that density -
   * still tight on distance, and enough of a choice set for attraction to mean something.
   */
  private static final int TARGET_DESTINATION_CANDIDATES = 30;

  /**
   * The nodes closest to a given distance from the origin, found by widening a search interval
   * around it until it holds enough candidates to choose between.
   *
   * <p>The interval has no fixed width, by design. A fixed fraction of the distance would need a
   * tolerance figure that nothing measures - how particular a person is about the length of the trip
   * they had in mind - and it would make the choice set wide where the network is dense and narrow
   * where it is sparse, which is the wrong way round. Doubling from a metre until the set is big
   * enough lets the network set the tolerance: a tight interval in a dense centre, a wider one in a
   * sparse periphery.
   *
   * @param network the graph to search
   * @param distance the straight-line radius to search around
   * @param restrictTo nodes the agent must already know, or null for no restriction
   * @return the best candidate set found; empty only when the graph offers nothing at all
   */
  protected List<NodeGraph> candidatesNearDistance(
      Graph network, double distance, Set<NodeGraph> restrictTo) {
    double tolerance = SEARCH_SEED_METRES;
    List<NodeGraph> widest = new ArrayList<>();
    for (int doublings = 0; doublings < MAX_SEARCH_DOUBLINGS; doublings++) {
      List<NodeGraph> candidates =
          NodesLookup.getNodesBetweenDistanceInterval(
              network, originNode, Math.max(0.0, distance - tolerance), distance + tolerance);
      if (restrictTo != null) {
        candidates.retainAll(restrictTo);
      }
      if (candidates.size() >= TARGET_DESTINATION_CANDIDATES) {
        state.trace().recordDestinationWidening(doublings);
        return candidates;
      }
      // Keep the widest set seen: if the graph never offers thirty, this is the answer.
      widest = candidates;
      tolerance *= 2.0;
    }
    state.trace().recordDestinationWidening(MAX_SEARCH_DOUBLINGS);
    return widest;
  }

  /**
   * Somewhere the agent knows, at about as far as it tends to walk.
   *
   * <p>The agent draws its own trip length, uniformly over
   * {@code [Pars.minRouteLength, Pars.maxRouteLength]}. Those are <i>walked</i> metres and the node
   * search works in straight lines, so the draw goes through
   * {@link NetworkCircuity#straightLineFor(double)} before the search.
   *
   * <p>Restricted to what the agent knows. A module that models location choice overrides this
   * entirely (see {@code ActivityAgent.chooseDestination}) and reaches here only with
   * {@code useDestinationChoice} off.
   */
  protected void defineRandomDestination() {

    Graph network = SharedCognitiveMap.getCommunityPrimalNetwork();
    Set<NodeGraph> knownNodes =
        new HashSet<>(
            GraphUtils.getNodesFromNodeIDs(
                getCognitiveMap().getAgentKnownNodes(), PedSimCity.nodesMap));

    double routeMetres =
        Pars.minRouteLength + random.nextDouble() * (Pars.maxRouteLength - Pars.minRouteLength);

    List<NodeGraph> candidates =
        candidatesNearDistance(network, NetworkCircuity.straightLineFor(routeMetres), knownNodes);
    if (candidates.isEmpty()) {
      state.trace().recordDestinationFallback();
      candidates = new ArrayList<>(network.getNodes());
    }

    destinationNode = selectWeightedDestination(candidates);
  }

  /**
   * Returns the POI-based selection weight for a candidate destination node.
   *
   * <p>Core agents have no destination data, so every node weighs 0.0 (uniform selection).
   * Modules override this to weight candidate nodes by their own attraction data.
   *
   * <p>There is deliberately no day/night argument: there is one attraction table per purpose, and
   * what changes after dark is which purposes are open, which
   * {@code pedsim.activity.agents.ActivityPurpose}'s opening windows already decide. A separate
   * table of night-time attractions would need a source none of the bundled data provides.
   *
   * @param node The candidate destination node.
   * @return The weight for that node (0.0 when no activity data is loaded).
   */
  protected double getPOIWeight(NodeGraph node) {
    return 0.0;
  }

  /**
   * Picks a destination from the candidates in the distance band.
   *
   * <p>Two things decide it, and they are not the same thing. The band says how far the trip should
   * be; the POI weights say what is worth walking to. Weighting by attraction alone conflates them,
   * because the candidates are not spread evenly over the band: they come from an annulus, so their
   * number grows with the radius, and a draw proportional to attraction inherits that growth. The
   * realised radius then sits above the drawn distance even when every weight is equal, and further
   * above it wherever the POIs happen to cluster.
   *
   * <p>So each candidate's weight is divided by the number of candidates sharing its radial shell.
   * This is the standard correction for a sampled choice set: divide by the probability the protocol
   * had of offering that alternative. Attraction still decides which node is chosen at a given
   * distance, and not the distance itself.
   *
   * @param candidates the nodes in the band
   * @return the chosen node, or null when there are none
   */
  protected NodeGraph selectWeightedDestination(List<NodeGraph> candidates) {
    if (candidates == null || candidates.isEmpty()) {
      return null;
    }

    double[] weights = new double[candidates.size()];
    double totalPoi = 0.0;
    for (int i = 0; i < candidates.size(); i++) {
      weights[i] = getPOIWeight(candidates.get(i));
      totalPoi += weights[i];
    }
    // No attraction data: every candidate is equally worth reaching, which is not the same as
    // every candidate being equally likely to be offered. The shell correction below still applies.
    if (totalPoi <= 0.0) {
      java.util.Arrays.fill(weights, 1.0);
    }

    applyShellCorrection(candidates, weights);

    double totalWeight = 0.0;
    for (double weight : weights) {
      totalWeight += weight;
    }
    if (totalWeight <= 0.0) {
      return candidates.get(random.nextInt(candidates.size()));
    }

    double draw = random.nextDouble() * totalWeight;
    double cumulative = 0.0;
    for (int i = 0; i < candidates.size(); i++) {
      cumulative += weights[i];
      if (draw <= cumulative) {
        return candidates.get(i);
      }
    }
    return candidates.get(candidates.size() - 1);
  }

  /** Number of radial shells the band is split into for the correction above. */
  private static final int RADIAL_SHELLS = 12;

  /**
   * Divides each weight by the number of candidates in the same radial shell, so that the choice
   * set's own geometry stops leaking into the chosen distance. Does nothing without an origin, or
   * when every candidate sits at the same radius.
   */
  private void applyShellCorrection(List<NodeGraph> candidates, double[] weights) {
    if (originNode == null) {
      return;
    }
    Coordinate origin = originNode.getCoordinate();
    double[] radii = new double[candidates.size()];
    double minRadius = Double.MAX_VALUE;
    double maxRadius = 0.0;
    for (int i = 0; i < candidates.size(); i++) {
      radii[i] = origin.distance(candidates.get(i).getCoordinate());
      minRadius = Math.min(minRadius, radii[i]);
      maxRadius = Math.max(maxRadius, radii[i]);
    }
    double span = maxRadius - minRadius;
    if (span <= 0.0) {
      return;
    }

    int[] shellCounts = new int[RADIAL_SHELLS];
    int[] shellOf = new int[candidates.size()];
    for (int i = 0; i < candidates.size(); i++) {
      int shell = (int) ((radii[i] - minRadius) / span * RADIAL_SHELLS);
      shellOf[i] = Math.min(shell, RADIAL_SHELLS - 1);
      shellCounts[shellOf[i]]++;
    }
    for (int i = 0; i < candidates.size(); i++) {
      weights[i] /= shellCounts[shellOf[i]];
    }
  }

  protected void handleReachedDestination() {

    reachedDestination.set(false);
    updateAgentPosition(destinationNode.getCoordinate());

    updateAgentLists(false, destinationNode == homeNode);
    originNode = null;
    lastDestination = destinationNode;
    destinationNode = null;
    switch (status) {
      case WALKING_ALONE:
        handleReachedSoloDestination();
        pedsim.core.engine.SimulationStateStore.getInstance().removeAgent(this.agentID);
        break;
      case GOING_HOME:
        handleReachedHome();
        break;
      default:
        break;
    }
  }

  /**
   * Moves the agent to the given coordinates.
   *
   * <p>The geometry is assigned directly: {@code VectorLayer.setGeometryLocation} queries and then
   * rebuilds the layer's entire quadtree on every call, which is O(agents) work per agent per step.
   * The layer's spatial index is instead refreshed once per step by the updater scheduled in
   * {@link pedsim.core.engine.PedSimCity#startMovingAgents()}.
   *
   * @param coordinate the coordinates.
   */
  public void updateAgentPosition(Coordinate coordinate) {
    Point newLocation = GEOMETRY_FACTORY.createPoint(coordinate);
    currentLocation.geometry = newLocation;
    pedsim.core.engine.SimulationStateStore.getInstance().updateAgent(this);
  }

  /**
   * Handles the agent's status when it reaches its solo destination.
   */
  protected void handleReachedSoloDestination() {
    status = AgentStatus.AT_DESTINATION;
    calculateTimeAtDestination(moment);
  }

  /**
   * Handles the agent's status when it reaches home.
   */
  protected void handleReachedHome() {
    status = AgentStatus.WAITING;
    pedsim.core.engine.SimulationStateStore.getInstance().removeAgent(this.agentID);
  }

  /**
   * How long the agent stays where it has just arrived.
   *
   * <p>Fifteen minutes to two hours, uniformly. The range is not sourced; it is what a stop looks
   * like when nothing is known about what the stop is for. Subclasses that know the purpose —
   * {@code ActivityAgent} has the persona's stay distributions — answer from that instead.
   *
   * @param steps when the agent arrived, in steps.
   */
  protected void calculateTimeAtDestination(double steps) {
    int randomMinutes = 15 + random.nextInt(106);
    timeAtDestination = (randomMinutes * TimePars.MINUTE_TO_STEPS) + steps;
  }

  /**
   * Sets the ordered OD list for agents that run a fixed sequence of trips.
   * Places the agent at the first origin without triggering a layer update.
   */
  public void setOD(List<Pair<NodeGraph, NodeGraph>> odPairs) {
    this.OD = new LinkedList<>(odPairs);
    if (!this.OD.isEmpty()) {
      this.originNode = this.OD.get(0).getValue0();
      placeAtOriginWithoutLayerUpdate();
    }
  }

  // Avoids a layer update before the first step (agent placed directly at origin
  // geometry).
  protected void placeAtOriginWithoutLayerUpdate() {
    if (originNode == null) {
      return;
    }
    this.currentLocation.geometry = GEOMETRY_FACTORY.createPoint(originNode.getCoordinate());
  }

  protected void selectNodesFromOD() {
    Pair<NodeGraph, NodeGraph> pair = OD.get(getTripsDone());
    originNode = pair.getValue0();
    destinationNode = pair.getValue1();
  }

  /**
   * The agent goes home after reaching its destination.
   */
  protected void goHome() {

    state.agentsWalking.add(this);
    status = AgentStatus.GOING_HOME;
    planTrip();
  }

  /**
   * Updates the agent's status in the agent lists.
   *
   * @param isWalking   indicates whether the agent is walking or not.
   * @param reachedHome indicates whether the agent has reached home.
   */
  public void updateAgentLists(boolean isWalking, boolean reachedHome) {

    state.agentsList.add(this);
    if (isWalking) {
      state.agentsWalking.add(this);
      state.agentsAtHome.remove(this);
    } else {
      if (reachedHome) {
        state.agentsAtHome.add(this);
      }
      state.agentsWalking.remove(this);
    }
  }

  /**
   * Plans the route for the agent.
   */
  protected void planRoute() {
    initialiseHeuristics(false);
    RoutePlanner planner = new RoutePlanner(originNode, destinationNode, this);
    initialiseRoute(planner.definePath());
  }

  /**
   * Builds this agent's route-choice heuristics <b>and stores them</b>, so that the routing code can
   * reach them through {@link #getHeuristics()}.
   *
   * <p>Every override of {@link #planRoute()} must call this. {@code Dijkstra} reads
   * {@link #getHeuristics()} unguarded when it evaluates a landmark-weighted cost, so an agent that
   * never stored its heuristics throws there and nowhere earlier.
   *
   * @param onlyDistanceMinimisation route by plain shortest path, sampling no model at all
   */
  protected void initialiseHeuristics(boolean onlyDistanceMinimisation) {
    heuristics = new Heuristics(this);
    configureHeuristics(heuristics);
    if (agentProperties == null) {
      return;
    }
    // An agent built with a model of its own keeps it; one without asks for a fresh model each
    // trip. Either way the working copy is rebuilt from a model here, so whatever the previous
    // trip's planners switched off is back on.
    RouteChoiceModel assigned = assignedRouteChoice();
    agentProperties.applyModel(
        assigned != null ? assigned : heuristics.defineHeuristic(onlyDistanceMinimisation));
  }

  /**
   * Gives this trip's {@link Heuristics} the agent's own route-choice activation, if it has one.
   *
   * <p>Core, activity and night agents have none, so they sample distance or angular minimisation.
   * A module whose agents have route-choice probabilities of their own overrides this and calls
   * {@link Heuristics#setActivation}.
   *
   * @param heuristics the heuristics built for this trip
   */
  protected void configureHeuristics(Heuristics heuristics) {}

  /**
   * The factor a street's cost is multiplied by when this agent plans a route. 1 for an agent whose
   * costs do not depend on what it has walked; a module whose agents prefer streets they know
   * overrides it.
   *
   * @param edge the street being priced
   * @return a positive multiplier
   */
  public double edgeCostFactor(EdgeGraph edge) {
    return 1.0;
  }

  /**
   * The factor this agent perceives a street's cost to be off by when it plans, in place of the
   * error drawn for it. The drawn error is independent at every relaxation of every search; an
   * agent whose estimate of a street should hold for the whole trip, or depend on how well it knows
   * the street, overrides this.
   *
   * @param edge the street being priced
   * @param drawn the error drawn for this relaxation
   * @return a positive multiplier of the street's cost
   */
  public double perceivedCostFactor(EdgeGraph edge, double drawn) {
    return drawn;
  }

  /**
   * Whether this agent plans over the whole network instead of confining the search to the streets
   * it knows. False for every agent; a module whose agents may plan through streets they have never
   * walked overrides it.
   */
  public boolean plansBeyondKnownNetwork() {
    return false;
  }

  /**
   * This agent's route choice, when it was decided before the agent started walking.
   *
   * <p>cityImage builds one agent per named scenario and empirical draws one per survey cluster:
   * that assignment <i>is</i> the experiment, so those agents answer here and never consult
   * {@link Heuristics}. Core, activity, night and learning agents return null and are given a
   * freshly sampled model for every trip.
   *
   * <p>A method to override rather than a field to set, so an agent that has a model states it in
   * one place - {@code CityImageAgent} already holds the scenario it was built with, and setting a
   * model derived from it would be the same fact written twice.
   *
   * @return the model to walk for this agent's whole life, or null to sample one per trip
   */
  protected RouteChoiceModel assignedRouteChoice() {
    return null;
  }

  /**
   * Sets the stoppable reference for the agent.
   *
   * @param a The stoppable reference.
   */
  public void setStoppable(Stoppable a) {
    this.killAgent = a;
  }

  /**
   * Removes the agent from the simulation.
   *
   */
  protected void removeAgent() {
    state.agentsList.remove(this);
    killAgent.stop();
    if (state.agentsList.isEmpty()) {
      // Nothing left to index, and while it stayed scheduled the schedule never emptied - which is
      // what kept the OD modules' `while (schedule.step(state))` running after every agent had
      // finished. See PedSimCity.stopSpatialIndexUpdater.
      state.stopSpatialIndexUpdater();
      state.finish();
    }
  }

  /**
   * Gets the geometry representing the agent's location.
   *
   * @return The geometry representing the agent's location.
   */
  public MasonGeometry getLocation() {
    return currentLocation;
  }

  /**
   * Gets the agent's properties.
   *
   * @return The agent's properties.
   */
  public AgentProperties getProperties() {
    return agentProperties;
  }

  /**
   * Gets the agent's cognitive map.
   *
   * @return The cognitive map.
   */
  public CognitiveMap getCognitiveMap() {
    return cognitiveMap;
  }

  public AgentStatus getStatus() {
    return status;
  }

  public void setStatus(AgentStatus status) {
    this.status = status;
  }

  /**
   * Checks if the agent is waiting.
   *
   * @return true if the agent is waiting, false otherwise.
   */
  protected boolean isWaiting() {
    return status.equals(AgentStatus.WAITING);
  }

  /**
   * Checks if the agent is walking alone.
   *
   * @return true if the agent is walking alone, false otherwise.
   */
  protected boolean isWalkingAlone() {
    return status.equals(AgentStatus.WALKING_ALONE);
  }

  /**
   * Checks if the agent is going home.
   *
   * @return true if the agent is going home, false otherwise.
   */
  protected boolean isGoingHome() {
    return status.equals(AgentStatus.GOING_HOME);
  }

  /**
   * Checks if the agent is at its destination.
   *
   * @return true if the agent is at its destination, false otherwise.
   */
  protected boolean isAtDestination() {
    return status.equals(AgentStatus.AT_DESTINATION);
  }

  /**
   * Checks if the agent is travelling by a mode the model does not simulate.
   *
   * @return true if the agent is away, false otherwise.
   */
  protected boolean isAway() {
    return status.equals(AgentStatus.AWAY);
  }

  /**
   * Gets the total distance the agent has walked.
   *
   * @return The total distance the agent has walked in kilometers.
   */
  public double getTotalMetersWalked() {
    return metersWalkedTot;
  }

  /**
   * Gets the distance the agent has walked in the current day.
   *
   * @return The distance walked by the agent today in kilometers.
   */
  public double getMetersWalkedDay() {
    return metersWalkedDay;
  }

  /**
   * Gets the simulation state of the agent.
   *
   * @return The PedSimCity simulation state.
   */
  public PedSimCity getState() {
    return state;
  }

  /**
   * The agent-type category this agent's volumes are tallied under. Plain agents have no sub-type,
   * so they fall under a single {@code DEFAULT} category (never null). Modules that group agents
   * (night = vulnerability, learning = learner, …) override this.
   */
  public Enum<?> getAgentScenario() {
    return pedsim.core.utilities.StringEnum.Default.DEFAULT;
  }

  /**
   * The simulation (time-context) scenario this agent's volumes are tallied under, or {@code null}
   * if the module has none. Activity overrides this to the hour of day; night to day/night.
   */
  public Enum<?> getSimulationScenario() {
    return null;
  }

  /**
   * Mean illuminance (lux) experienced on the just-completed trip, or {@code NaN} when the module
   * tracks no lighting. Modules that track lighting override this; recorded per trip by {@link
   * pedsim.core.engine.TripRouteRecorder}.
   */
  public double getTripMeanLux() {
    return Double.NaN;
  }

  public Heuristics getHeuristics() {
    return heuristics;
  }

  /**
   * @return the route
   */
  public Route getRoute() {
    return route;
  }

  /**
   * @param route the route to set
   */
  /**
   * Installs a freshly planned route and records the leg.
   *
   * <p><b>Assigning {@code route} directly instead skips the recording</b>, and a module that does
   * so walks normally while reporting no planned metres and writing no line to the per-leg trace.
   * Every planner goes through here - the base one, the night module's lighting-aware one, and the
   * chained legs of a trip chain, which call {@link #planRoute()} directly and so never reach
   * {@code reinitializeMovementPath()}.
   *
   * @param route the route this agent is about to walk
   */
  public void initialiseRoute(Route route) {
    this.route = route;
    if (route != null && state != null) {
      state.trace().recordPlannedRoute(this, route);
    }
  }

  /** This agent's seeded RNG. Collaborators must draw from it rather than from a global one. */
  public MersenneTwisterFast getRandom() {
    return random;
  }

  /** The generator this agent's route searches draw from: its own unless one is set apart. */
  public MersenneTwisterFast getRouteRandom() {
    return routeRandom != null ? routeRandom : random;
  }

  public void setHomeAndWorkplace(NodeGraph homeNode, NodeGraph workNode) {
    this.homeNode = homeNode;
    this.workNode = workNode;
  }

  /**
   * Gets the home node for the agent in the cognitive map.
   *
   * @return The home node for the agent.
   */
  /**
   * The places this agent's known space is built around.
   *
   * <p>The cognitive map's activity bone is the skeleton of the space someone knows: their anchors,
   * the regions around them, and the paths between. Core knows of two anchors, home and the
   * workplace, and that was long the literal shape of the code - which quietly assumed everyone has
   * a workplace. A retiree does not, and was left with a bone built around home alone: a known
   * world one neighbourhood wide, by accident rather than by decision.
   *
   * <p>Modules override this to say what anchors their people actually have. Whoever overrides it
   * should put home first: the connectivity paths are traced from the first anchor to the others.
   *
   * @return the anchors, never null and never containing null
   */
  public List<NodeGraph> cognitiveAnchors() {
    List<NodeGraph> anchors = new ArrayList<>(2);
    if (homeNode != null) {
      anchors.add(homeNode);
    }
    if (workNode != null) {
      anchors.add(workNode);
    }
    return anchors;
  }

  public NodeGraph getHome() {
    return homeNode;
  }

  public NodeGraph getWork() {
    return workNode;
  }

  /**
   * Whether this agent is vulnerable after dark. False for every agent core can build; the night
   * module carries the trait and overrides this. Recorded per trip by {@link
   * pedsim.core.engine.TripRouteRecorder}.
   *
   * @return whether the agent is vulnerable
   */
  public boolean isVulnerable() {
    return false;
  }

  public void setReachedDestination(boolean reached) {
    this.reachedDestination.set(reached);
  }

  /**
   * @param tripsDone the tripsDone to set
   */
  public void setTripsDone(int tripsDone) {
    this.tripsDone = tripsDone;
  }

  /**
   * @return the tripsDone
   */
  public int getTripsDone() {
    return tripsDone;
  }
}
