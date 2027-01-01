package pedsim.cityimage.agents;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import org.javatuples.Pair;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestInstance;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.locationtech.jts.planargraph.DirectedEdge;
import pedsim.cityimage.engine.CityImageEngine;
import pedsim.cityimage.engine.PedSimCityImage;
import pedsim.cityimage.parameters.TestPars;
import pedsim.cityimage.utilities.StringEnum.Scenario;
import pedsim.core.agents.Agent;
import pedsim.core.agents.AgentMovement;
import pedsim.core.cognition.cognitivemap.CognitiveMap;
import pedsim.core.cognition.metrics.Complexity;
import pedsim.core.engine.PedSimCity;
import pedsim.core.engine.ScenarioConfig;
import pedsim.core.parameters.Pars;
import pedsim.core.parameters.RouteChoicePars;
import pedsim.core.routing.elements.GlobalLandmarkNavigation;
import pedsim.core.routing.elements.LandmarkNavigation;
import pedsim.core.routing.elements.RegionBasedNavigation;
import pedsim.core.routing.elements.RegionLandmarkNavigation;
import sim.graph.Building;
import sim.graph.EdgeGraph;
import sim.graph.NodeGraph;
import sim.routing.Route;

/**
 * What a route-choice model does on a real city, which no unit test on the model objects can say.
 *
 * <p>The defect these exist for is not a wrong answer but <b>a mechanism that runs without
 * effect</b>: a gate on a set that is permanently empty, a threshold that is never crossed, a
 * derived layer nothing fills. It has happened at least ten times in this repository — eight dark
 * gates on {@code agentKnown*} sets, {@code getWayfindingEasinessThreshold} returning 0 so no
 * on-route mark was ever inserted, {@code edgesWithinParks} with no writer — and every one of them
 * presented as a model that <i>had no effect</i> rather than a model that <i>never ran</i>. Nothing
 * in the fast suite can see the difference, because the difference is only visible against a graph.
 *
 * <p>Two checks, on one prepared city:
 *
 * <ul>
 *   <li><b>{@code ROAD_DISTANCE} is minimal.</b> With the perception error pinned to zero it is the
 *       true shortest path by construction, so any model that beats it is not routing the OD pair it
 *       was given. This is the check that makes a silent substitution impossible to miss.
 *   <li><b>A scenario that names an element differs from its sibling.</b> Two scenarios that agree
 *       on every OD pair are one code path wearing two names, which is exactly how region
 *       navigation, barrier sub-goals and on-route marks each spent months inert.
 * </ul>
 *
 * <p><b>{@code --perceptionErrorSD=0} is the whole point of the fixture.</b> At the default 0.10
 * every edge cost in every model carries a random multiplier, which produces roughly 0.43 edge
 * overlap between two runs of a model and <i>itself</i>; two claims were made and retracted on 15
 * September 2026 because that noise was read as signal. Pinned, a difference is the model.
 *
 * <p>Tagged {@code slow} — it imports and prepares a whole city — so {@code mvn test} does not run
 * it. Run it with {@code mvn test -Dgroups=slow}.
 */
@Tag("slow")
@TestInstance(TestInstance.Lifecycle.PER_CLASS)
class RouteChoiceOnACityTest {

  /**
   * The smallest bundled city that satisfies the one-city-one-folder rule and carries everything the
   * scenarios need: barriers, and 6,867 buildings with
   * {@code lScore_sc} / {@code gScore_sc} plus 36,732 sight lines for the landmark models.
   * {@code Torino_centre} is smaller but its files are prefixed {@code TorinoCentre_}, which
   * {@code --cityName} cannot address.
   */
  private static final String CITY = "Muenster";

  /**
   * Enough OD pairs that "these two models never differ" is a statement about the models and not
   * about a lucky draw, and few enough that the whole class routes in seconds once the city is up.
   */
  private static final int OD_PAIRS = 40;

  /**
   * Metres of slack when comparing two route lengths. Floating-point summation over a few hundred
   * edges, not a modelling allowance: a model that genuinely beats the shortest path beats it by
   * much more than this.
   */
  private static final double LENGTH_TOLERANCE_M = 1e-6;

  /**
   * How many element-versus-sibling pairs {@value #CITY} can actually exercise, asserted rather than
   * discovered, so that a city quietly losing a layer turns this test red instead of green. It is
   * five: region and barrier navigation, in both their distance and angular forms, plus the two
   * combined.
   *
   * <p>Nine: region and barrier navigation in both their distance and angular forms, the two
   * combined, and the four landmark pairs. Muenster carries all of it - {@code lScore_sc},
   * {@code gScore_sc} and 36,732 sight lines on 6,867 buildings - so the landmark models are covered
   * too, which matters more than the rest: the on-route mark that no version of this code had ever
   * inserted lived there, and it stayed hidden for months because three differently-configured
   * landmark models agreeing to four decimal places was read as agreement rather than as absence.
   */
  private static final int ELEMENT_PAIRS_THIS_CITY_SUPPORTS = 9;

  private static PedSimCityImage city;
  private static Map<Scenario, CityImageAgent> agents;
  private static List<Pair<NodeGraph, NodeGraph>> odPairs;

  @BeforeAll
  void prepareCity() throws Exception {
    Pars.cityName = CITY;
    Pars.jobs = 1;
    Pars.exportHtmlDashboard = false;
    // The control this whole class depends on: every edge cost is then exactly its length.
    RouteChoicePars.perceptionErrorSD = 0.0;

    // "Testing Specific Route Choice Models" is the only design whose importer reads everything.
    // CityImageImport.importFiles() decides what the city IS from the design: the landmarks design
    // skips barriers, and the subdivisions design skips buildings AND sight lines - so running the
    // full scenario list under that design gives the landmark models no landmarks and they fall
    // back silently, which is the very defect this class exists to catch, staged by the test
    // itself.
    TestPars.stringMode = "Testing Specific Route Choice Models";
    TestPars.defineMode();
    // defineMode applies the design's own figures; a test wants its own.
    TestPars.numberTripsPerAgent = OD_PAIRS;
    TestPars.scenarios = Scenario.values();
    Pars.numAgents = TestPars.scenarios.length;
    Pars.jobs = 1;

    ScenarioConfig config = new ScenarioConfig(Scenario.values(), null);
    PreparedCity engine = new PreparedCity(config);
    engine.runJobs(config, false);

    city = engine.city;
    assertNotNull(city, "the city-image engine never reached its diagnostic hook");

    agents = new EnumMap<>(Scenario.class);
    for (Agent agent : city.getAgentsList()) {
      if (agent instanceof CityImageAgent cityImageAgent
          && cityImageAgent.getAgentScenario() instanceof Scenario scenario) {
        agents.put(scenario, cityImageAgent);
      }
    }
    assertFalse(agents.isEmpty(), "no city-image agents were built");

    odPairs = new ArrayList<>(agents.values().iterator().next().OD);
    assertFalse(odPairs.isEmpty(), "no OD pairs were generated");
  }

  /**
   * On identical OD pairs, is the distance baseline the shortest route?
   *
   * <p>If another model beats it, the baseline is not minimising distance and nothing else in a
   * comparison against it can be trusted. This is the one check that catches a model silently
   * serving something other than the route it was asked for — including the case the angular
   * fallback used to produce, where a model returned a shortest path under its own name.
   */
  @Test
  void roadDistanceIsMinimalOnEveryOdPair() {
    CityImageAgent baseline = agents.get(Scenario.ROAD_DISTANCE);
    assertNotNull(baseline, "ROAD_DISTANCE did not run");

    List<String> offences = new ArrayList<>();
    for (int trip = 0; trip < odPairs.size(); trip++) {
      double shortest = routeLength(baseline, trip);
      if (shortest <= 0.0) {
        continue; // an OD pair the baseline itself cannot route says nothing about the others
      }
      for (Map.Entry<Scenario, CityImageAgent> entry : agents.entrySet()) {
        if (entry.getKey() == Scenario.ROAD_DISTANCE) {
          continue;
        }
        double length = routeLength(entry.getValue(), trip);
        if (length > 0.0 && length < shortest - LENGTH_TOLERANCE_M) {
          offences.add(
              String.format(
                  "OD %d: %s routed %.1f m against ROAD_DISTANCE's %.1f m",
                  trip, entry.getKey(), length, shortest));
        }
      }
    }
    assertTrue(
        offences.isEmpty(),
        () ->
            "ROAD_DISTANCE is not minimal, so it is not the shortest path and no comparison "
                + "against it means anything:\n  "
                + String.join("\n  ", offences));
  }

  /**
   * A scenario that names a city-image element has to route differently from the scenario that does
   * not name it, on at least one OD pair out of {@value #OD_PAIRS}.
   *
   * <p>Byte-identical siblings are what the September 2026 audit kept finding, and the tell was
   * always read as agreement rather than as absence — three differently-configured landmark models
   * scoring 1.0740 to four decimal places on 255 ODs were not agreeing, they were one code path.
   *
   * <p>A pair whose data this city does not carry is skipped and named in the failure message, so
   * the test cannot pass by silently comparing nothing.
   */
  @Test
  void eachElementScenarioDiffersFromItsSibling() {
    Map<Scenario, Scenario> siblings = new LinkedHashMap<>();
    siblings.put(Scenario.REGION_DISTANCE, Scenario.ROAD_DISTANCE);
    siblings.put(Scenario.REGION_ANGULAR, Scenario.ANGULAR_CHANGE);
    siblings.put(Scenario.BARRIER_DISTANCE, Scenario.ROAD_DISTANCE);
    siblings.put(Scenario.BARRIER_ANGULAR, Scenario.ANGULAR_CHANGE);
    siblings.put(Scenario.REGION_BARRIER_DISTANCE, Scenario.REGION_DISTANCE);
    siblings.put(Scenario.LANDMARKS_DISTANCE, Scenario.ROAD_DISTANCE);
    siblings.put(Scenario.LOCAL_LANDMARKS_DISTANCE, Scenario.LANDMARKS_DISTANCE);
    siblings.put(Scenario.DISTANT_LANDMARKS_DISTANCE, Scenario.LANDMARKS_DISTANCE);
    siblings.put(Scenario.DISTANT_LANDMARKS, Scenario.DISTANT_LANDMARKS_DISTANCE);

    List<String> identical = new ArrayList<>();
    List<String> compared = new ArrayList<>();
    List<String> skipped = new ArrayList<>();

    for (Map.Entry<Scenario, Scenario> entry : siblings.entrySet()) {
      Scenario element = entry.getKey();
      Scenario sibling = entry.getValue();
      String missing = whatThisCityLacksFor(element);
      if (missing != null) {
        skipped.add(element + " (" + missing + ")");
        continue;
      }
      CityImageAgent with = agents.get(element);
      CityImageAgent without = agents.get(sibling);
      if (with == null || without == null) {
        skipped.add(element + " (scenario did not run)");
        continue;
      }
      compared.add(element + " vs " + sibling);
      if (!differsOnAnyOdPair(with, without)) {
        identical.add(element + " is byte-identical to " + sibling + " on every OD pair");
      }
    }

    assertTrue(
        compared.size() >= ELEMENT_PAIRS_THIS_CITY_SUPPORTS,
        () ->
            "expected at least "
                + ELEMENT_PAIRS_THIS_CITY_SUPPORTS
                + " element scenarios to be exercisable on "
                + CITY
                + " but only "
                + compared.size()
                + " were, so this test now checks less than it used to. Either a data layer "
                + "stopped loading or a scenario stopped running. Compared: "
                + compared
                + "; skipped: "
                + skipped);
    assertTrue(
        identical.isEmpty(),
        () ->
            "a scenario that names an element routed exactly like the one that does not, which "
                + "means the element never reached the route:\n  "
                + String.join("\n  ", identical)
                + "\n(compared: "
                + compared
                + "; skipped for missing data: "
                + skipped
                + ")");
  }

  /**
   * With no landmark in sight anywhere, {@code DISTANT_LANDMARKS} has nothing to choose by but the
   * metres, so its route is as long as the shortest one. A cost that counts segments instead, or
   * favours long ones, gives a longer route here.
   */
  @Test
  void distantLandmarksIsTheShortestPathWhenNoneIsInSight() {
    CityImageAgent baseline = agents.get(Scenario.ROAD_DISTANCE);
    CityImageAgent landmarks = agents.get(Scenario.DISTANT_LANDMARKS);
    Map<NodeGraph, List<Building>> inSight = new LinkedHashMap<>();
    for (NodeGraph node : PedSimCity.nodesMap.values()) {
      inSight.put(node, new ArrayList<>(node.visibleBuildings3d));
    }
    assertTrue(
        inSight.values().stream().anyMatch(buildings -> !buildings.isEmpty()),
        "no junction sees a landmark, so hiding them tests nothing");

    try {
      inSight.keySet().forEach(node -> node.visibleBuildings3d.clear());
      for (int trip = 0; trip < odPairs.size(); trip++) {
        assertEquals(
            routeLength(baseline, trip),
            routeLength(landmarks, trip),
            LENGTH_TOLERANCE_M,
            "OD " + trip + ": not the shortest route, with no landmark in sight");
      }
    } finally {
      inSight.forEach((node, buildings) -> node.visibleBuildings3d.addAll(buildings));
    }
  }

  /** At strength 0 landmarks in sight change nothing; at a high one some route is longer than at 1. */
  @Test
  void theStrengthOfDistantLandmarksRunsFromTheShortestPathUp() {
    CityImageAgent baseline = agents.get(Scenario.ROAD_DISTANCE);
    CityImageAgent landmarks = agents.get(Scenario.DISTANT_LANDMARKS);
    double strength = RouteChoicePars.distantLandmarksStrength;
    double atDefault = 0.0;
    double atHigh = 0.0;
    try {
      for (int trip = 0; trip < odPairs.size(); trip++) {
        RouteChoicePars.distantLandmarksStrength = 0.0;
        assertEquals(routeLength(baseline, trip), routeLength(landmarks, trip), LENGTH_TOLERANCE_M);
        RouteChoicePars.distantLandmarksStrength = strength;
        atDefault += routeLength(landmarks, trip);
        RouteChoicePars.distantLandmarksStrength = 4.0 * strength;
        atHigh += routeLength(landmarks, trip);
      }
    } finally {
      RouteChoicePars.distantLandmarksStrength = strength;
    }
    assertTrue(atHigh > atDefault, "routes as long at strength 4 as at 1: it reaches no route");
  }

  /**
   * The on-route marks are in the sequence the route passes through, in the order they were chosen,
   * and each of them once: also for an agent who looks for marks until there are no more.
   */
  @ParameterizedTest
  @ValueSource(doubles = {0.0, 1.0})
  void theMarksBetweenOriginAndDestinationAreInTheSequence(double threshold) {
    CityImageAgent agent = agents.get(Scenario.LOCAL_LANDMARKS_DISTANCE);
    double ofTheModel = RouteChoicePars.wayfindingEasinessThresholdCommunity;
    int marks = 0;
    try {
      RouteChoicePars.wayfindingEasinessThresholdCommunity = Math.max(threshold, ofTheModel);
      for (Pair<NodeGraph, NodeGraph> od : odPairs) {
        LandmarkNavigation navigation =
            new GlobalLandmarkNavigation(od.getValue0(), od.getValue1(), agent);
        List<NodeGraph> sequence = navigation.computeSequence();
        List<NodeGraph> expected = new ArrayList<>(navigation.getOnRouteMarks());
        marks += expected.size();
        assertEquals(expected.size(), new HashSet<>(expected).size(), "a mark was chosen twice");
        expected.add(0, od.getValue0());
        expected.add(od.getValue1());
        assertEquals(expected, sequence);
      }
    } finally {
      RouteChoicePars.wayfindingEasinessThresholdCommunity = ofTheModel;
    }
    assertTrue(marks > 0, "no route has a mark, so this tests nothing");
  }

  /** An agent who knows one junction only keeps it as a mark, although there are no others. */
  @Test
  void aMarkIsKeptWhenTheAgentKnowsNoOtherJunctionAhead() throws Exception {
    CityImageAgent agent = agents.get(Scenario.LOCAL_LANDMARKS_DISTANCE);
    Field known = CognitiveMap.class.getDeclaredField("agentKnownNodes");
    known.setAccessible(true);
    Object before = known.get(agent.getCognitiveMap());
    double ofTheModel = RouteChoicePars.wayfindingEasinessThresholdCommunity;
    int kept = 0;
    try {
      RouteChoicePars.wayfindingEasinessThresholdCommunity = 1.0;
      for (Pair<NodeGraph, NodeGraph> od : odPairs) {
        known.set(agent.getCognitiveMap(), new HashSet<Integer>());
        LandmarkNavigation everywhere =
            new GlobalLandmarkNavigation(od.getValue0(), od.getValue1(), agent);
        everywhere.computeSequence();
        if (everywhere.getOnRouteMarks().isEmpty()) {
          continue;
        }
        NodeGraph only = everywhere.getOnRouteMarks().get(0);
        known.set(agent.getCognitiveMap(), new HashSet<>(List.of(only.getID())));
        LandmarkNavigation navigation =
            new GlobalLandmarkNavigation(od.getValue0(), od.getValue1(), agent);
        List<NodeGraph> sequence = navigation.computeSequence();
        if (!navigation.getOnRouteMarks().isEmpty()) {
          kept++;
          assertEquals(List.of(od.getValue0(), only, od.getValue1()), sequence);
        }
      }
    } finally {
      known.set(agent.getCognitiveMap(), before);
      RouteChoicePars.wayfindingEasinessThresholdCommunity = ofTheModel;
    }
    assertTrue(kept > 0, "the junction known is never a mark, so this tests nothing");
  }

  /**
   * With regions, the marks are between the gateways of the region they are in. A mark is followed
   * by another only when the way to the exit of the region, from the mark, is still not easy.
   */
  @Test
  void theMarksWithinARegionAreInTheSequence() {
    CityImageAgent agent = agents.get(Scenario.LOCAL_LANDMARKS_DISTANCE);
    Complexity complexity = new Complexity();
    int marks = 0;
    int followed = 0;
    for (Pair<NodeGraph, NodeGraph> od : odPairs) {
      NodeGraph origin = od.getValue0();
      NodeGraph destination = od.getValue1();
      if (origin.getRegionID() == destination.getRegionID()) {
        continue;
      }
      List<NodeGraph> gateways =
          new RegionBasedNavigation(origin, destination, agent).computeSequence();
      LandmarkNavigation navigation =
          new RegionLandmarkNavigation(origin, destination, agent, gateways);
      List<NodeGraph> sequence = navigation.computeSequence();
      List<NodeGraph> chosen = navigation.getOnRouteMarks();
      marks += chosen.size();
      assertTrue(sequence.containsAll(chosen), "a mark is not in the sequence");

      for (int i = 0; i < sequence.size() - 1; i++) {
        NodeGraph mark = sequence.get(i);
        if (!chosen.contains(mark) || !chosen.contains(sequence.get(i + 1))) {
          continue;
        }
        int exit = i + 1;
        while (chosen.contains(sequence.get(exit))) {
          exit++;
        }
        followed++;
        double easiness =
            complexity.wayfindingEasinessRegion(
                mark, sequence.get(exit), origin, destination, agent);
        assertTrue(
            easiness < RouteChoicePars.wayfindingEasinessThresholdRegionsCommunity,
            "the agent looked for another mark although the way was easy: " + easiness);
      }
    }
    assertTrue(marks > 0, "no region has a mark, so this tests nothing");
    assertTrue(followed > 0, "no mark is followed by another, so the easiness is not tested");
  }

  /** The street an agent is on counts it, from when the agent enters it to when it leaves it. */
  @Test
  void anAgentIsCountedOnTheStreetItWalksAlong() {
    CityImageAgent agent = agents.get(Scenario.ROAD_DISTANCE);
    List<DirectedEdge> route = new ArrayList<>(routeFor(agent, 0).directedEdgesSequence);
    EdgeGraph first = (EdgeGraph) route.get(0).getEdge();
    EdgeGraph last = (EdgeGraph) route.get(route.size() - 1).getEdge();
    assertFalse(city.crowdness.isCrowded(first));

    AtomicBoolean arrived = new AtomicBoolean(false);
    AgentMovement movement =
        new AgentMovement(agent) {
          @Override
          public void updateData() {
            arrived.set(true);
          }
        };
    movement.initialisePath(agent.getRoute());
    assertTrue(city.crowdness.isCrowded(first), "the agent is not counted on its first street");
    for (int step = 0; step < 100_000 && !arrived.get(); step++) {
      movement.keepWalking();
    }
    assertTrue(arrived.get(), "the agent never arrived");
    assertFalse(city.crowdness.isCrowded(first), "the agent is still counted on its first street");
    assertFalse(city.crowdness.isCrowded(last), "the agent is still counted on its last street");
  }

  /** Why this city cannot exercise a scenario, or null when it can. */
  private static String whatThisCityLacksFor(Scenario scenario) {
    String name = scenario.name();
    if (name.contains("REGION") && PedSimCity.regionsMap.size() < 2) {
      return "fewer than two regions";
    }
    if (name.contains("BARRIER") && PedSimCity.barriersMap.isEmpty()) {
      return "no barriers";
    }
    if (name.contains("LANDMARK") && !PedSimCity.landmarksLoaded) {
      // Either the city has no lScore_sc/gScore_sc on its buildings, or - far more likely - the
      // running test design did not load them. See CityImageImport.importFiles().
      return "no landmark scores loaded";
    }
    return null;
  }

  private static boolean differsOnAnyOdPair(CityImageAgent one, CityImageAgent other) {
    for (int trip = 0; trip < odPairs.size(); trip++) {
      if (!edgeIds(one, trip).equals(edgeIds(other, trip))) {
        return true;
      }
    }
    return false;
  }

  /** Routes {@code trip} with this agent's own model and returns the edges it used, in order. */
  private static List<Integer> edgeIds(CityImageAgent agent, int trip) {
    Route route = routeFor(agent, trip);
    List<Integer> ids = new ArrayList<>();
    if (route == null || route.directedEdgesSequence == null) {
      return ids;
    }
    for (DirectedEdge directedEdge : route.directedEdgesSequence) {
      ids.add(((EdgeGraph) directedEdge.getEdge()).getID());
    }
    return ids;
  }

  private static double routeLength(CityImageAgent agent, int trip) {
    Route route = routeFor(agent, trip);
    return route == null ? 0.0 : route.getLength();
  }

  private static Route routeFor(CityImageAgent agent, int trip) {
    Pair<NodeGraph, NodeGraph> od = agent.OD.get(trip);
    agent.originNode = od.getValue0();
    agent.destinationNode = od.getValue1();
    agent.planRoute();
    return agent.getRoute();
  }

  /**
   * A city-image engine that stops after preparing the city.
   *
   * <p>Uses {@code runDiagnosticsInstead()}, the hook core already offers for work that needs the
   * prepared city and no simulated days. Preparing the city by hand instead would be a second,
   * drifting copy of the import-and-prepare sequence, and a test that prepares a city differently
   * from a run is testing a city no run produces.
   */
  private static final class PreparedCity extends CityImageEngine {

    private final ScenarioConfig config;
    private PedSimCityImage city;

    private PreparedCity(ScenarioConfig config) {
      super(PedSimCityImage::new);
      this.config = config;
    }

    @Override
    protected boolean runDiagnosticsInstead() {
      city = (PedSimCityImage) stateFactory.create(baseSeed, 0, config);
      city.start();
      return true;
    }
  }
}
