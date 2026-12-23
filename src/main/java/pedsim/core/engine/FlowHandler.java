package pedsim.core.engine;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.stream.Collectors;
import pedsim.core.agents.Agent;
import pedsim.core.cognition.cognitivemap.CognitiveMap;
import pedsim.core.cognition.cognitivemap.SharedCognitiveMap;
import pedsim.core.parameters.Pars;
import pedsim.core.utilities.RouteData;
import sim.graph.EdgeGraph;
import sim.graph.GraphUtils;
import sim.routing.Route;
import sim.util.geo.MasonGeometry;

/**
 * The FlowHandler class provides methods for updating various data related to agent movement and
 * route storing in the simulation.
 */
public class FlowHandler {

  public Map<Integer, Map<String, Integer>> volumesMap = new HashMap<>();

  /** The routes walked since the last export; emptied when the day is written out. */
  public List<RouteData> routesData = new ArrayList<>();

  public int job;

  Map<Integer, Map<String, Integer>> knownEdgesMap = new HashMap<>();
  Map<Integer, Map<String, Integer>> knownLandmarksMap = new HashMap<>();
  private final PedSimCity state;
  private final Enum<?>[] enumAgentScenarios;
  private final Enum<?>[] enumScenarios;
  protected String[] scenarios;
  Exporter exporter;

  public FlowHandler(int job, PedSimCity state, String appName) {
    this.job = job;
    this.state = state;
    this.enumAgentScenarios = getAgentScenarioValues();
    this.enumScenarios = getSimulationScenarioValues();

    if (enumAgentScenarios != null && enumScenarios != null) {
      scenarios =
          Arrays.stream(enumAgentScenarios)
              .flatMap(
                  agentScenario ->
                      Arrays.stream(enumScenarios)
                          .map(simScenario -> agentScenario + "_" + simScenario))
              .toArray(String[]::new);
    } else if (enumAgentScenarios != null) {
      scenarios = Arrays.stream(enumAgentScenarios).map(Enum::toString).toArray(String[]::new);
    } else if (enumScenarios != null) {
      scenarios = Arrays.stream(enumScenarios).map(Enum::toString).toArray(String[]::new);
    } else {
      scenarios = new String[0];
    }

    initializeEdgeVolumes();
    initializeCognitiveMapCollector();
    exporter = state.createExporter(this, appName);
  }

  public Enum<?>[] getAgentScenarioValues() {
    return state.scenarioConfig.getAgentScenarioValues();
  }

  public Enum<?>[] getSimulationScenarioValues() {
    return state.scenarioConfig.getSimulationScenarioValues();
  }

  /**
   * Initialises the edge volumes for the simulation. This method assigns initial volume values to
   * edges based on the selected route choice models or empirical agent groups. If the simulation is
   * not empirical, it initialises volumes based on the route choice models. If the simulation is
   * empirical-based, it initialises volumes based on empirical agent groups.
   */
  protected void initializeEdgeVolumes() {
    if (volumesMap.isEmpty()) {
      for (int edgeID : PedSimCity.edgesMap.keySet()) {
        volumesMap.put(edgeID, Arrays.stream(scenarios).collect(Collectors.toMap(s -> s, s -> 0)));
      }
    } else {
      volumesMap.values().forEach(m -> m.replaceAll((k, v) -> 0));
    }
  }

  private void initializeCognitiveMapCollector() {
    if (knownEdgesMap.isEmpty()) {
      for (Integer edgeID : PedSimCity.edgesMap.keySet()) {
        knownEdgesMap.put(
            edgeID, Arrays.stream(scenarios).collect(Collectors.toMap(s -> s, s -> 0)));
      }
    } else {
      knownEdgesMap.values().forEach(m -> m.replaceAll((k, v) -> 0));
    }

    if (knownLandmarksMap.isEmpty()) {
      for (Integer buildingID : PedSimCity.buildingsMap.keySet()) {
        knownLandmarksMap.put(
            buildingID, Arrays.stream(scenarios).collect(Collectors.toMap(s -> s, s -> 0)));
      }
    } else {
      knownLandmarksMap.values().forEach(m -> m.replaceAll((k, v) -> 0));
    }
  }

  /**
   * Counts a walked route into the edge volumes: each edge once, under the agent's scenario and the
   * simulation scenario in force when the agent entered that edge, so a trip spanning two hours
   * counts each street in the hour it was walked. A module that declares no simulation scenarios
   * has columns by agent type alone, and its volumes are counted by agent type alone.
   *
   * @param agent the agent that walked the route
   * @param route the edges walked, in order
   * @param agentScenarioValue the agent's scenario, or null
   * @param edgeScenarioValues the simulation scenario per edge of {@code route.edgesSequence}, index
   *     for index; the last one also labels the route record
   */
  public synchronized void updateFlowsData(
      Agent agent, Route route, Enum<?> agentScenarioValue, List<Enum<?>> edgeScenarioValues) {

    if (edgeScenarioValues.size() != route.edgesSequence.size()) {
      throw new IllegalArgumentException(
          edgeScenarioValues.size()
              + " scenarios for a route of "
              + route.edgesSequence.size()
              + " edges");
    }
    Enum<?> lastScenario =
        edgeScenarioValues.isEmpty() ? null : edgeScenarioValues.get(edgeScenarioValues.size() - 1);
    for (int i = 0; i < route.edgesSequence.size(); i++) {
      Enum<?> countedScenario = enumScenarios == null ? null : edgeScenarioValues.get(i);
      String attribute = attribute(agentScenarioValue, countedScenario);
      Map<String, Integer> edgeVolume =
          volumesMap.computeIfAbsent(route.edgesSequence.get(i).getID(), k -> new HashMap<>());
      edgeVolume.put(attribute, edgeVolume.getOrDefault(attribute, 0) + 1);
    }
    if (Pars.exportRoutes) {
      RouteData routeData =
          createRouteData(agent, route, attribute(agentScenarioValue, lastScenario));
      routeData.edgeIDsSequence = GraphUtils.getEdgeIDs(route.edgesSequence);
      routesData.add(routeData);
    }
  }

  /** The volume key for an agent scenario and a simulation scenario, either of which may be null. */
  private static String attribute(Enum<?> agentScenarioValue, Enum<?> scenarioValue) {
    return (agentScenarioValue != null && scenarioValue != null)
        ? agentScenarioValue.toString() + "_" + scenarioValue.toString()
        : (agentScenarioValue != null ? agentScenarioValue.toString() : "DEFAULT");
  }

  /**
   * Creates and initialises a new RouteData object for the given agent.
   *
   * @param agent The agent for which route data is created.
   * @return A RouteData object containing route information.
   */
  private RouteData createRouteData(Agent agent, Route route, String attribute) {
    RouteData routeData = new RouteData();
    routeData.origin = agent.originNode.getID();
    routeData.destination = agent.destinationNode.getID();
    routeData.lineGeometry = route.getLineString();
    routeData.scenario = attribute;
    return routeData;
  }

  /**
   * Updates the edge data on the basis of the passed agent's route and its edges sequence.
   *
   * @param scenarioValue The simulation scenario for which to update data.
   * @throws Exception if an error occurs during cognitive map processing.
   */
  public synchronized void updateCognitiveMapsData(Enum<?> scenarioValue) throws Exception {

    for (Agent agent : state.agentsList) {
      String agentScenarioValueStr =
          (agent.getAgentScenario() != null) ? agent.getAgentScenario().toString() : null;
      String attribute =
          (scenarioValue != null && agentScenarioValueStr != null)
              ? agentScenarioValueStr + "_" + scenarioValue.toString()
              : (agentScenarioValueStr != null ? agentScenarioValueStr : "DEFAULT");

      CognitiveMap cognitiveMap = agent.getCognitiveMap();
      if (!cognitiveMap.formed) {
        continue;
      }

      for (EdgeGraph edgeGraph : cognitiveMap.getEdgesInKnownNetwork()) {
        Map<String, Integer> edgeMap =
            knownEdgesMap.computeIfAbsent(edgeGraph.getID(), k -> new HashMap<>());
        edgeMap.put(attribute, edgeMap.getOrDefault(attribute, 0) + 1);
      }

      Set<Integer> buildings = cognitiveMap.getLocalLandmarksIDs();
      List<MasonGeometry> buildingGeoemetries =
          SharedCognitiveMap.getBuildings().getGeometriesFromIDs(buildings);

      for (MasonGeometry buildingGeometry : buildingGeoemetries) {
        int buildingID = buildingGeometry.getIntegerAttribute("buildingID");
        Map<String, Integer> buildingMap =
            knownLandmarksMap.computeIfAbsent(buildingID, k -> new HashMap<>());
        buildingMap.put(attribute, buildingMap.getOrDefault(attribute, 0) + 1);
      }
    }
  }

  /** Exact volume file written by this job's latest daily export. */
  public Path lastVolumesFile() {
    return exporter.lastVolumesFile == null ? null : Path.of(exporter.lastVolumesFile);
  }

  /**
   * Exports the flows data for the specified day.
   *
   * @param day The day for which the flow data should be exported.
   * @throws Exception if there is an error during the export process.
   */
  public void exportFlowsData(int day) throws Exception {
    exporter.savePedestrianVolumes(day, scenarios);
    if (Pars.exportRoutes) {
      exporter.saveRoutes(day);
    }
    initializeEdgeVolumes();
    clearRoutesData();
  }

  /**
   * Discards the routes collected so far. Called once the day holding them has been exported: each
   * route carries its geometry and its edge sequence, so a run that kept them all would grow its
   * heap with every simulated day.
   */
  public synchronized void clearRoutesData() {
    routesData.clear();
  }

  public void exportCognitiveMapsData(int day) throws Exception {

    exporter.saveCognitiveMapsData(day, scenarios);
    exporter.saveKnownLandmarksData(day, scenarios);
    initializeCognitiveMapCollector();
  }
}
