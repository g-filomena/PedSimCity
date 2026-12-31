package pedsim.core.engine;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.time.LocalDateTime;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.logging.Logger;
import pedsim.core.agents.Agent;
import pedsim.core.parameters.Pars;
import pedsim.core.parameters.TimePars;
import pedsim.core.utilities.LoggerUtil;

/**
 * Sends agents out to walk: the departures a day's travel demand says are due now.
 *
 * <p>There is one release mechanism, for every module: a count of departures. Each module states
 * how much travel its population makes as a number of departures per person per day, spread over the
 * day by {@link TravelDemand#departureShare}, and the metres fall out of where those people choose
 * to go. No distance is consulted here, and no budget is spent.
 */
public class AgentReleaseManager implements AutoCloseable {

  protected static final Logger logger = LoggerUtil.getLogger();
  protected LocalDateTime currentTime;

  /** Seeded from the model's seed and the day, so a release schedule is repeatable. */
  private final DepartureDraw draw;

  protected PedSimCity state;

  /**
   * Who goes out, when, and by what mode. Resolved once: the release manager is built per day, and
   * the demand object caches a departure profile that is itself rebuilt per day.
   */
  protected final TravelDemand demand;

  /** Measurement only: what the population has walked so far today, for the log. */
  protected double metersWalkedSoFarToday;

  private final int dayNumber;
  private String logFilePath;
  private PrintWriter logWriter = null;

  /**
   * Constructor for AgentReleaseManager.
   *
   * @param state     the PedSimCity instance representing the simulation state.
   * @param dayNumber the current simulated day number.
   */
  public AgentReleaseManager(PedSimCity state, int dayNumber) {
    this.state = state;
    this.demand = state.travelDemand();
    this.dayNumber = dayNumber;
    draw = new DepartureDraw(state.seed() * 7919L + dayNumber);
    resetMetersWalkedSoFar();
    state.trace().reset();
    metersWalkedSoFarToday = 0.0;
    initLogFile();
  }

  /**
   * Releases agents to start walking based on the calculated walking distances
   * for the day.
   *
   * @param steps the current simulation step count.
   */
  public void releaseAgents(double steps) {

    currentTime = TimePars.getTime(steps);

    // Module hook: a module may take over this release event entirely (e.g. paired releases for
    // an A/B experiment); the standard release is then skipped.
    int overrideReleased = demand.releaseAgentsOverride(steps, dayNumber);
    if (overrideReleased >= 0) {
      if (overrideReleased > 0) {
        logRelease(steps, overrideReleased);
      }
      return;
    }

    metersWalkedSoFarToday = computeMetersWalkedSoFar();

    // Scheduled departures first. People with somewhere they have to be are not a matter of
    // chance, and the unscheduled count below has already had their travel subtracted.
    int agentsReleased = releaseScheduled(steps);
    double departuresPerPerson = demand.unscheduledDeparturesPerPerson(currentTime);
    if (departuresPerPerson > 0.0) {
      agentsReleased += releaseByChance(steps, departuresPerPerson);
    }

    logRelease(steps, agentsReleased);

    if (currentTime.getMinute() == 0) {
      logWalkingAgents();
    }
  }

  /**
   * Sends out the agents whose scheduled departure falls in this release event.
   *
   * <p>No weighting, no budget, no filter: these agents are at home and it is time to go. Having a
   * job means going to it, so a commute is generated rather than drawn; what is left to chance is
   * the discretionary travel around it.
   *
   * @param steps the current simulation step count
   * @return the number of agents released
   */
  private int releaseScheduled(double steps) {
    int released = 0;
    int now = currentTime.getHour() * 60 + currentTime.getMinute();
    for (Agent agent : demand.scheduledDepartures(currentTime)) {
      int minutesAhead = Math.max(0, demand.scheduledMinute(agent, currentTime) - now);
      agent.leaveAt(steps + minutesAhead * TimePars.MINUTE_TO_STEPS);
      released++;
    }
    return released;
  }

  /**
   * Releases the agents that set off by chance in this release event.
   *
   * <p>The expected number is the population's daily departures spread over the day by the departure
   * share; {@link DepartureDraw} says who leaves and at what moment of the interval.
   *
   * <p>Nothing here consults a distance. How far these people walk is settled where they choose
   * where to go, and the day's metres are an outcome to be compared against
   * {@code metersPerDayPerPerson} rather than a budget arranged to match it.
   *
   * @param steps the current simulation step count
   * @param departuresPerPerson unscheduled departures one person makes on an average day
   * @return the number of agents released
   */
  private int releaseByChance(double steps, double departuresPerPerson) {
    double expected =
        Pars.numAgents
            * departuresPerPerson
            * demand.departureShare(currentTime)
            * demand.releaseBudgetMultiplier(currentTime);

    // Sorted by ID: the key set of a ConcurrentHashMap iterates in identity-hash order.
    List<Agent> atHome = new ArrayList<>(state.agentsAtHome);
    atHome.sort(Comparator.comparingInt(agent -> agent.agentID));
    int hour = currentTime.getHour();
    int[] agentIDs = new int[atHome.size()];
    double[] weights = new double[atHome.size()];
    for (int i = 0; i < agentIDs.length; i++) {
      agentIDs[i] = atHome.get(i).agentID;
      weights[i] = demand.releaseCandidateWeight(atHome.get(i), hour);
    }

    List<DepartureDraw.Departure> departures = draw.over(agentIDs, weights, expected);
    for (DepartureDraw.Departure departure : departures) {
      atHome
          .get(departure.index())
          .leaveAt(steps + departure.share() * TimePars.releaseAgentsEverySteps);
    }
    return departures.size();
  }

  /**
   * Logs how many agents are walking and how far the population has walked today.
   *
   * <p>Reported rather than compared: the day's metres are whatever the day's destinations turn out
   * to be, so there is no hourly expectation to print them against.
   */
  private void logWalkingAgents() {
    logger.info(
        String.format(
            "TIME: %02d:%02d | Agents walking: %d | KM walked today: %.1f",
            currentTime.getHour(),
            currentTime.getMinute(),
            state.agentsWalking.size(),
            metersWalkedSoFarToday / 1000));
  }

  /**
   * Computes the total meters walked by all agents in the simulation up to the
   * current time.
   *
   * @return the total meters walked by all agents.
   */
  private double computeMetersWalkedSoFar() {
    return state.agentsList.stream().mapToDouble(Agent::getMetersWalkedDay).sum();
  }

  /**
   * Resets the metersWalkedDay attribute for all agents in the simulation to
   * zero.
   */
  private void resetMetersWalkedSoFar() {
    state.agentsList.forEach(agent -> agent.metersWalkedDay = 0.0);
  }

  private void initLogFile() {
    try {
      File dir = new File("outputs");
      if (!dir.exists() && !dir.mkdirs()) {
        logger.warning("Could not create outputs directory for agent release log.");
        return;
      }

      logFilePath = "outputs/agent_release_day_" + dayNumber + ".csv";

      logWriter = new PrintWriter(new BufferedWriter(new FileWriter(logFilePath, false)));
      logWriter.println("step,datetime,agents_released");
      logWriter.flush();

      if (logWriter.checkError()) {
        logger.warning("Could not write agent release log header.");
      }

    } catch (IOException e) {
      logger.warning("Could not initialise agent release log file: " + e.getMessage());
    }
  }

  private void logRelease(double step, int agentsReleased) {
    if (logWriter == null) {
      return;
    }

    logWriter.printf("%f,%s,%d%n", step, currentTime, agentsReleased);

    logWriter.flush();

    if (logWriter.checkError()) {
      logger.warning("Could not write agent release log entry.");
    }
  }

  @Override
  public void close() {
    logger.info(
        String.format(
            "Day %d: planned %.0f m, walked %.0f m on completed legs "
                + "(%d route lengths unusable), revisit %.2fx (worst leg %.1fx), "
                + "%d band widenings, "
                + "%d fallbacks to any node, %d/%d angular routes served as shortest path; "
                + "%d landmark routes served as shortest path; "
                + "%d routes found only beyond the agent's known network (%d angular); "
                + "%d known networks left in pieces",
            dayNumber,
            state.trace().plannedRouteMeters(),
            state.trace().walkedRouteMeters(),
            state.trace().unusableRouteLengths(),
            state.trace().revisitFactor(),
            state.trace().worstLegRevisit(),
            state.trace().destinationWidenings(),
            state.trace().destinationFallbacks(),
            state.trace().angularFallbacks(),
            state.trace().angularAttempts(),
            state.trace().landmarkFallbacks(),
            state.trace().fullNetworkEscalations(),
            state.trace().fullNetworkEscalationsAngular(),
            pedsim.core.cognition.network.NetworkBuilder.leftInPieces()));
    logger.info("Day " + dayNumber + ": " + state.trace().mechanismSummary());
    String sideStreets = pedsim.core.cognition.network.NetworkBuilder.sideStreetSummary();
    if (!sideStreets.isEmpty()) {
      logger.info(sideStreets);
    }
    if (logWriter != null) {
      logWriter.flush();
      logWriter.close();
      logWriter = null;
    }
  }
}
