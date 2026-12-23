package pedsim.core.parameters;

import pedsim.core.utilities.StringEnum.AgentBarrierType;

/**
 * The parameters of route choice: how streets are perceived, landmarks and anchors, and the part
 * regions and barriers play.
 */
public class RouteChoicePars {

  public static boolean useGravityModel = true;
  public static double thresholdTurn = 45;

  // Default route-choice split used when NO empirical (cluster) data drives the agent: how often
  // agents minimise road distance (shortest path) vs angular change (least-turn / simplest path).
  public static double defaultProbabilityDistanceMinimisation = 0.5;
  public static double defaultProbabilityAngularMinimisation = 0.5;

  public static Integer[] cityCentreRegionsID = {};
  public static boolean includeTertiary = true;

  // Landmark Integration
  public static double distanceNodeLandmark = 50.0;
  public static double distanceAnchors = 2000;
  public static double threshold3dVisibility = 300;
  // Threshold Percentile to identify salient nodes
  public static double salientNodesPercentile = 0.90;

  // to speed-up, it can be higher; it can be lower for more prototypical
  public static int nrAnchors = 25;

  public static double globalLandmarkThresholdCommunity = 0.30;
  public static double localLandmarkThresholdCommunity = 0.35;
  // weight Global Landmarkness in combination with edge costs (road distance)
  public static double globalLandmarknessWeightDistanceCommunity = 0.85;
  // weight Global Landmarkness in combination with edge costs (angular change)
  public static double globalLandmarknessWeightAngularCommunity = 0.95;

  /**
   * How strongly {@code DISTANT_LANDMARKS} follows landmarks: a segment costs its length times
   * {@code (1 - globalLandmarkness)} to this power. At 0 it gives the shortest route; the higher it
   * is, the longer the detours to keep a landmark in sight. Not calibrated.
   */
  public static double distantLandmarksStrength = 1.0;

  // Wayfinding Easiness threshold
  public static double wayfindingEasinessThresholdCommunity = 0.95; // global navigation for local
  // landmark identification
  // within regions for local landmark identification
  public static double wayfindingEasinessThresholdRegionsCommunity = 0.85;

  // Region-based navigation Threshold - meters
  public static double regionNavActivationThreshold = 500;

  // Barrier perception of a model that navigates by barriers and states none of its own (see
  // RouteChoiceModel.BarrierPreferences.fromParameters). Survey-driven modules draw their own.

  /** Which barriers can become sub-goals. */
  public static AgentBarrierType barrierType = AgentBarrierType.ALL;

  /** Whether streets along parks and water cost {@link #naturalBarrierFactor} times their length. */
  public static boolean preferenceNaturalBarriers = true;

  /** Whether streets along roads and railways cost {@link #severingBarrierFactor} times theirs. */
  public static boolean aversionSeveringBarriers = true;

  /** Cost multiplier for a street along a park or water. */
  public static double naturalBarrierFactor = 0.70;

  /** Cost multiplier for a street along a road or railway. */
  public static double severingBarrierFactor = 1.30;

  /**
   * Standard deviation of the multiplier {@code Dijkstra.costPerceptionError} applies to every edge
   * cost, on every relaxation, in every model: an agent does not perceive a street's cost exactly.
   *
   * <p>It is behaviour, not noise to be switched off casually. But over a route it does not average
   * out enough to ignore - at 0.10 it produces roughly 0.20 volume divergence and 0.43 edge overlap
   * between two models whether or not those models differ - so <b>any comparison between
   * route-choice models must set it to 0 first</b>, or it reads the dice as the model.
   *
   * <p>At 0 the draw is degenerate and the multiplier is exactly 1.0, so {@code ROAD_DISTANCE} is
   * the true shortest path and is minimal on every OD pair by construction. That is the check that
   * makes a silent substitution impossible to miss: if another model beats it, the distance
   * baseline is not minimising distance and nothing else in the comparison can be trusted.
   *
   * <p>The draw is made either way, so the random stream is the same at any sigma and a run pinned
   * here stays comparable with one that is not in everything except the perception error.
   */
  public static double perceptionErrorSD = 0.10;
}
