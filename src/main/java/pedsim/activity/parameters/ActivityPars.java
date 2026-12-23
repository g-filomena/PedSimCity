package pedsim.activity.parameters;

/**
 * Parameters for the activity-based behavioural layer: persona mix, habitual destination choice,
 * daily agenda size, the seasonal-daylight model, the walk-share filter, weather and the
 * persona-conditioned release.
 *
 * <p>All values have sensible defaults so cities without the corresponding data degrade
 * gracefully; each can be overridden per run before {@code runJobs()}.
 */
public class ActivityPars {

  // --- Persona mix (fractions of the sampled agent population; should sum to 1.0) ---
  /**
   * Whether departures are timed by the agenda system rather than by the tuned diurnal curve in
   * {@code TimePars.computeTimeStepShare}.
   *
   * <p>On, the daily profile is a prediction built from mandatory start windows, opening hours and
   * persona preferences, things set outside this model, so it can be wrong, and being wrong is
   * informative. Off, the old curve is restored: useful for isolating the effect of this change,
   * not as a fallback when the prediction disappoints.
   */
  public static boolean useAgendaDepartureProfile = true;

  /**
   * Share of workers who walk to work, and of students who walk to their place of study.
   *
   * <p>Measured, not fitted, and <b>Turin-specific</b>: ISTAT, <i>Matrice del pendolarismo</i>,
   * 15th census (2011), restricted to residents of Torino (001/272) whose place of work or study is
   * in the same municipality - which is the only commute this model can represent. Of 233,399
   * intra-Turin work commutes, 16.3% are made on foot; of 121,512 study commutes, 38.0%. Derivation
   * and the full mode split in {@code COMMUTE_DISTANCE.md}.
   *
   * <p>These replace the national 12.0% / 27.9% (ISTAT 2017, <i>Spostamenti quotidiani</i>, Fig. 3),
   * which answered a broader question: every commute in Italy, including the half of Piedmont's that
   * leaves its own municipality and could never be walked.
   *
   * <p><b>These are now the check, not an input.</b> Nothing reads them to decide anything: the
   * per-agent decision is {@code ActivityAgent.decideCommuteMode}, a draw against the walk-share
   * curve at the agent's own home-work distance, and the population share that comes out is
   * logged against these two figures once per simulated day by
   * {@code ActivityTravelDemand.prepare}. They stopped being an input when the commute stopped
   * being a lottery: a share of the day's trips had to be told to the departure profile only
   * because the model could not generate the commutes it was certain to have.
   *
   * <p>Watch that log. The curve is English and pooled over all trip purposes, while these are
   * Italian and specific to commuting, and commutes are systematically less walked than
   * discretionary trips of the same length. A large gap is a statement about the curve, or about
   * where the model is putting workplaces, and not something to close by moving a number.
   *
   *
   * <p>National figures. Turin has a metro, four tram lines and above-average car ownership, so
   * the local value is plausibly lower still, but substituting a guess for a measurement would
   * give back exactly what these numbers were fetched to remove.
   */
  public static double walkShareCommuteWorker = 0.163;

  public static double walkShareCommuteStudent = 0.380;

  /**
   * Distance decay on workplace choice: a WORK-tagged node's attraction is divided by
   * {@code max(10, d)^this} when {@code RouteChoicePars.useGravityModel} is set.
   *
   * <p>Fitted together with {@link #workplaceMinDistanceMetres} and the commute curves. Set it too
   * high and workplaces concentrate just past the floor, at a distance nearly everyone walks, which
   * pushes the walked commute share far above what ISTAT measures.
   *
   * <p>What it has to reproduce is in {@code COMMUTE_DISTANCE.md}: the walked share above, and the
   * four-band distribution of walked commute lengths. The share and the shape are one target -
   * matching 16.3% by pushing workplaces far away while the walked commutes come out too long is
   * worse than the present state, not better.
   */
  public static double workplaceDistanceDecay = 1.0;

  /**
   * Distance (m) at which a <b>commute</b> is walked with probability 0.5, and the logit steepness.
   *
   * <p>Separate from {@link #walkShareHalfDistance}, the pooled DfT curve that answers the same
   * question for trips in general, and that separation is the finding. The pooled curve mixes every
   * trip purpose; a commute is not a discretionary trip and is walked far less at the same distance.
   * Holding one curve for both is what made the model walk 47% of work commutes where Turin walks
   * 16.3%, and no workplace distribution could repair it - the share and the length distribution
   * moved in opposite directions across the whole decay range.
   *
   * <p>Fitted, not invented: {@code CommuteCalibration} scores candidate curves against the ISTAT
   * commuting matrix for Torino (see {@code COMMUTE_DISTANCE.md}) - the 16.3% walked share and the
   * four-band length distribution, five targets for two parameters plus the decay. The optimum is
   * sharp: 800 m / 0.0015 at a decay of 1.0 reproduces 16.1% and 76.4 / 19.9 / 3.7 / 0.1 against
   * 16.3% and 76.2 / 19.0 / 3.4 / 1.3, and the misfit roughly quintuples one decay step either side.
   *
   * <p>Turin against England, at 800 m: 0.50 here, 0.78 on the NTS curve.
   */
  public static double walkShareCommuteHalfDistance = 800.0;

  public static double walkShareCommuteSteepness = 0.0015;

  /**
   * The same pair, for the journey to a place of study.
   *
   * <p>Separate from the work curve for the reason the work curve is separate from the general one:
   * purpose. A fourteen-year-old deciding how to get to school is not an adult deciding how to get
   * to work - no car of their own, a catchment rather than a labour market, sometimes a parent
   * walking them. ISTAT measures the two separately and they differ by more than a factor of two:
   * 38.0% of intra-Turin study commutes are walked against 16.3% of work commutes.
   *
   * <p>Fitted the same way and to the same five-target structure, on the study rows of the matrix:
   * with {@link #educationDistanceDecay} at 1.5, a curve of 1,200 m / 0.0019 gives 38.6% and
   * 87.7 / 11.3 / 1.0 / 0.0 against 38.0% and 87.5 / 11.1 / 0.9 / 0.5 - misfit 1.6.
   *
   * <p>The decay alone does not get there. At the work curve, the best education decay reproduces
   * the length distribution almost exactly and still walks only 29.8%, eight points short: students
   * walk further before giving up, which is a property of the curve and not of where schools are.
   */
  public static double walkShareStudentHalfDistance = 1200.0;

  public static double walkShareStudentSteepness = 0.0019;

  /**
   * Distance decay on the choice of a place of study, separate from
   * {@link #workplaceDistanceDecay}.
   *
   * <p>1.5 against work's 1.0: schools are more local than jobs, which is what a catchment means,
   * and ISTAT sees it directly - 87.5% of walked study trips are under fifteen minutes against
   * 76.2% of walked work trips. Sharing one decay between the two was never a decision, only the
   * same method called twice.
   */
  public static double educationDistanceDecay = 1.5;

  /**
   * Sweep the workplace decay against the ISTAT commuting matrix and exit, without simulating.
   * See {@code pedsim.activity.engine.CommuteCalibration}.
   */
  public static boolean calibrateCommute = false;

  /** Home locations drawn for that sweep. Cheap: no agents, no days, no routes. */
  public static int calibrationHomes = 20000;

  /**
   * Closest a workplace may be assigned, in metres.
   *
   * <p>No source. It exists because a {@code 1/d^2} decay with no floor gives the nearest tagged
   * node almost all the mass and everyone works next door. Stated in metres so that it is visibly a
   * number somebody chose, and calibrated together with {@link #workplaceDistanceDecay}. Do not
   * derive it from the discretionary trip range: a commute is not a discretionary trip and sizing
   * one by the other is what caps commutes at a walkable distance.
   */
  public static double workplaceMinDistanceMetres = 0.0;

  /**
   * Share of the 15-24 band in employment. {@link pedsim.activity.agents.Persona#sample} thins the
   * student share by it so the employed young are counted once, as workers.
   *
   * <p><b>A national order of magnitude, not a Turin figure</b> - ISTAT's Italian 15-24 employment
   * rate has run in the high teens; Piedmont and a city rate are higher. Set the local value in
   * {@code <City>.properties}.
   */
  public static double youthEmploymentRate = 0.18;

  public static double workerShare = 0.50;
  public static double studentShare = 0.15;
  public static double retireeShare = 0.20;
  public static double flexShare = 0.15;

  /**
   * Share of a zone's adults who are women, used only where the census carries no {@code
   * female_pct} column. Italy's adult sex ratio, near enough everywhere; a city that has the column
   * reads it per zone instead.
   */
  public static double femaleShare = 0.52;

  // --- Destination choice as a choice (experimental, behind the switch below) ---
  /**
   * Switches destination choice from "find a node at the sampled distance" to "choose among the
   * opportunities around here". See {@link pedsim.activity.agents.DestinationChoice}.
   *
   * <p>On by default since 11 September 2026. The switch stays so the two can still be compared on
   * the same seed: the old path is handed a trip-length distribution, this one produces one, and
   * whether the produced one matches what travel surveys observe is the question worth asking.
   */
  public static boolean useDestinationChoice = true;

  /**
   * Weight on the size term, {@code ln(attraction)}. At 1.0 a node's pull is proportional to its
   * opportunities: ten times the attraction is ln(10), about 2.3 utility points, before distance.
   */
  public static double sizeWeight = 1.0;

  /**
   * Impedance per metre. **This is the coefficient that shapes the trip-length distribution**, and
   * the only one here that has to be calibrated: it is set so that the lengths the model produces
   * match an observed distribution, rather than being handed one. At 0.0012 the utility cost of a
   * kilometre is 1.2 points, which is roughly the pull of a node with three times the attraction.
   *
   * <p>Provisional. It has not been fitted to anything yet; the run that would fit it needs the
   * observed distribution to fit against, and for Italy that means the Audimob microdata.
   *
   * <p><b>Do not rescale it to hold {@code distanceWeight × Pars.networkCircuityFactor}
   * invariant.</b> Only that product sets any choice probability, so a change in the measured
   * circuity moves it and the temptation is to compensate here. Compensating pins this coefficient
   * to a circuity figure derived from a set of trips, and re-imports through the coefficient
   * exactly the circularity that measuring circuity from the network removes. A few per cent of
   * drift in a coefficient that has never been fitted costs nothing; a coefficient pinned to a
   * trip-length distribution the model produced itself is a circularity.
   *
   * <p>{@code Torino.properties} sets this key, so changing the Java default alone does nothing
   * for Turin.
   */
  public static double distanceWeight = 0.0012;

  /**
   * Bonus for a place the agent already knows. A term, not a branch: a familiar place competes with
   * a nearer or better one instead of overriding both, which is what the old reuse probability did.
   */
  public static double habitWeight = 1.5;

  /**
   * Trips one person makes on an average day, by any mode.
   *
   * <p>ISFORT 22nd report: 2.53 trips a day for the mobile population, who are 80.8% of everyone,
   * so 2.04 trips per resident per day. It counts <i>legs</i>, which is what the survey counts, and
   * it is the only figure here the survey gives directly.
   *
   * <p>Every mode, deliberately. How many of these are walked is decided trip by trip, once the
   * destination is known, by {@link pedsim.core.engine.TravelDemand#walkProbability(double)} - so
   * the walking share is something the model produces and is checked on, not something it is told.
   * A figure with the walking share already divided into it cannot do that, and it also hides which
   * of the two numbers a bad result came from.
   *
   * <p>What the model does with it is subtract the legs today's commutes account for, whatever mode
   * those are made by, and buy the remainder as discretionary chains - dividing by the chain length
   * {@code DailyAgenda.expectedLegs} computes rather than by a constant. Keep the two separate:
   * folding a chain length into this figure would make an agenda probability change how many trips
   * the population makes, while the survey number it came from stayed put.
   */
  public static double tripsPerPersonPerDay = 2.04;

  /**
   * Half-distance of the walking share curve for trips in general, in metres: the length at which
   * half of all trips are walked. With {@link #walkShareSteepness} it is the logit
   * {@code ActivityTravelDemand.walkCurve} draws against once a destination has been chosen.
   *
   * <p><b>English, and borrowed.</b> DfT National Travel Survey NTS0308 (England 2025) gives the
   * walking share of trips by length - 81.6% under a mile, 38.6% between one and two, 6.3% between
   * two and five - which fits 2,290 m at a steepness of 0.00084.
   *
   * <p>It imports a level as well as a shape, and the level is wrong in two directions that do not
   * cancel: England walks more than Italy (ISFORT puts walking at 19.3% of trips in 2024), while
   * Audimob excludes walking trips under five minutes and so under-counts exactly the short trips
   * that dominate. It is the best-evidenced curve available until the Audimob microdata allow an
   * Italian fit - ISFORT publishes distance classes and modal shares separately and never crosses
   * them, which is the gap {@code references/README.md} records.
   *
   * <p><b>Pulled in from the NTS fit's 2,290 m, which is English and too generous here.</b> Audimob
   * puts walking at 20.6% of Italian trips against the model's realised share, and 1,500 m is a step
   * toward that which keeps the curve above {@link #walkShareCommuteHalfDistance}'s 800 m - a
   * discretionary trip is walked more readily than a commute of the same length, which is the
   * distinction the two curves exist to make. It is an interim value: the level moves with it, but
   * the level cannot be fixed by this alone, because the NTS <i>slope</i> is shallower than the
   * ISTAT-fitted Italian ones and no half-distance makes a shallow curve steep. Both go together
   * when the Audimob microdata allow a fit.
   *
   * <p>Not the commute curve: see {@link #walkShareCommuteHalfDistance}, which is ISTAT-fitted for
   * Turin. Holding one curve for both is what made the model walk 47% of work commutes.
   */
  public static double walkShareHalfDistance = 1500.0;

  /** Steepness of the general walking-share logit; see {@link #walkShareHalfDistance}. */
  public static double walkShareSteepness = 0.00084;

  /**
   * Share of the work commutes not walked that are made by public transport, the rest by car,
   * bicycle or anything else that puts no one on the street. A journey by public transport walks to
   * a stop near its origin and from a stop near its destination ({@code TransitStops}).
   *
   * <p>A city fact, so zero here and stated in the city file. For Turin it is ISTAT's 2011
   * commuting matrix restricted to commutes inside the city: bus, tram and metro are 28.4% of work
   * commutes and walking 16.3%, so 28.4 / 83.7 of those not walked (see
   * {@code COMMUTE_DISTANCE.md}).
   */
  public static double transitShareWorker = 0.0;

  /** The same share for study commutes; 33.1 / 62.0 in Turin. See {@link #transitShareWorker}. */
  public static double transitShareStudent = 0.0;

  /**
   * The same share for discretionary trips. No source gives it for Turin, so the city file states
   * the work commute's figure until one does.
   */
  public static double transitShareDiscretionary = 0.0;

  /**
   * Share of the work commutes neither walked nor made by public transport that are driven. Only a
   * driven commute to a workplace inside the limited-traffic zone puts anyone on the street, walking
   * from the car park ({@code CarParks}); elsewhere the car is left at the door. A city fact, zero
   * here: for Turin, ISTAT 2011, car drivers are 43.7% of work commutes inside the city and those
   * neither walked nor by public transport 55.3%.
   */
  public static double carShareWorker = 0.0;

  /** The same share for study commutes (car passengers 24.0 of 28.9 in Turin). */
  public static double carShareStudent = 0.0;

  /** The same share for discretionary trips; no Turin source, the city file states the work one. */
  public static double carShareDiscretionary = 0.0;

  /**
   * How far from a destination in the limited-traffic zone a car park is looked for, straight line;
   * the nearest is taken when none is this close. Unsourced.
   */
  public static double carParkRadiusMetres = 800.0;

  /** Speed of a car journey, km/h; it decides only when the driver reappears. Unsourced. */
  public static double carSpeedKmh = 20.0;

  /**
   * Share of workers who leave the workplace for lunch on a working day, to a dining destination
   * near it. A city fact, zero here; see the city file for Turin's derivation.
   */
  public static double lunchOutShareWorker = 0.0;

  /**
   * Share of workers who go home for lunch, by the commute's mode, when the break leaves time to
   * eat there. A city fact, zero here; see the city file for Turin's derivation.
   */
  public static double lunchHomeShareWorker = 0.0;

  /**
   * Shortest and longest lunch break of a worker who goes home for it, minutes, travel included.
   * Unsourced: the one to one and a half hours an Italian working day commonly allows.
   */
  public static int lunchHomeBreakMinMinutes = 60;

  public static int lunchHomeBreakMaxMinutes = 90;

  /**
   * Tourist nights spent in the city in each month, January to December, comma-separated: the
   * accommodation statistics' presences. A night's tourists are the month's nights over its days.
   * A city fact, empty here; a city without it has no tourists.
   */
  public static String touristNightsByMonth = "";

  /**
   * A tourist's day, each time drawn uniformly in its window, minutes of the day: out among the
   * sights, lunch on the way, back to the accommodation, out again for dinner. Unsourced: an
   * ordinary sightseeing day, nothing measured.
   */
  public static int touristLeaveEarliestMinute = 540;

  public static int touristLeaveLatestMinute = 630;

  public static int touristLunchEarliestMinute = 750;

  public static int touristLunchLatestMinute = 810;

  public static int touristBackEarliestMinute = 990;

  public static int touristBackLatestMinute = 1110;

  public static int touristEveningEarliestMinute = 1170;

  public static int touristEveningLatestMinute = 1230;

  /** Share of tourists who go on from dinner to a bar or a show. Unsourced. */
  public static double touristNightlifeShare = 0.3;

  /**
   * How far from where a tourist stands a sight is considered, straight line. Wider than {@link
   * #choiceSetRadiusMetres}: a visitor crosses the city for a sight it came to see. Unsourced.
   */
  public static double touristChoiceSetRadiusMetres = 8000.0;

  /**
   * Earliest and latest minute of the day a lunch break starts. Unsourced: the hours Italian
   * workplaces break for lunch.
   */
  public static int lunchEarliestMinute = 720;

  public static int lunchLatestMinute = 810;

  /**
   * Shortest and longest stay at the place eaten at, minutes. Nomisma for the Cirfood Osservatorio
   * Buona Pausa Pranzo (1,200 interviews): a lunch break out rarely lasts more than 40 minutes.
   */
  public static int lunchStayMinMinutes = 20;

  public static int lunchStayMaxMinutes = 40;

  /**
   * How far a stop may be from where a journey starts or ends, straight line, for that stop to
   * serve it. 500 m is the planning convention for a walk to a stop, not a measurement.
   */
  public static double transitAccessRadiusMetres = 500.0;

  /**
   * Speed on board, km/h, for the time an agent spends away between two stops (distance between
   * them times the network's circuity). Unsourced: a figure for urban surface transit; it decides
   * only when the rider reappears, not where anyone walks.
   */
  public static double transitSpeedKmh = 15.0;

  /**
   * Hours a day the network runs, to turn a stop's daily departures into a headway; the wait is
   * half of it, between one and fifteen minutes. Unsourced, like {@link #transitSpeedKmh}.
   */
  public static double transitServiceHours = 19.0;

  /**
   * How many alternatives the choice is actually computed over.
   *
   * <p>Drawn uniformly from the opportunities within reach. Uniform sampling is what makes this
   * free: the correction it would need is identical for every alternative and cancels in the
   * softmax, so the sampled choice is the same choice. Enumerating them all cost roughly five times
   * as much per leg and changed nothing.
   */
  public static int choiceSetSize = 60;

  /**
   * How far out the choice set reaches, in metres.
   *
   * <p>It bounds the behaviour as well as the work: at 3,000 m it truncates the trip-length
   * distribution rather than merely saving computation. Full Torino, 1,693 agents, one day, the same
   * fixed seed, varying only this:
   *
   * <pre>
   *   1,500 m   715 trips   mean leg 1,103 m
   *   3,000 m   644 trips   mean leg 1,384 m
   *   6,000 m   664 trips   mean leg 1,438 m
   *  12,000 m   639 trips   mean leg 1,371 m
   * </pre>
   *
   * <p>It converges by 6,000 m - the last step moves the mean by less than the run-to-run spread -
   * but 1,500 m truncates the trip-length distribution badly and 3,000 m still costs about 4% of
   * the mean leg against the converged value. Since the trip-length distribution is the headline
   * output of the destination-choice work, a 4% truncation is a result, not a rounding.
   *
   * <p>Either this should be 6,000 and the claim above becomes true again, or it stays at 3,000 and
   * the 4% is reported with every trip-length figure. That is a modelling call, not a tidy-up, so
   * the value is left where it was and the measurement written down.
   */
  public static double choiceSetRadiusMetres = 3000.0;

  // --- Habitual destination choice (the mechanism the switch above replaces) ---
  // Exploration vs preferential return, the two mechanisms Song, Koren, Wang & Barabasi (2010),
  // Nature Physics 6:818-823, measure on mobile-phone trajectories. The chance that the next trip
  // goes to a place never visited before decays with the number of places already known, as
  // P_new = rho * S^-gamma; the complement returns to a known place, chosen in proportion to how
  // often it has been visited. Both values are theirs: gamma = 0.21 +/- 0.02 fitted on the data,
  // rho normally distributed across users with mean 0.6. They replace a flat 0.70 reuse
  // probability that had no source, and they make the tendency to repeat a place something the
  // agent acquires rather than something it is issued with.
  /** Scale of the exploration probability. */
  public static double explorationRho = 0.60;

  /** Decay of the exploration probability in the number of places already known. */
  public static double explorationGamma = 0.21;

  /**
   * How many familiar places an agent holds at once, across all purposes.
   *
   * <p>Alessandretti, Sapiezynski, Sekara, Lehmann &amp; Baronchelli (2018), Nature Human Behaviour
   * 2:485-491, follow about 40,000 individuals across four datasets and find that the number of
   * familiar locations a person visits at any point is a conserved quantity of roughly 25: the set
   * of places keeps turning over while its size does not grow. That is the capacity here, and it
   * replaces three-per-purpose, a figure with no source that also happened to freeze an agent's
   * geography permanently — once a purpose had three places, nothing new was ever recorded for it
   * again, so an agent could go on exploring and never learn. When the capacity is full the
   * least-visited place makes room, which is the turnover the paper measures.
   */
  public static int familiarLocationCapacity = 25;

  // --- Daily agenda ---
  /** Probability that a released non-working agent plans a second discretionary activity. */
  public static double secondActivityProbability = 0.40;

  /** Probability that a working agent chains one discretionary activity after work. */
  public static double postWorkActivityProbability = 0.45;

  /** Probability that a working agent chains a second discretionary activity after work. */
  public static double secondPostWorkActivityProbability = 0.15;

  // --- Daylight ---
  /**
   * Where the city is, in degrees, or {@code NaN} while unknown.
   *
   * <p>Measured from the street network by {@link pedsim.activity.engine.CityLocation} when the
   * environment is prepared - the centre of the network's minimum bounding circle, transformed out
   * of the CRS the layer declares - so it is a fact about the loaded geometry rather than a figure
   * anyone types. It sits here rather than in core because the only thing that asks is the daylight
   * model, and there is no default: a city whose position cannot be established gets the fixed
   * {@link #dayStartHour} / {@link #nightStartHour} window instead of somebody else's sunset.
   */
  public static double cityLatitude = Double.NaN;

  public static double cityLongitude = Double.NaN;

  /**
   * The city's time zone, as an IANA id such as {@code Europe/Rome}, or blank when it has not said.
   *
   * <p>Darkness is computed in solar time and reported in clock time, so the conversion needs the
   * offset the city's clocks actually keep - summer time included. A city that names no zone is
   * assumed to keep the standard time of its nearest 15-degree meridian all year, which is an hour
   * out through the summer wherever daylight saving is observed. It cannot be derived from the
   * position: zone boundaries are political.
   */
  public static String timeZoneId = "";

  /** Civil-twilight buffer: it is still light this many minutes before sunrise / after sunset. */
  public static double twilightBufferMinutes = 30;

  /**
   * Start of the fixed daylight window, in hours, used only when the city's position is unknown.
   * Set it to state a city's day directly instead of having it computed.
   */
  public static double dayStartHour = 6.0;

  /** End of the fixed daylight window, in hours; the counterpart of {@link #dayStartHour}. */
  public static double nightStartHour = 20.0;

  // --- Weather ---
  /** Per-day stochastic weather: rainy days suppress walking, discretionary trips most. */
  public static boolean useWeather = true;

  /** Probability that any given simulated day is rainy. */
  public static double rainyDayProbability = 0.25;

  /** Release-budget multiplier on rainy days (suppresses overall walking volume). */
  public static double rainReleaseMultiplier = 0.75;

  /**
   * Multiplier on the agenda's chained-activity probabilities on rainy days: rain cuts optional
   * second stops and post-work outings harder than commutes (which still happen).
   */
  public static double rainDiscretionaryMultiplier = 0.6;

  // --- Census-conditioned personas ---
  /**
   * When the census zones carry age-structure shares ({@code retiree_pct}, {@code student_pct}),
   * personas are sampled per home zone instead of from the global shares above.
   */
  public static boolean useCensusPersonas = true;

  // --- Persona-conditioned release ---
  /** Weights who is released when by persona × hour (commuters at peaks, retirees midday). */
  public static boolean usePersonaReleaseWeights = true;

  // --- POI classification ---
  /** Maximum distance (m) between a tagged POI/building and the network node it attracts to. */
  public static double poiClaimRadius = 300.0;

  /**
   * Building footprint area (m²) worth one venue's attraction. POIs (venues) always weigh 1.0;
   * a classified building weighs {@code max(1, footprintArea / this)} so a 10,000 m² office block
   * attracts proportionally more WORK trips than a corner office. 200 m² is the preparation
   * pipeline's minimum building footprint, i.e. the smallest building ≈ one venue.
   */
  public static double buildingAreaPerAttractionUnit = 200.0;

  private ActivityPars() {}
}
