# Learning module — assessment and future work

*Assessment date: July 2026. Files reviewed: all of `pedsim.learning` plus its wiring into
`core` navigation (`Heuristics`, `LandmarkNavigation`, `GlobalLandmarkNavigation`,
`RegionLandmarkNavigation`, core `CognitiveMap`).*

*Update 2026-07-22: the mechanical, behaviour-preserving bugs have been fixed (see the Bugs
section — items 1, 3, and most of 4). The `/length*100` exposure constant and the `memoryTraces`
policy call remain open, as do all the logic/modelling issues (1–3), the smaller conceptual notes,
and every performance item. Compiles clean (`mvn -Pall-modules compile`).*

*Update 2026-11-09: the vividness grid was reworked (pure vividness, no smoothing state, constant-time decay, easiness per space); the smoothing and per-step decay items below are closed. `TODO.md` is current.*

*Update 2026-09-14: **`TODO.md` beside this file is now the current list** and supersedes the
Performance section below — items 1 (per-step decay), 2 (landmark filtering) and 6
(`readjustCognitiveMap`) are done, and the module completed a day for the first time. The policy
call this file records as "absolute vs percentile threshold" is now the single most load-bearing
open question, because the code had been comparing a pre-decay percentile against post-decay values
and now recomputes consistently — which makes uniform decay a no-op on known space by construction.
Items 3 (novelty window), 4 (nested `parallelStream`s), 5 (`sampleBuffer` boxing) and Issues 1–3 are
untouched.*

*Update 2026-11-08: route meaningfulness, novelty, complexity, exposure, `memoryTraces` and the
vividness-driven landmark thresholds were deleted, so Issue 1's landmark channels, the `memoryTraces`
bug, the novelty window and the `/length*100` constant no longer exist. Issues 2 and 3 stand.
`TODO.md` is the current list.*

## Verdict

Conceptually the strongest module in the codebase — the visibility-space collage is a good
operationalization of Tversky's "cognitive collage", and memorability-relative-to-personal-history
is well grounded. Three structural weaknesses: the learning→behavior loop is mostly open, decay is
mathematically almost inert given the percentile threshold, and there is one real grid-indexing bug
plus an avoidable per-step decay cost that dominates the module's runtime.

## What works (keep)

- Rasterizing the **visibility space** of walked routes (cones + buffers), not just the walked
  polyline: you remember what you *saw*. Consistent with spatial-knowledge-acquisition literature
  (Siegel & White onward).
- **Meaningfulness as within-agent z-scores** (CDF-rescaled) of easiness / exposure / novelty
  against the agent's own route history — memorability relative to personal experience
  (distinctiveness effects).
- Ebbinghaus-style decay with rehearsal; interpretable half-life parameter (14 days).
- Novice→expert threshold shaping with different exponents for global vs local landmarks
  (`ElementsSensitivity`).
- Clean architecture: thin `LearningAgent`, cognitive map slotted polymorphically, engine reuses
  the activity module.

## Issue 1 — the learning→behavior loop is mostly open

Channels traced from the vividness grid to actual behavior:

| Channel | Status |
|---|---|
| Collage → binary known network → Dijkstra filtering | **Closed** — the only strong one |
| Wayfinding-easiness threshold → landmark navigation | Semi-closed — driven by *static* `spatialAbility`, never evolves with experience |
| Local-landmark threshold → navigation | **Open** — `LandmarkNavigation` uses `Heuristics.getLocalLandmarksThreshold()` (community constant, `Heuristics.java:181`); the vividness-adaptive threshold only scores memorability of already-walked routes (`RouteProperties.cumulativeLandmarkness`) |
| Global-landmark threshold | **Dead code** — `ElementsSensitivity.globalLandmarksThreshold()` is never called |

The evolving vividness grid feeds back mainly into *what gets remembered*, not *how the agent
navigates*. **Fix direction:** route local/global landmark thresholds through the cognitive map
(as wayfinding easiness already is) and drive wayfinding easiness by `effectiveVividness(o, d)`
rather than static ability. This is the change that makes the model deliver on its premise.
Changes results — shaping functions need sign-off before wiring.

## Issue 2 — decay is nearly inert by construction

**Decided 9 Nov 2026: the absolute threshold** (`memoryThreshold` = 0.5 walks). What follows is the
state of the problem before that.

- The collage threshold is a **percentile** (`memoryPercentile = 0.15`) of positive grid values;
  decay is uniform multiplicative. Uniform scaling leaves the above/below-percentile set
  **invariant**: an agent who stops walking never forgets anything, despite "half-life = 14 days".
- The `changeTriggered` firings in `IncrementalLearning.applyDecay` come from comparing post-decay
  values against the *pre-decay* threshold — a numerical sliver, not modeled forgetting.
- Decay's only real role today is recency-weighting old deposits against new ones.
- Percentile thresholding also makes knownness **zero-sum**: learning a new district raises the bar
  and can silently "unlearn" an old one without any decay.

**Decision needed (modelling, not code):** absolute threshold in calibrated weight units → true
forgetting; or keep the relative/percentile semantics → decay can be reformulated for free (see
perf item below) and "half-life" language should be dropped.

## Issue 3 — graded memory, binary interface

All the continuous machinery collapses to known/unknown sets at the routing boundary. Cheap way to
make familiarity behaviorally graded: modulate the per-edge cost-perception noise (currently
`fromDistribution(1.0, 0.10)`) by local vividness — familiar space → tight perception, faint space
→ noisy perception. No pathfinding-architecture change needed.

## Smaller conceptual notes

- The 5 seed routes (`buildBasicMemory`) are all home↔work with identical parameters (the
  `randomizeRouteChoiceParameters` TODO) — seed novelty/meaningfulness statistics are
  near-degenerate; only the 10% cost noise differentiates them.
- Novelty compares each new route against **every** route ever walked — implausible as memory,
  quadratic as code. A sliding window (last K routes) fixes both.
- `smoothedVividness` lives inside `VividnessGrid` as hidden, order-dependent state; it is really
  agent state and should only advance on actually-walked routes.

## Bugs

1. ✅ **FIXED (2026-07-22) — `VividnessGrid.updateCollage` stride mismatch (was real corruption):**
   recomputed `width`/`height` locally with `Math.round` while the constructor and the `density`
   array use `Math.ceil` (lines ~129–130 vs ~32–33). When a dimension's fraction is < .5 (e.g.
   2002 m / 5 → ceil 401, round 400) every row read the density array with the wrong stride →
   silently shifted collage. Now reads `this.width`/`this.height`/`this.originX`/`this.originY`.
   *(Changes results: the collage was corrupted before the fix.)*
2. `memoryTraces` is write-only — every trip permanently retains a `Polygon` + `Route` per agent;
   nothing reads it. Future feature seed or leak — **decide (open, policy).**
3. ✅ **FIXED (2026-07-22)** — `LearningSimulationModule` comment "learning adds no static caches"
   was false: `RouteProperties.visibilityPolygonsCache` is static, unbounded, and survived across
   jobs (cones depend on the run's obstruction layer). Added `RouteProperties.clearVisibilityCache()`,
   called from `clearStaticData()`; comment corrected.
4. Minor: ✅ duplicated `this.route = route;` removed; ✅ unused `Random` in `ElementsSensitivity`
   removed; ✅ `calculatelocallLandmarksThreshold` → `calculateLocalLandmarksThreshold` (both
   `CognitiveMap` callers updated); ✅ negative-coordinate truncation in `VividnessGrid.toGridX`/
   `toGridY`/`getValueAt` now uses `Math.floor`. **Still open:** `/length*100` magic constant in
   exposure (content — deferred to discussion).

## Performance (ranked)

1. **Per-step decay** (`applyDecay`): per learner per step, O(cells) quickselect *with a full
   float[] copy allocation* + O(cells) multiply. ~360k cells/agent for a 3×3 km activity space at
   5 m cells. Because decay is uniform multiplicative, replace with a **global decay multiplier**
   per grid (or deposit new weights scaled by `e^{+λt}`): O(1) per step, identical semantics; the
   percentile-crossing check can go entirely (see Issue 2).
2. **Landmark filtering in `RouteProperties.computeRouteProperties`:**
   `getGlobalLandmarks().getGeometries().contains(building)` does a full defensive copy of the
   landmark layer + linear scan *per building along the route*, with expensive
   `MasonGeometry.equals`. Hoist both layers into `HashSet`s once (or compare buildingID sets).
3. **Novelty is quadratic over the run:** JTS `intersection` against every past route;
   `routesSoFar` unbounded with full LineStrings. Window it.
4. Nested `parallelStream`s in `cumulativeLandmarkness` are overhead on tiny collections and half
   the reason `supportsParallel()` is false — sequential is faster *and* re-enables parallel jobs.
5. `sampleBuffer` boxes tens of thousands of `Double`s per `effectiveVividness` call
   (400 m radius / 5 m cells → 25.6k probes per buffer); use sum/count accumulators.
6. `readjustCognitiveMap` per trip (`getNodesWithinPolygon` per collage polygon + full
   `NetworkBuilder.buildKnownNetwork()`) — acceptable per-trip, would not be per-step.

## Suggested order of work

1. ✅ **Done (2026-07-22)** — `updateCollage` stride bug (plus the other mechanical bugs: negative-
   coordinate `floor`, static-cache clear, duplicate assignment, unused field, method typo).
2. Lazy decay via global multiplier — deletes the dominant running cost, zero semantic change.
   *(Note: removing the percentile-crossing check is coupled to the Issue 2 decision.)*
3. Landmark-set hoist in `RouteProperties` — biggest per-trip win. **Pure perf, ready to do.**
4. Close the feedback loop (Issue 1) — needs modelling sign-off on shaping functions first.
5. Policy decisions: absolute vs percentile threshold, novelty window size, `memoryTraces` future.

Remaining pure-perf items (behaviour-preserving, no discussion needed): landmark-set hoist (3),
`sampleBuffer` boxing → sum/count accumulators, and dropping the nested `parallelStream`s in
`cumulativeLandmarkness` (also re-enables parallel jobs). Everything else (Issues 1–3, decay
semantics, novelty window, seed diversity, `memoryTraces`, the exposure constant) is a
logic/modelling call still pending discussion.
