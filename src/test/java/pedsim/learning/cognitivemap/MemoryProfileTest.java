package pedsim.learning.cognitivemap;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import pedsim.core.cognition.cognitivemap.CognitiveMap;
import pedsim.learning.parameters.LearningPars;

/** The three memory profiles: who is in which, and what each keeps and how fast it forgets. */
class MemoryProfileTest {

  @Test
  void thePopulationSplitsInTheConfiguredShares() {
    int n = 10_000;
    int[] counts = new int[3];
    for (int i = 0; i < n; i++) {
      counts[MemoryProfile.of(CognitiveMap.spatialAbilityAt((i + 0.5) / n)).ordinal()]++;
    }
    assertEquals(LearningPars.integratorShare, counts[0] / (double) n, 1e-3);
    assertEquals(
        1.0 - LearningPars.integratorShare - LearningPars.impreciseShare,
        counts[1] / (double) n,
        1e-3);
    assertEquals(LearningPars.impreciseShare, counts[2] / (double) n, 1e-3);
  }

  @Test
  void aHigherAbilityIsNeverInALowerGroup() {
    int last = MemoryProfile.IMPRECISE.ordinal();
    for (int i = 0; i < 1000; i++) {
      int now = MemoryProfile.of(CognitiveMap.spatialAbilityAt((i + 0.5) / 1000)).ordinal();
      assertTrue(now <= last, "groups run imprecise, non-integrator, integrator as ability rises");
      last = now;
    }
  }

  @Test
  void onlyTheImpreciseAddLessOfAWalkAndOnlyTheIntegratorsKeepAndHoldTheLastingPart() {
    assertEquals(1.0, MemoryProfile.INTEGRATOR.routeGain(), 0.0);
    assertEquals(1.0, MemoryProfile.NON_INTEGRATOR.routeGain(), 0.0);
    assertEquals(LearningPars.impreciseRouteGain, MemoryProfile.IMPRECISE.routeGain(), 0.0);

    assertEquals(1.0, MemoryProfile.INTEGRATOR.keep(), 0.0);
    assertEquals(LearningPars.unintegratedKeep, MemoryProfile.NON_INTEGRATOR.keep(), 0.0);
    assertEquals(LearningPars.unintegratedKeep, MemoryProfile.IMPRECISE.keep(), 0.0);

    assertEquals(1.0, MemoryProfile.INTEGRATOR.fade(), 0.0);
    assertEquals(LearningPars.unintegratedFade, MemoryProfile.IMPRECISE.fade(), 0.0);
  }

  @Test
  void theWalkedTracesFadeAtOneRateForEveryoneAndTheLastingPartAtTheProfilesRate() {
    double halfLife = LearningPars.consolidatedHalfLife;
    assertEquals(
        0.5,
        IncrementalLearning.consolidatedDecayFactor(MemoryProfile.INTEGRATOR, (long) halfLife),
        1e-3);
    double fast =
        IncrementalLearning.consolidatedDecayFactor(MemoryProfile.IMPRECISE, (long) halfLife);
    assertEquals(Math.pow(0.5, LearningPars.unintegratedFade), fast, 1e-3);
    assertTrue(IncrementalLearning.computeDecayFactor() < 1.0);
  }
}
