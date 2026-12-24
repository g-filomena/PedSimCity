package pedsim.learning.cognitivemap;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Envelope;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.Polygon;
import pedsim.learning.parameters.LearningPars;

/** The vividness raster: fading, growth, the known-space collage and the vividness of a space. */
class VividnessGridTest {

  private static final GeometryFactory FACTORY = new GeometryFactory();
  private static final double CELL = 5.0;

  private double radiusWas;
  private double shareWas;

  /** Most tests run with every walk fading to nothing; the floor has tests of its own. */
  @BeforeEach
  void shrinkTheSamplingDisc() {
    radiusWas = LearningPars.RouteVividnessRadius;
    shareWas = LearningPars.consolidatedShare;
    LearningPars.RouteVividnessRadius = 50.0;
    LearningPars.consolidatedShare = 0.0;
  }

  @AfterEach
  void restore() {
    LearningPars.RouteVividnessRadius = radiusWas;
    LearningPars.consolidatedShare = shareWas;
  }

  private static Polygon square(double x, double y, double side) {
    return FACTORY.createPolygon(
        new Coordinate[] {
          new Coordinate(x, y),
          new Coordinate(x + side, y),
          new Coordinate(x + side, y + side),
          new Coordinate(x, y + side),
          new Coordinate(x, y)
        });
  }

  private static VividnessGrid gridOver(double x, double y, double side) {
    return new VividnessGrid(new Envelope(x, x + side, y, y + side), CELL);
  }

  @Test
  void aStampedCellHoldsOneWalkPerRoute() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.addVisibilitySpace(square(10, 10, 30));
    assertEquals(2.0, grid.getValueAt(20, 20), 1e-6);
    assertEquals(0.0, grid.getValueAt(80, 80), 0.0);
  }

  @Test
  void aCopyHoldsWhatTheGridHeldAndChangesOnItsOwn() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.decay(0.5);
    VividnessGrid copy = grid.copy();
    assertEquals(grid.getValueAt(20, 20), copy.getValueAt(20, 20), 1e-9);

    grid.addVisibilitySpace(square(10, 10, 30));
    grid.decay(0.5);
    assertEquals(0.5, copy.getValueAt(20, 20), 1e-6);
    assertTrue(grid.getValueAt(20, 20) > copy.getValueAt(20, 20));

    copy.addVisibilitySpace(square(60, 60, 20));
    assertEquals(0.0, grid.getValueAt(70, 70), 0.0);
  }

  @Test
  void aCellOutsideTheRasterReadsZero() {
    VividnessGrid grid = gridOver(0, 0, 100);
    assertEquals(0.0, grid.getValueAt(-3, 50), 0.0);
    assertEquals(0.0, grid.getValueAt(500, 50), 0.0);
  }

  @Test
  void fadingScalesEveryCellAndStampsAfterwardsAreFullStrength() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.decay(0.5);
    grid.decay(0.5);
    assertEquals(0.25, grid.getValueAt(20, 20), 1e-6);

    grid.addVisibilitySpace(square(60, 60, 20));
    assertEquals(1.0, grid.getValueAt(70, 70), 1e-5);
    assertEquals(0.25, grid.getValueAt(20, 20), 1e-6);
  }

  @Test
  void foldingTheScaleChangesNoValueAndForgetsTheNegligible() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    int forgotten = 0;
    double expected = 1.0;
    for (int i = 0; i < 12; i++) {
      forgotten += grid.decay(0.5);
      expected *= 0.5;
    }
    assertEquals(0, forgotten);
    assertEquals(expected, grid.getValueAt(20, 20), 1e-9);

    for (int i = 0; i < 30; i++) {
      forgotten += grid.decay(0.5);
    }
    assertTrue(forgotten > 0);
    assertEquals(0, grid.rememberedCells());
  }

  @Test
  void growingKeepsEveryCellWhereItWas() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    // reaches left of and below the origin by a non-multiple of the cell size
    grid.addVisibilitySpace(square(-23.3, -17.9, 12));
    assertEquals(1.0, grid.getValueAt(20, 20), 1e-6);
    assertEquals(1.0, grid.getValueAt(-18, -12), 1e-6);
    assertEquals(0.0, grid.getValueAt(50, 50), 0.0);
  }

  @Test
  void theCollageCoversExactlyTheCellsAboveTheThreshold() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.addVisibilitySpace(square(10, 10, 15));

    List<Polygon> all = grid.updateCollage(1.0);
    assertEquals(1, all.size());
    assertEquals(900.0, all.get(0).getArea(), 1e-6);

    List<Polygon> twice = grid.updateCollage(2.0);
    assertEquals(1, twice.size());
    assertEquals(225.0, twice.get(0).getArea(), 1e-6);
  }

  @Test
  void aThresholdOfZeroOnAnEmptyGridIsNotTheWholeGrid() {
    VividnessGrid grid = gridOver(0, 0, 100);
    assertTrue(grid.updateCollage(0.0).isEmpty());
  }

  @Test
  void theCollageThresholdIsInRealUnitsAfterFading() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.decay(0.5);
    assertTrue(grid.updateCollage(0.6).isEmpty());
    assertEquals(1, grid.updateCollage(0.5).size());
  }

  @Test
  void theCollageHasFadedOnlyOnceItsWeakestCellIsBelowTheThreshold() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.addVisibilitySpace(square(10, 10, 15));
    grid.updateCollage(0.5);
    assertFalse(grid.collageHasFaded());

    grid.decay(0.6); // the walked-once cells are at 0.6, the walked-twice at 1.2
    assertFalse(grid.collageHasFaded());
    grid.decay(0.9); // 0.54
    assertFalse(grid.collageHasFaded());
    grid.decay(0.9); // 0.486 < 0.5
    assertTrue(grid.collageHasFaded());

    List<Polygon> now = grid.updateCollage(0.5);
    assertEquals(225.0, now.get(0).getArea(), 1e-6);
    assertFalse(grid.collageHasFaded());
  }

  @Test
  void anEmptyCollageNeverHasFaded() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.updateCollage(0.5);
    grid.decay(0.1);
    assertFalse(grid.collageHasFaded());
  }

  @Test
  void theCollageFadesCorrectlyAcrossAFold() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    for (int i = 0; i < 100; i++) {
      grid.addVisibilitySpace(square(10, 10, 30)); // 101 walks
    }
    grid.updateCollage(0.5);
    int steps = 0;
    while (!grid.collageHasFaded()) {
      grid.decay(0.9);
      steps++;
      assertTrue(steps < 200);
    }
    // 101 * 0.9^n < 0.5  <=>  n > ln(202) / -ln(0.9)
    assertEquals((int) Math.ceil(Math.log(202.0) / -Math.log(0.9)), steps);
    assertTrue(grid.updateCollage(0.5).isEmpty());
  }

  @Test
  void aConsolidatedShareOfEveryWalkIsLeftWhenTheRestHasFaded() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    assertEquals(1.0, grid.getValueAt(20, 20), 1e-6);
    for (int i = 0; i < 60; i++) {
      grid.decay(0.5);
    }
    assertEquals(0.32, grid.getValueAt(20, 20), 1e-6);
    assertEquals(0.32, grid.getValueAt(20, 20), 1e-6);
    assertTrue(grid.rememberedCells() > 0);
  }

  @Test
  void aPlaceWalkedOnceFallsOutOfTheCollageAndOneWalkedTwiceDoesNot() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.setDay(1);
    grid.addVisibilitySpace(square(10, 10, 15));
    assertEquals(900.0, grid.updateCollage(0.5).get(0).getArea(), 1e-6);

    int steps = 0;
    while (!grid.collageHasFaded()) {
      grid.decay(0.9);
      assertTrue(++steps < 500);
    }
    // the walked-once cells: 0.32 + 0.68 * 0.9^n falls below 0.5
    assertEquals((int) Math.ceil(Math.log(0.18 / 0.68) / Math.log(0.9)), steps);
    assertEquals(225.0, grid.updateCollage(0.5).get(0).getArea(), 1e-6);

    for (int i = 0; i < 500; i++) {
      grid.decay(0.9);
    }
    assertFalse(grid.collageHasFaded());
    assertEquals(225.0, grid.updateCollage(0.5).get(0).getArea(), 1e-6);
  }

  @Test
  void aSmallerKeepLeavesASmallerFloorAndACopyKeepsIt() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.setKeep(0.5);
    grid.addVisibilitySpace(square(10, 10, 30));
    VividnessGrid copy = grid.copy();
    for (int i = 0; i < 60; i++) {
      grid.decay(0.5);
      copy.decay(0.5);
    }
    assertEquals(0.16, grid.getValueAt(20, 20), 1e-6);
    assertEquals(0.16, copy.getValueAt(20, 20), 1e-6);
  }

  @Test
  void onlyTheFirstWalkOfTheDayAddsToTheConsolidatedStore() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.addVisibilitySpace(square(10, 10, 30)); // the way back, the same day
    assertEquals(1.68, grid.getValueAt(20, 20), 1e-5);
    for (int i = 0; i < 60; i++) {
      grid.decay(0.5);
    }
    assertEquals(0.32, grid.getValueAt(20, 20), 1e-6);

    grid.setDay(1);
    grid.addVisibilitySpace(square(10, 10, 30));
    for (int i = 0; i < 60; i++) {
      grid.decay(0.5);
    }
    assertEquals(0.64, grid.getValueAt(20, 20), 1e-6);
  }

  @Test
  void aWalkThereAndBackTheSameDayIsForgottenLikeAWalkOnce() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.updateCollage(0.5);
    int steps = 0;
    while (!grid.collageHasFaded()) {
      grid.decay(0.9);
      assertTrue(++steps < 500);
    }
    assertTrue(grid.updateCollage(0.5).isEmpty());
  }

  @Test
  void theConsolidatedStoreFadesOnItsOwnAndTheCollageMustBeBuiltAgain() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.setDay(1);
    grid.addVisibilitySpace(square(10, 10, 30));
    for (int i = 0; i < 60; i++) {
      grid.decay(0.5);
    }
    assertEquals(900.0, grid.updateCollage(0.5).get(0).getArea(), 1e-6);

    grid.decayConsolidated(0.5);
    assertEquals(0.32, grid.getValueAt(20, 20), 1e-6);
    assertTrue(grid.updateCollage(0.5).isEmpty());
  }

  @Test
  void aShareOfZeroFadesEverythingAsBefore() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    for (int i = 0; i < 100; i++) {
      grid.decay(0.5);
    }
    assertEquals(0, grid.rememberedCells());
  }

  @Test
  void growingKeepsTheConsolidatedStoreToo() {
    LearningPars.consolidatedShare = 0.32;
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(10, 10, 30));
    grid.addVisibilitySpace(square(-23.3, -17.9, 12));
    for (int i = 0; i < 60; i++) {
      grid.decay(0.5);
    }
    assertEquals(0.32, grid.getValueAt(20, 20), 1e-6);
    assertEquals(0.32, grid.getValueAt(-18, -12), 1e-6);
  }

  @Test
  void aStampMeasuresNoveltyBeforeItAdds() {
    VividnessGrid grid = gridOver(0, 0, 100);
    double first = grid.stamp(square(10, 10, 30), novelty -> 1.0 + novelty);
    assertEquals(1.0, first, 1e-12);
    assertEquals(2.0, grid.getValueAt(20, 20), 1e-6);

    // a cell holding 2 walks counts 2/3, so the same space is now 1/3 new
    double second = grid.stamp(square(10, 10, 30), novelty -> 1.0);
    assertEquals(1.0 / 3.0, second, 1e-6);
    assertEquals(3.0, grid.getValueAt(20, 20), 1e-6);
  }

  @Test
  void aStampOutsideEverythingIsEntirelyNewAndLeavesNothing() {
    VividnessGrid grid = gridOver(0, 0, 100);
    assertEquals(1.0, grid.stamp(square(500, 500, 0.5), novelty -> 1.0), 0.0);
    assertEquals(0, grid.rememberedCells());
  }

  @Test
  void vividnessIsZeroWhereNothingIsRemembered() {
    VividnessGrid grid = gridOver(0, 0, 400);
    assertEquals(
        0.0, grid.vividnessBetween(new Coordinate(100, 100), new Coordinate(300, 300)), 0.0);
  }

  @Test
  void oneRememberedCellDoesNotMakeASpaceVivid() {
    VividnessGrid grid = gridOver(0, 0, 400);
    grid.addVisibilitySpace(square(100, 100, CELL));
    double v = grid.vividnessBetween(new Coordinate(100, 100), new Coordinate(300, 300));
    assertTrue(v > 0.0 && v < 0.01, "vividness " + v);
  }

  @Test
  void vividnessRisesWithRepetitionAndStaysBelowOne() {
    VividnessGrid grid = gridOver(0, 0, 400);
    Coordinate a = new Coordinate(100, 100);
    Coordinate b = new Coordinate(200, 100);
    double previous = 0.0;
    for (int walks = 1; walks <= 50; walks++) {
      grid.addVisibilitySpace(square(0, 50, 300));
      double v = grid.vividnessBetween(a, b);
      assertTrue(v > previous, "walk " + walks);
      assertTrue(v <= 1.0);
      previous = v;
    }
    assertTrue(previous > 0.9);
  }

  @Test
  void vividnessFallsAsMemoryFades() {
    VividnessGrid grid = gridOver(0, 0, 400);
    Coordinate a = new Coordinate(100, 100);
    Coordinate b = new Coordinate(200, 100);
    grid.addVisibilitySpace(square(0, 50, 300));
    double fresh = grid.vividnessBetween(a, b);
    for (int i = 0; i < 20; i++) {
      grid.decay(0.9);
    }
    assertTrue(grid.vividnessBetween(a, b) < fresh);
  }

  @Test
  void vividnessDoesNotDependOnWhatWasAskedBefore() {
    VividnessGrid grid = gridOver(0, 0, 400);
    grid.addVisibilitySpace(square(0, 50, 300));
    Coordinate a = new Coordinate(100, 100);
    Coordinate b = new Coordinate(200, 100);
    double first = grid.vividnessBetween(a, b);
    grid.vividnessBetween(new Coordinate(300, 300), new Coordinate(350, 350));
    assertEquals(first, grid.vividnessBetween(a, b), 0.0);
  }

  @Test
  void aSpaceReachingBeyondTheRasterCountsOutsideAsUnknown() {
    VividnessGrid grid = gridOver(0, 0, 100);
    grid.addVisibilitySpace(square(0, 0, 100));
    double inside = grid.vividnessBetween(new Coordinate(50, 50), new Coordinate(50, 50));
    double edge = grid.vividnessBetween(new Coordinate(0, 0), new Coordinate(0, 0));
    assertTrue(edge < inside);
    assertTrue(edge > 0.0);
  }

  @Test
  void effectiveVividnessIsBlendedBoundedAndPure() {
    assertEquals(0.0, VividnessGrid.effectiveVividness(0.0, 0.0), 0.0);
    assertEquals(1.0, VividnessGrid.effectiveVividness(1.0, 1.0), 1e-12);
    assertEquals(1.0, VividnessGrid.effectiveVividness(7.0, 3.0), 1e-12);
    assertEquals(0.3 * 0.5, VividnessGrid.effectiveVividness(0.0, 0.5), 1e-12);
    assertEquals(
        VividnessGrid.effectiveVividness(0.4, 0.6),
        VividnessGrid.effectiveVividness(0.4, 0.6),
        0.0);
  }

  @Test
  void theCollageCoversExactlyTheCellsAtOrAboveTheThreshold() {
    VividnessGrid grid = gridOver(0, 0, 200);
    grid.addVisibilitySpace(square(10, 10, 60));
    grid.addVisibilitySpace(square(40, 30, 50));
    grid.addVisibilitySpace(square(40, 30, 50));
    grid.addVisibilitySpace(square(120, 100, 20));

    List<Polygon> collage = grid.updateCollage(1.0);

    double cells = 0;
    for (int x = 0; x < 200; x += 5) {
      for (int y = 0; y < 200; y += 5) {
        if (grid.getValueAt(x + 2.5, y + 2.5) >= 1.0) {
          cells++;
        }
      }
    }
    double area = collage.stream().mapToDouble(Polygon::getArea).sum();
    assertEquals(cells * CELL * CELL, area, 1e-6);
  }
}
