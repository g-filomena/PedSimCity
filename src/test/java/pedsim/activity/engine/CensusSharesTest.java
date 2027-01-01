package pedsim.activity.engine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.DoubleSummaryStatistics;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import sim.field.geo.VectorLayer;
import sim.util.geo.AttributeValue;
import sim.util.geo.MasonGeometry;

/** The shares of women, retirees, students and workers of each zone reach the population. */
class CensusSharesTest {

  @Test
  void aShareIsReadAsNumberOrAsText() {
    assertEquals(0.25, ActivityEnvironment.zoneValueOrNaN(zone(0.25), "retiree_pct"));
    assertEquals(0.25, ActivityEnvironment.zoneValueOrNaN(zone("0.25"), "retiree_pct"));
  }

  @Test
  void aColumnTheCensusDoesNotProvideIsNotZero() {
    assertTrue(Double.isNaN(ActivityEnvironment.zoneValueOrNaN(zone(0.25), "worker_pct")));
  }

  @Test
  void aValueThatIsNotANumberStopsTheRun() {
    assertThrows(
        IllegalArgumentException.class,
        () -> ActivityEnvironment.zoneValueOrNaN(zone("unknown"), "retiree_pct"));
  }

  @Tag("slow")
  @ParameterizedTest
  @CsvSource({
    "Torino, female_pct retiree_pct student_pct worker_pct",
    "Liverpool, female_pct retiree_pct student_pct"
  })
  void theSharesOfACityAreNumbersAndDifferAcrossZones(String city, String shares) throws Exception {
    Path file = Path.of("src", "main", "resources", city, city + "_censusData.gpkg");
    VectorLayer layer = new VectorLayer();
    VectorLayer.readGPKG(file.toUri().toURL(), layer);
    assertFalse(layer.getGeometries().isEmpty());
    for (String share : shares.split(" ")) {
      DoubleSummaryStatistics values = new DoubleSummaryStatistics();
      for (MasonGeometry zone : layer.getGeometries()) {
        assertInstanceOf(Number.class, zone.getAttributes().get(share).getValue(), share);
        values.accept(ActivityEnvironment.zoneValueOrNaN(zone, share));
      }
      assertTrue(values.getMin() >= 0.0 && values.getMax() <= 1.0, share + ": " + values);
      assertTrue(values.getMax() - values.getMin() > 0.1, share + ": " + values);
    }
  }

  private static MasonGeometry zone(Object retirees) {
    MasonGeometry zone =
        new MasonGeometry(new GeometryFactory().createPoint(new Coordinate(0.0, 0.0)));
    zone.getAttributes().put("retiree_pct", new AttributeValue(retirees));
    return zone;
  }
}
