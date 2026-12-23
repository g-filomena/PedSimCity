package pedsim.core.engine;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.GeometryFactory;
import pedsim.core.agents.Agent;
import pedsim.core.parameters.Pars;
import pedsim.core.utilities.StringEnum.Hour;
import pedsim.core.utilities.StringEnum.Learner;
import pedsim.core.utilities.StringEnum.Vulnerable;
import sim.graph.EdgeGraph;
import sim.routing.Route;

/** The volumes a walked route is counted into are the ones the exporter reads back. */
class StreetVolumesTest {
  private static final int STREET = 30;
  private boolean exportRoutes;

  @BeforeEach
  void keepNoRoutes() {
    exportRoutes = Pars.exportRoutes;
    Pars.exportRoutes = false;
  }

  @AfterEach
  void restore() {
    Pars.exportRoutes = exportRoutes;
  }

  /** Learning declares its agent types and no hours, while its agents report the hour. */
  @Test
  void aModuleWithoutHoursCountsByAgentType() {
    FlowHandler flows = walk(new ScenarioConfig(Learner.values(), null), Learner.LEARNER);
    assertEquals(1, volume(flows, Learner.LEARNER, null));
    assertEquals(0, volume(flows, Learner.NOT_LEARNER, null));
  }

  @Test
  void aModuleWithHoursCountsByAgentTypeAndHour() {
    Vulnerable type = Vulnerable.values()[0];
    FlowHandler flows = walk(new ScenarioConfig(Vulnerable.values(), Hour.values()), type);
    assertEquals(1, volume(flows, type, Hour.H08));
    assertEquals(0, volume(flows, type, Hour.H09));
  }

  private static FlowHandler walk(ScenarioConfig config, Enum<?> agentType) {
    EdgeGraph street =
        new EdgeGraph(
            new GeometryFactory()
                .createLineString(new Coordinate[] {new Coordinate(0, 0), new Coordinate(3, 4)}));
    street.setID(STREET);
    Route route = new Route();
    route.edgesSequence = List.of(street);
    FlowHandler flows = new PedSimCity(1, 0, config).flowHandler;
    flows.updateFlowsData(new Agent(), route, agentType, List.of(Hour.H08));
    return flows;
  }

  private static int volume(FlowHandler flows, Enum<?> agentType, Enum<?> hour) {
    return Exporter.cellVolume(flows.volumesMap.get(STREET), agentType, hour);
  }
}
