package pedsim.core.server;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** The command a remote run is made of. */
class RemoteLauncherTest {

  private static RemoteLauncher launcher() {
    RemoteLauncher launcher =
        new RemoteLauncher(
            new ServerProjectConfig("checkout", "pedsim.core.launcher.CoreLauncher"));
    launcher.setMaven("mvn");
    launcher.setJavaBinDir("");
    return launcher;
  }

  @Test
  void theModelRunsOnWhatMavenCompiledAndResolved() {
    String command = launcher().buildRemoteCommand("--headless --cityName=Torino");

    assertTrue(command.contains(" && mvn -B -q -Pall-modules compile dependency:build-classpath"));
    String file = command.replaceAll("(?s).*-Dmdep\\.outputFile=(\\S+).*", "$1");
    assertTrue(command.contains("-cp \"target/classes:$(cat " + file + ")\""), command);
    assertTrue(command.endsWith("pedsim.core.launcher.CoreLauncher --headless --cityName=Torino"));
  }

  @Test
  void aGivenJdkCompilesTheModelToo() {
    RemoteLauncher launcher = launcher();
    launcher.setJavaBinDir("/opt/jdk-21/bin");
    String command = launcher.buildRemoteCommand("");

    assertTrue(command.contains("JAVA_HOME=/opt/jdk-21/bin/.. mvn "), command);
    assertTrue(command.contains("&& /opt/jdk-21/bin/java -XX"), command);
    assertFalse(command.contains("&& java "), command);
  }
}
