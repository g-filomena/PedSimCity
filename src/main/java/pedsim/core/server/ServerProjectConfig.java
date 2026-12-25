package pedsim.core.server;

public class ServerProjectConfig {

  private final String projectDir;
  private final String mainClass;

  public ServerProjectConfig(String projectDir, String mainClass) {
    this.projectDir = projectDir;
    this.mainClass = mainClass;
  }

  public String getProjectDir() {
    return projectDir;
  }

  public String getMainClass() {
    return mainClass;
  }
}
