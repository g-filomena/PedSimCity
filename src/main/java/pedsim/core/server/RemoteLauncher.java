package pedsim.core.server;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.util.ArrayList;
import java.util.List;
import pedsim.core.utilities.LoggerUtil;

/**
 * Handles launching and stopping the simulation on a remote server via SSH.
 */
public class RemoteLauncher {

  /** Where Maven leaves the classpath of the dependencies, in the server's checkout. */
  private static final String CLASSPATH_FILE = "target/classpath.txt";

  // --- SSH / remote env config (defaults from server.properties; override via setters) ---
  private String sshPath = ServerConfig.sshExecutable();
  private String keyPath = ServerConfig.sshKey();
  private String server = ServerConfig.serverHost();

  // Project-specific remote config (editable after init)
  private String projectDir;
  private String mainClass;

  // Remote Java toolchain
  private String javaBinDir = ServerConfig.javaBinDir();
  private String maven = ServerConfig.maven();

  private String lastPid = null;

  public RemoteLauncher(ServerProjectConfig projectConfig) {
    this.projectDir = projectConfig.getProjectDir();
    this.mainClass = projectConfig.getMainClass();
  }

  // -------------------------
  // Getters & setters
  // -------------------------
  public String getSshPath() {
    return sshPath;
  }

  public void setSshPath(String sshPath) {
    this.sshPath = sshPath;
  }

  public String getKeyPath() {
    return keyPath;
  }

  public void setKeyPath(String keyPath) {
    this.keyPath = keyPath;
  }

  public String getServer() {
    return server;
  }

  public void setServer(String server) {
    this.server = server;
  }

  public String getProjectDir() {
    return projectDir;
  }

  public void setProjectDir(String projectDir) {
    this.projectDir = projectDir;
  }

  public String getMainClass() {
    return mainClass;
  }

  public void setMainClass(String mainClass) {
    this.mainClass = mainClass;
  }

  public String getJavaBinDir() {
    return javaBinDir;
  }

  public void setJavaBinDir(String javaBinDir) {
    this.javaBinDir = javaBinDir;
  }

  public String getMaven() {
    return maven;
  }

  public void setMaven(String maven) {
    this.maven = maven;
  }

  public String getLastPid() {
    return lastPid;
  }

  // -------------------------
  // Public API
  // -------------------------

  /**
   * Runs a simulation remotely over SSH.
   *
   * <p>Took a {@code PedSimCityApplet} until the AWT GUI was removed: it read the run's parameters
   * out of the panel's text fields and wrote progress back into the panel's log area. It now takes
   * the argument string directly and logs like everything else, which also means a remote run is
   * reproducible from what is written down rather than from what was typed into a window.
   *
   * @param fullArgs the command line to run on the server, e.g. {@code --headless --cityName=Torino}
   */
  public Process runOnServer(String fullArgs) {
    String remoteCmd = buildRemoteCommand(fullArgs);

    LoggerUtil.getLogger().info("[SERVER][CMD] " + remoteCmd);

    try {
      ProcessBuilder pb = sshCommand(remoteCmd);
      pb.redirectErrorStream(true);
      Process proc = pb.start();

      new Thread(
              () -> {
                try (BufferedReader reader =
                    new BufferedReader(new InputStreamReader(proc.getInputStream()))) {
                  String line;
                  while ((line = reader.readLine()) != null) {
                    if (line.matches("\\d+")) {
                      lastPid = line.trim();
                      LoggerUtil.getLogger().info("[SERVER] PID: " + lastPid);
                    } else {
                      LoggerUtil.getLogger().info("[SERVER] " + line);
                    }
                  }
                } catch (Exception ex) {
                  LoggerUtil.getLogger().warning("Error reading server output: " + ex.getMessage());
                }
              })
          .start();
      return proc;

    } catch (IOException e) {
      LoggerUtil.getLogger().severe("SSH Error: " + e.getMessage());
      return null;
    }
  }

  /**
   * Stops the remote simulation, by PID when one was captured and otherwise by main class.
   *
   * <p>The {@code pkill -f} fallback matches on the main class name, which also appears in the ssh
   * command line that carries it. Killing on a pattern that matches your own invocation kills the
   * shell running it - collect the PIDs in one call and kill them in the next.
   */
  public void stopOnServer() {
    String killCmd = lastPid != null ? "kill " + lastPid : "pkill -f " + mainClass;
    try {
      sshCommand(killCmd).start();
      LoggerUtil.getLogger().info("[SERVER] Sent kill command (" + killCmd + ")");
    } catch (IOException e) {
      LoggerUtil.getLogger().severe("SSH Error: " + e.getMessage());
    }
  }

  // -------------------------
  // Command line
  // -------------------------

  private static final String USAGE =
      """
      Runs a simulation on the configured server over SSH.

        java -cp "target/classes;<deps>" pedsim.core.server.RemoteLauncher \\
            --remoteMainClass=pedsim.night.launcher.NightLauncher \\
            [--remoteProjectDir=...] [--sshKey=...] [--server=user@host] \\
            [--javaBinDir=...] [--maven=...] \\
            -- --headless --cityName=Torino --days=1

        java ... pedsim.core.server.RemoteLauncher --stop --remoteMainClass=...

      Everything after -- (and anything not listed above) is passed to the remote run.
      Defaults come from server.properties.

      Note: the remote command does a git pull and compiles there with Maven, so it runs committed code.
      Uncommitted work has to be shipped by hand: copy the build over and run java there.\
      """;

  /**
   * Runs the simulation on the server from the command line.
   *
   * <p><b>Console versus log, in the one class where both are right.</b> Everything this launcher
   * observes - the command it issued, the remote PID, the server's own output, an SSH failure -
   * goes to {@link LoggerUtil}, like every other run. {@link #USAGE} is the exception: help text is
   * the program's output rather than a record of what it did, and a thirty-line reference prefixed
   * {@code INFO:} on every row is not help. So the diagnosis is logged and the reference text is
   * printed.
   *
   * @param args launcher options, then the run's own arguments
   */
  public static void main(String[] args) throws Exception {
    if (args.length == 0 || List.of(args).contains("--help")) {
      System.out.println(USAGE);
      return;
    }

    String mainClass = null;
    String projectDir = ServerConfig.remoteProjectDir("");
    String keyOverride = null;
    String serverOverride = null;
    String javaBinOverride = null;
    String mavenOverride = null;
    boolean stop = false;
    List<String> passThrough = new ArrayList<>();
    boolean afterSeparator = false;

    for (String arg : args) {
      if (afterSeparator) {
        passThrough.add(arg);
      } else if ("--".equals(arg)) {
        afterSeparator = true;
      } else if ("--stop".equals(arg)) {
        stop = true;
      } else if (arg.startsWith("--remoteMainClass=")) {
        mainClass = value(arg);
      } else if (arg.startsWith("--remoteProjectDir=")) {
        projectDir = value(arg);
      } else if (arg.startsWith("--maven=")) {
        mavenOverride = value(arg);
      } else if (arg.startsWith("--sshKey=")) {
        keyOverride = value(arg);
      } else if (arg.startsWith("--server=")) {
        serverOverride = value(arg);
      } else if (arg.startsWith("--javaBinDir=")) {
        javaBinOverride = value(arg);
      } else {
        passThrough.add(arg);
      }
    }

    if (mainClass == null || mainClass.isBlank()) {
      LoggerUtil.getLogger().severe("--remoteMainClass is required.");
      System.out.println(USAGE);
      return;
    }

    RemoteLauncher launcher = new RemoteLauncher(new ServerProjectConfig(projectDir, mainClass));
    if (keyOverride != null) {
      launcher.setKeyPath(keyOverride);
    }
    if (serverOverride != null) {
      launcher.setServer(serverOverride);
    }
    if (javaBinOverride != null) {
      launcher.setJavaBinDir(javaBinOverride);
    }
    if (mavenOverride != null) {
      launcher.setMaven(mavenOverride);
    }

    if (launcher.getServer().isBlank()) {
      LoggerUtil.getLogger()
          .severe(
              "No server configured: set server.host in server.properties, or pass"
                  + " --server=user@host.");
      return;
    }

    if (stop) {
      launcher.stopOnServer();
      return;
    }

    Process proc = launcher.runOnServer(String.join(" ", passThrough));
    if (proc == null) {
      System.exit(1);
    }
    // The output reader runs on its own thread, so without this the JVM would exit before the
    // first line of the remote run arrived.
    System.exit(proc.waitFor());
  }

  private static String value(String arg) {
    return arg.substring(arg.indexOf('=') + 1).trim();
  }

  // -------------------------
  // Internals
  // -------------------------

  /** Build the ssh invocation, including {@code -i <key>} only when a key path is configured. */
  private ProcessBuilder sshCommand(String remoteCmd) {
    List<String> args = new ArrayList<>();
    args.add(sshPath);
    if (!keyPath.isBlank()) {
      args.add("-i");
      args.add(keyPath);
    }
    args.add(server);
    args.add(remoteCmd);
    return new ProcessBuilder(args);
  }

  /**
   * The command the server runs: pull, compile with Maven, run on the classes and the dependencies
   * Maven resolves there.
   */
  String buildRemoteCommand(String fullArgs) {
    boolean ownJdk = !javaBinDir.isBlank();
    String java = ownJdk ? javaBinDir + "/java" : "java";
    // Maven compiles with the JDK of JAVA_HOME, not with the java on the PATH.
    String mvn = ownJdk ? "JAVA_HOME=" + javaBinDir + "/.. " + maven : maven;

    return "echo '>> Checking Java version' && "
        + java
        + " -version && "
        + "cd "
        + projectDir
        + " && "
        + "echo '>> pulling repo' && git pull && "
        + "echo '>> compiling sources' && "
        + mvn
        + " -B -q -Pall-modules compile dependency:build-classpath"
        + " -DincludeScope=runtime -Dmdep.outputFile="
        + CLASSPATH_FILE
        + " && "
        + "echo '>> running simulation' && "
        + java
        + " -XX:+UseNUMA -XX:+UseParallelGC -Xmx256G "
        + "-cp \"target/classes:$(cat "
        + CLASSPATH_FILE
        + ")\" "
        + mainClass
        + " "
        + fullArgs;
  }
}
