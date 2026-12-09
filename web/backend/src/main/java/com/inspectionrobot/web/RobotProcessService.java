package com.inspectionrobot.web;

import jakarta.annotation.PreDestroy;
import org.springframework.beans.factory.annotation.Value;
import org.springframework.context.event.EventListener;
import org.springframework.boot.context.event.ApplicationReadyEvent;
import org.springframework.http.HttpStatus;
import org.springframework.stereotype.Service;
import org.springframework.web.server.ResponseStatusException;
import tools.jackson.databind.JsonNode;
import tools.jackson.databind.json.JsonMapper;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.UUID;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;

@Service
public class RobotProcessService {
    private static final String IP = "/usr/sbin/ip";
    private static final String CAN_DEVICE = "can0";
    private static final int CAN_BITRATE = 500_000;
    private final Path workspace;
    private final Path webDirectory;
    private final Path dataDirectory;
    private final Path processGroupsFile;
    private final Map<Long, String> processGroups = new HashMap<>();
    private final MapService maps;
    private final RosGatewayClient rosGateway;
    private final JsonMapper json;
    private Process gateway;
    private Process car;
    private Process mapping;
    private Process navigation;
    private String activeMap;

    public RobotProcessService(@Value("${robot.workspace}") String workspace,
                               @Value("${robot.data-dir}") String dataDirectory,
                               MapService maps, RosGatewayClient gateway, JsonMapper json) {
        this.workspace = Path.of(workspace);
        this.webDirectory = Path.of(System.getProperty("user.dir"));
        this.dataDirectory = Path.of(dataDirectory).toAbsolutePath();
        this.processGroupsFile = this.dataDirectory.resolve("ros-process-groups");
        this.maps = maps;
        this.rosGateway = gateway;
        this.json = json;
    }

    @EventListener(ApplicationReadyEvent.class)
    public synchronized void startGateway() {
        cleanupOrphanGroups();
        gateway = start("ros-gateway", "source /opt/ros/humble/setup.bash && source "
            + quote(workspace.resolve("install/local_setup.bash").toString())
            + " && exec python3 " + quote(webDirectory.resolve("ros/gateway.py").toString()));
    }

    public synchronized void startCar() {
        if (alive(car)) return;
        if (alive(mapping) || alive(navigation)) {
            throw new ResponseStatusException(HttpStatus.CONFLICT, "请先停止建图或导航，再启动整机");
        }
        stop(car);
        prepareCan();
        car = launch("car", "robot_bringup start_car.launch.py visualize:=false rviz:=false");
    }

    private void prepareCan() {
        JsonNode link = canLink();
        if (!canConfigured(link)) {
            String error = "配置 can0 失败，请检查 PCAN-USB 和 can0 的免密码配置权限";
            if (canUp(link)) runCanCommand(error, "/usr/bin/sudo", "-n", IP, "link", "set", CAN_DEVICE, "down");
            runCanCommand(error, "/usr/bin/sudo", "-n", IP, "link", "set", CAN_DEVICE, "up", "type", "can",
                "bitrate", Integer.toString(CAN_BITRATE));
            if (!canConfigured(canLink())) {
                throw new ResponseStatusException(HttpStatus.SERVICE_UNAVAILABLE, "can0 未以 500 kbit/s 正常启用");
            }
        }
        if (runCanCommand("读取 CAN 帧失败，请检查 can-utils 和 PCAN-USB", "/usr/bin/candump",
                "-n", "1", "-T", "3000", CAN_DEVICE).isEmpty()) {
            throw new ResponseStatusException(HttpStatus.SERVICE_UNAVAILABLE,
                "can0 已启用（500 kbit/s），但 3 秒内未收到 CAN 帧，请检查底盘供电和 CAN 线");
        }
    }

    private JsonNode canLink() {
        String output = runCanCommand("读取 can0 失败，请检查 PCAN-USB 是否连接", IP,
            "-details", "-json", "link", "show", "dev", CAN_DEVICE);
        JsonNode link = json.readTree(output).path(0);
        if (!"can".equals(link.path("linkinfo").path("info_kind").asText())) {
            throw new ResponseStatusException(HttpStatus.SERVICE_UNAVAILABLE, "can0 不是可配置波特率的 SocketCAN 接口");
        }
        return link;
    }

    private boolean canUp(JsonNode link) {
        for (JsonNode flag : link.path("flags")) {
            if ("UP".equals(flag.asText())) return true;
        }
        return false;
    }

    private boolean canConfigured(JsonNode link) {
        JsonNode can = link.path("linkinfo").path("info_data");
        String state = can.path("state").asText();
        return canUp(link) && can.path("bittiming").path("bitrate").asInt() == CAN_BITRATE
            && !List.of("BUS-OFF", "STOPPED", "SLEEPING").contains(state);
    }

    private String runCanCommand(String message, String... command) {
        Process process = null;
        try {
            process = new ProcessBuilder(command).start();
            if (!process.waitFor(5, TimeUnit.SECONDS)) {
                throw new ResponseStatusException(HttpStatus.GATEWAY_TIMEOUT, message + "：命令超时");
            }
            if (process.exitValue() != 0) {
                String error = new String(process.getErrorStream().readAllBytes(), StandardCharsets.UTF_8).strip();
                throw new ResponseStatusException(HttpStatus.SERVICE_UNAVAILABLE, message + "：" + error);
            }
            return new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).strip();
        } catch (IOException exception) {
            throw new ResponseStatusException(HttpStatus.SERVICE_UNAVAILABLE, message + "：" + exception.getMessage(), exception);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException(exception);
        } finally {
            if (process != null && process.isAlive()) process.destroyForcibly();
        }
    }

    public synchronized void stopCar() {
        RuntimeException failure = null;
        try {
            stopModesAndMotion(alive(car), navigation, mapping);
        } catch (RuntimeException exception) {
            failure = exception;
        }
        try {
            stop(car);
        } catch (RuntimeException exception) {
            if (failure == null) failure = exception;
        }
        if (!alive(car) && !alive(mapping) && !alive(navigation) && alive(gateway)) {
            rosGateway.resetLocalization();
        }
        if (failure != null) throw failure;
        navigation = null;
        mapping = null;
        car = null;
        activeMap = null;
    }

    public synchronized void startMapping() {
        requireCar();
        if (alive(mapping)) return;
        stopModesAndMotion(navigation != null || mapping != null, navigation, mapping);
        rosGateway.resetLocalization(Map.of("captureMappingStart", true));
        navigation = null;
        mapping = launch("mapping", "robot_bringup mapping.launch.py");
        activeMap = null;
    }

    public synchronized void stopMapping() {
        if (mapping == null) return;
        stopModesAndMotion(true, mapping);
        rosGateway.resetLocalization();
        mapping = null;
    }

    public synchronized void stopNavigation() {
        if (navigation == null) return;
        stopModesAndMotion(true, navigation);
        rosGateway.resetLocalization();
        navigation = null;
        activeMap = null;
    }

    public synchronized void startNavigation(String mapId, boolean useMappingStart) {
        requireCar();
        Path yaml = maps.yamlPath(mapId);
        Object startPose = useMappingStart ? maps.get(mapId).get("mappingStartPose") : null;
        stopModesAndMotion(mapping != null || navigation != null, mapping, navigation);
        rosGateway.resetLocalization(startPose == null ? Map.of() : Map.of("initialPose", startPose));
        mapping = null;
        navigation = launch("navigation", "robot_bringup navigation.launch.py map:=" + quote(yaml.toString()));
        activeMap = mapId;
    }

    public synchronized Map<String, Object> state() {
        Map<String, Object> ros = rosGateway.state();
        boolean carReady = alive(car) && Boolean.TRUE.equals(ros.get("carReady"));
        boolean mappingRunning = alive(mapping) && carReady && Boolean.TRUE.equals(ros.get("slamReady"));
        boolean nav2Ready = alive(navigation) && carReady && Boolean.TRUE.equals(ros.get("nav2Ready"));
        String mode = alive(mapping) ? mappingRunning ? "MAPPING" : "STARTING"
            : alive(navigation) ? nav2Ready ? "NAVIGATION" : "STARTING"
            : alive(car) ? carReady ? "READY" : "STARTING" : "STOPPED";
        Map<String, Object> state = new HashMap<>();
        state.put("mode", mode);
        state.put("carRunning", carReady);
        state.put("carProcessRunning", alive(car));
        state.put("mappingRunning", mappingRunning);
        state.put("mappingProcessRunning", alive(mapping));
        state.put("navigationRunning", nav2Ready);
        state.put("navigationProcessRunning", alive(navigation));
        state.put("activeMap", activeMap == null ? "" : activeMap);
        state.put("carReady", carReady);
        state.put("nav2Ready", nav2Ready);
        state.put("poseReady", ros.get("poseReady"));
        state.put("poseConfirmed", ros.get("poseConfirmed"));
        state.put("ros", ros);
        return state;
    }

    public synchronized void commandVelocity(double linearX, double angularZ) {
        if (!Double.isFinite(linearX) || !Double.isFinite(angularZ)
                || Math.abs(linearX) > 0.15 || Math.abs(angularZ) > 0.5) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "超出建图遥控速度范围");
        }
        if ((linearX != 0 || angularZ != 0) && !Boolean.TRUE.equals(state().get("mappingRunning"))) {
            throw new ResponseStatusException(HttpStatus.CONFLICT, "网页遥控仅在建图就绪时启用");
        }
        rosGateway.cmdVel(Map.of("linearX", linearX, "angularZ", angularZ));
    }

    public synchronized void saveMap(String name) {
        if (name == null || !name.matches("[A-Za-z0-9_-]+")) throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "地图名称只能包含字母、数字、下划线和短横线");
        var ros = rosGateway.state();
        if (!alive(mapping) || !alive(car) || !Boolean.TRUE.equals(ros.get("carReady")) || !Boolean.TRUE.equals(ros.get("slamReady")))
            throw new ResponseStatusException(HttpStatus.CONFLICT, "请等待建图就绪");
        Path prefix = workspace.resolve("maps").resolve(name);
        if (Files.exists(prefix.resolveSibling(name + ".yaml")) || Files.exists(prefix.resolveSibling(name + ".pgm")))
            throw new ResponseStatusException(HttpStatus.CONFLICT, "同名地图已存在，请使用新名称");
        Process saver = rosCommand("map-saver", "ros2 run nav2_map_server map_saver_cli -t /map -f "
            + quote(prefix.toString()) + " --fmt pgm");
        try {
            if (!saver.waitFor(90, TimeUnit.SECONDS)) {
                stop(saver);
                throw new ResponseStatusException(HttpStatus.GATEWAY_TIMEOUT, "地图保存超时");
            }
            int exitCode = saver.exitValue();
            stop(saver);
            if (exitCode != 0) throw new ResponseStatusException(HttpStatus.BAD_GATEWAY, "地图保存失败，请查看 map-saver.log");
            if (ros.get("mappingStartPose") instanceof Map<?, ?> startPose) maps.saveMappingStart(name, startPose);
        } catch (IOException exception) {
            throw new IllegalStateException("地图已保存，但写入建图起点失败", exception);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException(exception);
        }
    }

    private Process launch(String name, String command) {
        return rosCommand(name, "ros2 launch " + command);
    }

    private Process rosCommand(String name, String command) {
        return start(name, "source /opt/ros/humble/setup.bash && source "
            + quote(workspace.resolve("install/local_setup.bash").toString())
            + " && exec " + command);
    }

    private synchronized Process start(String name, String command) {
        try {
            Path logs = dataDirectory.resolve("logs");
            Files.createDirectories(logs);
            String marker = UUID.randomUUID().toString();
            ProcessBuilder builder = new ProcessBuilder("setsid", "bash", "-lc", command)
                .directory(workspace.toFile())
                .redirectErrorStream(true)
                .redirectOutput(ProcessBuilder.Redirect.appendTo(logs.resolve(name + ".log").toFile()));
            builder.environment().put("FASTRTPS_DEFAULT_PROFILES_FILE",
                workspace.resolve("install/robot_bringup/share/robot_bringup/config/fastdds.xml").toString());
            builder.environment().put("INSPECTION_ROBOT_GROUP", marker);
            builder.environment().put("ROBOT_DATA_DIR", dataDirectory.toString());
            Process process = builder.start();
            processGroups.put(process.pid(), marker);
            saveProcessGroups();
            return process;
        } catch (java.io.IOException exception) {
            throw new IllegalStateException(exception);
        }
    }

    private void requireCar() {
        if (!alive(car) || !Boolean.TRUE.equals(rosGateway.state().get("carReady"))) {
            throw new ResponseStatusException(HttpStatus.CONFLICT, "请先启动并等待整机就绪");
        }
    }

    private boolean alive(Process process) {
        return process != null && process.isAlive();
    }

    private void stopModesAndMotion(boolean confirmStop, Process... processes) {
        RuntimeException failure = null;
        if (alive(navigation) && alive(gateway) && Arrays.asList(processes).contains(navigation)) {
            try {
                rosGateway.haltRoute();
            } catch (RuntimeException exception) {
                failure = exception;
            }
        }
        for (Process process : processes) {
            try {
                stop(process);
            } catch (RuntimeException exception) {
                if (failure == null) failure = exception;
            }
        }
        if (confirmStop) {
            try {
                rosGateway.stopRobot();
            } catch (RuntimeException exception) {
                if (failure == null) failure = exception;
            }
        }
        if (failure != null) throw failure;
    }

    private void stop(Process process) {
        if (process == null || !processGroups.containsKey(process.pid())) return;
        List<ProcessHandle> tree = new ArrayList<>(process.descendants().toList());
        try {
            signalGroup(process.pid(), "TERM");
            if (!waitForTree(process, tree, 8)) {
                signalGroup(process.pid(), "KILL");
                if (!waitForTree(process, tree, 2)) {
                    throw new ResponseStatusException(HttpStatus.GATEWAY_TIMEOUT, "ROS launch 子进程未退出");
                }
            }
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            tree.forEach(ProcessHandle::destroyForcibly);
            process.destroyForcibly();
            throw new IllegalStateException(exception);
        } catch (java.io.IOException exception) {
            tree.forEach(ProcessHandle::destroyForcibly);
            process.destroyForcibly();
            throw new IllegalStateException(exception);
        }
        processGroups.remove(process.pid());
        saveProcessGroups();
    }

    private void signalGroup(long pid, String signal) throws java.io.IOException, InterruptedException {
        new ProcessBuilder("/bin/kill", "-" + signal, "--", "-" + pid).start().waitFor();
    }

    private boolean waitForTree(Process process, List<ProcessHandle> tree, int seconds)
        throws java.io.IOException, InterruptedException {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(seconds);
        while (process.isAlive() || tree.stream().anyMatch(ProcessHandle::isAlive) || groupAlive(process.pid())) {
            if (System.nanoTime() >= deadline) return false;
            Thread.sleep(50);
        }
        return true;
    }

    private boolean groupAlive(long pid) throws java.io.IOException, InterruptedException {
        return new ProcessBuilder("/bin/kill", "-0", "--", "-" + pid).start().waitFor() == 0;
    }

    private boolean waitForGroup(long pid, int seconds) throws java.io.IOException, InterruptedException {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(seconds);
        while (groupAlive(pid)) {
            if (System.nanoTime() >= deadline) return false;
            Thread.sleep(50);
        }
        return true;
    }

    private void cleanupOrphanGroups() {
        if (!Files.exists(processGroupsFile)) return;
        try {
            for (String line : Files.readAllLines(processGroupsFile)) {
                String[] entry = line.split("\t", 2);
                if (entry.length != 2) continue;
                long pid = Long.parseLong(entry[0]);
                if (!ownsProcessGroup(pid, entry[1])) continue;
                signalGroup(pid, "TERM");
                if (!waitForGroup(pid, 8)) {
                    signalGroup(pid, "KILL");
                    if (!waitForGroup(pid, 2)) throw new IllegalStateException("ROS launch 子进程未退出");
                }
            }
            Files.deleteIfExists(processGroupsFile);
        } catch (java.io.IOException exception) {
            throw new IllegalStateException(exception);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException(exception);
        }
    }

    private boolean ownsProcessGroup(long pgid, String marker) throws java.io.IOException {
        String expected = "INSPECTION_ROBOT_GROUP=" + marker;
        try (var processes = Files.newDirectoryStream(Path.of("/proc"))) {
            for (Path process : processes) {
                try {
                    String stat = Files.readString(process.resolve("stat"));
                    String[] fields = stat.substring(stat.lastIndexOf(')') + 2).split(" ");
                    if (Long.parseLong(fields[2]) != pgid) continue;
                    String environment = new String(Files.readAllBytes(process.resolve("environ")),
                        StandardCharsets.ISO_8859_1);
                    if (Arrays.asList(environment.split("\u0000")).contains(expected)) return true;
                } catch (java.io.IOException | NumberFormatException exception) {
                    // Processes can exit while /proc is being inspected.
                }
            }
        }
        return false;
    }

    private synchronized void saveProcessGroups() {
        try {
            if (processGroups.isEmpty()) {
                Files.deleteIfExists(processGroupsFile);
                return;
            }
            Path temporary = processGroupsFile.resolveSibling(processGroupsFile.getFileName() + ".tmp");
            String records = processGroups.entrySet().stream()
                .map(entry -> entry.getKey() + "\t" + entry.getValue())
                .collect(java.util.stream.Collectors.joining("\n"));
            Files.writeString(temporary, records, StandardCharsets.UTF_8);
            Files.move(temporary, processGroupsFile, StandardCopyOption.ATOMIC_MOVE,
                StandardCopyOption.REPLACE_EXISTING);
        } catch (java.io.IOException exception) {
            throw new IllegalStateException(exception);
        }
    }

    private String quote(String value) {
        return "'" + value.replace("'", "'\\''") + "'";
    }

    @PreDestroy
    public void close() {
        try {
            stopCar();
        } finally {
            stop(gateway);
        }
    }
}
