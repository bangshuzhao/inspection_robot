package com.inspectionrobot.web;

import jakarta.annotation.PreDestroy;
import org.springframework.beans.factory.annotation.Value;
import org.springframework.context.event.EventListener;
import org.springframework.boot.context.event.ApplicationReadyEvent;
import org.springframework.http.HttpStatus;
import org.springframework.stereotype.Service;
import org.springframework.web.server.ResponseStatusException;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import java.util.concurrent.TimeUnit;

@Service
public class RobotProcessService {
    private final Path workspace;
    private final Path webDirectory;
    private final Path dataDirectory;
    private final MapService maps;
    private Process gateway;
    private Process car;
    private Process mapping;
    private Process navigation;
    private String activeMap;

    public RobotProcessService(@Value("${robot.workspace}") String workspace,
                               @Value("${robot.data-dir}") String dataDirectory,
                               MapService maps) {
        this.workspace = Path.of(workspace);
        this.webDirectory = Path.of(System.getProperty("user.dir"));
        this.dataDirectory = Path.of(dataDirectory).toAbsolutePath();
        this.maps = maps;
    }

    @EventListener(ApplicationReadyEvent.class)
    public void startGateway() {
        gateway = start("ros-gateway", "source /opt/ros/humble/setup.bash && source "
            + quote(workspace.resolve("install/local_setup.bash").toString())
            + " && exec python3 " + quote(webDirectory.resolve("ros/gateway.py").toString()));
    }

    public synchronized void startCar() {
        if (alive(car)) return;
        car = launch("car", "robot_bringup start_car.launch.py visualize:=false rviz:=false");
    }

    public synchronized void stopCar() {
        stop(navigation);
        navigation = null;
        stop(mapping);
        mapping = null;
        stop(car);
        car = null;
        activeMap = null;
    }

    public synchronized void startMapping() {
        requireCar();
        stop(navigation);
        navigation = null;
        mapping = launch("mapping", "robot_bringup mapping.launch.py");
        activeMap = null;
    }

    public synchronized void stopMapping() {
        stop(mapping);
        mapping = null;
    }

    public synchronized void stopNavigation() {
        stop(navigation);
        navigation = null;
        activeMap = null;
    }

    public synchronized void startNavigation(String mapId) {
        requireCar();
        Path yaml = maps.yamlPath(mapId);
        stop(mapping);
        mapping = null;
        stop(navigation);
        navigation = launch("navigation", "robot_bringup navigation.launch.py map:=" + quote(yaml.toString()));
        activeMap = mapId;
    }

    public synchronized Map<String, Object> state() {
        String mode = alive(mapping) ? "MAPPING" : alive(navigation) ? "NAVIGATION" : alive(car) ? "READY" : "STOPPED";
        return Map.of("mode", mode, "carRunning", alive(car), "mappingRunning", alive(mapping),
            "navigationRunning", alive(navigation), "activeMap", activeMap == null ? "" : activeMap);
    }

    public synchronized void saveMap(String name) {
        if (!name.matches("[A-Za-z0-9_-]+")) throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "地图名称只能包含字母、数字、下划线和短横线");
        if (!alive(mapping)) throw new ResponseStatusException(HttpStatus.CONFLICT, "请先启动建图");
        Path prefix = workspace.resolve("maps").resolve(name);
        Process saver = rosCommand("map-saver", "ros2 run nav2_map_server map_saver_cli -t /map -f "
            + quote(prefix.toString()) + " --fmt pgm");
        try {
            if (!saver.waitFor(90, TimeUnit.SECONDS)) {
                saver.destroyForcibly();
                throw new ResponseStatusException(HttpStatus.GATEWAY_TIMEOUT, "地图保存超时");
            }
            if (saver.exitValue() != 0) throw new ResponseStatusException(HttpStatus.BAD_GATEWAY, "地图保存失败，请查看 map-saver.log");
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

    private Process start(String name, String command) {
        try {
            Path logs = dataDirectory.resolve("logs");
            Files.createDirectories(logs);
            File output = logs.resolve(name + ".log").toFile();
            return new ProcessBuilder("bash", "-lc", command)
                .directory(workspace.toFile())
                .redirectErrorStream(true)
                .redirectOutput(ProcessBuilder.Redirect.appendTo(output))
                .start();
        } catch (java.io.IOException exception) {
            throw new IllegalStateException(exception);
        }
    }

    private void requireCar() {
        if (!alive(car)) throw new ResponseStatusException(HttpStatus.CONFLICT, "请先启动整机");
    }

    private boolean alive(Process process) {
        return process != null && process.isAlive();
    }

    private void stop(Process process) {
        if (!alive(process)) return;
        process.descendants().forEach(ProcessHandle::destroy);
        process.destroy();
        try {
            if (!process.waitFor(8, TimeUnit.SECONDS)) {
                process.descendants().forEach(ProcessHandle::destroyForcibly);
                process.destroyForcibly();
            }
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            process.descendants().forEach(ProcessHandle::destroyForcibly);
            process.destroyForcibly();
        }
    }

    private String quote(String value) {
        return "'" + value.replace("'", "'\\''") + "'";
    }

    @PreDestroy
    public void close() {
        stopCar();
        stop(gateway);
    }
}
