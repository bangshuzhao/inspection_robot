package com.inspectionrobot.web;

import tools.jackson.databind.json.JsonMapper;
import org.springframework.core.io.FileSystemResource;
import org.springframework.data.redis.core.StringRedisTemplate;
import org.springframework.http.MediaType;
import org.springframework.http.ResponseEntity;
import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.security.access.prepost.PreAuthorize;
import org.springframework.security.core.Authentication;
import org.springframework.web.bind.annotation.GetMapping;
import org.springframework.web.bind.annotation.PathVariable;
import org.springframework.web.bind.annotation.PostMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RestController;
import org.springframework.web.server.ResponseStatusException;
import org.springframework.http.HttpStatus;

import java.io.File;
import java.time.Duration;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

@RestController
@RequestMapping("/api")
public class RobotController {
    private final RobotProcessService processes;
    private final RosGatewayClient gateway;
    private final MapService maps;
    private final RouteService routes;
    private final JdbcTemplate db;
    private final StringRedisTemplate redis;
    private final JsonMapper json;

    public RobotController(RobotProcessService processes, RosGatewayClient gateway, MapService maps,
                          RouteService routes, JdbcTemplate db, StringRedisTemplate redis,
                          JsonMapper json) {
        this.processes = processes;
        this.gateway = gateway;
        this.maps = maps;
        this.routes = routes;
        this.db = db;
        this.redis = redis;
        this.json = json;
    }

    @GetMapping("/runtime")
    Map<String, Object> runtime() {
        Map<String, Object> state = new HashMap<>(processes.state());
        state.put("ros", gateway.state());
        redis.opsForValue().set("robot:runtime", json.writeValueAsString(state), Duration.ofSeconds(5));
        return state;
    }

    @GetMapping("/robot/map")
    Map<String, Object> map() {
        return gateway.map();
    }

    @GetMapping("/robot/cloud")
    Map<String, Object> cloud() {
        return gateway.cloud();
    }

    @PostMapping("/system/start")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> startCar(Authentication user) {
        processes.startCar();
        log(user.getName(), "START_SYSTEM", "system", null);
        return processes.state();
    }

    @PostMapping("/system/stop")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> stopCar(Authentication user) {
        processes.stopCar();
        log(user.getName(), "STOP_SYSTEM", "system", null);
        return processes.state();
    }

    @PostMapping("/mapping/start")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> startMapping(Authentication user) {
        processes.startMapping();
        log(user.getName(), "START_MAPPING", "system", null);
        return processes.state();
    }

    @PostMapping("/mapping/stop")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> stopMapping(Authentication user) {
        processes.stopMapping();
        log(user.getName(), "STOP_MAPPING", "system", null);
        return processes.state();
    }

    @GetMapping("/maps")
    List<Map<String, Object>> maps() {
        return maps.list();
    }

    @GetMapping("/maps/{id}/image")
    ResponseEntity<FileSystemResource> mapImage(@PathVariable String id) {
        File image = maps.image(id);
        return ResponseEntity.ok().contentType(MediaType.APPLICATION_OCTET_STREAM)
            .body(new FileSystemResource(image));
    }

    @PostMapping("/maps/save")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, String> saveMap(@RequestBody Map<String, String> body, Authentication user) {
        String name = body.get("name");
        processes.saveMap(name);
        maps.get(name);
        log(user.getName(), "SAVE_MAP", "map", name);
        return Map.of("id", name, "message", "地图已保存");
    }

    @PostMapping("/navigation/stop")
    Map<String, Object> stopNavigation(Authentication user) {
        processes.stopNavigation();
        log(user.getName(), "STOP_NAVIGATION_MODE", "system", null);
        return processes.state();
    }

    @PostMapping("/navigation/prepare")
    Map<String, Object> prepareNavigation(@RequestBody Map<String, String> body, Authentication user) {
        String mapId = body.get("mapId");
        processes.startNavigation(mapId);
        log(user.getName(), "START_NAVIGATION_MODE", "map", mapId);
        return processes.state();
    }

    @PostMapping("/robot/initialpose")
    Map<String, Boolean> initialPose(@RequestBody Map<String, Object> body) {
        gateway.initialPose(body);
        return Map.of("ok", true);
    }

    @PostMapping("/navigation/start")
    Map<String, Object> startNavigation(@RequestBody Map<String, Long> body, Authentication user) {
        Map<String, Object> route = routes.get(body.get("routeId"));
        String mapId = route.get("mapId").toString();
        String runningMap = processes.state().get("activeMap").toString();
        if (!mapId.equals(runningMap)) throw new ResponseStatusException(HttpStatus.CONFLICT, "请先启动路线对应的地图");
        Map<String, Object> result = gateway.startNavigation(Map.of("points", route.get("points")));
        String gatewayId = result.get("id").toString();
        long id = db.queryForObject("INSERT INTO navigation_task(gateway_id,map_id,route_id,username,status) VALUES(?,?,?,?,?) RETURNING id",
            Long.class, gatewayId, mapId, body.get("routeId"), user.getName(), result.get("status").toString());
        log(user.getName(), "START_ROUTE", "task", Long.toString(id));
        return Map.of("id", id, "status", result.get("status"));
    }

    @PostMapping("/navigation/{id}/cancel")
    Map<String, Boolean> cancelNavigation(@PathVariable long id, Authentication user) {
        Map<String, Object> task = task(id);
        gateway.cancelNavigation(task.get("gateway_id").toString());
        db.update("UPDATE navigation_task SET status='CANCELING' WHERE id=?", id);
        log(user.getName(), "CANCEL_ROUTE", "task", Long.toString(id));
        return Map.of("ok", true);
    }

    @GetMapping("/navigation/tasks")
    List<Map<String, Object>> navigationTasks() {
        return db.queryForList("SELECT t.id,COALESCE(r.name,'已删除路线') AS routeName,t.map_id AS mapId,"
            + "t.username,t.status,t.started_at AS startedAt,t.ended_at AS endedAt "
            + "FROM navigation_task t LEFT JOIN route r ON r.id=t.route_id ORDER BY t.id DESC LIMIT 50");
    }

    @GetMapping("/navigation/{id}")
    Map<String, Object> navigation(@PathVariable long id) {
        Map<String, Object> task = task(id);
        Map<String, Object> current = gateway.navigation(task.get("gateway_id").toString());
        String status = current.get("status").toString();
        if (List.of("SUCCEEDED", "FAILED", "CANCELED").contains(status)) {
            db.update("UPDATE navigation_task SET status=?,ended_at=CURRENT_TIMESTAMP,result_message=? WHERE id=?",
                status, current.getOrDefault("message", ""), id);
        } else {
            db.update("UPDATE navigation_task SET status=? WHERE id=?", status, id);
        }
        current.put("taskId", id);
        return current;
    }

    private Map<String, Object> task(long id) {
        try {
            return db.queryForMap("SELECT * FROM navigation_task WHERE id=?", id);
        } catch (org.springframework.dao.EmptyResultDataAccessException exception) {
            throw new ResponseStatusException(HttpStatus.NOT_FOUND, "导航任务不存在");
        }
    }

    private void log(String username, String action, String type, String id) {
        db.update("INSERT INTO operation_log(username,action,object_type,object_id) VALUES(?,?,?,?)",
            username, action, type, id);
    }
}
