package com.inspectionrobot.web;

import tools.jackson.databind.json.JsonMapper;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.scheduling.annotation.Scheduled;
import org.springframework.core.io.FileSystemResource;
import org.springframework.data.redis.core.StringRedisTemplate;
import org.springframework.web.bind.annotation.ExceptionHandler;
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
import org.springframework.web.client.HttpClientErrorException;
import org.springframework.web.client.RestClientException;
import org.springframework.web.client.RestClientResponseException;
import org.springframework.web.server.ResponseStatusException;
import org.springframework.http.HttpStatusCode;
import org.springframework.http.HttpStatus;

import java.io.File;
import java.time.Duration;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;

@RestController
@RequestMapping("/api")
public class RobotController {
    private static final Logger LOGGER = LoggerFactory.getLogger(RobotController.class);
    private static final String ACTIVE = "status IN ('SUBMITTED','RUNNING','CANCELING')";
    // Persist only after the mode manager has confirmed exit. A gateway outage may span a backend restart.
    private static final String MODE_EXIT = "导航模式已退出：";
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
        redis.opsForValue().set("robot:runtime", json.writeValueAsString(state), Duration.ofSeconds(5));
        return state;
    }

    @Scheduled(fixedDelay = 2000, initialDelay = 2000)
    public void reconcileNavigationTasks() {
        synchronized (processes) {
            for (long id : activeTaskIds()) {
                try {
                    reconcile(task(id));
                } catch (RestClientException | ResponseStatusException error) {
                    // A transport outage provides no evidence about the outcome of the goal.
                    LOGGER.debug("导航任务 {} 等待网关对账", id, error);
                }
            }
        }
    }

    @ExceptionHandler(RestClientException.class)
    ResponseEntity<Map<String, String>> gatewayError(RestClientException error) {
        return apiError(RosGatewayClient.failure(error));
    }

    @ExceptionHandler(ResponseStatusException.class)
    ResponseEntity<Map<String, String>> apiError(ResponseStatusException error) {
        return ResponseEntity.status(error.getStatusCode()).body(Map.of("message", error.getReason()));
    }

    @GetMapping("/robot/map")
    Map<String, Object> map() {
        return gateway.map();
    }

    @GetMapping("/robot/cloud")
    Map<String, Object> cloud() {
        return gateway.cloud();
    }

    @GetMapping("/robot/costmaps")
    Map<String, Object> costmaps() {
        return gateway.costmaps();
    }

    @PostMapping("/system/start")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> startCar(Authentication user) {
        processes.startCar();
        log(user.getName(), "START_SYSTEM", "system", null);
        return Map.of("ok", true);
    }

    @PostMapping("/system/stop")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> stopCar(Authentication user) {
        synchronized (processes) {
            processes.stopCar();
            retireActiveTasks("整机已停止");
        }
        log(user.getName(), "STOP_SYSTEM", "system", null);
        return Map.of("ok", true);
    }

    @PostMapping("/mapping/start")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> startMapping(Authentication user) {
        synchronized (processes) {
            processes.startMapping();
            retireActiveTasks("已切换到建图模式");
        }
        log(user.getName(), "START_MAPPING", "system", null);
        return Map.of("ok", true);
    }

    @PostMapping("/mapping/stop")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Object> stopMapping(Authentication user) {
        processes.stopMapping();
        log(user.getName(), "STOP_MAPPING", "system", null);
        return Map.of("ok", true);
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
        synchronized (processes) {
            processes.stopNavigation();
            retireActiveTasks("导航模式已停止");
        }
        log(user.getName(), "STOP_NAVIGATION_MODE", "system", null);
        return Map.of("ok", true);
    }

    record NavigationPreparation(String mapId, Boolean useMappingStart) {}

    @PostMapping("/navigation/prepare")
    Map<String, Object> prepareNavigation(@RequestBody NavigationPreparation body, Authentication user) {
        String mapId = body.mapId();
        synchronized (processes) {
            processes.startNavigation(mapId, !Boolean.FALSE.equals(body.useMappingStart()));
            retireActiveTasks("已重新加载导航地图");
        }
        log(user.getName(), "START_NAVIGATION_MODE", "map", mapId);
        return Map.of("ok", true);
    }

    @PostMapping("/robot/initialpose")
    Map<String, Boolean> initialPose(@RequestBody Map<String, Object> body) {
        if (!(body.get("mapId") instanceof String mapId) || mapId.isBlank()) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "请提供选取初始位姿时的 mapId");
        }
        Map<String, Object> pose = Map.of("mapId", mapId, "x", number(body.get("x")), "y", number(body.get("y")),
            "yaw", number(body.getOrDefault("yaw", 0)));
        synchronized (processes) {
            Map<String, Object> state = checkedState();
            if (!mapId.equals(state.get("activeMap"))) {
                throw new ResponseStatusException(HttpStatus.CONFLICT, "初始位姿所属地图与当前导航地图不一致");
            }
            if (!Boolean.TRUE.equals(state.get("navigationProcessRunning")) || !Boolean.TRUE.equals(state.get("carReady"))) {
                throw new ResponseStatusException(HttpStatus.CONFLICT, "请先启动导航进程并等待底盘就绪");
            }
            if (!(state.get("ros") instanceof Map<?, ?> ros) || !Boolean.TRUE.equals(ros.get("localizationReady"))) {
                throw new ResponseStatusException(HttpStatus.CONFLICT, "定位服务尚未就绪，暂不能发布初始位姿");
            }
            if (!activeTaskIds().isEmpty()) throw new ResponseStatusException(HttpStatus.CONFLICT, "请先结束当前导航任务");
            gateway.initialPose(pose);
        }
        return Map.of("ok", true);
    }

    private static double number(Object value) {
        if (value instanceof Number n && Double.isFinite(n.doubleValue())) return n.doubleValue();
        throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "需要有限数值参数");
    }

    private Map<String, Object> checkedState() {
        Map<String, Object> state = processes.state();
        if (state.get("ros") instanceof Map<?, ?> ros && Boolean.FALSE.equals(ros.get("rosOnline"))) {
            int code = ros.get("gatewayStatus") instanceof Number n ? n.intValue() : 503;
            throw new ResponseStatusException(HttpStatusCode.valueOf(code), ros.get("gatewayError") instanceof String detail ? detail : "无法获取 ROS 网关状态");
        }
        return state;
    }

    @PostMapping("/robot/cmd_vel")
    @PreAuthorize("hasRole('ADMIN')")
    Map<String, Boolean> cmdVel(@RequestBody Map<String, Object> body) {
        processes.commandVelocity(number(body.getOrDefault("linearX", 0)), number(body.getOrDefault("angularZ", 0)));
        return Map.of("ok", true);
    }

    @PostMapping("/navigation/start")
    Map<String, Object> startNavigation(@RequestBody Map<String, Long> body, Authentication user) {
        Long routeId = body.get("routeId");
        if (routeId == null) throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "需要 routeId");
        synchronized (processes) {
            Map<String, Object> state = checkedState();
            if (!Boolean.TRUE.equals(state.get("carReady")) || !Boolean.TRUE.equals(state.get("nav2Ready"))) {
                throw new ResponseStatusException(HttpStatus.CONFLICT, "底盘或 Nav2 尚未就绪");
            }
            if (!Boolean.TRUE.equals(state.get("poseReady")) || !Boolean.TRUE.equals(state.get("poseConfirmed"))) {
                throw new ResponseStatusException(HttpStatus.CONFLICT, "请先设置并确认当前定位");
            }
            for (long id : activeTaskIds()) reconcile(task(id));
            String goalId = UUID.randomUUID().toString();
            var reservation = routes.reserveNavigation(routeId, (String) state.get("activeMap"), goalId, user.getName());
            long id = reservation.id();
            try {
                var result = gateway.startNavigation(Map.of("id", goalId, "points", reservation.points()));
                var current = applyState(id, goalId, result);
                current.put("id", id);
                return current;
            } catch (RestClientException error) {
                String detail = RosGatewayClient.failure(error).getReason();
                if (error instanceof RestClientResponseException http && (http.getStatusCode().is4xxClientError()
                        || Boolean.TRUE.equals(RosGatewayClient.errorBody(http).get("notSubmitted")))) {
                    finishTask(id, "FAILED", detail);
                } else {
                    // A lost reply leaves the UUID reserved until Nav2 confirms the outcome.
                    db.update("UPDATE navigation_task SET result_message=? WHERE id=? AND " + ACTIVE, detail, id);
                }
                throw error;
            }
        }
    }

    @PostMapping("/navigation/{id}/cancel")
    Map<String, Object> cancelNavigation(@PathVariable long id, Authentication user) {
        synchronized (processes) {
            var saved = task(id);
            if (active(saved)) {
                if (!"CANCELING".equals(saved.get("status"))) {
                    db.update("UPDATE navigation_task SET status='CANCELING' WHERE id=? AND " + ACTIVE, id);
                    log(user.getName(), "CANCEL_ROUTE", "task", Long.toString(id));
                }
                var current = reconcile(task(id), true);
                if (Boolean.TRUE.equals(current.get("cancelRejected"))) {
                    throw new ResponseStatusException(HttpStatus.CONFLICT, current.get("message").toString());
                }
                return Map.of("ok", true, "status", current.get("status"));
            }
            return Map.of("ok", true, "status", saved.get("status"));
        }
    }

    @GetMapping("/navigation/tasks")
    List<Map<String, Object>> navigationTasks() {
        return db.queryForList("SELECT t.id,COALESCE(r.name,'已删除路线') AS routeName,t.map_id AS mapId,"
            + "t.username,t.status,t.result_message AS message,t.started_at AS startedAt,t.ended_at AS endedAt "
            + "FROM navigation_task t LEFT JOIN route r ON r.id=t.route_id ORDER BY t.id DESC LIMIT 50");
    }

    @GetMapping("/navigation/{id}")
    Map<String, Object> navigation(@PathVariable long id) {
        synchronized (processes) {
            return reconcile(task(id));
        }
    }

    private List<Long> activeTaskIds() {
        return db.queryForList("SELECT id FROM navigation_task WHERE " + ACTIVE, Long.class);
    }

    private boolean active(Map<String, Object> task) {
        return List.of("SUBMITTED", "RUNNING", "CANCELING").contains(task.get("status"));
    }

    private Map<String, Object> reconcile(Map<String, Object> saved) {
        return reconcile(saved, false);
    }

    private Map<String, Object> reconcile(Map<String, Object> saved, boolean explicitCancel) {
        long id = ((Number) saved.get("id")).longValue();
        if (!active(saved)) return savedState(saved);
        String goalId = (String) saved.get("gateway_id");
        String reason = (String) saved.get("result_message");
        if (reason != null && reason.startsWith(MODE_EXIT)) return retireTask(id, goalId, reason);
        Map<String, Object> remote;
        try {
            remote = gateway.navigation(goalId);
        } catch (HttpClientErrorException.NotFound missing) {
            if (!RosGatewayClient.missingTask(missing)) throw missing;
            // Older gateways generated unrelated 32-character IDs that Nav2 cannot look up.
            var state = checkedState();
            boolean actionGone = Boolean.FALSE.equals(state.get("navigationProcessRunning"))
                && state.get("ros") instanceof Map<?, ?> ros && Boolean.FALSE.equals(ros.get("nav2Ready"));
            if (goalId.length() != 36 || actionGone) {
                finishTask(id, "FAILED", "网关无此任务，原 Nav2 目标无法恢复");
                return savedState(task(id));
            }
            remote = gateway.recoverNavigation(goalId);
        }
        if ("CANCELING".equals(saved.get("status")) && active(remote)
                && (explicitCancel || !Boolean.TRUE.equals(remote.get("cancelRejected")))) {
            remote = gateway.cancelNavigation(goalId);
        }
        return applyState(id, goalId, remote);
    }

    private Map<String, Object> applyState(long id, String goalId, Map<String, Object> remote) {
        if (remote == null || !goalId.equals(remote.get("id"))) {
            throw new ResponseStatusException(HttpStatus.BAD_GATEWAY, "网关任务标识不匹配");
        }
        String status = String.valueOf(remote.get("status"));
        String message = String.valueOf(remote.getOrDefault("message", ""));
        switch (status) {
            case "SUCCEEDED", "PARTIAL", "FAILED", "CANCELED" -> finishTask(id, status, message);
            case "RUNNING" -> db.update("UPDATE navigation_task SET status=?,result_message=? WHERE id=? AND "
                + (Boolean.TRUE.equals(remote.get("cancelRejected")) ? ACTIVE : "status IN ('SUBMITTED','RUNNING')")
                + " AND (status<>? OR COALESCE(result_message,'')<>?)", status, message, id, status, message);
            case "CANCELING" -> db.update("UPDATE navigation_task SET status=? WHERE id=? AND status IN ('SUBMITTED','RUNNING')", status, id);
            case "SUBMITTED" -> {
                if (!message.isBlank()) {
                    db.update("UPDATE navigation_task SET result_message=? WHERE id=? AND " + ACTIVE
                        + " AND COALESCE(result_message,'')=''", message, id);
                }
            }
            default -> throw new ResponseStatusException(HttpStatus.BAD_GATEWAY, "未知网关任务状态 " + status);
        }
        var result = new HashMap<>(remote);
        Map<String, Object> persisted = task(id);
        result.putAll(savedState(persisted));
        if (active(persisted) && !message.isBlank()) result.put("message", message);
        return result;
    }

    private Map<String, Object> savedState(Map<String, Object> saved) {
        return Map.of("taskId", saved.get("id"), "status", saved.get("status"),
            "message", saved.get("result_message") == null ? "" : saved.get("result_message"));
    }

    private void finishTask(long id, String status, String message) {
        // Retain the original transport/ROS failure if a later UUID lookup cannot recover the outcome.
        db.update("""
            UPDATE navigation_task SET status=?,ended_at=CURRENT_TIMESTAMP,result_message=CASE
                WHEN ?='FAILED' AND COALESCE(result_message,'')<>'' AND result_message<>?
                THEN result_message || '。' || ? ELSE ? END WHERE id=? AND
            """ + ACTIVE, status, status, message, message, message, id);
    }

    private void retireActiveTasks(String reason) {
        db.update("UPDATE navigation_task SET status='CANCELING',result_message=? WHERE " + ACTIVE, MODE_EXIT + reason);
        for (long id : activeTaskIds()) reconcile(task(id));
    }

    private Map<String, Object> retireTask(long id, String goalId, String reason) {
        try {
            return applyState(id, goalId, gateway.retireNavigation(goalId));
        } catch (HttpClientErrorException.NotFound absent) {
            if (!RosGatewayClient.missingTask(absent)) throw absent;
            finishTask(id, "CANCELED", reason);
            return savedState(task(id));
        }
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
