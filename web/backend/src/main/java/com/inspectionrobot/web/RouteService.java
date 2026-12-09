package com.inspectionrobot.web;

import org.springframework.http.HttpStatus;
import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;
import org.springframework.web.server.ResponseStatusException;

import java.util.List;
import java.util.Map;

@Service
public class RouteService {
    private final JdbcTemplate db;

    public RouteService(JdbcTemplate db) {
        this.db = db;
    }

    @Transactional(readOnly = true)
    public List<Map<String, Object>> list() {
        List<Map<String, Object>> routes = db.queryForList("SELECT id,name,map_id AS mapId,created_by AS createdBy,created_at AS createdAt FROM route ORDER BY updated_at DESC");
        routes.forEach(route -> route.put("points", points(((Number) route.get("id")).longValue())));
        return routes;
    }

    @Transactional(readOnly = true)
    public Map<String, Object> get(long id) {
        Map<String, Object> route;
        try {
            route = db.queryForMap("SELECT id,name,map_id AS mapId,created_by AS createdBy FROM route WHERE id=?", id);
        } catch (org.springframework.dao.EmptyResultDataAccessException exception) {
            throw new ResponseStatusException(HttpStatus.NOT_FOUND, "路线不存在");
        }
        route.put("points", points(id));
        return route;
    }

    @Transactional
    public long create(String name, String mapId, List<Map<String, Object>> points, String username) {
        long id = db.queryForObject("INSERT INTO route(name,map_id,created_by) VALUES(?,?,?) RETURNING id", Long.class, name, mapId, username);
        savePoints(id, points);
        return id;
    }

    @Transactional
    public void update(long id, String name, String mapId, List<Map<String, Object>> points) {
        if (db.update("UPDATE route SET name=?,map_id=?,updated_at=CURRENT_TIMESTAMP WHERE id=?", name, mapId, id) == 0) {
            throw new ResponseStatusException(HttpStatus.NOT_FOUND, "路线不存在");
        }
        db.update("DELETE FROM route_point WHERE route_id=?", id);
        savePoints(id, points);
    }

    @Transactional
    public void delete(long id) {
        db.update("DELETE FROM route_point WHERE route_id=?", id);
        if (db.update("DELETE FROM route WHERE id=?", id) == 0) {
            throw new ResponseStatusException(HttpStatus.NOT_FOUND, "路线不存在");
        }
    }

    record Submission(long id, List<Map<String, Object>> points) {}

    @Transactional
    public Submission reserveNavigation(long routeId, String mapId, String gatewayId, String username) {
        // The first statement takes SQLite's writer lock. Route metadata, points and reservation
        // therefore belong to one revision, including when another connection edits the route.
        List<Long> ids = db.queryForList("""
            INSERT INTO navigation_task(gateway_id,map_id,route_id,username,status)
            SELECT ?,map_id,id,?,'SUBMITTED' FROM route WHERE id=? AND map_id=?
            AND NOT EXISTS (SELECT 1 FROM navigation_task WHERE status IN ('SUBMITTED','RUNNING','CANCELING'))
            RETURNING id
            """, Long.class, gatewayId, username, routeId, mapId);
        if (ids.isEmpty()) {
            Map<String, Object> route = get(routeId);
            throw new ResponseStatusException(HttpStatus.CONFLICT, mapId.equals(route.get("mapId"))
                ? "当前已有导航任务" : "请先启动路线对应的地图");
        }
        List<Map<String, Object>> snapshot = points(routeId);
        validatePoints(snapshot);
        long id = ids.getFirst();
        db.update("INSERT INTO operation_log(username,action,object_type,object_id) VALUES(?,'START_ROUTE','task',?)",
            username, Long.toString(id));
        return new Submission(id, snapshot);
    }

    private void validatePoints(List<Map<String, Object>> points) {
        if (points == null || points.isEmpty()) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "路线至少需要一个点位");
        }
        for (Map<String, Object> point : points) {
            if (point == null || !finite(point.get("x")) || !finite(point.get("y"))
                    || !finite(point.getOrDefault("yaw", 0))) {
                throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "路线点位坐标和朝向必须为有限数值");
            }
        }
    }

    private boolean finite(Object value) {
        return value instanceof Number number && Double.isFinite(number.doubleValue());
    }

    private List<Map<String, Object>> points(long routeId) {
        return db.queryForList("SELECT x,y,yaw FROM route_point WHERE route_id=? ORDER BY seq", routeId);
    }

    private void savePoints(long routeId, List<Map<String, Object>> points) {
        validatePoints(points);
        for (int i = 0; i < points.size(); i++) {
            Map<String, Object> point = points.get(i);
            db.update("INSERT INTO route_point(route_id,seq,x,y,yaw) VALUES(?,?,?,?,?)", routeId, i,
                ((Number) point.get("x")).doubleValue(), ((Number) point.get("y")).doubleValue(),
                ((Number) point.getOrDefault("yaw", 0)).doubleValue());
        }
    }
}
