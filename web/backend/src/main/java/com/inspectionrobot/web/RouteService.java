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

    public List<Map<String, Object>> list() {
        List<Map<String, Object>> routes = db.queryForList("SELECT id,name,map_id AS mapId,created_by AS createdBy,created_at AS createdAt FROM route ORDER BY updated_at DESC");
        routes.forEach(route -> route.put("points", points(((Number) route.get("id")).longValue())));
        return routes;
    }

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

    public void delete(long id) {
        db.update("DELETE FROM route_point WHERE route_id=?", id);
        db.update("DELETE FROM route WHERE id=?", id);
    }

    private List<Map<String, Object>> points(long routeId) {
        return db.queryForList("SELECT x,y,yaw FROM route_point WHERE route_id=? ORDER BY seq", routeId);
    }

    private void savePoints(long routeId, List<Map<String, Object>> points) {
        for (int i = 0; i < points.size(); i++) {
            Map<String, Object> point = points.get(i);
            db.update("INSERT INTO route_point(route_id,seq,x,y,yaw) VALUES(?,?,?,?,?)", routeId, i,
                ((Number) point.get("x")).doubleValue(), ((Number) point.get("y")).doubleValue(),
                ((Number) point.getOrDefault("yaw", 0)).doubleValue());
        }
    }
}
