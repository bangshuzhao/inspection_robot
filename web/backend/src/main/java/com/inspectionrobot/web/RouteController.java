package com.inspectionrobot.web;

import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.security.access.prepost.PreAuthorize;
import org.springframework.security.core.Authentication;
import org.springframework.web.bind.annotation.DeleteMapping;
import org.springframework.web.bind.annotation.GetMapping;
import org.springframework.web.bind.annotation.PathVariable;
import org.springframework.web.bind.annotation.PostMapping;
import org.springframework.web.bind.annotation.PutMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RestController;

import java.util.List;
import java.util.Map;

@RestController
@RequestMapping("/api/routes")
public class RouteController {
    private final RouteService routes;
    private final JdbcTemplate db;
    private final MapService maps;

    public RouteController(RouteService routes, JdbcTemplate db, MapService maps) {
        this.routes = routes;
        this.db = db;
        this.maps = maps;
    }

    @GetMapping
    List<Map<String, Object>> list() {
        return routes.list();
    }

    @PostMapping
    @PreAuthorize("hasAnyRole('USER', 'ADMIN')")
    Map<String, Long> create(@RequestBody Map<String, Object> body, Authentication user) {
        String mapId = body.get("mapId").toString();
        maps.get(mapId);
        long id = routes.create(body.get("name").toString(), mapId, points(body), user.getName());
        log(user.getName(), "CREATE_ROUTE", id);
        return Map.of("id", id);
    }

    @PutMapping("/{id}")
    @PreAuthorize("hasAnyRole('USER', 'ADMIN')")
    Map<String, Boolean> update(@PathVariable long id, @RequestBody Map<String, Object> body, Authentication user) {
        String mapId = body.get("mapId").toString();
        maps.get(mapId);
        routes.update(id, body.get("name").toString(), mapId, points(body));
        log(user.getName(), "UPDATE_ROUTE", id);
        return Map.of("ok", true);
    }

    @DeleteMapping("/{id}")
    @PreAuthorize("hasAnyRole('USER', 'ADMIN')")
    Map<String, Boolean> delete(@PathVariable long id, Authentication user) {
        routes.delete(id);
        log(user.getName(), "DELETE_ROUTE", id);
        return Map.of("ok", true);
    }

    private List<Map<String, Object>> points(Map<String, Object> body) {
        List<?> values = (List<?>) body.get("points");
        return values.stream().map(point -> (Map<String, Object>) point).toList();
    }

    private void log(String username, String action, long id) {
        db.update("INSERT INTO operation_log(username,action,object_type,object_id) VALUES(?,?,?,?)",
            username, action, "route", Long.toString(id));
    }
}
