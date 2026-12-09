package com.inspectionrobot.web;

import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.security.access.prepost.PreAuthorize;
import org.springframework.security.core.Authentication;
import org.springframework.security.crypto.password.PasswordEncoder;
import org.springframework.session.FindByIndexNameSessionRepository;
import org.springframework.session.Session;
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
@RequestMapping("/api/users")
@PreAuthorize("hasRole('ADMIN')")
public class UserController {
    private final JdbcTemplate db;
    private final PasswordEncoder passwords;
    private final FindByIndexNameSessionRepository<? extends Session> sessions;

    public UserController(JdbcTemplate db, PasswordEncoder passwords,
                          FindByIndexNameSessionRepository<? extends Session> sessions) {
        this.db = db;
        this.passwords = passwords;
        this.sessions = sessions;
    }

    @GetMapping
    List<Map<String, Object>> list() {
        return db.queryForList("SELECT id,username,role,enabled,created_at AS createdAt FROM app_user ORDER BY id");
    }

    @PostMapping
    Map<String, Long> create(@RequestBody Map<String, String> body, Authentication user) {
        long id = db.queryForObject("INSERT INTO app_user(username,password_hash,role) VALUES(?,?,?) RETURNING id",
            Long.class, body.get("username"), passwords.encode(body.get("password")), body.get("role"));
        log(user.getName(), "CREATE_USER", Long.toString(id));
        return Map.of("id", id);
    }

    @PutMapping("/{id}")
    Map<String, Boolean> update(@PathVariable long id, @RequestBody Map<String, Object> body, Authentication user) {
        Map<String, Object> previous = db.queryForMap("SELECT username,role FROM app_user WHERE id=?", id);
        String role = body.get("role").toString();
        boolean enabled = Boolean.TRUE.equals(body.get("enabled"));
        db.update("UPDATE app_user SET role=?,enabled=? WHERE id=?",
            role, enabled ? 1 : 0, id);
        String password = (String) body.get("password");
        if (password != null && !password.isBlank()) {
            db.update("UPDATE app_user SET password_hash=? WHERE id=?", passwords.encode(password), id);
        }
        if (!enabled || ("ADMIN".equals(previous.get("role")) && "USER".equals(role))) {
            sessions.findByPrincipalName(previous.get("username").toString()).keySet().forEach(sessions::deleteById);
        }
        log(user.getName(), "UPDATE_USER", Long.toString(id));
        return Map.of("ok", true);
    }

    private void log(String username, String action, String id) {
        db.update("INSERT INTO operation_log(username,action,object_type,object_id) VALUES(?,?,?,?)",
            username, action, "user", id);
    }
}
