package com.inspectionrobot.web;

import org.springframework.boot.ApplicationArguments;
import org.springframework.boot.ApplicationRunner;
import org.springframework.beans.factory.annotation.Value;
import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.security.authentication.CredentialsExpiredException;
import org.springframework.security.core.Authentication;
import org.springframework.security.core.authority.SimpleGrantedAuthority;
import org.springframework.security.core.userdetails.User;
import org.springframework.security.core.userdetails.UserDetails;
import org.springframework.security.core.userdetails.UserDetailsService;
import org.springframework.security.core.userdetails.UsernameNotFoundException;
import org.springframework.security.crypto.password.PasswordEncoder;
import org.springframework.session.FindByIndexNameSessionRepository;
import org.springframework.session.Session;
import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;

import java.util.List;

@Service
public class UserService implements UserDetailsService, ApplicationRunner {
    private final JdbcTemplate db;
    private final PasswordEncoder passwords;
    private final String adminPassword;
    private final FindByIndexNameSessionRepository<? extends Session> sessions;

    public UserService(JdbcTemplate db, PasswordEncoder passwords,
                       FindByIndexNameSessionRepository<? extends Session> sessions,
                       @Value("${robot.admin-password}") String adminPassword) {
        this.db = db;
        this.passwords = passwords;
        this.adminPassword = adminPassword;
        this.sessions = sessions;
    }

    @Override
    @Transactional
    public void run(ApplicationArguments args) {
        String hash = db.query("SELECT password_hash FROM app_user WHERE username='admin'",
            rs -> rs.next() ? rs.getString(1) : null);
        boolean oldDefault = hash != null && passwords.matches("admin123", hash);
        if (hash == null || oldDefault) {
            if (adminPassword.isBlank() || "admin123".equals(adminPassword)) {
                throw new IllegalStateException("首次启动或替换旧默认密码时请设置新的 ADMIN_PASSWORD");
            }
            if (oldDefault) {
                db.update("UPDATE app_user SET password_hash=? WHERE username='admin'", passwords.encode(adminPassword));
                revokeSessions("admin");
            } else {
                db.update("INSERT INTO app_user(username,password_hash,role) VALUES(?,?,?)",
                    "admin", passwords.encode(adminPassword), "ADMIN");
            }
        }
    }

    @Override
    public UserDetails loadUserByUsername(String username) {
        return db.query("SELECT u.*, COALESCE(v.version,0) AS session_version FROM app_user u "
            + "LEFT JOIN account_session_version v ON v.username=u.username WHERE u.username=?", rs -> {
            if (!rs.next()) throw new UsernameNotFoundException(username);
            return new SessionUser(username, rs.getString("password_hash"), rs.getString("role"),
                rs.getBoolean("enabled"), rs.getLong("session_version"));
        }, username);
    }

    void revokeSessions(String username) {
        db.update("INSERT INTO account_session_version(username,version) VALUES(?,1) "
            + "ON CONFLICT(username) DO UPDATE SET version=version+1", username);
        sessions.findByPrincipalName(username).keySet().forEach(sessions::deleteById);
    }

    boolean hasCurrentSession(Authentication authentication) {
        if (authentication == null || !authentication.isAuthenticated()
                || !(authentication.getPrincipal() instanceof User user)) return false;
        // Sessions created before versioning may lack a principal index. Require a new login.
        if (user instanceof SessionUser current) {
            Long version = db.queryForObject("SELECT COALESCE((SELECT version FROM account_session_version WHERE username=?),0)",
                Long.class, current.getUsername());
            if (current.version == version) return true;
        }
        throw new CredentialsExpiredException("账号权限或密码已更新，请重新登录");
    }

    private static final class SessionUser extends User {
        private static final long serialVersionUID = 1L;
        private final long version;

        SessionUser(String username, String hash, String role, boolean enabled, long version) {
            super(username, hash, enabled, true, true, true, List.of(new SimpleGrantedAuthority("ROLE_" + role)));
            this.version = version;
        }
    }
}
