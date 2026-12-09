package com.inspectionrobot.web;

import org.springframework.boot.ApplicationArguments;
import org.springframework.boot.ApplicationRunner;
import org.springframework.beans.factory.annotation.Value;
import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.security.core.userdetails.User;
import org.springframework.security.core.userdetails.UserDetails;
import org.springframework.security.core.userdetails.UserDetailsService;
import org.springframework.security.core.userdetails.UsernameNotFoundException;
import org.springframework.security.crypto.password.PasswordEncoder;
import org.springframework.stereotype.Service;

@Service
public class UserService implements UserDetailsService, ApplicationRunner {
    private final JdbcTemplate db;
    private final PasswordEncoder passwords;
    private final String adminPassword;

    public UserService(JdbcTemplate db, PasswordEncoder passwords,
                       @Value("${robot.admin-password}") String adminPassword) {
        this.db = db;
        this.passwords = passwords;
        this.adminPassword = adminPassword;
    }

    @Override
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
            } else {
                db.update("INSERT INTO app_user(username,password_hash,role) VALUES(?,?,?)",
                    "admin", passwords.encode(adminPassword), "ADMIN");
            }
        }
    }

    @Override
    public UserDetails loadUserByUsername(String username) {
        return db.query("SELECT username,password_hash,role,enabled FROM app_user WHERE username=?", rs -> {
            if (!rs.next()) throw new UsernameNotFoundException(username);
            return User.withUsername(rs.getString("username"))
                .password(rs.getString("password_hash"))
                .roles(rs.getString("role"))
                .disabled(rs.getInt("enabled") == 0)
                .build();
        }, username);
    }
}
