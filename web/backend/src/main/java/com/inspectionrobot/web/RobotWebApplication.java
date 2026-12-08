package com.inspectionrobot.web;

import org.springframework.boot.SpringApplication;
import org.springframework.boot.autoconfigure.SpringBootApplication;
import org.springframework.scheduling.annotation.EnableScheduling;

@SpringBootApplication
@EnableScheduling
public class RobotWebApplication {
    public static void main(String[] args) {
        SpringApplication.run(RobotWebApplication.class, args);
    }
}
