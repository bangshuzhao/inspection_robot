package com.inspectionrobot.web;

import org.springframework.beans.factory.annotation.Value;
import org.springframework.http.HttpStatus;
import org.springframework.http.MediaType;
import org.springframework.http.HttpMethod;
import org.springframework.http.client.BufferingClientHttpRequestFactory;
import org.springframework.http.client.SimpleClientHttpRequestFactory;
import org.springframework.web.client.RestClientResponseException;
import org.springframework.web.client.ResourceAccessException;
import org.springframework.web.server.ResponseStatusException;
import org.springframework.stereotype.Service;
import org.springframework.web.client.RestClient;
import org.springframework.web.client.RestClientException;

import java.util.Map;

@Service
public class RosGatewayClient {
    private final RestClient client;

    public RosGatewayClient(@Value("${robot.gateway-url}") String url) {
        var factory = new SimpleClientHttpRequestFactory();
        factory.setConnectTimeout(2000);
        factory.setReadTimeout(6000);
        // The Python HTTP server reads JSON by Content-Length. Buffer small commands, not map responses.
        var fixedLengthPosts = new BufferingClientHttpRequestFactory(factory, (uri, method) -> method == HttpMethod.POST);
        client = RestClient.builder().baseUrl(url).requestFactory(fixedLengthPosts).build();
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> state() {
        try {
            return client.get().uri("/internal/state").retrieve().body(Map.class);
        } catch (RestClientException exception) {
            var failure = failure(exception);
            return Map.of("gatewayStatus", failure.getStatusCode().value(), "gatewayError", failure.getReason(),
                "rosOnline", false, "carReady", false, "nav2Ready", false,
                "slamReady", false, "poseReady", false, "poseConfirmed", false);
        }
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> map() {
        return client.get().uri("/internal/robot/map").retrieve().body(Map.class);
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> cloud() {
        return client.get().uri("/internal/robot/cloud").retrieve().body(Map.class);
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> costmaps() {
        return client.get().uri("/internal/robot/costmaps").retrieve().body(Map.class);
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> startNavigation(Object body) {
        return client.post().uri("/internal/navigation/start").contentType(MediaType.APPLICATION_JSON)
            .body(body).retrieve().body(Map.class);
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> navigation(String id) {
        return client.get().uri("/internal/navigation/{id}", id).retrieve().body(Map.class);
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> recoverNavigation(String id) {
        return client.get().uri("/internal/navigation/{id}/recover", id).retrieve().body(Map.class);
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> cancelNavigation(String id) {
        return client.post().uri("/internal/navigation/{id}/cancel", id).retrieve().body(Map.class);
    }

    static ResponseStatusException failure(RestClientException error) {
        if (error instanceof RestClientResponseException http) {
            String detail = http.getResponseBodyAsString();
            if (errorBody(http).get("message") instanceof String message) detail = message;
            return new ResponseStatusException(http.getStatusCode(), detail.isBlank() ? http.getMessage() : detail, error);
        }
        HttpStatus status = error instanceof ResourceAccessException ? HttpStatus.SERVICE_UNAVAILABLE : HttpStatus.BAD_GATEWAY;
        return new ResponseStatusException(status, error.getMessage(), error);
    }

    static boolean missingTask(RestClientResponseException http) {
        var body = errorBody(http);
        return Boolean.TRUE.equals(body.get("taskMissing")) || "导航任务不存在".equals(body.get("message"));
    }

    static Map<?, ?> errorBody(RestClientResponseException http) {
        try {
            Map<?, ?> body = http.getResponseBodyAs(Map.class);
            if (body != null) return body;
        } catch (RuntimeException ignored) {
            // The original text is retained when the upstream did not send JSON.
        }
        return Map.of();
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> retireNavigation(String id) {
        return client.post().uri("/internal/navigation/{id}/retire", id).retrieve().body(Map.class);
    }

    public void initialPose(Object body) {
        client.post().uri("/internal/initialpose").contentType(MediaType.APPLICATION_JSON)
            .body(body).retrieve().toBodilessEntity();
    }

    public void cmdVel(Object body) {
        client.post().uri("/internal/robot/cmd_vel").contentType(MediaType.APPLICATION_JSON)
            .body(body).retrieve().toBodilessEntity();
    }

    public void stopRobot() {
        client.post().uri("/internal/robot/stop").contentType(MediaType.APPLICATION_JSON)
            .body(Map.of()).retrieve().toBodilessEntity();
    }

    public void haltRoute() {
        client.post().uri("/internal/navigation/halt").retrieve().toBodilessEntity();
    }

    public void resetLocalization() {
        resetLocalization(Map.of());
    }

    public void resetLocalization(Map<String, Object> options) {
        client.post().uri("/internal/robot/reset-localization").contentType(MediaType.APPLICATION_JSON)
            .body(options).retrieve().toBodilessEntity();
    }
}
