package com.inspectionrobot.web;

import org.springframework.beans.factory.annotation.Value;
import org.springframework.http.MediaType;
import org.springframework.stereotype.Service;
import org.springframework.web.client.RestClient;
import org.springframework.web.client.RestClientException;

import java.util.Map;

@Service
public class RosGatewayClient {
    private final RestClient client;

    public RosGatewayClient(@Value("${robot.gateway-url}") String url) {
        client = RestClient.builder().baseUrl(url).build();
    }

    @SuppressWarnings("unchecked")
    public Map<String, Object> state() {
        try {
            return client.get().uri("/internal/state").retrieve().body(Map.class);
        } catch (RestClientException exception) {
            return Map.of("rosOnline", false, "mapReady", false, "poseReady", false, "nav2Ready", false);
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
    public Map<String, Object> startNavigation(Object body) {
        return client.post().uri("/internal/navigation/start").contentType(MediaType.APPLICATION_JSON)
            .body(body).retrieve().body(Map.class);
    }

    public Map<String, Object> navigation(String id) {
        return client.get().uri("/internal/navigation/{id}", id).retrieve().body(Map.class);
    }

    public void cancelNavigation(String id) {
        client.post().uri("/internal/navigation/{id}/cancel", id).retrieve().toBodilessEntity();
    }

    public void initialPose(Object body) {
        client.post().uri("/internal/initialpose").contentType(MediaType.APPLICATION_JSON)
            .body(body).retrieve().toBodilessEntity();
    }
}
