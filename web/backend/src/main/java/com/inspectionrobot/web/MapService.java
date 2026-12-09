package com.inspectionrobot.web;

import org.springframework.beans.factory.annotation.Value;
import org.springframework.http.HttpStatus;
import org.springframework.jdbc.core.JdbcTemplate;
import org.springframework.stereotype.Service;
import org.springframework.web.server.ResponseStatusException;
import org.yaml.snakeyaml.Yaml;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

@Service
public class MapService {
    private final Path mapDirectory;
    private final JdbcTemplate db;

    public MapService(@Value("${robot.workspace}") String workspace, JdbcTemplate db) {
        mapDirectory = Path.of(workspace, "maps");
        this.db = db;
    }

    public List<Map<String, Object>> list() {
        File[] files = mapDirectory.toFile().listFiles((dir, name) -> name.endsWith(".yaml"));
        if (files == null) return List.of();
        return Arrays.stream(files).map(this::readMap).toList();
    }

    public Map<String, Object> get(String id) {
        return readMap(yamlPath(id).toFile());
    }

    public Path yamlPath(String id) {
        if (id == null || !id.matches("[A-Za-z0-9_-]+")) throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "地图名称无效");
        Path file = mapDirectory.resolve(id + ".yaml");
        if (!Files.isRegularFile(file)) throw new ResponseStatusException(HttpStatus.NOT_FOUND, "地图不存在");
        return file;
    }

    public void saveMappingStart(String id, Map<?, ?> pose) throws IOException {
        var values = List.of(pose.get("x"), pose.get("y"), pose.get("yaw"));
        Files.writeString(yamlPath(id), "\nmapping_start_pose: " + values + "\n", StandardOpenOption.APPEND);
    }

    private Map<String, Object> readMap(File file) {
        try (FileInputStream input = new FileInputStream(file)) {
            Map<String, Object> data = new Yaml().load(input);
            String id = file.getName().replaceFirst("\\.yaml$", "");
            String imageName = data.get("image").toString();
            Path image = file.toPath().getParent().resolve(imageName).normalize();
            List<?> origin = (List<?>) data.get("origin");
            double resolution = ((Number) data.get("resolution")).doubleValue();
            double x = ((Number) origin.get(0)).doubleValue();
            double y = ((Number) origin.get(1)).doubleValue();
            double yaw = ((Number) origin.get(2)).doubleValue();
            db.update("INSERT OR REPLACE INTO map_catalog VALUES(?,?,?,?,?,?,?,?)",
                id, id, file.getAbsolutePath(), image.toString(), resolution, x, y, yaw);
            var map = new HashMap<>(Map.of("id", id, "name", id, "resolution", resolution,
                "origin", List.of(x, y, yaw), "imageUrl", "/api/maps/" + id + "/image"));
            if (data.get("mapping_start_pose") instanceof List<?> start && start.size() == 3
                    && start.stream().allMatch(value -> value instanceof Number number && Double.isFinite(number.doubleValue()))) {
                map.put("mappingStartPose", Map.of("x", start.get(0), "y", start.get(1), "yaw", start.get(2)));
            }
            return map;
        } catch (IOException exception) {
            throw new IllegalStateException(exception);
        }
    }

    public File image(String id) {
        get(id);
        Path image = mapDirectory.resolve(id + ".yaml");
        try (FileInputStream input = new FileInputStream(image.toFile())) {
            Map<String, Object> data = new Yaml().load(input);
            Path file = image.getParent().resolve(data.get("image").toString()).normalize();
            return file.toFile();
        } catch (IOException exception) {
            throw new IllegalStateException(exception);
        }
    }
}
