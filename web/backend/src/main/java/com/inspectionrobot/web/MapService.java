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
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.Map;

@Service
public class MapService {
    private final Path mapDirectory;
    private final JdbcTemplate db;
    private final Yaml yaml = new Yaml();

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
        if (!id.matches("[A-Za-z0-9_-]+")) throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "地图名称无效");
        File file = mapDirectory.resolve(id + ".yaml").toFile();
        if (!file.isFile()) throw new ResponseStatusException(HttpStatus.NOT_FOUND, "地图不存在");
        return readMap(file);
    }

    public Path yamlPath(String id) {
        get(id);
        return mapDirectory.resolve(id + ".yaml");
    }

    private Map<String, Object> readMap(File file) {
        try (FileInputStream input = new FileInputStream(file)) {
            Map<String, Object> data = yaml.load(input);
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
            return Map.of("id", id, "name", id, "resolution", resolution,
                "origin", List.of(x, y, yaw), "imageUrl", "/api/maps/" + id + "/image");
        } catch (IOException exception) {
            throw new IllegalStateException(exception);
        }
    }

    public File image(String id) {
        get(id);
        Path image = mapDirectory.resolve(id + ".yaml");
        try (FileInputStream input = new FileInputStream(image.toFile())) {
            Map<String, Object> data = yaml.load(input);
            Path file = image.getParent().resolve(data.get("image").toString()).normalize();
            return file.toFile();
        } catch (IOException exception) {
            throw new IllegalStateException(exception);
        }
    }
}
