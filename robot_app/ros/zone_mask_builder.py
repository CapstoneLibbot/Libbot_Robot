from __future__ import annotations

import math
from pathlib import Path
import re
from typing import Any, Dict, Optional


class ZoneMaskBuilder:
    """Normalizes backend navigation zones and rasterizes keepout/speed PGM masks."""

    ZONE_POLICIES: Dict[str, Dict[str, Any]] = {
        "KEEP_OUT": {
            "mask_layer": "keepout",
            "mask_value": "LETHAL",
            "blocked_actions": ("GOAL",),
        },
        "SPEED_LIMIT": {
            "mask_layer": "speed",
            "requires_max_speed": True,
            "mask_value": "SPEED_LIMIT",
        },
        "NO_STOP": {"blocked_actions": ("GOAL", "WAIT")},
    }
    ZONE_MASK_LAYERS: Dict[str, Dict[str, str]] = {
        "keepout": {
            "filename_suffix": "keepout_mask",
            "mode": "trinary",
            "launch_argument": "keepout_mask",
            "load_client": "_keepout_mask_load_client",
            "encoding": "LETHAL",
        },
        "speed": {
            "filename_suffix": "speed_mask",
            "mode": "scale",
            "launch_argument": "speed_mask",
            "load_client": "_speed_mask_load_client",
            "encoding": "SPEED_LIMIT",
        },
    }

    def __init__(self, maps_dir: Path) -> None:
        self.maps_dir = Path(maps_dir).resolve()

    @classmethod
    def normalize_zones(cls, zones: list[Dict[str, Any]]) -> list[Dict[str, Any]]:
        normalized: list[Dict[str, Any]] = []
        for index, zone in enumerate(zones):
            if not isinstance(zone, dict):
                raise ValueError(f"Navigation zone {index} must be an object.")
            zone_type = str(zone.get("zone_type", "")).strip().upper()
            policy = cls.ZONE_POLICIES.get(zone_type)
            if policy is None:
                raise ValueError(f"Unsupported navigation zone type '{zone_type}'.")
            bounds = {key: float(zone.get(key)) for key in ("min_x", "min_y", "max_x", "max_y")}
            if not all(math.isfinite(value) for value in bounds.values()):
                raise ValueError("Navigation zone bounds must be finite.")
            if bounds["min_x"] >= bounds["max_x"] or bounds["min_y"] >= bounds["max_y"]:
                raise ValueError("Navigation zone bounds must have positive width and height.")
            width_value = zone.get("width")
            height_value = zone.get("height")
            if (width_value is None) != (height_value is None):
                raise ValueError("Oriented navigation zones must provide both width and height.")
            width = height = None
            if width_value is not None:
                width, height = float(width_value), float(height_value)
                if not math.isfinite(width) or not math.isfinite(height) or width <= 0.0 or height <= 0.0:
                    raise ValueError("Oriented navigation zone dimensions must be positive and finite.")
            try:
                rotation_angle = float(zone.get("rotation_angle", 0.0) or 0.0)
            except (TypeError, ValueError, OverflowError) as exc:
                raise ValueError("Navigation zone rotation must be numeric.") from exc
            if not math.isfinite(rotation_angle):
                raise ValueError("Navigation zone rotation must be finite.")
            max_speed = 0.0
            if policy.get("requires_max_speed"):
                try:
                    max_speed = float(zone.get("max_speed", 0.0) or 0.0)
                except (TypeError, ValueError, OverflowError) as exc:
                    raise ValueError("Navigation zone speed must be numeric.") from exc
                if not math.isfinite(max_speed) or max_speed <= 0.0:
                    raise ValueError("SPEED_LIMIT requires max_speed greater than zero.")
            normalized.append({
                "zone_type": zone_type,
                **bounds,
                "width": width,
                "height": height,
                "rotation_angle": rotation_angle,
                "max_speed": max_speed,
            })
        return normalized

    @staticmethod
    def zone_contains_world(zone: Dict[str, Any], world_x: float, world_y: float) -> bool:
        width, height = zone.get("width"), zone.get("height")
        if width is None or height is None:
            return zone["min_x"] <= world_x <= zone["max_x"] and zone["min_y"] <= world_y <= zone["max_y"]

        center_x = (zone["min_x"] + zone["max_x"]) / 2.0
        center_y = (zone["min_y"] + zone["max_y"]) / 2.0
        dx, dy = world_x - center_x, world_y - center_y
        angle = zone["rotation_angle"]
        cosine, sine = math.cos(angle), math.sin(angle)
        local_x = cosine * dx + sine * dy
        local_y = -sine * dx + cosine * dy
        return abs(local_x) <= width / 2.0 and abs(local_y) <= height / 2.0

    @staticmethod
    def zone_world_corners(zone: Dict[str, Any]) -> list[tuple[float, float]]:
        width, height = zone.get("width"), zone.get("height")
        center_x = (zone["min_x"] + zone["max_x"]) / 2.0
        center_y = (zone["min_y"] + zone["max_y"]) / 2.0
        if width is None or height is None:
            return [
                (zone["min_x"], zone["min_y"]), (zone["min_x"], zone["max_y"]),
                (zone["max_x"], zone["min_y"]), (zone["max_x"], zone["max_y"]),
            ]

        cosine, sine = math.cos(zone["rotation_angle"]), math.sin(zone["rotation_angle"])
        return [
            (center_x + cosine * local_x - sine * local_y,
             center_y + sine * local_x + cosine * local_y)
            for local_x, local_y in (
                (-width / 2.0, -height / 2.0), (-width / 2.0, height / 2.0),
                (width / 2.0, -height / 2.0), (width / 2.0, height / 2.0),
            )
        ]

    @staticmethod
    def counts_by_type(zones: list[Dict[str, Any]]) -> Dict[str, int]:
        counts: Dict[str, int] = {}
        for zone in zones:
            zone_type = zone["zone_type"]
            counts[zone_type] = counts.get(zone_type, 0) + 1
        return counts

    @classmethod
    def required_mask_layers(cls, zones: list[Dict[str, Any]]) -> set[str]:
        return {
            policy["mask_layer"]
            for zone in zones
            if (policy := cls.ZONE_POLICIES.get(zone["zone_type"])) is not None
            and policy.get("mask_layer")
        }

    @classmethod
    def blocking_action(
        cls,
        zones: list[Dict[str, Any]],
        action: str,
        pose: Dict[str, float],
    ) -> Optional[str]:
        action_key = str(action).strip().upper()
        x = float(pose.get("x", 0.0))
        y = float(pose.get("y", 0.0))
        for zone in zones:
            policy = cls.ZONE_POLICIES.get(zone["zone_type"], {})
            if action_key in policy.get("blocked_actions", ()) and cls.zone_contains_world(zone, x, y):
                return str(zone["zone_type"])
        return None

    @staticmethod
    def pgm_dimensions(image_path: Path) -> tuple[int, int]:
        data = image_path.read_bytes()
        index = 0

        def token() -> bytes:
            nonlocal index
            while index < len(data):
                if data[index] in b" \t\r\n\v\f":
                    index += 1
                elif data[index] == ord("#"):
                    while index < len(data) and data[index] not in b"\r\n":
                        index += 1
                else:
                    break
            start = index
            while index < len(data) and data[index] not in b" \t\r\n\v\f#":
                index += 1
            if start == index:
                raise ValueError("The saved map image has an invalid PGM header.")
            return data[start:index]

        if token() not in (b"P2", b"P5"):
            raise ValueError("Saved navigation maps must use a PGM image.")
        width, height = int(token()), int(token())
        max_value = int(token())
        if width <= 0 or height <= 0 or max_value <= 0:
            raise ValueError("The saved map PGM dimensions are invalid.")
        return width, height

    @staticmethod
    def merge_mask_cell(cells: bytearray, offset: int, value: int, config: Dict[str, str]) -> None:
        if config["encoding"] == "LETHAL":
            cells[offset] = max(cells[offset], value)
        elif config["encoding"] == "SPEED_LIMIT":
            cells[offset] = value if cells[offset] == 0 else min(cells[offset], value)
        else:
            raise ValueError(f"Unsupported navigation mask encoding '{config['encoding']}'.")

    def write_masks(
        self,
        map_yaml_path: Path,
        zones: list[Dict[str, Any]],
        speed_multiplier_override: Optional[float] = None,
    ) -> tuple[Dict[str, Path], float, Dict[str, int]]:
        import yaml

        metadata = yaml.safe_load(map_yaml_path.read_text(encoding="utf-8"))
        if not isinstance(metadata, dict) or not isinstance(metadata.get("image"), str):
            raise ValueError("Saved map YAML must define an image file.")
        image_path = (map_yaml_path.parent / metadata["image"]).resolve()
        if self.maps_dir not in image_path.parents or not image_path.is_file():
            raise ValueError("The saved map image is not available in the robot maps directory.")
        width, height = self.pgm_dimensions(image_path)
        resolution = float(metadata.get("resolution", 0.0))
        origin = metadata.get("origin")
        if not math.isfinite(resolution) or resolution <= 0.0 or not isinstance(origin, list) or len(origin) < 3:
            raise ValueError("Saved map YAML has invalid resolution or origin metadata.")
        origin_x, origin_y, origin_yaw = (float(value) for value in origin[:3])
        if not all(math.isfinite(value) for value in (origin_x, origin_y, origin_yaw)):
            raise ValueError("Saved map origin must contain finite coordinates.")

        layer_cells = {layer: bytearray(width * height) for layer in self.ZONE_MASK_LAYERS}
        speed_zones = [
            zone for zone in zones
            if self.ZONE_POLICIES[zone["zone_type"]].get("mask_value") == "SPEED_LIMIT"
        ]
        max_zone_speed = max((zone["max_speed"] for zone in speed_zones), default=1.0)
        speed_multiplier = (
            float(speed_multiplier_override)
            if speed_multiplier_override is not None
            else max_zone_speed / 100.0
        )
        if not math.isfinite(speed_multiplier) or speed_multiplier <= 0.0:
            raise ValueError("Speed filter multiplier must be a positive finite value.")
        cosine, sine = math.cos(origin_yaw), math.sin(origin_yaw)

        for zone in zones:
            policy = self.ZONE_POLICIES[zone["zone_type"]]
            layer = policy.get("mask_layer")
            if layer is None:
                continue
            layer_config = self.ZONE_MASK_LAYERS[layer]
            cells = layer_cells[layer]
            encoding = policy.get("mask_value")
            if encoding == "LETHAL":
                cell_value = 1
            elif encoding == "SPEED_LIMIT":
                cell_value = max(1, min(100, round(zone["max_speed"] / speed_multiplier)))
            else:
                raise ValueError(f"Navigation zone type '{zone['zone_type']}' has no supported mask encoding.")

            corners = self.zone_world_corners(zone)
            local = [
                (cosine * (wx - origin_x) + sine * (wy - origin_y),
                 -sine * (wx - origin_x) + cosine * (wy - origin_y))
                for wx, wy in corners
            ]
            min_col = max(0, int(math.floor(min(p[0] for p in local) / resolution)))
            max_col = min(width - 1, int(math.floor(max(p[0] for p in local) / resolution)))
            min_row = max(0, height - 1 - int(math.floor(max(p[1] for p in local) / resolution)))
            max_row = min(height - 1, height - 1 - int(math.floor(min(p[1] for p in local) / resolution)))
            if max_col < min_col or max_row < min_row:
                continue
            for row in range(min_row, max_row + 1):
                local_y = (height - row - 0.5) * resolution
                for col in range(min_col, max_col + 1):
                    local_x = (col + 0.5) * resolution
                    world_x = origin_x + cosine * local_x - sine * local_y
                    world_y = origin_y + sine * local_x + cosine * local_y
                    if self.zone_contains_world(zone, world_x, world_y):
                        self.merge_mask_cell(cells, row * width + col, cell_value, layer_config)

        # Keep sub-cell zones represented by at least their center cell on the raster.
        for zone in zones:
            policy = self.ZONE_POLICIES[zone["zone_type"]]
            layer = policy.get("mask_layer")
            if layer is None:
                continue
            layer_config = self.ZONE_MASK_LAYERS[layer]
            encoding = policy.get("mask_value")
            cell_value = (
                1 if encoding == "LETHAL"
                else max(1, min(100, round(zone["max_speed"] / speed_multiplier)))
            )
            world_x = (zone["min_x"] + zone["max_x"]) / 2.0
            world_y = (zone["min_y"] + zone["max_y"]) / 2.0
            dx, dy = world_x - origin_x, world_y - origin_y
            col = int(math.floor((cosine * dx + sine * dy) / resolution))
            grid_row = int(math.floor((-sine * dx + cosine * dy) / resolution))
            image_row = height - 1 - grid_row
            if 0 <= col < width and 0 <= image_row < height:
                self.merge_mask_cell(layer_cells[layer], image_row * width + col, cell_value, layer_config)

        stem = re.sub(r"[^A-Za-z0-9_-]", "_", map_yaml_path.stem)
        mask_paths: Dict[str, Path] = {}
        mask_cell_counts: Dict[str, int] = {}

        for layer, config in self.ZONE_MASK_LAYERS.items():
            yaml_path = self.maps_dir / f"{stem}_{config['filename_suffix']}.yaml"
            pgm_path = yaml_path.with_suffix(".pgm")
            cells = layer_cells[layer]
            encoding = config["encoding"]
            with pgm_path.open("w", encoding="ascii", newline="\n") as image:
                image.write(f"P2\n{width} {height}\n255\n")
                for row in range(height):
                    values = []
                    for col in range(width):
                        value = cells[row * width + col]
                        if encoding == "LETHAL":
                            values.append("0" if value else "255")
                        elif encoding == "SPEED_LIMIT":
                            values.append(str(round((100 - value) * 255 / 100)))
                    image.write(" ".join(values) + "\n")
            yaml_path.write_text(
                f"image: {pgm_path.name}\nresolution: {resolution:.12g}\n"
                f"origin: [{origin_x:.12g}, {origin_y:.12g}, {origin_yaw:.12g}]\n"
                f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: {config['mode']}\n",
                encoding="utf-8",
            )
            mask_paths[layer] = yaml_path
            mask_cell_counts[layer] = sum(value != 0 for value in cells)
        return mask_paths, speed_multiplier, mask_cell_counts
