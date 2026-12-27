import argparse
import json
import math
import random
from pathlib import Path


UAV_DEFAULTS = {
    "Recon": {"max_speed": 50.0, "comm_range": 240.0},
    "Cargo": {"max_speed": 30.0, "comm_range": 200.0},
    "Relay": {"max_speed": 40.0, "comm_range": 320.0},
}


def point_in_zone(x: float, y: float, zone: dict, pad: float = 12.0) -> bool:
    zx = zone["position"]["x"]
    zy = zone["position"]["y"]
    if zone["shape"] == "Rectangle":
        w = zone["width"]
        h = zone["height"]
        return (zx - pad) <= x <= (zx + w + pad) and (zy - pad) <= y <= (zy + h + pad)
    else:
        r = zone["radius"] + pad
        return math.hypot(x - zx, y - zy) <= r


def point_in_any_zone(x: float, y: float, zones: list[dict], pad: float = 12.0) -> bool:
    return any(point_in_zone(x, y, z, pad=pad) for z in zones)


def cell_is_clear(
    x: float,
    y: float,
    cell_size: float,
    blocked_zones: list[dict],
    extra_pad: float = 4.0,
) -> bool:
    pad = max(cell_size * 0.75, 12.0) + extra_pad
    if point_in_any_zone(x, y, blocked_zones, pad=pad):
        return False
    gx = int(x // cell_size)
    gy = int(y // cell_size)
    pts = (
        ((gx + 0.5) * cell_size, (gy + 0.5) * cell_size),
        (gx * cell_size, gy * cell_size),
        ((gx + 1) * cell_size, gy * cell_size),
        (gx * cell_size, (gy + 1) * cell_size),
        ((gx + 1) * cell_size, (gy + 1) * cell_size),
    )
    for px, py in pts:
        if point_in_any_zone(px, py, blocked_zones, pad=extra_pad):
            return False
    return True


def sample_safe_point(
    rng: random.Random,
    width: float,
    height: float,
    blocked_zones: list[dict],
    margin: float = 30.0,
    max_attempts: int = 500,
    cell_size: float = 20.0,
    existing_points: list[dict] | None = None,
    min_separation: float = 0.0,
) -> dict:
    if width <= 2.0 * margin or height <= 2.0 * margin:
        raise ValueError("Map dimensions too small for safe sampling margin.")
    for _ in range(max_attempts):
        x = round(rng.uniform(margin, width - margin), 2)
        y = round(rng.uniform(margin, height - margin), 2)
        if not (0.0 <= x < width and 0.0 <= y < height):
            continue
        if not cell_is_clear(x, y, cell_size, blocked_zones):
            continue
        if existing_points and min_separation > 0.0:
            if any(math.hypot(x - p["x"], y - p["y"]) < min_separation for p in existing_points):
                continue
        return {"x": x, "y": y}
    raise RuntimeError("Could not find a safe point outside obstacles and no-fly zones.")


def generate_zone(
    rng: random.Random,
    zone_id: str,
    width: float,
    height: float,
    base_pos: dict,
) -> dict:
    shape = rng.choice(["Rectangle", "Circle"])
    margin = 40.0

    for _ in range(300):
        if shape == "Rectangle":
            zw = round(rng.uniform(50.0, min(140.0, width * 0.2)), 2)
            zh = round(rng.uniform(50.0, min(120.0, height * 0.2)), 2)
            zx = round(rng.uniform(margin, width - margin - zw), 2)
            zy = round(rng.uniform(margin, height - margin - zh), 2)
            zone = {
                "id": zone_id,
                "shape": "Rectangle",
                "position": {"x": zx, "y": zy},
                "width": zw,
                "height": zh,
                "radius": 0.0,
            }
        else:
            r = round(rng.uniform(30.0, min(65.0, min(width, height) * 0.12)), 2)
            zx = round(rng.uniform(margin + r, width - margin - r), 2)
            zy = round(rng.uniform(margin + r, height - margin - r), 2)
            zone = {
                "id": zone_id,
                "shape": "Circle",
                "position": {"x": zx, "y": zy},
                "width": 0.0,
                "height": 0.0,
                "radius": r,
            }

        if not point_in_zone(base_pos["x"], base_pos["y"], zone, pad=35.0):
            return zone

    raise RuntimeError(f"Could not place zone {zone_id} safely away from base.")


def build_scenario(
    uav_count: int = 5,
    width: float = 800.0,
    height: float = 600.0,
    cell_size: float = 20.0,
    obstacle_count: int = 3,
    radar_count: int = 2,
    no_fly_count: int = 1,
    formation: str = "None",
    seed: int | None = None,
) -> dict:
    if isinstance(uav_count, bool) or not isinstance(uav_count, int) or uav_count <= 0:
        raise ValueError("uav_count must be a positive integer.")
    if width <= 120.0 or height <= 120.0 or cell_size <= 0.0:
        raise ValueError("Invalid map dimensions or cell_size.")
    if obstacle_count < 0 or radar_count < 0 or no_fly_count < 0:
        raise ValueError("Zone counts must be non-negative.")
    if formation not in {"None", "V", "Circle"}:
        raise ValueError(f"Invalid formation: {formation!r}")
    if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int) or not (0 <= seed <= 4294967295)):
        raise ValueError("seed must be an integer in [0, 4294967295].")

    rng = random.Random(seed)

    base_pos = {
        "x": round(max(60.0, width * 0.1), 2),
        "y": round(max(60.0, height * 0.12), 2),
    }
    base = {
        "position": base_pos,
        "comm_range": 250.0,
    }

    obstacles = [
        generate_zone(rng, f"obs_{i + 1}", width, height, base_pos)
        for i in range(obstacle_count)
    ]
    no_fly_zones = [
        generate_zone(rng, f"nfz_{i + 1}", width, height, base_pos)
        for i in range(no_fly_count)
    ]
    blocked_zones = obstacles + no_fly_zones

    radar_zones = []
    for i in range(radar_count):
        r = round(rng.uniform(55.0, 110.0), 2)
        cx = round(rng.uniform(r + 20.0, width - r - 20.0), 2)
        cy = round(rng.uniform(r + 20.0, height - r - 20.0), 2)
        radar_zones.append(
            {
                "id": f"rad_{i + 1}",
                "center": {"x": cx, "y": cy},
                "radius": r,
                "cost": round(rng.uniform(1.5, 5.0), 2),
            }
        )

    uav_types = ["Recon", "Cargo", "Relay"]
    uavs = []
    placed_starts: list[dict] = []
    for i in range(uav_count):
        uav_type = uav_types[i % len(uav_types)]
        defaults = UAV_DEFAULTS[uav_type]
        start_pos = sample_safe_point(
            rng, width, height, blocked_zones,
            cell_size=cell_size, existing_points=placed_starts, min_separation=25.0,
        )
        placed_starts.append(start_pos)
        target_pos = sample_safe_point(
            rng, width, height, blocked_zones,
            cell_size=cell_size, existing_points=[start_pos], min_separation=max(40.0, 2.0 * cell_size),
        )

        uavs.append(
            {
                "id": i + 1,
                "type": uav_type,
                "position": start_pos,
                "max_speed": defaults["max_speed"],
                "battery_pct": round(rng.uniform(80.0, 100.0), 1),
                "comm_range": defaults["comm_range"],
                "target": target_pos,
            }
        )

    scenario = {
        "version": 1,
        "map": {
            "width": width,
            "height": height,
            "cell_size": cell_size,
        },
        "base": base,
        "uavs": uavs,
        "obstacles": obstacles,
        "radar_zones": radar_zones,
        "no_fly_zones": no_fly_zones,
        "formation": formation,
    }
    if seed is not None:
        scenario["seed"] = seed

    return scenario


def save_scenario(scenario: dict, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8") as f:
        json.dump(scenario, f, indent=2)
    print(f"Scenario generated: {output_path}")


def generate_presets(project_root: Path) -> None:
    scenarios_dir = project_root / "data" / "scenarios"
    presets = {
        "basic.json": dict(
            uav_count=3, width=800.0, height=600.0, obstacle_count=1,
            radar_count=1, no_fly_count=0, formation="None", seed=101
        ),
        "obstacle_test.json": dict(
            uav_count=4, width=900.0, height=700.0, obstacle_count=6,
            radar_count=2, no_fly_count=2, formation="None", seed=202
        ),
        "swarm_test.json": dict(
            uav_count=8, width=1000.0, height=800.0, obstacle_count=3,
            radar_count=2, no_fly_count=1, formation="V", seed=303
        ),
        "demo.json": dict(
            uav_count=6, width=1000.0, height=750.0, obstacle_count=4,
            radar_count=3, no_fly_count=2, formation="Circle", seed=404
        ),
    }

    for filename, params in presets.items():
        scenario = build_scenario(**params)
        save_scenario(scenario, scenarios_dir / filename)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="AeroGrid JSON Scenario Generator")
    parser.add_argument("--seed", type=int, default=None, help="Random seed for deterministic output")
    parser.add_argument("--uav-count", type=int, default=5, help="Number of UAVs")
    parser.add_argument("--width", type=float, default=800.0, help="Map width")
    parser.add_argument("--height", type=float, default=600.0, help="Map height")
    parser.add_argument("--cell-size", type=float, default=20.0, help="Grid cell size")
    parser.add_argument("--obstacles", type=int, default=3, help="Number of obstacles")
    parser.add_argument("--radars", type=int, default=2, help="Number of radar threat zones")
    parser.add_argument("--no-fly", type=int, default=1, help="Number of no-fly zones")
    parser.add_argument(
        "--formation",
        choices=["None", "V", "Circle"],
        default="None",
        help="Initial swarm formation",
    )
    parser.add_argument("--output", type=str, default=None, help="Output JSON file path")
    parser.add_argument(
        "--generate-presets",
        action="store_true",
        help="Generate basic.json, obstacle_test.json, swarm_test.json, and demo.json",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    project_root = Path(__file__).resolve().parent.parent

    if args.generate_presets:
        generate_presets(project_root)
        return

    scenario = build_scenario(
        uav_count=args.uav_count,
        width=args.width,
        height=args.height,
        cell_size=args.cell_size,
        obstacle_count=args.obstacles,
        radar_count=args.radars,
        no_fly_count=args.no_fly,
        formation=args.formation,
        seed=args.seed,
    )

    output_path = (
        Path(args.output)
        if args.output
        else project_root / "data" / "scenarios" / "generated.json"
    )
    save_scenario(scenario, output_path)


if __name__ == "__main__":
    main()