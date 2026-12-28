import argparse
import json
import math
import sys
from pathlib import Path

VALID_TYPES = {"Recon", "Cargo", "Relay"}
VALID_SHAPES = {"Rectangle", "Circle"}
VALID_FORMATIONS = {"None", "V", "Circle"}


def is_num(v) -> bool:
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def has_lone_surrogate(s: str) -> bool:
    return any(0xD800 <= ord(ch) <= 0xDFFF for ch in s)


def check_surrogates(obj: object, path: str, errors: list[str]) -> None:
    if isinstance(obj, str):
        if has_lone_surrogate(obj):
            errors.append(f"{path}: contains unpaired UTF-16 surrogate")
    elif isinstance(obj, list):
        for idx, item in enumerate(obj):
            check_surrogates(item, f"{path}[{idx}]", errors)
    elif isinstance(obj, dict):
        for k, val in obj.items():
            if isinstance(k, str) and has_lone_surrogate(k):
                errors.append(f"{path}: key contains unpaired UTF-16 surrogate")
            check_surrogates(val, f"{path}.{k}", errors)


INT32_MIN = -2147483648
INT32_MAX = 2147483647
UINT32_MAX = 4294967295


def is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def is_int32(v) -> bool:
    return is_int(v) and INT32_MIN <= v <= INT32_MAX


def is_uint32(v) -> bool:
    return is_int(v) and 0 <= v <= UINT32_MAX


def inside_map(x: float, y: float, w: float, h: float) -> bool:
    return 0.0 <= x < w and 0.0 <= y < h


def point_in_zone(x: float, y: float, z: dict) -> bool:
    pos = z.get("position", {})
    zx, zy = float(pos.get("x", 0.0)), float(pos.get("y", 0.0))
    if z.get("shape") == "Rectangle":
        return zx <= x <= zx + float(z.get("width", 0.0)) and zy <= y <= zy + float(z.get("height", 0.0))
    return math.hypot(x - zx, y - zy) <= float(z.get("radius", 0.0))


def point_blocked(x: float, y: float, hard_zones: list) -> bool:
    return any(point_in_zone(x, y, z) for z in hard_zones)


def validate_scenario(data: object) -> list[str]:
    errors: list[str] = []
    check_surrogates(data, "root", errors)
    if not isinstance(data, dict):
        return ["root: expected a JSON object"]

    if not is_int(data.get("version")) or data["version"] != 1:
        errors.append(f"version: unsupported or invalid version ({data.get('version')!r})")

    m = data.get("map")
    w = h = 0.0
    if not isinstance(m, dict):
        errors.append("map: missing or invalid object")
    else:
        for k in ("width", "height", "cell_size"):
            if not is_num(m.get(k)) or float(m[k]) <= 0.0:
                errors.append(f"map.{k}: must be a finite positive number")
        if is_num(m.get("width")) and is_num(m.get("height")):
            w, h = float(m["width"]), float(m["height"])

    b = data.get("base")
    if not isinstance(b, dict):
        errors.append("base: missing or invalid object")
    else:
        bp = b.get("position")
        if not isinstance(bp, dict) or not is_num(bp.get("x")) or not is_num(bp.get("y")):
            errors.append("base.position: must have finite x and y")
        elif w > 0 and h > 0 and not inside_map(float(bp["x"]), float(bp["y"]), w, h):
            errors.append("base.position: outside map bounds")
        if not is_num(b.get("comm_range")) or float(b["comm_range"]) <= 0.0:
            errors.append("base.comm_range: must be a finite positive number")

    form = data.get("formation", "None")
    if not isinstance(form, str) or form not in VALID_FORMATIONS:
        errors.append(f"formation: invalid value ({form!r})")

    seed = data.get("seed")
    if seed is not None and not is_uint32(seed):
        errors.append(f"seed: must be an integer in [0, {UINT32_MAX}]")

    hard_zones: list[dict] = []
    all_zone_ids: set[str] = set()
    for field in ("obstacles", "no_fly_zones"):
        zones = data.get(field, [])
        if not isinstance(zones, list):
            errors.append(f"{field}: must be an array")
            continue
        for i, z in enumerate(zones):
            ctx = f"{field}[{i}]"
            if not isinstance(z, dict):
                errors.append(f"{ctx}: must be an object")
                continue
            zid = z.get("id")
            if not isinstance(zid, str) or not zid:
                errors.append(f"{ctx}.id: must be a non-empty string")
            elif zid in all_zone_ids:
                errors.append(f"{ctx}.id: duplicate zone id '{zid}'")
            else:
                all_zone_ids.add(zid)
            shape = z.get("shape")
            for dim_key in ("width", "height", "radius"):
                if dim_key in z and z[dim_key] is not None and not is_num(z[dim_key]):
                    errors.append(f"{ctx}.{dim_key}: must be a finite number")
            if not isinstance(shape, str) or shape not in VALID_SHAPES:
                errors.append(f"{ctx}.shape: invalid shape ({shape!r})")
            pos = z.get("position")
            if not isinstance(pos, dict) or not is_num(pos.get("x")) or not is_num(pos.get("y")):
                errors.append(f"{ctx}.position: must have finite x and y")
            else:
                if w > 0 and h > 0 and not inside_map(float(pos["x"]), float(pos["y"]), w, h):
                    errors.append(f"{ctx}.position: outside map bounds")
                if shape == "Rectangle":
                    if not is_num(z.get("width")) or float(z["width"]) <= 0 or not is_num(z.get("height")) or float(z["height"]) <= 0:
                        errors.append(f"{ctx}: rectangle requires positive width and height")
                    else:
                        hard_zones.append(z)
                elif shape == "Circle":
                    if not is_num(z.get("radius")) or float(z["radius"]) <= 0:
                        errors.append(f"{ctx}.radius: circle requires positive radius")
                    else:
                        hard_zones.append(z)

    radars = data.get("radar_zones", [])
    if not isinstance(radars, list):
        errors.append("radar_zones: must be an array")
    else:
        for i, r in enumerate(radars):
            ctx = f"radar_zones[{i}]"
            if not isinstance(r, dict):
                errors.append(f"{ctx}: must be an object")
                continue
            rid = r.get("id")
            if not isinstance(rid, str) or not rid:
                errors.append(f"{ctx}.id: must be a non-empty string")
            elif rid in all_zone_ids:
                errors.append(f"{ctx}.id: duplicate zone id '{rid}'")
            else:
                all_zone_ids.add(rid)
            c = r.get("center")
            if not isinstance(c, dict) or not is_num(c.get("x")) or not is_num(c.get("y")):
                errors.append(f"{ctx}.center: must have finite x and y")
            elif w > 0 and h > 0 and not inside_map(float(c["x"]), float(c["y"]), w, h):
                errors.append(f"{ctx}.center: outside map bounds")
            if not is_num(r.get("radius")) or float(r["radius"]) <= 0:
                errors.append(f"{ctx}.radius: must be positive")
            if not is_num(r.get("cost")) or float(r["cost"]) < 0:
                errors.append(f"{ctx}.cost: must be >= 0")

    if isinstance(b, dict):
        bp = b.get("position")
        if isinstance(bp, dict) and is_num(bp.get("x")) and is_num(bp.get("y")):
            if w > 0 and h > 0 and inside_map(float(bp["x"]), float(bp["y"]), w, h) and point_blocked(float(bp["x"]), float(bp["y"]), hard_zones):
                errors.append("base.position: inside obstacle or no-fly zone")

    uavs = data.get("uavs")
    valid_uav_ids: set[int] = set()
    seen_starts: list[tuple[int, float, float]] = []
    if not isinstance(uavs, list) or not uavs:
        errors.append("uavs: must be a non-empty array")
    else:
        for i, u in enumerate(uavs):
            ctx = f"uavs[{i}]"
            if not isinstance(u, dict):
                errors.append(f"{ctx}: must be an object")
                continue
            uid = u.get("id")
            if not is_int32(uid) or uid <= 0:
                errors.append(f"{ctx}.id: must be a positive 32-bit integer")
            elif uid in valid_uav_ids:
                errors.append(f"{ctx}.id: duplicate UAV id {uid}")
            else:
                valid_uav_ids.add(uid)
            utype = u.get("type")
            if not isinstance(utype, str) or utype not in VALID_TYPES:
                errors.append(f"{ctx}.type: unknown UAV type ({utype!r})")
            if "max_acceleration" in u and u["max_acceleration"] is not None:
                if not is_num(u["max_acceleration"]) or float(u["max_acceleration"]) <= 0.0:
                    errors.append(f"{ctx}.max_acceleration: must be finite and positive")
            if "max_turn_rate_rad_per_sec" in u and u["max_turn_rate_rad_per_sec"] is not None:
                if not is_num(u["max_turn_rate_rad_per_sec"]) or float(u["max_turn_rate_rad_per_sec"]) <= 0.0:
                    errors.append(f"{ctx}.max_turn_rate_rad_per_sec: must be finite and positive")
            if "sensor_duty" in u and u["sensor_duty"] is not None:
                if not is_num(u["sensor_duty"]) or not (0.0 <= float(u["sensor_duty"]) <= 1.0):
                    errors.append(f"{ctx}.sensor_duty: must be between 0 and 1")
            if "payload_weight_kg" in u and u["payload_weight_kg"] is not None:
                if not is_num(u["payload_weight_kg"]) or float(u["payload_weight_kg"]) < 0.0 or not math.isfinite(240.0 + float(u["payload_weight_kg"]) * 20.0):
                    errors.append(f"{ctx}.payload_weight_kg: must be finite and non-negative")
            if "patrol_waypoints" in u and u["patrol_waypoints"] is not None:
                wps = u["patrol_waypoints"]
                if not isinstance(wps, list):
                    errors.append(f"{ctx}.patrol_waypoints: must be an array")
                else:
                    for wi, wp in enumerate(wps):
                        wctx = f"{ctx}.patrol_waypoints[{wi}]"
                        if not isinstance(wp, dict) or not is_num(wp.get("x")) or not is_num(wp.get("y")):
                            errors.append(f"{wctx}: must have finite x and y")
                        elif w > 0 and h > 0:
                            wx, wy = float(wp["x"]), float(wp["y"])
                            if not inside_map(wx, wy, w, h):
                                errors.append(f"{wctx}: outside map bounds")
                            elif point_blocked(wx, wy, hard_zones):
                                errors.append(f"{wctx}: inside obstacle or no-fly zone")
            if not is_num(u.get("max_speed")) or float(u["max_speed"]) <= 0:
                errors.append(f"{ctx}.max_speed: must be positive")
            if not is_num(u.get("battery_pct")) or not (0.0 <= float(u["battery_pct"]) <= 100.0):
                errors.append(f"{ctx}.battery_pct: must be between 0 and 100")
            if not is_num(u.get("comm_range")) or float(u["comm_range"]) <= 0:
                errors.append(f"{ctx}.comm_range: must be positive")
            for pfield in ("position", "target"):
                pt = u.get(pfield)
                if not isinstance(pt, dict) or not is_num(pt.get("x")) or not is_num(pt.get("y")):
                    errors.append(f"{ctx}.{pfield}: must have finite x and y")
                elif w > 0 and h > 0:
                    px, py = float(pt["x"]), float(pt["y"])
                    if not inside_map(px, py, w, h):
                        errors.append(f"{ctx}.{pfield}: outside map bounds")
                    elif point_blocked(px, py, hard_zones):
                        errors.append(f"{ctx}.{pfield}: inside obstacle or no-fly zone")
                if pfield == "position" and isinstance(pt, dict) and is_num(pt.get("x")) and is_num(pt.get("y")):
                    px, py = float(pt["x"]), float(pt["y"])
                    for prev_i, prev_x, prev_y in seen_starts:
                        if math.hypot(px - prev_x, py - prev_y) < 1e-6:
                            errors.append(f"{ctx}.position: overlaps start position with uavs[{prev_i}]")
                    seen_starts.append((i, px, py))

    events = data.get("mission_events", [])
    if events is not None:
        if not isinstance(events, list):
            errors.append("mission_events: must be an array")
        else:
            seen_ev: set[str] = set()
            for i, ev in enumerate(events):
                ctx = f"mission_events[{i}]"
                if not isinstance(ev, dict):
                    errors.append(f"{ctx}: must be an object")
                    continue
                eid = ev.get("id")
                if not isinstance(eid, str) or not eid:
                    errors.append(f"{ctx}.id: must be a non-empty string")
                elif eid in seen_ev:
                    errors.append(f"{ctx}.id: duplicate event id '{eid}'")
                else:
                    seen_ev.add(eid)
                when = ev.get("when")
                if not isinstance(when, dict):
                    errors.append(f"{ctx}.when: must be an object")
                else:
                    wuid = when.get("uavId", when.get("uav_id"))
                    if not is_int32(wuid) or wuid not in valid_uav_ids:
                        errors.append(f"{ctx}.when.uavId: unknown UAV id ({wuid!r})")
                    axis = when.get("axis")
                    if not isinstance(axis, str) or axis not in ("x", "y"):
                        errors.append(f"{ctx}.when.axis: invalid axis ({axis!r})")
                    atl = when.get("atLeast", when.get("at_least"))
                    limit = w if axis == "x" else h
                    if not is_num(atl) or (limit > 0 and not (0.0 <= float(atl) < limit)):
                        errors.append(f"{ctx}.when.atLeast: must be finite and within map bounds")
                targets = ev.get("targets")
                if not isinstance(targets, list) or not targets:
                    errors.append(f"{ctx}.targets: must be a non-empty array")
                else:
                    seen_tu: set[int] = set()
                    for j, tu in enumerate(targets):
                        tctx = f"{ctx}.targets[{j}]"
                        if not isinstance(tu, dict):
                            errors.append(f"{tctx}: must be an object")
                            continue
                        tuid = tu.get("id", tu.get("uav_id"))
                        if not is_int32(tuid) or tuid not in valid_uav_ids:
                            errors.append(f"{tctx}.id: unknown UAV id ({tuid!r})")
                        elif tuid in seen_tu:
                            errors.append(f"{tctx}.id: duplicate target UAV id {tuid}")
                        else:
                            seen_tu.add(tuid)
                        if not is_num(tu.get("x")) or not is_num(tu.get("y")):
                            errors.append(f"{tctx}: must have finite x and y")
                        elif w > 0 and h > 0:
                            tx, ty = float(tu["x"]), float(tu["y"])
                            if not inside_map(tx, ty, w, h):
                                errors.append(f"{tctx}: outside map bounds")
                            elif point_blocked(tx, ty, hard_zones):
                                errors.append(f"{tctx}: inside obstacle or no-fly zone")

    return errors


def collect_files(paths: list[str]) -> tuple[list[Path], list[str]]:
    files: list[Path] = []
    missing: list[str] = []
    for raw in paths:
        p = Path(raw)
        if not p.exists():
            missing.append(f"{raw}: path not found")
        elif p.is_dir():
            found = sorted(p.glob("*.json"))
            if not found:
                missing.append(f"{raw}: no .json files found")
            files.extend(found)
        else:
            files.append(p)
    return files, missing


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate AeroGrid v1 JSON scenario files.")
    parser.add_argument("paths", nargs="*", default=["data/scenarios"], help="JSON file(s) or directory path(s)")
    args = parser.parse_args()

    files, missing = collect_files(args.paths)
    failed = bool(missing)
    for msg in missing:
        print(f"[FAIL] {msg}")

    for path in files:
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            print(f"[FAIL] {path}: {exc}")
            failed = True
            continue
        errs = validate_scenario(data)
        if errs:
            print(f"[FAIL] {path}:")
            for err in errs:
                print(f"  - {err}")
            failed = True
        else:
            print(f"[OK]   {path}")

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
