#!/usr/bin/env python3
"""Desktop viewer that animates PathPlanner .path files."""

from __future__ import annotations

import argparse
import math
import sys
import time
from bisect import bisect_left
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def load_json(path: Path) -> Dict:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def find_pathplanner_dir(root: Path) -> Optional[Path]:
    candidate = root / "src" / "main" / "deploy" / "pathplanner"
    if candidate.is_dir():
        return candidate
    matches = list(root.glob("**/src/main/deploy/pathplanner"))
    return matches[0] if matches else None


def load_field_size_from_navgrid(pathplanner_dir: Path) -> Optional[Tuple[float, float]]:
    navgrid = pathplanner_dir / "navgrid.json"
    if not navgrid.is_file():
        return None
    data = load_json(navgrid)
    field_size = data.get("field_size")
    if not field_size:
        return None
    try:
        return float(field_size["x"]), float(field_size["y"])
    except (KeyError, TypeError, ValueError):
        return None


def load_calibration(calibration_path: Path) -> Optional[Dict[str, Dict[str, float]]]:
    if not calibration_path.is_file():
        return None
    data = load_json(calibration_path)
    try:
        origin = data["origin_px"]
        far = data["far_px"]
        return {
            "origin_px": {"x": float(origin["x"]), "y": float(origin["y"])},
            "far_px": {"x": float(far["x"]), "y": float(far["y"])},
        }
    except (KeyError, TypeError, ValueError) as exc:
        raise SystemExit(f"Invalid calibration file: {calibration_path} ({exc})")


def field_to_px(
    x: float,
    y: float,
    calibration: Dict[str, Dict[str, float]],
    field_length: float,
    field_width: float,
) -> Tuple[float, float]:
    ox = calibration["origin_px"]["x"]
    oy = calibration["origin_px"]["y"]
    fx = calibration["far_px"]["x"]
    fy = calibration["far_px"]["y"]
    sx = (fx - ox) / field_length if field_length else 0.0
    sy = (fy - oy) / field_width if field_width else 0.0
    return ox + x * sx, oy + y * sy


def field_scale(
    calibration: Dict[str, Dict[str, float]],
    field_length: float,
    field_width: float,
) -> Tuple[float, float]:
    ox = calibration["origin_px"]["x"]
    oy = calibration["origin_px"]["y"]
    fx = calibration["far_px"]["x"]
    fy = calibration["far_px"]["y"]
    sx = (fx - ox) / field_length if field_length else 1.0
    sy = (fy - oy) / field_width if field_width else 1.0
    return sx, sy


def cubic_bezier(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    p3: Tuple[float, float],
    samples: int,
) -> List[Tuple[float, float]]:
    points = []
    if samples < 2:
        samples = 2
    for i in range(samples):
        t = i / (samples - 1)
        u = 1 - t
        x = (
            u * u * u * p0[0]
            + 3 * u * u * t * p1[0]
            + 3 * u * t * t * p2[0]
            + t * t * t * p3[0]
        )
        y = (
            u * u * u * p0[1]
            + 3 * u * u * t * p1[1]
            + 3 * u * t * t * p2[1]
            + t * t * t * p3[1]
        )
        points.append((x, y))
    return points


def sample_path(waypoints: List[Dict], samples_per_segment: int = 60) -> List[Tuple[float, float]]:
    if len(waypoints) < 2:
        return []
    points: List[Tuple[float, float]] = []
    for idx in range(len(waypoints) - 1):
        current = waypoints[idx]
        nxt = waypoints[idx + 1]
        p0 = current["anchor"]
        p1 = current["nextControl"] or p0
        p2 = nxt["prevControl"] or nxt["anchor"]
        p3 = nxt["anchor"]
        segment = cubic_bezier(
            (p0["x"], p0["y"]),
            (p1["x"], p1["y"]),
            (p2["x"], p2["y"]),
            (p3["x"], p3["y"]),
            samples_per_segment,
        )
        if idx > 0:
            segment = segment[1:]
        points.extend(segment)
    return points


def build_arc_length(points: List[Tuple[float, float]]) -> Tuple[List[float], float]:
    if not points:
        return [], 0.0
    cumulative = [0.0]
    total = 0.0
    for i in range(1, len(points)):
        dx = points[i][0] - points[i - 1][0]
        dy = points[i][1] - points[i - 1][1]
        seg = math.hypot(dx, dy)
        total += seg
        cumulative.append(total)
    return cumulative, total


def position_at_distance(
    points: List[Tuple[float, float]],
    cumulative: List[float],
    distance: float,
) -> Tuple[float, float]:
    if not points:
        return 0.0, 0.0
    if distance <= 0:
        return points[0]
    if distance >= cumulative[-1]:
        return points[-1]
    idx = bisect_left(cumulative, distance)
    if idx == 0:
        return points[0]
    prev_dist = cumulative[idx - 1]
    next_dist = cumulative[idx]
    ratio = 0.0 if next_dist == prev_dist else (distance - prev_dist) / (next_dist - prev_dist)
    x0, y0 = points[idx - 1]
    x1, y1 = points[idx]
    return x0 + (x1 - x0) * ratio, y0 + (y1 - y0) * ratio


def pick_path_file(paths_dir: Path, chosen: Optional[str]) -> Path:
    if chosen:
        name = chosen
        if not name.endswith(".path"):
            name += ".path"
        return paths_dir / name

    files = sorted(paths_dir.glob("*.path"))
    if not files:
        raise SystemExit("No .path files found.")
    print("Select a path:")
    for idx, file in enumerate(files, start=1):
        print(f"{idx}) {file.stem}")
    selection = input("Enter selection: ").strip()
    if not selection:
        selection = "1"
    try:
        choice = int(selection)
    except ValueError:
        choice = 1
    if choice < 1 or choice > len(files):
        choice = 1
    return files[choice - 1]


def main() -> None:
    parser = argparse.ArgumentParser(description="PathPlanner path viewer")
    parser.add_argument("--root", required=True, type=Path, help="Repo root")
    parser.add_argument("--path", type=str, default=None, help="Path name to open")
    parser.add_argument("--field-image", type=Path, default=None)
    parser.add_argument("--field-length", type=float, default=None)
    parser.add_argument("--field-width", type=float, default=None)
    parser.add_argument(
        "--calibration-file",
        type=Path,
        default=Path("fields/FE-2026-_REBUILT_Playing_Field.json"),
    )
    parser.add_argument("--speed", type=float, default=1.0, help="Speed multiplier")
    parser.add_argument("--loop", action="store_true")
    args = parser.parse_args()

    root = args.root
    pathplanner_dir = find_pathplanner_dir(root)
    if not pathplanner_dir:
        raise SystemExit("Could not locate src/main/deploy/pathplanner in the project.")
    paths_dir = pathplanner_dir / "paths"

    path_file = pick_path_file(paths_dir, args.path)
    if not path_file.is_file():
        raise SystemExit(f"Path file not found: {path_file}")

    field_image = args.field_image
    if not field_image:
        local_default = Path.cwd() / "fields" / "FE-2026-_REBUILT_Playing_Field.png"
        if local_default.is_file():
            field_image = local_default
        else:
            raise SystemExit(
                "No field image provided. Use --field-image or place fields/FE-2026-_REBUILT_Playing_Field.png in the working directory."
            )
    if not field_image.is_file():
        raise SystemExit(f"Field image not found: {field_image}")

    field_length = args.field_length
    field_width = args.field_width
    if field_length is None or field_width is None:
        size = load_field_size_from_navgrid(pathplanner_dir)
        if size:
            field_length = field_length or size[0]
            field_width = field_width or size[1]
    if field_length is None or field_width is None:
        raise SystemExit("Field size could not be determined. Provide --field-length and --field-width.")

    default_calibration = Path("fields/FE-2026-_REBUILT_Playing_Field.json")
    if default_calibration.is_file():
        calibration = load_calibration(default_calibration)
    elif args.calibration_file.is_file():
        calibration = load_calibration(args.calibration_file)
    else:
        calibration = None
        print("Warning: no calibration file found. Using image corners for mapping.", file=sys.stderr)

    try:
        from PIL import Image
    except ImportError:
        Image = None

    if Image:
        image = Image.open(field_image)
    else:
        import matplotlib.image as mpimg

        image = mpimg.imread(field_image)

    image_width = image.size[0] if Image and hasattr(image, "size") else image.shape[1]
    image_height = image.size[1] if Image and hasattr(image, "size") else image.shape[0]

    import matplotlib.pyplot as plt
    from matplotlib import animation
    from matplotlib.patches import Polygon
    from matplotlib.widgets import Button, Slider

    data = load_json(path_file)
    waypoints = data.get("waypoints", [])
    if len(waypoints) < 2:
        raise SystemExit("Path must have at least two waypoints.")

    path_points = sample_path(waypoints)
    cumulative, total_length = build_arc_length(path_points)
    max_vel = data.get("globalConstraints", {}).get("maxVelocity", 1.0) or 1.0
    duration = total_length / max_vel if total_length > 0 else 1.0

    if calibration:
        display_points = [field_to_px(x, y, calibration, field_length, field_width) for x, y in path_points]
        sx, sy = field_scale(calibration, field_length, field_width)
    else:
        display_points = path_points
        sx, sy = 1.0, 1.0

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_axes([0.05, 0.18, 0.9, 0.75])
    if calibration:
        ax.set_xlim(0, image_width)
        ax.set_ylim(image_height, 0)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.imshow(image, origin="upper")
    else:
        ax.set_xlim(0, field_length)
        ax.set_ylim(0, field_width)
        ax.set_xlabel("Field X (m)")
        ax.set_ylabel("Field Y (m)")
        ax.imshow(image, extent=(0, field_length, 0, field_width), origin="lower")

    if display_points:
        xs, ys = zip(*display_points)
        ax.plot(xs, ys, color="#00c2ff", linewidth=2.0)

    robot_size_m = 31.0 * 0.0254
    robot_width = robot_size_m * abs(sx)
    robot_height = robot_size_m * abs(sy)

    robot_patch = Polygon([(0, 0), (0, 0), (0, 0), (0, 0)], closed=True, color="#ff5ea8", ec="#111111")
    ax.add_patch(robot_patch)
    front_line, = ax.plot([], [], color="#111111", linewidth=2.0)

    time_ax = fig.add_axes([0.05, 0.1, 0.7, 0.03])
    speed_ax = fig.add_axes([0.05, 0.05, 0.7, 0.03])
    play_ax = fig.add_axes([0.8, 0.05, 0.15, 0.08])

    time_slider = Slider(time_ax, "Time", 0.0, duration, valinit=0.0)
    speed_slider = Slider(speed_ax, "Speed", 0.1, 3.0, valinit=args.speed)
    play_button = Button(play_ax, "Play")

    time_text = fig.text(0.8, 0.12, "t=0.00s", fontsize=9)

    playing = {"active": False}
    last_tick = {"time": time.perf_counter()}
    updating_slider = {"active": False}
    loop_enabled = {"active": args.loop}

    def update_robot(current_time: float) -> None:
        distance = (current_time / duration) * total_length if duration > 0 else 0.0
        pos = position_at_distance(path_points, cumulative, distance)
        next_pos = position_at_distance(path_points, cumulative, min(distance + 0.01, total_length))
        if calibration:
            px, py = field_to_px(pos[0], pos[1], calibration, field_length, field_width)
            nx, ny = field_to_px(next_pos[0], next_pos[1], calibration, field_length, field_width)
        else:
            px, py = pos
            nx, ny = next_pos

        angle_rad = math.atan2(ny - py, nx - px)
        cos_a = math.cos(angle_rad)
        sin_a = math.sin(angle_rad)
        hw = robot_width / 2.0
        hh = robot_height / 2.0
        corners = [
            (-hw, -hh),
            (hw, -hh),
            (hw, hh),
            (-hw, hh),
        ]
        rotated = []
        for cx, cy in corners:
            rx = cx * cos_a - cy * sin_a + px
            ry = cx * sin_a + cy * cos_a + py
            rotated.append((rx, ry))
        robot_patch.set_xy(rotated)

        heading_len = robot_width * 0.7
        hx = px + math.cos(angle_rad) * heading_len
        hy = py + math.sin(angle_rad) * heading_len
        front_line.set_data([px, hx], [py, hy])
        time_text.set_text(f"t={current_time:.2f}s / {duration:.2f}s")

    def on_time_change(val) -> None:
        if updating_slider["active"]:
            return
        update_robot(val)
        fig.canvas.draw_idle()

    def toggle_play(event) -> None:
        playing["active"] = not playing["active"]
        play_button.label.set_text("Pause" if playing["active"] else "Play")
        last_tick["time"] = time.perf_counter()

    def on_key(event) -> None:
        if event.key == " ":
            toggle_play(event)
        elif event.key == "left":
            time_slider.set_val(max(0.0, time_slider.val - 0.1))
        elif event.key == "right":
            time_slider.set_val(min(duration, time_slider.val + 0.1))
        elif event.key == "r":
            time_slider.set_val(0.0)
        elif event.key == "l":
            loop_enabled["active"] = not loop_enabled["active"]

    def step(_frame) -> None:
        if not playing["active"]:
            return
        now = time.perf_counter()
        dt = now - last_tick["time"]
        last_tick["time"] = now
        speed = speed_slider.val
        new_time = time_slider.val + dt * speed
        if new_time > duration:
            if loop_enabled["active"]:
                new_time = new_time % duration
            else:
                new_time = duration
                playing["active"] = False
                play_button.label.set_text("Play")
        updating_slider["active"] = True
        time_slider.set_val(new_time)
        updating_slider["active"] = False
        update_robot(new_time)

    time_slider.on_changed(on_time_change)
    play_button.on_clicked(toggle_play)
    fig.canvas.mpl_connect("key_press_event", on_key)

    update_robot(0.0)
    anim = animation.FuncAnimation(fig, step, interval=33, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    import json

    main()
