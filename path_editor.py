#!/usr/bin/env python3
"""Interactive editor for PathPlanner .path files.

Click to add waypoints, drag anchors/handles to edit, and save to a repo.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple


DEFAULT_TEMPLATE = {
    "version": "2025.0",
    "waypoints": [],
    "rotationTargets": [],
    "constraintZones": [],
    "pointTowardsZones": [],
    "eventMarkers": [],
    "globalConstraints": {
        "maxVelocity": 3.0,
        "maxAcceleration": 3.0,
        "maxAngularVelocity": 540.0,
        "maxAngularAcceleration": 720.0,
        "nominalVoltage": 12.0,
        "unlimited": False,
    },
    "goalEndState": {
        "velocity": 0.0,
        "rotation": 0.0,
    },
    "reversed": False,
    "folder": None,
    "idealStartingState": {
        "velocity": 0.0,
        "rotation": 0.0,
    },
    "useDefaultConstraints": True,
}


def load_json(path: Path) -> Dict:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def save_json(path: Path, data: Dict) -> None:
    with path.open("w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)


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


def field_to_px(x: float, y: float, calibration: Dict[str, Dict[str, float]], field_length: float, field_width: float) -> Tuple[float, float]:
    ox = calibration["origin_px"]["x"]
    oy = calibration["origin_px"]["y"]
    fx = calibration["far_px"]["x"]
    fy = calibration["far_px"]["y"]
    sx = (fx - ox) / field_length if field_length else 0.0
    sy = (fy - oy) / field_width if field_width else 0.0
    return ox + x * sx, oy + y * sy


def px_to_field(x: float, y: float, calibration: Dict[str, Dict[str, float]], field_length: float, field_width: float) -> Tuple[float, float]:
    ox = calibration["origin_px"]["x"]
    oy = calibration["origin_px"]["y"]
    fx = calibration["far_px"]["x"]
    fy = calibration["far_px"]["y"]
    sx = (fx - ox) / field_length if field_length else 0.0
    sy = (fy - oy) / field_width if field_width else 0.0
    if sx == 0 or sy == 0:
        return 0.0, 0.0
    return (x - ox) / sx, (y - oy) / sy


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


def sample_path(waypoints: List[Dict], samples_per_segment: int = 40) -> List[Tuple[float, float]]:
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


def prompt_text(prompt: str, default: Optional[str] = None) -> Optional[str]:
    suffix = f" [{default}]" if default is not None else ""
    value = input(f"{prompt}{suffix}: ").strip()
    if not value and default is not None:
        return default
    return value or None


def prompt_float(prompt: str, default: Optional[float] = None) -> Optional[float]:
    suffix = f" [{default}]" if default is not None else ""
    value = input(f"{prompt}{suffix}: ").strip()
    if not value and default is not None:
        return default
    if not value:
        return None
    try:
        return float(value)
    except ValueError:
        print("Invalid number. Keeping previous value.")
        return default


def prompt_bool(prompt: str, default: Optional[bool] = None) -> Optional[bool]:
    suffix = ""
    if default is not None:
        suffix = " [y]" if default else " [n]"
    value = input(f"{prompt}{suffix}: ").strip().lower()
    if not value and default is not None:
        return default
    if value in {"y", "yes", "true", "1"}:
        return True
    if value in {"n", "no", "false", "0"}:
        return False
    return default


def pick_path_file(paths_dir: Path, chosen: Optional[str]) -> Tuple[Path, bool]:
    paths_dir.mkdir(parents=True, exist_ok=True)
    if chosen:
        name = chosen
        if not name.endswith(".path"):
            name += ".path"
        return paths_dir / name, not (paths_dir / name).is_file()

    files = sorted(paths_dir.glob("*.path"))
    print("Select a path:")
    print("0) <New Path>")
    for idx, file in enumerate(files, start=1):
        print(f"{idx}) {file.stem}")
    selection = input("Enter selection: ").strip()
    if not selection:
        selection = "0"
    try:
        choice = int(selection)
    except ValueError:
        choice = 0
    if choice <= 0 or choice > len(files):
        name = prompt_text("Enter new path name")
        if not name:
            raise SystemExit("No path name provided.")
        if not name.endswith(".path"):
            name += ".path"
        return paths_dir / name, True
    return files[choice - 1], False


def build_template(paths_dir: Path) -> Dict:
    for file in sorted(paths_dir.glob("*.path")):
        try:
            data = load_json(file)
        except Exception:
            continue
        data["waypoints"] = []
        data["rotationTargets"] = []
        data["constraintZones"] = data.get("constraintZones", [])
        data["pointTowardsZones"] = data.get("pointTowardsZones", [])
        data["eventMarkers"] = data.get("eventMarkers", [])
        return data
    return json.loads(json.dumps(DEFAULT_TEMPLATE))


class PathEditor:
    def __init__(
        self,
        path_file: Path,
        path_data: Dict,
        field_image,
        field_length: float,
        field_width: float,
        calibration: Optional[Dict[str, Dict[str, float]]],
        image_size: Tuple[int, int],
    ) -> None:
        self.path_file = path_file
        self.data = path_data
        self.waypoints = self.data.get("waypoints", [])
        self.field_image = field_image
        self.field_length = field_length
        self.field_width = field_width
        self.calibration = calibration
        self.image_width, self.image_height = image_size
        self.selected: Optional[Tuple[int, str]] = None
        self.dragging = False
        self.last_drag_field: Optional[Tuple[float, float]] = None
        self.dirty = False

        import matplotlib.pyplot as plt

        self.plt = plt
        self.fig = plt.figure(figsize=(12, 8))
        self.ax_field = self.fig.add_axes([0.05, 0.05, 0.68, 0.9])
        self.ax_panel = self.fig.add_axes([0.76, 0.05, 0.22, 0.9])
        self.ax_panel.axis("off")
        self.fig.canvas.mpl_connect("button_press_event", self.on_click)
        self.fig.canvas.mpl_connect("button_release_event", self.on_release)
        self.fig.canvas.mpl_connect("motion_notify_event", self.on_motion)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)
        self.render()

    def field_to_display(self, x: float, y: float) -> Tuple[float, float]:
        if self.calibration:
            return field_to_px(x, y, self.calibration, self.field_length, self.field_width)
        return x, y

    def display_to_field(self, x: float, y: float) -> Tuple[float, float]:
        if self.calibration:
            return px_to_field(x, y, self.calibration, self.field_length, self.field_width)
        return x, y

    def render(self) -> None:
        self.ax_field.clear()
        if self.calibration and self.image_width and self.image_height:
            self.ax_field.set_xlim(0, self.image_width)
            self.ax_field.set_ylim(self.image_height, 0)
            self.ax_field.set_xticks([])
            self.ax_field.set_yticks([])
            self.ax_field.imshow(self.field_image, origin="upper")
        else:
            self.ax_field.set_xlim(0, self.field_length)
            self.ax_field.set_ylim(0, self.field_width)
            self.ax_field.set_xlabel("Field X (m)")
            self.ax_field.set_ylabel("Field Y (m)")
            self.ax_field.imshow(
                self.field_image,
                extent=(0, self.field_length, 0, self.field_width),
                origin="lower",
            )

        curve = sample_path(self.waypoints)
        if curve:
            curve_display = [self.field_to_display(x, y) for x, y in curve]
            xs, ys = zip(*curve_display)
            self.ax_field.plot(xs, ys, color="#00c2ff", linewidth=2.0, zorder=2)

        for idx, waypoint in enumerate(self.waypoints):
            anchor = waypoint["anchor"]
            ax, ay = self.field_to_display(anchor["x"], anchor["y"])
            is_selected = self.selected == (idx, "anchor")
            self.ax_field.scatter(
                [ax],
                [ay],
                s=60 if is_selected else 45,
                color="#ffd166" if is_selected else "#f0c94d",
                edgecolors="#111111",
                zorder=4,
            )

            for handle_type, color in (("prev", "#f77f00"), ("next", "#2a9d8f")):
                handle = waypoint.get(f"{handle_type}Control")
                if not handle:
                    continue
                hx, hy = self.field_to_display(handle["x"], handle["y"])
                is_handle_selected = self.selected == (idx, handle_type)
                self.ax_field.plot([ax, hx], [ay, hy], color="#bbbbbb", linewidth=1.0, zorder=3)
                self.ax_field.scatter(
                    [hx],
                    [hy],
                    s=50 if is_handle_selected else 35,
                    marker="s",
                    color="#ffd166" if is_handle_selected else color,
                    edgecolors="#111111",
                    zorder=4,
                )

            label = waypoint.get("linkedName")
            if label:
                self.ax_field.text(ax + 5, ay - 5, label, fontsize=8, color="white")

        self.render_panel()
        self.fig.canvas.draw_idle()

    def render_panel(self) -> None:
        self.ax_panel.clear()
        self.ax_panel.axis("off")
        title = self.path_file.name
        status = "*" if self.dirty else ""
        lines = [
            f"Path: {title}{status}",
            "",
            f"Waypoints: {len(self.waypoints)}",
        ]
        if self.selected:
            idx, handle = self.selected
            wp = self.waypoints[idx]
            lines.extend(
                [
                    f"Selected: {handle} #{idx + 1}",
                    f"Name: {wp.get('linkedName')}",
                    f"Anchor: ({wp['anchor']['x']:.2f}, {wp['anchor']['y']:.2f})",
                ]
            )
        lines.extend(
            [
                "",
                "Rotation Targets:",
            ]
        )
        for idx, target in enumerate(self.data.get("rotationTargets", [])):
            lines.append(
                f"  {idx}) pos={target.get('waypointRelativePos')}, rot={target.get('rotationDegrees')}"
            )

        constraints = self.data.get("globalConstraints", {})
        goal = self.data.get("goalEndState", {})
        ideal = self.data.get("idealStartingState", {})
        lines.extend(
            [
                "",
                "Global Constraints:",
                f"  maxVel={constraints.get('maxVelocity')}",
                f"  maxAccel={constraints.get('maxAcceleration')}",
                f"  maxAngVel={constraints.get('maxAngularVelocity')}",
                f"  maxAngAccel={constraints.get('maxAngularAcceleration')}",
                f"  nominalVoltage={constraints.get('nominalVoltage')}",
                f"  unlimited={constraints.get('unlimited')}",
                "",
                "Goal End State:",
                f"  velocity={goal.get('velocity')}",
                f"  rotation={goal.get('rotation')}",
                "",
                "Ideal Starting State:",
                f"  velocity={ideal.get('velocity')}",
                f"  rotation={ideal.get('rotation')}",
                "",
                f"reversed={self.data.get('reversed')}",
                f"useDefaultConstraints={self.data.get('useDefaultConstraints')}",
                "",
                "Keys:",
                "  click: add/select", 
                "  drag: move", 
                "  n: rename", 
                "  p: toggle prev handle",
                "  o: toggle next handle",
                "  backspace: delete",
                "  r: edit rotation targets",
                "  c: edit constraints",
                "  g: edit goal end",
                "  i: edit ideal start",
                "  v: toggle reversed",
                "  u: toggle useDefaultConstraints",
                "  s: save",
                "  q: quit",
            ]
        )

        self.ax_panel.text(0.0, 1.0, "\n".join(lines), va="top", fontsize=8)

    def find_nearest_handle(self, event) -> Optional[Tuple[int, str]]:
        if event.x is None or event.y is None:
            return None
        threshold_px = 10.0
        candidates: List[Tuple[float, int, str]] = []
        for idx, waypoint in enumerate(self.waypoints):
            anchor = waypoint["anchor"]
            ax, ay = self.field_to_display(anchor["x"], anchor["y"])
            anchor_px = self.ax_field.transData.transform((ax, ay))
            dist = math.hypot(anchor_px[0] - event.x, anchor_px[1] - event.y)
            candidates.append((dist, idx, "anchor"))
            for handle_type in ("prev", "next"):
                handle = waypoint.get(f"{handle_type}Control")
                if not handle:
                    continue
                hx, hy = self.field_to_display(handle["x"], handle["y"])
                handle_px = self.ax_field.transData.transform((hx, hy))
                dist = math.hypot(handle_px[0] - event.x, handle_px[1] - event.y)
                candidates.append((dist, idx, handle_type))

        if not candidates:
            return None
        dist, idx, handle = min(candidates, key=lambda item: item[0])
        return (idx, handle) if dist <= threshold_px else None

    def on_click(self, event) -> None:
        if event.inaxes != self.ax_field or event.button != 1:
            return
        handle = self.find_nearest_handle(event)
        if handle:
            self.selected = handle
            self.dragging = True
            if event.xdata is not None and event.ydata is not None:
                self.last_drag_field = self.display_to_field(event.xdata, event.ydata)
            self.render()
            return

        if event.xdata is None or event.ydata is None:
            return
        fx, fy = self.display_to_field(event.xdata, event.ydata)
        name = prompt_text("Linked name (blank for none)")
        self.waypoints.append(
            {
                "anchor": {"x": fx, "y": fy},
                "prevControl": None,
                "nextControl": None,
                "isLocked": False,
                "linkedName": name,
            }
        )
        self.selected = (len(self.waypoints) - 1, "anchor")
        self.dirty = True
        self.render()

    def on_release(self, event) -> None:
        if event.button != 1:
            return
        self.dragging = False
        self.last_drag_field = None

    def on_motion(self, event) -> None:
        if not self.dragging or not self.selected:
            return
        if event.xdata is None or event.ydata is None:
            return
        fx, fy = self.display_to_field(event.xdata, event.ydata)
        idx, handle = self.selected
        waypoint = self.waypoints[idx]
        if handle == "anchor":
            if self.last_drag_field:
                dx = fx - self.last_drag_field[0]
                dy = fy - self.last_drag_field[1]
            else:
                dx = dy = 0.0
            waypoint["anchor"]["x"] = fx
            waypoint["anchor"]["y"] = fy
            if waypoint.get("prevControl"):
                waypoint["prevControl"]["x"] += dx
                waypoint["prevControl"]["y"] += dy
            if waypoint.get("nextControl"):
                waypoint["nextControl"]["x"] += dx
                waypoint["nextControl"]["y"] += dy
            self.last_drag_field = (fx, fy)
        else:
            key = f"{handle}Control"
            waypoint[key] = {"x": fx, "y": fy}
        self.dirty = True
        self.render()

    def toggle_handle(self, handle_type: str) -> None:
        if not self.selected:
            return
        idx, _ = self.selected
        waypoint = self.waypoints[idx]
        key = f"{handle_type}Control"
        if waypoint.get(key):
            waypoint[key] = None
        else:
            anchor = waypoint["anchor"]
            offset = max(self.field_length * 0.03, 0.2)
            dx = -offset if handle_type == "prev" else offset
            waypoint[key] = {"x": anchor["x"] + dx, "y": anchor["y"]}
        self.dirty = True
        self.render()

    def rename_selected(self) -> None:
        if not self.selected:
            return
        idx, _ = self.selected
        waypoint = self.waypoints[idx]
        name = prompt_text("Linked name", waypoint.get("linkedName"))
        waypoint["linkedName"] = name
        self.dirty = True
        self.render()

    def delete_selected(self) -> None:
        if not self.selected:
            return
        idx, handle = self.selected
        waypoint = self.waypoints[idx]
        if handle == "anchor":
            del self.waypoints[idx]
            self.selected = None
        else:
            waypoint[f"{handle}Control"] = None
        self.dirty = True
        self.render()

    def edit_rotation_targets(self) -> None:
        targets = self.data.get("rotationTargets", [])
        print("Rotation targets:")
        for idx, target in enumerate(targets):
            print(f"{idx}) pos={target.get('waypointRelativePos')} rot={target.get('rotationDegrees')}")
        action = input("Action [a=add, e=edit, d=delete, c=clear]: ").strip().lower()
        if not action:
            return
        if action == "c":
            self.data["rotationTargets"] = []
            self.dirty = True
            self.render()
            return
        if action == "a":
            pos = prompt_float("waypointRelativePos")
            rot = prompt_float("rotationDegrees")
            if pos is None or rot is None:
                return
            targets.append({"waypointRelativePos": pos, "rotationDegrees": rot})
        elif action in {"e", "d"}:
            idx = prompt_float("index")
            if idx is None:
                return
            index = int(idx)
            if index < 0 or index >= len(targets):
                print("Invalid index.")
                return
            if action == "d":
                del targets[index]
            else:
                target = targets[index]
                pos = prompt_float("waypointRelativePos", target.get("waypointRelativePos"))
                rot = prompt_float("rotationDegrees", target.get("rotationDegrees"))
                if pos is not None:
                    target["waypointRelativePos"] = pos
                if rot is not None:
                    target["rotationDegrees"] = rot
        self.data["rotationTargets"] = targets
        self.dirty = True
        self.render()

    def edit_constraints(self) -> None:
        constraints = self.data.get("globalConstraints", {})
        constraints["maxVelocity"] = prompt_float("maxVelocity", constraints.get("maxVelocity"))
        constraints["maxAcceleration"] = prompt_float("maxAcceleration", constraints.get("maxAcceleration"))
        constraints["maxAngularVelocity"] = prompt_float("maxAngularVelocity", constraints.get("maxAngularVelocity"))
        constraints["maxAngularAcceleration"] = prompt_float("maxAngularAcceleration", constraints.get("maxAngularAcceleration"))
        constraints["nominalVoltage"] = prompt_float("nominalVoltage", constraints.get("nominalVoltage"))
        constraints["unlimited"] = prompt_bool("unlimited", constraints.get("unlimited"))
        self.data["globalConstraints"] = constraints
        self.dirty = True
        self.render()

    def edit_goal_end_state(self) -> None:
        goal = self.data.get("goalEndState", {})
        goal["velocity"] = prompt_float("goal velocity", goal.get("velocity"))
        goal["rotation"] = prompt_float("goal rotation", goal.get("rotation"))
        self.data["goalEndState"] = goal
        self.dirty = True
        self.render()

    def edit_ideal_start_state(self) -> None:
        ideal = self.data.get("idealStartingState", {})
        ideal["velocity"] = prompt_float("ideal velocity", ideal.get("velocity"))
        ideal["rotation"] = prompt_float("ideal rotation", ideal.get("rotation"))
        self.data["idealStartingState"] = ideal
        self.dirty = True
        self.render()

    def save(self) -> None:
        self.data["waypoints"] = self.waypoints
        save_json(self.path_file, self.data)
        self.dirty = False
        print(f"Saved {self.path_file}")
        self.render()

    def on_key(self, event) -> None:
        if event.key == "n":
            self.rename_selected()
        elif event.key == "p":
            self.toggle_handle("prev")
        elif event.key == "o":
            self.toggle_handle("next")
        elif event.key in {"backspace", "delete"}:
            self.delete_selected()
        elif event.key == "r":
            self.edit_rotation_targets()
        elif event.key == "c":
            self.edit_constraints()
        elif event.key == "g":
            self.edit_goal_end_state()
        elif event.key == "i":
            self.edit_ideal_start_state()
        elif event.key == "v":
            self.data["reversed"] = not bool(self.data.get("reversed"))
            self.dirty = True
            self.render()
        elif event.key == "u":
            self.data["useDefaultConstraints"] = not bool(self.data.get("useDefaultConstraints"))
            self.dirty = True
            self.render()
        elif event.key == "s":
            self.save()
        elif event.key == "q":
            if self.dirty:
                confirm = input("Unsaved changes. Quit anyway? [y/N]: ").strip().lower()
                if confirm not in {"y", "yes"}:
                    return
            self.plt.close(self.fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive PathPlanner .path editor")
    parser.add_argument("--root", required=True, type=Path, help="Repo root")
    parser.add_argument("--path", type=str, default=None, help="Path name to open or create")
    parser.add_argument("--field-image", type=Path, default=None)
    parser.add_argument("--field-length", type=float, default=None)
    parser.add_argument("--field-width", type=float, default=None)
    parser.add_argument("--calibration-file", type=Path, default=Path("field_calibration.json"))
    args = parser.parse_args()

    root = args.root
    pathplanner_dir = find_pathplanner_dir(root)
    if not pathplanner_dir:
        raise SystemExit("Could not locate src/main/deploy/pathplanner in the project.")
    paths_dir = pathplanner_dir / "paths"

    path_file, is_new = pick_path_file(paths_dir, args.path)

    field_image = args.field_image
    if not field_image:
        local_default = Path.cwd() / "FE-2026-_REBUILT_Playing_Field.png"
        if local_default.is_file():
            field_image = local_default
        else:
            raise SystemExit("No field image provided. Use --field-image or place FE-2026-_REBUILT_Playing_Field.png in the working directory.")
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

    default_calibration = Path("field_calibration.json")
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

    image_size = (0, 0)
    if Image and hasattr(image, "size"):
        image_size = image.size
    elif hasattr(image, "shape"):
        image_size = (image.shape[1], image.shape[0])

    if is_new:
        path_data = build_template(paths_dir)
    else:
        path_data = load_json(path_file)

    editor = PathEditor(
        path_file=path_file,
        path_data=path_data,
        field_image=image,
        field_length=field_length,
        field_width=field_width,
        calibration=calibration,
        image_size=image_size,
    )

    editor.plt.show()


if __name__ == "__main__":
    main()
