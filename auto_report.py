#!/usr/bin/env python3
"""Generate a PDF report of FRC autonomous routines with field overlays.

This script scans a robot code directory for PathPlanner autos (.auto) and
paths (.path), then renders each auto on top of a field image.
"""

from __future__ import annotations

import argparse
import io
import json
import math
import sys
import textwrap
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple


def find_latest_png(downloads_dir: Path) -> Optional[Path]:
    pngs = list(downloads_dir.glob("*.png"))
    if not pngs:
        return None
    return max(pngs, key=lambda p: p.stat().st_mtime)


def find_pathplanner_dir(root: Path) -> Optional[Path]:
    candidate = root / "src" / "main" / "deploy" / "pathplanner"
    if candidate.is_dir():
        return candidate
    matches = list(root.glob("**/src/main/deploy/pathplanner"))
    return matches[0] if matches else None


def load_json(path: Path) -> Dict:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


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


def collect_auto_files(autos_dir: Path) -> List[Path]:
    return sorted(autos_dir.glob("*.auto"))


def normalize_path_name(name: str) -> str:
    return name.strip()


def parse_command(command: Dict) -> Tuple[List[str], List[str]]:
    cmd_type = command.get("type", "unknown")
    data = command.get("data", {})

    if cmd_type == "sequential":
        steps: List[str] = []
        paths: List[str] = []
        for item in data.get("commands", []):
            descs, found = parse_command(item)
            steps.extend(descs)
            paths.extend(found)
        return steps, paths

    if cmd_type in {"parallel", "deadline", "race"}:
        desc_groups: List[List[str]] = []
        paths: List[str] = []
        for item in data.get("commands", []):
            descs, found = parse_command(item)
            if descs:
                desc_groups.append(descs)
            paths.extend(found)
        flat = []
        for group in desc_groups:
            flat.extend(group)
        label_map = {
            "parallel": "Run in parallel",
            "deadline": "Deadline group",
            "race": "Race group",
        }
        label = label_map.get(cmd_type, "Grouped")
        if flat:
            return [f"{label}: {'; '.join(flat)}"], paths
        return [label], paths

    if cmd_type == "path":
        path_name = normalize_path_name(data.get("pathName", ""))
        if path_name:
            return [f"Follow path {path_name}"], [path_name]
        return ["Follow path"], []

    if cmd_type == "named":
        name = data.get("name", "").strip()
        if name:
            return [f"Run named command: {name}"], []
        return ["Run named command"], []

    if cmd_type == "wait":
        wait_time = data.get("waitTime")
        if isinstance(wait_time, (int, float)):
            return [f"Wait {wait_time:.2f} seconds"], []
        return ["Wait"], []

    return [f"Run command type: {cmd_type}"], []


def extract_auto_description(auto_data: Dict) -> Tuple[List[str], List[str]]:
    command = auto_data.get("command")
    if not command:
        return [], []
    descriptions, paths = parse_command(command)
    return descriptions, dedupe_preserve_order(paths)


def dedupe_preserve_order(items: Iterable[str]) -> List[str]:
    seen = set()
    result = []
    for item in items:
        if item and item not in seen:
            seen.add(item)
            result.append(item)
    return result


def load_path_points(path_file: Path, samples_per_segment: int = 50) -> List[Tuple[float, float]]:
    data = load_json(path_file)
    waypoints = data.get("waypoints", [])
    if len(waypoints) < 2:
        return []

    points: List[Tuple[float, float]] = []
    for idx in range(len(waypoints) - 1):
        current = waypoints[idx]
        nxt = waypoints[idx + 1]

        p0 = current.get("anchor", {})
        p1 = current.get("nextControl") or p0
        p2 = nxt.get("prevControl") or nxt.get("anchor", {})
        p3 = nxt.get("anchor", {})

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


def collect_named_locations(paths_dir: Path) -> Dict[str, Tuple[float, float]]:
    locations: Dict[str, Tuple[float, float]] = {}
    for path_file in sorted(paths_dir.glob("*.path")):
        data = load_json(path_file)
        for waypoint in data.get("waypoints", []):
            name = waypoint.get("linkedName")
            if not name:
                continue
            anchor = waypoint.get("anchor") or {}
            if "x" not in anchor or "y" not in anchor:
                continue
            if name not in locations:
                locations[name] = (float(anchor["x"]), float(anchor["y"]))
    return locations


def place_labels_near_points(
    ax,
    points: List[Tuple[float, float]],
    names: List[str],
    data_per_px_x: float,
    data_per_px_y: float,
    label_fontsize: int = 8,
) -> None:
    if not points:
        return
    data_per_px_x = abs(data_per_px_x) or 1.0
    data_per_px_y = abs(data_per_px_y) or 1.0
    avg_char_px = 6.0
    label_height_px = 12.0
    radii_px = [12, 18, 24, 30, 36, 42, 50, 60]
    angles_deg = list(range(0, 360, 30))
    offsets_px = []
    for radius in radii_px:
        for angle in angles_deg:
            radians = math.radians(angle)
            offsets_px.append((radius * math.cos(radians), radius * math.sin(radians)))

    placed_boxes: List[Tuple[float, float, float, float]] = []
    x_min, x_max = ax.get_xlim()
    y_min, y_max = ax.get_ylim()
    left = min(x_min, x_max)
    right = max(x_min, x_max)
    bottom = min(y_min, y_max)
    top = max(y_min, y_max)

    for (x, y), name in zip(points, names):
        label_width_px = max(1.0, len(name)) * avg_char_px + 10.0
        label_width = label_width_px * data_per_px_x
        label_height = label_height_px * data_per_px_y
        best = None
        best_score = None
        for dx_px, dy_px in offsets_px:
            dx = dx_px * data_per_px_x
            dy = dy_px * data_per_px_y
            lx = x + dx
            ly = y + dy
            ha = "left" if dx >= 0 else "right"
            va = "bottom" if dy >= 0 else "top"
            if ha == "left":
                box_left = lx
                box_right = lx + label_width
            else:
                box_left = lx - label_width
                box_right = lx
            if va == "bottom":
                box_bottom = ly
                box_top = ly + label_height
            else:
                box_bottom = ly - label_height
                box_top = ly

            outside_px = 0.0
            if box_left < left:
                outside_px += (left - box_left) / data_per_px_x
            if box_right > right:
                outside_px += (box_right - right) / data_per_px_x
            if box_bottom < bottom:
                outside_px += (bottom - box_bottom) / data_per_px_y
            if box_top > top:
                outside_px += (box_top - top) / data_per_px_y

            overlap_area_px = 0.0
            for pb_left, pb_right, pb_bottom, pb_top in placed_boxes:
                ix_left = max(box_left, pb_left)
                ix_right = min(box_right, pb_right)
                iy_bottom = max(box_bottom, pb_bottom)
                iy_top = min(box_top, pb_top)
                if ix_right > ix_left and iy_top > iy_bottom:
                    area = (ix_right - ix_left) * (iy_top - iy_bottom)
                    overlap_area_px += area / (data_per_px_x * data_per_px_y)

            distance_px = math.hypot(dx_px, dy_px)
            score = overlap_area_px * 1000.0 + outside_px * 40.0 + distance_px
            if best_score is None or score < best_score:
                best_score = score
                best = (lx, ly, ha, va, box_left, box_right, box_bottom, box_top)

        if best is None:
            best = (x, y, "left", "bottom", x, x + label_width, y, y + label_height)

        lx, ly, ha, va, box_left, box_right, box_bottom, box_top = best
        placed_boxes.append((box_left, box_right, box_bottom, box_top))
        ax.plot([x, lx], [y, ly], color="white", linewidth=0.8, alpha=0.7, zorder=2)
        ax.text(
            lx,
            ly,
            name,
            fontsize=label_fontsize,
            color="white",
            ha=ha,
            va=va,
            bbox={"boxstyle": "round,pad=0.2", "facecolor": "black", "alpha": 0.6},
            zorder=4,
        )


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


def transform_points(
    points: List[Tuple[float, float]],
    field_length: float,
    field_width: float,
    flip_x: bool,
    flip_y: bool,
    rotate_deg: float,
) -> List[Tuple[float, float]]:
    if not points:
        return []
    transformed = []
    cx = field_length / 2.0
    cy = field_width / 2.0
    radians = math.radians(rotate_deg)
    cos_r = math.cos(radians)
    sin_r = math.sin(radians)
    for x, y in points:
        if flip_x:
            x = field_length - x
        if flip_y:
            y = field_width - y
        if rotate_deg:
            dx = x - cx
            dy = y - cy
            x = cx + dx * cos_r - dy * sin_r
            y = cy + dx * sin_r + dy * cos_r
        transformed.append((x, y))
    return transformed


def format_description(description: List[str], width: int = 110) -> str:
    if not description:
        return "No command description available."
    bullets = []
    for item in description:
        bullets.append(textwrap.fill(item, width=width, initial_indent="- ", subsequent_indent="  "))
    return "\n".join(bullets)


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


def field_points_to_pixels(
    points: List[Tuple[float, float]],
    origin_px: Dict[str, float],
    far_px: Dict[str, float],
    field_length: float,
    field_width: float,
) -> List[Tuple[float, float]]:
    if not points:
        return []
    ox = origin_px["x"]
    oy = origin_px["y"]
    fx = far_px["x"]
    fy = far_px["y"]
    sx = (fx - ox) / field_length if field_length else 0.0
    sy = (fy - oy) / field_width if field_width else 0.0
    return [(ox + x * sx, oy + y * sy) for x, y in points]


def describe_field_location(x: float, y: float, field_length: float, field_width: float) -> str:
    if field_length <= 0 or field_width <= 0:
        return "Location relative to field origin"
    x_ratio = x / field_length
    y_ratio = y / field_width

    if x_ratio < 0.2:
        x_desc = "near the origin end"
    elif x_ratio < 0.4:
        x_desc = "origin-side half"
    elif x_ratio < 0.6:
        x_desc = "near midfield"
    elif x_ratio < 0.8:
        x_desc = "far-side half"
    else:
        x_desc = "near the far end"

    if y_ratio < 0.2:
        y_desc = "lower edge"
    elif y_ratio < 0.4:
        y_desc = "lower half"
    elif y_ratio < 0.6:
        y_desc = "center band"
    elif y_ratio < 0.8:
        y_desc = "upper half"
    else:
        y_desc = "upper edge"

    return f"{x_desc}, {y_desc}"


def calibrate_field_image(field_image_path: Path, calibration_path: Path) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise SystemExit(f"matplotlib is required: {exc}")

    try:
        from PIL import Image
    except ImportError:
        Image = None

    if Image:
        image = Image.open(field_image_path)
    else:
        import matplotlib.image as mpimg

        image = mpimg.imread(field_image_path)

    fig, ax = plt.subplots()
    ax.imshow(image)
    ax.set_title("Click field origin (0,0) then opposite corner")
    points = plt.ginput(2, timeout=-1)
    plt.close(fig)

    if len(points) != 2:
        raise SystemExit("Calibration cancelled: expected two clicks")

    origin = {"x": float(points[0][0]), "y": float(points[0][1])}
    far = {"x": float(points[1][0]), "y": float(points[1][1])}

    payload = {
        "field_image": str(field_image_path),
        "origin_px": origin,
        "far_px": far,
    }
    with calibration_path.open("w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2)
    print(f"Wrote calibration to {calibration_path}")


def render_report(
    autos: List[Path],
    paths_dir: Path,
    field_image_path: Path,
    field_length: float,
    field_width: float,
    output_path: Path,
    flip_path_x: bool,
    flip_path_y: bool,
    rotate_deg: float,
    flip_field_x: bool,
    flip_field_y: bool,
    calibration: Optional[Dict[str, Dict[str, float]]],
) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise SystemExit(f"matplotlib is required: {exc}")

    try:
        from reportlab.lib.pagesizes import letter
        from reportlab.lib.utils import ImageReader
        from reportlab.pdfgen import canvas
    except ImportError as exc:
        raise SystemExit(f"reportlab is required: {exc}")

    try:
        from PIL import Image
    except ImportError:
        Image = None

    field_image = None
    if rotate_deg and calibration:
        raise SystemExit("Rotation is not supported with calibration. Rotate the image file and recalibrate.")

    if rotate_deg:
        if not Image:
            raise SystemExit("pillow is required to rotate the field image")
        field_image = Image.open(field_image_path).rotate(rotate_deg, expand=True)
    else:
        if Image:
            field_image = Image.open(field_image_path)
        else:
            import matplotlib.image as mpimg

            field_image = mpimg.imread(field_image_path)

    image_width = None
    image_height = None
    if Image and field_image is not None and hasattr(field_image, "size"):
        image_width, image_height = field_image.size
    elif field_image is not None and hasattr(field_image, "shape"):
        image_height, image_width = field_image.shape[:2]

    if flip_field_x or flip_field_y:
        if Image and field_image is not None and hasattr(field_image, "transpose"):
            if flip_field_x:
                field_image = field_image.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
            if flip_field_y:
                field_image = field_image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        else:
            if flip_field_x:
                field_image = field_image[:, ::-1]
            if flip_field_y:
                field_image = field_image[::-1]

        if calibration and image_width is not None and image_height is not None:
            if flip_field_x:
                calibration["origin_px"]["x"] = image_width - calibration["origin_px"]["x"]
                calibration["far_px"]["x"] = image_width - calibration["far_px"]["x"]
            if flip_field_y:
                calibration["origin_px"]["y"] = image_height - calibration["origin_px"]["y"]
                calibration["far_px"]["y"] = image_height - calibration["far_px"]["y"]

    auto_entries = []
    for auto_file in autos:
        auto_data = load_json(auto_file)
        description, path_names = extract_auto_description(auto_data)
        auto_entries.append((auto_file.stem, description, path_names))

    named_locations = collect_named_locations(paths_dir)

    def fig_to_png_bytes(fig, dpi: int = 200) -> io.BytesIO:
        buf = io.BytesIO()
        fig.savefig(buf, format="png", dpi=dpi)
        plt.close(fig)
        buf.seek(0)
        return buf

    fig = plt.figure(figsize=(8.5, 11))
    gs = fig.add_gridspec(100, 1)
    ax_text = fig.add_subplot(gs[:30, 0])
    ax_plot = fig.add_subplot(gs[30:, 0])
    ax_text.axis("off")
    if calibration and image_width is not None and image_height is not None:
        ax_plot.set_xlim(0, image_width)
        ax_plot.set_ylim(image_height, 0)
        ax_plot.set_aspect("equal", adjustable="box")
        ax_plot.set_xticks([])
        ax_plot.set_yticks([])
        ax_plot.grid(False)
        ax_plot.imshow(
            field_image,
            origin="upper",
        )
    else:
        ax_plot.set_xlim(0, field_length)
        ax_plot.set_ylim(0, field_width)
        ax_plot.set_aspect("equal", adjustable="box")
        ax_plot.set_xlabel("Field X (m)")
        ax_plot.set_ylabel("Field Y (m)")
        ax_plot.grid(False)
        ax_plot.imshow(
            field_image,
            extent=(0, field_length, 0, field_width),
            origin="lower",
        )

    ax_text.text(0.0, 0.95, "Named Locations", fontsize=16, fontweight="bold", va="top")
    ax_text.text(0.0, 0.82, "Descriptions:", fontsize=12, fontweight="bold", va="top")
    if named_locations:
        items = sorted(named_locations.items())
        description_lines = []
        for name, (x, y) in items:
            desc = describe_field_location(x, y, field_length, field_width)
            description_lines.append(f"- {name}: {desc} (x={x:.2f}m, y={y:.2f}m)")
        ax_text.text(0.0, 0.74, "\n".join(description_lines), fontsize=9, va="top")
        points = list(loc for _, loc in items)
        if calibration:
            points = transform_points(points, field_length, field_width, flip_path_x, flip_path_y, 0.0)
            points = field_points_to_pixels(
                points,
                calibration["origin_px"],
                calibration["far_px"],
                field_length,
                field_width,
            )
        else:
            points = transform_points(points, field_length, field_width, flip_path_x, flip_path_y, rotate_deg)
        xs, ys = zip(*points)
        ax_plot.scatter(xs, ys, s=40, color="#f0c94d", edgecolors="#111111", zorder=3)
        fig.canvas.draw()
        bbox = ax_plot.get_window_extent()
        data_width = abs(ax_plot.get_xlim()[1] - ax_plot.get_xlim()[0])
        data_height = abs(ax_plot.get_ylim()[1] - ax_plot.get_ylim()[0])
        data_per_px_x = data_width / max(1.0, bbox.width)
        data_per_px_y = data_height / max(1.0, bbox.height)
        place_labels_near_points(
            ax_plot,
            list(zip(xs, ys)),
            [name for name, _ in items],
            data_per_px_x,
            data_per_px_y,
        )
    else:
        ax_plot.text(0.5, 0.5, "No named locations found.", transform=ax_plot.transAxes, ha="center")

    named_locations_img = fig_to_png_bytes(fig)

    auto_page_images: List[io.BytesIO] = []
    colors = plt.get_cmap("tab10")
    for auto_name, description, path_names in auto_entries:
        fig = plt.figure(figsize=(8.5, 11))
        gs = fig.add_gridspec(100, 1)
        ax_text = fig.add_subplot(gs[:28, 0])
        ax_plot = fig.add_subplot(gs[28:, 0])

        ax_text.axis("off")
        ax_text.text(0.0, 0.95, auto_name, fontsize=16, fontweight="bold", va="top")
        ax_text.text(0.0, 0.75, "Description:", fontsize=12, fontweight="bold", va="top")
        ax_text.text(0.0, 0.68, format_description(description), fontsize=10, va="top")

        if calibration and image_width is not None and image_height is not None:
            ax_plot.set_xlim(0, image_width)
            ax_plot.set_ylim(image_height, 0)
            ax_plot.set_aspect("equal", adjustable="box")
            ax_plot.set_xlabel("")
            ax_plot.set_ylabel("")
            ax_plot.set_xticks([])
            ax_plot.set_yticks([])
            ax_plot.grid(False)
            ax_plot.imshow(
                field_image,
                origin="upper",
            )
        else:
            ax_plot.set_xlim(0, field_length)
            ax_plot.set_ylim(0, field_width)
            ax_plot.set_aspect("equal", adjustable="box")
            ax_plot.set_xlabel("Field X (m)")
            ax_plot.set_ylabel("Field Y (m)")
            ax_plot.grid(False)
            ax_plot.imshow(
                field_image,
                extent=(0, field_length, 0, field_width),
                origin="lower",
            )

        plotted_any = False
        for idx, path_name in enumerate(path_names):
            path_file = paths_dir / f"{path_name}.path"
            if not path_file.is_file():
                print(f"Warning: missing path file {path_file}", file=sys.stderr)
                continue
            points = load_path_points(path_file)
            if calibration:
                points = transform_points(points, field_length, field_width, flip_path_x, flip_path_y, 0.0)
                points = field_points_to_pixels(
                    points,
                    calibration["origin_px"],
                    calibration["far_px"],
                    field_length,
                    field_width,
                )
            else:
                points = transform_points(points, field_length, field_width, flip_path_x, flip_path_y, rotate_deg)
            if not points:
                continue
            xs, ys = zip(*points)
            color = colors(idx % 10)
            ax_plot.plot(xs, ys, label=path_name, linewidth=2.0, color=color)
            ax_plot.scatter([xs[0]], [ys[0]], color=color, marker="o", s=30)
            ax_plot.scatter([xs[-1]], [ys[-1]], color=color, marker="^", s=40)
            plotted_any = True

        if plotted_any:
            ax_plot.legend(loc="upper right", fontsize=8)

        auto_page_images.append(fig_to_png_bytes(fig))

    c = canvas.Canvas(str(output_path), pagesize=letter)
    page_width, page_height = letter

    c.setFont("Helvetica-Bold", 18)
    c.drawString(72, page_height - 72, "Autonomous Routine Report")
    c.setFont("Helvetica-Bold", 14)
    c.drawString(72, page_height - 110, "Table of Contents")
    c.setFont("Helvetica", 11)

    toc_entries = [("Named Locations", "named_locations", 2)]
    for idx, (auto_name, _, _) in enumerate(auto_entries, start=1):
        dest = f"auto_{idx}_{auto_name.replace(' ', '_')}"
        toc_entries.append((auto_name, dest, idx + 2))

    y = page_height - 140
    line_height = 16
    for idx, (title, dest, page_num) in enumerate(toc_entries, start=1):
        line = f"{idx}. {title} .... {page_num}"
        c.drawString(72, y, line)
        line_width = c.stringWidth(line, "Helvetica", 11)
        c.linkRect("", dest, (72, y - 2, 72 + line_width, y + 11), relative=0, thickness=0)
        y -= line_height

    c.showPage()

    c.bookmarkPage("named_locations")
    c.addOutlineEntry("Named Locations", "named_locations", level=0, closed=False)
    c.drawImage(ImageReader(named_locations_img), 0, 0, width=page_width, height=page_height)
    c.showPage()

    for idx, (auto_name, _, _) in enumerate(auto_entries, start=1):
        dest = f"auto_{idx}_{auto_name.replace(' ', '_')}"
        c.bookmarkPage(dest)
        c.addOutlineEntry(auto_name, dest, level=0, closed=False)
        c.drawImage(ImageReader(auto_page_images[idx - 1]), 0, 0, width=page_width, height=page_height)
        c.showPage()

    c.save()


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate a PDF report of PathPlanner autos.")
    parser.add_argument("root", type=Path, help="Root directory of the robot project")
    parser.add_argument("--output", type=Path, default=Path("auto_report.pdf"))
    parser.add_argument("--field-image", type=Path, default=None)
    parser.add_argument("--field-length", type=float, default=None)
    parser.add_argument("--field-width", type=float, default=None)
    parser.add_argument("--calibrate", action="store_true", help="Capture field corner pixel coordinates")
    parser.add_argument(
        "--calibration-file",
        type=Path,
        default=Path("fields/FE-2026-_REBUILT_Playing_Field.json"),
    )
    parser.add_argument("--flip-path-x", action="store_true", help="Flip path coordinates horizontally")
    parser.add_argument("--flip-path-y", action="store_true", help="Flip path coordinates vertically")
    parser.add_argument("--flip-field-x", action="store_true", help="Flip field image horizontally")
    parser.add_argument("--flip-field-y", action="store_true", help="Flip field image vertically")
    parser.add_argument("--rotate", type=float, default=0.0, help="Rotate field image (degrees)")
    args = parser.parse_args()

    root = args.root
    pathplanner_dir = find_pathplanner_dir(root)
    if not pathplanner_dir:
        raise SystemExit("Could not locate src/main/deploy/pathplanner in the project.")

    autos_dir = pathplanner_dir / "autos"
    paths_dir = pathplanner_dir / "paths"
    if not autos_dir.is_dir():
        raise SystemExit(f"Autos directory not found: {autos_dir}")
    if not paths_dir.is_dir():
        raise SystemExit(f"Paths directory not found: {paths_dir}")

    autos = collect_auto_files(autos_dir)
    if not autos:
        raise SystemExit(f"No .auto files found in {autos_dir}")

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

    if args.calibrate:
        calibrate_field_image(field_image, args.calibration_file)
        return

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
        print(
            "Warning: no calibration file found. Using image corners for mapping.",
            file=sys.stderr,
        )

    render_report(
        autos=autos,
        paths_dir=paths_dir,
        field_image_path=field_image,
        field_length=field_length,
        field_width=field_width,
        output_path=args.output,
        flip_path_x=args.flip_path_x,
        flip_path_y=args.flip_path_y,
        rotate_deg=args.rotate,
        flip_field_x=args.flip_field_x,
        flip_field_y=args.flip_field_y,
        calibration=calibration,
    )

    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
