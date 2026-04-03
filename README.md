# Auto Report

Generate a PDF report of FRC PathPlanner autonomous routines with field overlays and a clickable table of contents.

## Requirements

- Python 3.10+
- `matplotlib`
- `pillow`
- `reportlab`

If you use `uv`, you can run without installing globally.

## Quick Start

```bash
uv run --with matplotlib --with pillow --with reportlab -- python3 auto_report.py /path/to/robot --output auto_report.pdf
```

By default the script uses `./FE-2026-_REBUILT_Playing_Field.png` as the field image. Provide your own image with `--field-image`.

## Calibration

Calibration lets you define where `(0,0)` and the opposite corner are on the field image.

```bash
uv run --with matplotlib --with pillow --with reportlab -- python3 auto_report.py /path/to/robot --calibrate --calibration-file field_calibration.json
```

Then generate the report using the calibration file:

```bash
uv run --with matplotlib --with pillow --with reportlab -- python3 auto_report.py /path/to/robot --output auto_report.pdf --calibration-file field_calibration.json
```

## Path Editor

Interactive editor for PathPlanner `.path` files.

```bash
uv run -- python3 path_editor.py --root /path/to/robot
```

Options:

- `--path Name` Open or create a specific path.
- `--field-image /path/to/field.png` Use a specific field image.
- `--calibration-file field_calibration.json` Use a calibration file if not in the working directory.

Keybinds in the editor:

- click: add/select waypoint
- drag: move anchor or control handle
- `p`: toggle previous handle
- `o`: toggle next handle
- `n`: rename linkedName
- `backspace`: delete selected
- `r`: edit rotation targets
- `c`: edit global constraints
- `g`: edit goal end state
- `i`: edit ideal starting state
- `v`: toggle reversed
- `u`: toggle useDefaultConstraints
- `s`: save
- `q`: quit

## Path Viewer

Desktop viewer that animates a PathPlanner `.path` file with constant-velocity motion.

```bash
uv run -- python3 path_viewer.py --root /path/to/robot
```

Options:

- `--path Name` Open a specific path.
- `--field-image /path/to/field.png` Use a specific field image.
- `--calibration-file field_calibration.json` Use a calibration file if not in the working directory.
- `--speed 1.0` Speed multiplier (slider also available).
- `--loop` Loop the animation.

Controls:

- Play/Pause button
- Time scrub slider
- Speed slider
- Space: play/pause
- Left/Right: step
- `r`: reset
- `l`: toggle loop

## Common Options

- `--field-image /path/to/field.png` Use a specific field image.
- `--field-length 16.54 --field-width 8.07` Override field size in meters.
- `--flip-field-x` or `--flip-field-y` Flip the background image.
- `--flip-path-x` or `--flip-path-y` Flip PathPlanner coordinates.
- `--rotate 90` Rotate the image (not supported when calibration is used).

## Notes

- Autos are read from `src/main/deploy/pathplanner/autos` and paths from `src/main/deploy/pathplanner/paths`.
- The report includes a "Named Locations" page that plots `linkedName` waypoints.
- The table of contents is clickable in PDF viewers that support internal links.
