"""Rebuild or verify the grayscale office layers and the physical AprilGrid."""
import argparse
import json
from pathlib import Path

from PIL import Image, ImageChops

TOOLS = Path(__file__).resolve().parent
MESH = TOOLS.parent / "assets/textures/xvisio_office_mesh"
GRID = MESH / "aprilgrid.yaml"
ATLAS = (1536, 1152)
PIXELS_PER_METER = 1000


def read_grid(path=GRID):
    # The shared flat YAML uses JSON values and comment-only lines.
    grid = {}
    for line in path.read_text().splitlines():
        if line.strip() and not line.lstrip().startswith("#"):
            key, value = line.split(":", 1)
            grid[key.strip()] = json.loads(value)
    return grid


def board_image(grid):
    # The supplied binary module map is baked by libn for this ID range.
    # A different range requires a new map, not a relabeling of the pixels.
    path = TOOLS / f"office_aprilgrid_{grid['family']}_{grid['first_id']}.png"
    if not path.is_file():
        raise ValueError(f"Regenerate the libn module map for this family and first ID: {path}")
    cells = Image.open(path).convert("L")
    pitch = grid["tag_size_m"] + grid["gap_m"]
    module = grid["tag_size_m"] / 5
    scale = round(module * PIXELS_PER_METER)
    size = tuple(round((grid[key]-1)*pitch/module) + 9 for key in ("cols", "rows"))
    if (cells.size != size or set(cells.tobytes()) != {0, 255}
            or abs(pitch/module-10) > 1e-8 or abs(module*PIXELS_PER_METER-scale) > 1e-8):
        raise ValueError("The module map, tag pitch or texture resolution is incompatible")
    ink = cells.resize(tuple(n*scale for n in size), Image.Resampling.NEAREST)
    board = Image.new("L", ATLAS, 255)
    offset = tuple((n-m)//2 for n, m in zip(ATLAS, ink.size))
    if min(offset) < 0:
        raise ValueError("AprilGrid exceeds the atlas")
    board.paste(ink, offset)
    return board


def update_layers(directory, check):
    def emit(name, expected):
        path = directory / name
        if not check:
            expected.save(path)
            return
        with Image.open(path) as stored:
            if (stored.mode != expected.mode or stored.size != expected.size
                    or ImageChops.difference(stored, expected).getbbox()):
                raise ValueError(f"Inconsistent texture: {path}")

    emit("rgb_8.png", board_image(read_grid(directory / GRID.name)).convert("RGB"))
    for layer in range(9):
        # The exterior uses a separate monochrome photograph.
        source = TOOLS / "office_exterior.jpg" if layer == 6 else directory / f"rgb_{layer}.png"
        with Image.open(source) as image:
            emit(f"image_{layer}.png", image.convert("L"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path, default=MESH)
    parser.add_argument("--check", action="store_true", help="verify decoded pixels without writing")
    args = parser.parse_args()
    update_layers(args.directory, args.check)
