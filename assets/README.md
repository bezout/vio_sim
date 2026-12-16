# Included textures

These eleven grayscale PNGs were generated procedurally for the earlier Python
package and are reused by this C++ port. They are included under the package MIT
license. Text in the original poster images is rasterized.

The runtime expects these filenames under the texture directory:

wall_panel.png, floor_tiles.png, ceiling_tiles.png, poster_light.png,
poster_dark.png, door.png, crate_a.png, crate_b.png, crate_c.png,
corridor_wall.png, warehouse_wall.png.

Mipmap pyramids are computed when the textures are loaded. Built-in images are
512x512, but replacement PNGs do not have to share the same resolution.

The twelve `lab_*.png` textures were generated procedurally for the `lab_room`
environment with seed 61728. They contain generic grayscale patterns and labels;
no pixels, fonts or other assets from the reference photograph are included.
They are loaded only when `lab_room` is selected. The supplied PNG bytes should
be retained for reproducible renders because regeneration can depend on the
NumPy and Pillow versions used by the authoring script.

The `xvisio_office/` textures come from 16 photographs of the two adjoining
office spaces taken on 10 December 2026. Rectified photographs supply the
windows, storage rack, workbench, mountain print, calibration board and furniture
faces. The floor repeats a patch of the actual wood laminate, with the grain
along the room. One ceiling tile spans approximately 0.60 m. The tabletop
textures combine photographed equipment with clean patches of the desk surfaces.
Hidden regions and small accessories were simplified. The PNGs contain the
appearance needed by the simulator and can be used without the original JPEGs.

The `xvisio_office_mesh/` scene combines the geometry of the full Blender export
`bureau_complet.glb` with the rectified photographs from `xvisio_office/`.
The converter maps the whiteboard, displays, ceiling tiles and workbench.
Each staggered floor plank samples a different strip of the parquet photograph.
Shelf labels are mapped to the fronts of boxes and tubs. Diffuse lighting from
the modeled ceiling panels and glazed ends is baked into the mesh vertices and
wall textures, with additional soft contact shadows on walls, floor and desks.

The window frames and curtains are geometry. Rays pass through the clear
openings to a courtyard with a ground plane and a backdrop 12 m beyond each
façade. This distance is an estimate. `tools/office_exterior.jpg` is a
synthesized panorama based on the visible buildings, cars and vegetation in the
window photos. The two façades use different portions. Rebuild the bundled
grayscale and RGB assets with Python 3 and Pillow. The RGB textures use the
original photo colors, `tools/office_exterior_rgb.jpg`, and the Blender
material colors for untextured surfaces:

```bash
python3 tools/convert_office_glb.py /path/to/bureau_complet.glb original_export
# Follow the furnishing and lighting steps in ../README.md to produce the final assets.
```

The default renderer uses OpenGL compute when available and falls back to CPU
rendering. Both paths trace the same triangle hierarchy and use opaque
surfaces and a simple lighting model. The optional range and surface ID exports
share mesh intersections on the GPU. The CPU implementation is the reference
when hardware rendering is unavailable. The 3000 × 1616 parquet layer uses
the original photo strips. The AprilGrid pose and measured dimensions are in
`xvisio_office_mesh/aprilgrid.yaml`. The scene uses the source model’s estimated dimensions.

`examples/xvisio-fr-loop-walk.yaml` runs the 92-second loop-closure route,
with two round trips in each room and a return to the initial desk.

Run `python3 tools/office_textures.py --check` from the VioSim root to verify
the nine grayscale layers and the AprilGrid texture. Omit `--check` to rebuild
them. The monochrome courtyard uses `tools/office_exterior.jpg`. All other
grayscale layers are derived from RGB. The board uses the family and first
ID in `aprilgrid.yaml` to select the lossless module map exported by libn.
