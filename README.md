# VioSim

VioSim is a standalone C++17 simulator for synchronized cameras and an IMU,
released under the included MIT license. It provides the `viosim_core` library,
the `viosim` dataset generator and the `viosim_lab_preview` application.

It generates two, four or six synchronized grayscale images, a SEUCM or UCM camera
calibration, noisy and clean IMU streams, ground truth, and dataset metadata.
The simulator does not depend on any SLAM implementation.

## Renderer selection

The default is `renderer: auto`: use hardware GPU rendering when available,
otherwise fall back to CPU (including builds without GPU support and inaccessible
graphics devices). Offline generation reports the selected renderer and fallback
reason; `config_used.yaml` records the effective backend. Explicit `renderer: cpu`
still forces CPU, while `renderer: gpu` requires GPU and fails if unavailable.

## GPU ray cache, postprocessing, and profiling

The GPU computes camera rays once when the renderer starts, using the same
UCM/SEUCM/KBCM shader formulas as the reference path. The default rig shares one table;
explicit per-camera intrinsics use a separate table for each camera. Box scenes also
store ray differences for mipmapping. Mesh scenes compute ray differentials
on the GPU during rendering and cache only the directions (3.91 MiB at 640×400,
one sample per pixel).
It is independent of poses, trajectory, noise and recording length. Changing
calibration, resolution or supersampling requires constructing a new renderer.
For box scenes at 640x400 it uses 11.72 MiB with `samples: 1` and mipmapping, or 46.88 MiB with
`samples: 2`. Without mipmapping, only the ray directions are stored (one third
of that memory). CPU rendering already precomputes its rays.

```yaml
gpu_precompute_rays: true # Default; false retains the reference path for A/B tests
profile_render: true     # Default false; available in live mode and offline exports
gpu_postprocess: true    # Default; blur, contrast, noise and 8-bit conversion on GPU
```

Offline generation prints the profile directly to the terminal.

GPU postprocessing uses two separable Gaussian passes with the same kernel and
reflect-101 boundaries as the CPU. The second pass applies contrast, brightness,
Gaussian read noise and rounding, and stores R8UI pixels. Readback therefore
transfers one byte per pixel instead of four. Only image packaging remains on
the CPU. With profiling enabled, the host waits explicitly for fisheye
rendering, fisheye postprocessing and RGB/ToF rendering, so each stage's
completion time is reported separately from readback.
The image noise preserves the SplitMix64 stream and Box-Muller pairing of the
CPU implementation, indexed by pixel for parallel execution. It remains
deterministic for fixed seeds on the same GPU/driver. Float arithmetic can cause
rare one-level grayscale differences from CPU output; cross-device bitwise
identity is not guaranteed. IMU noise is unchanged. Select `gpu_postprocess: false`
to keep the original CPU postprocessing and float readback for comparisons.
These three options affect only the GPU backend; CPU output is unchanged.

Profiling prints cumulative average/maximum milliseconds per camera group:
`mutex_wait`, host `submit`, host `gpu_wait_host`,
`readback`, `post_cpu`, and `total_host`. `post_cpu` includes image packaging and,
when GPU postprocessing is disabled, float copies, blur, noise and conversion.
Host durations measure elapsed time,
including OS scheduling; they are not CPU utilization measurements.
`gpu_wait_host` measures waiting for completion after submission, including
driver and OS scheduling; it is not a pure shader execution time. Hardware
timer queries were not retained because this driver's compute timestamps were
inconsistent with completion times. `total_host` already includes all stages.
The profiler explicitly finishes GPU work before readback to separate waiting
from the transfer; this extra synchronization is absent when profiling is off.
`ray_init_host_ms` includes the one-time GPU wait when profiling.
The cache falls back to the reference calculation if it exceeds the driver's
maximum shader-storage buffer size; `ray_cache_MiB=0` identifies that case.

Build `test_viosim_gpu_rays` and pass the texture directory to compare cached and
reference pixels on a hardware EGL/OpenGL renderer. Hardware tests are opt-in.
Configure with `-DVIOSIM_TEST_GPU=ON` and run `ctest --test-dir <build> -L gpu
--output-on-failure` to check the office, RGB-D readback, stereo geometry,
calibrated rigs and cached rays. The ray test requires `VIOSIM_BUILD_APPS=ON`.

```bash
cmake --build /tmp/slam_build_viosim/standalone --parallel 10 --target test_viosim_gpu_rays
/tmp/slam_build_viosim/standalone/apps/test_viosim_gpu_rays assets/textures
```

Camera projection defaults to `camera_model: seucm`, using the SEUCM convention. Set `alpha` (default 4/9) and `beta` (default 1)
in the simulator YAML. The distortion center is centered: `eu = cx`, `ev = cy`.
These defaults preserve the rays of the previous `xi: 0.8` UCM projection.
For the original model, select `camera_model: ucm`; only that model uses `xi`.
CPU/GPU rendering, live calibration and exported calibration use the selected
model. SEUCM exports eight intrinsics: `[fx, fy, cx, cy, eu, ev, alpha, beta]`.

### Calibrated multi-camera rigs

Import a two-, four- or six-camera `calib_fisheyes.txt` directly:

```bash
<build>/apps/viosim generate \
  --calibration /path/to/calib_fisheyes.txt \
  --renderer gpu --samples 1 --output /tmp/calibrated_sequence
```

The importer reads each `R=`, `T=` and `SEUCM` or `KBCM` record without changing the
camera-to-IMU transform. All cameras must share the image resolution. A supplied
`IMU-Fisheye-shift-us` must be zero. Both the CPU and GPU implement the full
SEUCM model with independent principal point `(cx, cy)` and distortion center
`(eu, ev)`. Camera selection preserves the original calibration indices.

Flat YAML can instead set `camN_intrinsics: [fx, fy, cx, cy, eu, ev, alpha, beta]`
alongside `camera_count`, `camN_rotation_bc`, and `camN_translation_bc`.
A `calibration: relative/path.txt` entry resolves relative to its YAML file;
`config_used.yaml` always stores the resolved numerical parameters.

Uniform resolution changes rescale focal lengths and both SEUCM pixel centers
with the pixel-center convention `(x + 0.5) * scale - 0.5`. The KBCM polynomial
and all rigid transforms stay fixed. A change of aspect ratio requires a new
calibration specifying the intended crop. A YAML file containing inline
intrinsics defines their reference dimensions. Apply overrides on the CLI
or in a subsequent YAML file. For a synthetic FOV-based rig, focal lengths
are derived directly from the requested width and FOV.

The included `examples/b50.yaml` uses the exact four-camera optical calibration
from B50 `dataset1`, at 640x480. Its 20-Hz images, 500-Hz IMU and noise profile
are simulation choices, not measured B50 specifications:

```bash
<build>/apps/viosim generate --config examples/b50.yaml --output /tmp/viosim_b50
```

GPU ray caching, mipmapping and GPU postprocessing remain available. At 640x480,
four separate mipmapped tables use 56.25 MiB for `samples: 1`, or 225 MiB for
`samples: 2`. Each camera has its own buffer, so the storage-block size check
applies per camera (14.0625 or 56.25 MiB), rather than to the four-table total.
The default shared-intrinsics rig retains its single table. As before, a table
that exceeds the device's per-buffer limit falls back to computing rays in the
GPU shader; `ray_cache_MiB=0` identifies this case.

The calibrated GPU cache can be checked explicitly on a hardware EGL/OpenGL
renderer (this test is not part of regular CTest):

```bash
<build>/apps/test_viosim_gpu_rays assets/textures examples/b50_calib_fisheyes.txt
<build>/test_viosim_calibration examples/b50_calib_fisheyes.txt assets/textures gpu
```

### Six-camera helmet

`examples/helmet6.yaml` describes a synthetic helmet rig for horizontal 360-degree
coverage. It uses B50-like SEUCM distortion (`alpha: 0.60`, `beta: 1.10`), centered
640x480 images and a 125-degree horizontal FOV. This is a design calibration,
not the measured B50 calibration or a literal crop of its images.

The optical centers lie on a 24 cm diameter horizontal circle. Cameras face
radially outward, upright, every 60 degrees. Their order is front, front-right,
rear-right, rear, rear-left, front-left. The IMU/body origin is the ring center;
body X points right, Y down and Z forward. Adjacent centers, including cameras
5 and 0, are 12 cm apart. A rigid carrier around the helmet must maintain these
transforms; helmet fit and head/helmet occlusion are not simulated.

`examples/helmet6_design.txt` is the same nominal rig in the raw design format
accepted by `xv_full_process --design-from-file`: six SEUCM cameras, complete
intrinsics, camera-to-IMU rotations/translations in metres and a zero
`IMU-Fisheye-shift-us`. Camera order and body axes match `helmet6.yaml`.
The nominal focal lengths are 290.9886274181942 pixels. This file describes
the optical design, not a mechanical CAD model or measured calibration.
Update it when changing the YAML's optical geometry.

```bash
xv_full_process check_design --design-from-file examples/helmet6_design.txt -f 6
```

The nominal overlap with each neighbor is 65 degrees at infinity. Overlap
decreases for nearby objects: this does not guarantee stereo coverage in every
direction close to the wearer. Coverage here refers to the horizontal horizon,
not a complete sphere. The default smooth figure eight is 60 seconds long,
with the front camera aligned to the direction of travel, 20-Hz synchronized
images and a 500-Hz IMU. Synthetic noise densities of 0.0002 rad/s/sqrt(Hz) and
0.002 m/s²/sqrt(Hz) allow static initialization during the two-second rest.
These rates and noise parameters are design choices.

The enclosing SLAM V2 retains all six neighboring stereo pairs, including 5-0.
Descriptor orientation falls back to camera zero's image axes when there is no
reference point visible to every camera in the omnidirectional rig.

```bash
<build>/apps/viosim generate --config examples/helmet6.yaml --dry-run
<build>/apps/viosim generate --config examples/helmet6.yaml --output /tmp/viosim_helmet6
```

From the enclosing fast_slam checkout, after rebuilding `slam-gui`:

```bash
<slam-build>/xslam_sdk/third-party/fast_slam/apps/slam_gui/slam-gui \
  --v2 --display --realtime 1 --viosim /absolute/path/to/viosim/examples/helmet6.yaml
```

GPU ray caching, mipmapping and GPU postprocessing support all six views. The
shared optics use one ray table (14.0625 MiB at `samples: 1` with mipmapping).
Six independent intrinsics use six buffers (84.375 MiB total). The compute shader
uses eight storage buffers: six ray buffers plus scene geometry/materials.
Postprocessing reuses one binding, restored before the next camera group.
The explicit GPU checks also exercise six different intrinsics and camera
selection; run them on hardware with:

```bash
<build>/test_viosim_helmet6 examples/helmet6.yaml assets/textures gpu
<build>/apps/test_viosim_gpu_rays assets/textures examples/helmet6.yaml
```

## Build

Required: CMake 3.16 or later, a C++17 compiler and libpng development files.
On Debian/Ubuntu, install `cmake`, `ninja-build`, `g++` and `libpng-dev`.
OpenMP and EGL/OpenGL development files are optional.

```bash
git clone git@github.com:bezout/vio_sim.git
cd vio_sim
cmake -S . -B /tmp/slam_build_viosim/standalone -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/slam_build_viosim/standalone --parallel 10
ctest --test-dir /tmp/slam_build_viosim/standalone --output-on-failure
```

| CMake option | Effect |
|---|---|
| `VIOSIM_BUILD_APPS` | Builds the generator and preview; defaults to ON for standalone builds, OFF as a subdirectory. |
| `VIOSIM_OPENMP` | Enables parallel rendering when OpenMP is available. |
| `VIOSIM_GPU` | Enables the EGL/OpenGL backend when development files are available. |
| `BUILD_TESTING` | Builds unit and integration tests. |
| `VIOSIM_TEST_GPU` | Registers GPU tests in CTest on systems with EGL/OpenGL. Defaults to OFF. |
| `BUILD_SHARED_LIBS` | Selects shared libraries in standalone builds; defaults to OFF. |

For library-only use, configure with `-DVIOSIM_BUILD_APPS=OFF`.
The project can also be included with `add_subdirectory(vio_sim)`; consumers
link to `viosim_core` and use headers from `include/viosim`.

The build copies `assets/` next to the generator. Install with
`cmake --install /tmp/slam_build_viosim/standalone --prefix /tmp/viosim-install`.
Executables go to `bin`, libraries to `lib`, headers to `include`, and
textures/examples to `share/viosim`.

### Source layout

* `include/viosim/config_fields.inc` lists scalar keys, types and defaults by
  group. The public `Config` retains flat field access. Parsing, serialization
  and validation live in `src/config.cpp`. Structured camera and IMU fields
  have explicit parsing rules.
* `CameraModel` holds the optical calibration. `Camera` adds the per-pixel
  buffers used for rendering. The live device and calibration files share
  the same reported intrinsics and extrinsics.
* `Simulation::render_camera_group` selects the backend for images and optional
  geometry. A mesh GPU pass can return range and surface IDs with the images.
  CPU geometry workers share immutable center rays for each calibration.
* `src/gpu/` contains EGL context management, GL resources, compute shaders and
  rendering passes. `src/mipmaps.hpp` builds CPU grayscale and RGB pyramids.
* `src/dataset.cpp` coordinates export. Calibration and sensor metadata live
  in `src/dataset_metadata.cpp`, and `src/target_export.cpp` handles AprilGrid
  geometry and visibility.

## Generate a sequence

```bash
<build>/apps/viosim generate \
  --scene office \
  --trajectory figure8 \
  --difficulty easy \
  --duration 8 \
  --period 8 \
  --threads 4 \
  --output /tmp/viosim_office_easy_8s
```

The included configurations are under `examples/`:

```bash
<build>/apps/viosim generate \
  --config examples/office_hard.yaml \
  --output /tmp/viosim_office_hard
```

The `*_live.yaml` examples use long finite durations for SLAM endurance runs;
the other examples remain short enough for offline dataset generation.

### Named presets

The following built-in presets are intended for quick live-SLAM experiments and
do not require a YAML file: `office-controller`, `office-bias-validation`,
`corridor-10m`, `warehouse-scanner`, and `lab-room-scanner`.
They all use `trajectory: random_long` and therefore the collision-aware,
continuously certified trajectory generator.
`corridor-10m` stays static for 2 s, travels 10 m along the corridor in 5 s,
then stays static for a further 2 s. Its IMU has neither noise nor initial
bias; the `easy` camera rendering remains unchanged.
`office-bias-validation` starts with 2 s static, then uses 28 s of 6-DoF
controller motion. It has ideal images and IMU measurements, so the V2 bias
reference is exactly zero on all six axes.

```bash
<build>/apps/viosim list-presets
<build>/apps/viosim generate \
  --preset office-bias-validation --output /tmp/viosim_bias_validation
```

CLI options override a preset, so `--preset warehouse-scanner --duration 300`
extends that live source to five minutes. The `random_long` presets use the
built-in motion-profile defaults; use YAML when a motion parameter itself needs
to change.

`--samples 1` renders one ray per output pixel; the default `--samples 2`
renders four. `--threads` parallelizes camera groups. Existing nonempty output
directories are refused and are never deleted by VioSim.

`xvisio_office` uses photo-textured primitives. `xvisio_office_mesh` uses the full
office mesh with baked lighting. Run `viosim generate --config examples/xvisio-fr-loop-walk.yaml`
for a 92-second stereo sequence with two round trips in each room.

### High-resolution stereo

The 640×400 live example uses bilinear filtering to preserve small tag edges.
The HD override selects mipmaps for a lower corner reprojection error at 1920×1200.
The preflight estimates uncompressed image, range and ID storage. It does not
initialize EGL or account for compression, previews or metadata.

```bash
<build>/apps/viosim generate --config examples/xvisio-fr-loop-walk.yaml \
  --config examples/xvisio-stereo-hd.yaml --dry-run
<build>/test_viosim_office examples/xvisio-fr-loop-walk.yaml assets/textures gpu
```

Omit `--dry-run` to generate a sequence. The HD profile requires a hardware GPU.
Use `--samples 2` for four subpixel rays. Use `--depth-every 1` for range and
surface IDs on every frame, or increase the interval to reduce storage.
Mesh textures retain native dimensions. The GPU builds mipmaps and filters
grayscale and RGB using UV gradients. `gpu_anisotropy` defaults to 1. Try 4
on supported hardware to preserve oblique texture detail. The CPU uses
isotropic trilinear filtering. Geometry uses an instantaneous center ray at
the frame midpoint, shared with the grayscale pass whenever possible.
Range is in metres along the unit ray. ToF is optical-axis depth.
Zero means a miss. Mesh IDs use `7 + 6 * zero_based_group`.

`export_targets: true` reads the furnished mesh's `aprilgrid.yaml`, verifies
the 280 corners against its geometry and writes the world coordinates to
`groundtruth/targets.json`. Corner numbers 0–3 run from bottom left through
bottom right, top right and top left. The CSV includes the libn observation
index, ideal pixel coordinates, range and visibility for every corner of every
camera. Visibility tests image bounds and ray occlusion. It does not predict
decoder success, including during blackout. Projection uses the physical
calibration and frame midpoint even with a rolling shutter.

Optional grayscale controls default to a global instantaneous shutter,
unit gain, linear response and no additional noise. For example:

```yaml
cam1_gain: 1.03
vignette: 0.25          # fractional attenuation in image corners
shot_noise: 0.12        # Gaussian approximation, sigma = coefficient * sqrt(signal)
response_gamma: 1.1     # output exponent 1/gamma
exposure_ms: 4
exposure_samples: 3    # equally spaced temporal midpoint samples
readout_ms: 8          # top to bottom
```

Exposure and readout extrapolate camera motion locally at constant linear and
angular velocity, including the camera lever arm. Each duration must fit in
one camera period. The auxiliary live RGB and ToF captures remain instantaneous.
The manifest records the effective renderer, geometry backend, Git revision
at CMake configuration and an FNV-1a checksum over scene assets. For the
office mesh, it covers the mesh and numbered grayscale layers plus the target
description when enabled. RGB-only files do not affect a stereo export.
Use the same driver, resolved config and assets for pixel reproducibility.

The furnished office preserves the original surface IDs and appends the
new geometry. Its photo boards reference the three original RGB and grayscale
survey images. Ambient occlusion is baked into the wall, floor and desktop
atlases. The same geometry is used for stereo, RGB and axial depth.

The calibration board (mesh group 9) is a 7-row, 10-column Standard41h12
AprilGrid. IDs run from 2045 at the top left to 2114 at the bottom right.
The measured border spans five 12 mm modules. Its side and the gap between
neighbouring measured borders are both 60 mm. The nine-module symbols
therefore cover 108 mm each, leaving 12 mm between printed symbols.
The panel is 1.20 × 0.84 m with 6 mm white margins. For the default libn
TL origin, a grid point (u, v, 0) in metres maps to world coordinates
(-3.52, 2.86 + u, 1.64 - v). Layer 8 uses the same module map for both sensors.

To reproduce `tools/office_aprilgrid_tagStandard41h12_2045.png` with Fast SLAM's libn and OpenCV,
use the following in a program including `libn/detection/aprilgrid.hpp`.
The draw dimensions give 12 pixels per module. The crop excludes the outer
white margin. No libn dependency is needed at simulation time.

```cpp
n::AprilGrid grid(7, 10, n::SE3(), 0.06, 0.06, 2045, n::AprilGrid::TAGSTANDARD41H12);
cv::Mat board, cells, check;
grid.draw(1200, 1536, 198, board);
cv::Mat ink = board(cv::boundingRect(board == 0));
CV_Assert(ink.size() == cv::Size(1188, 828));
cv::resize(ink, cells, cv::Size(99, 69), 0, 0, cv::INTER_AREA);
cv::resize(cells, check, ink.size(), 0, 0, cv::INTER_NEAREST);
CV_Assert(cv::countNonZero(check != ink) == 0);
cv::imwrite("tools/office_aprilgrid_tagStandard41h12_2045.png", cells);
```

Run `python3 tools/office_textures.py --check` to verify the baked layers
against the source images and grid description. Omit `--check` to regenerate
those layers. Rebuild the mesh as well after changing the board geometry.

To regenerate the assets from a fresh `tools/convert_office_glb.py` export,
run the following from the VioSim root on Linux. Use a separate output
directory. This requires NumPy, Pillow, DejaVu fonts and a shared build of
`viosim_core`. Set `lib` to the directory containing `libviosim_core.so`.

```bash
g++ -std=c++17 -O3 -fopenmp -Iinclude tools/office_occlusion.cpp \
  -L"$lib" -Wl,-rpath,"$lib" -lviosim_core -o office_occlusion
OMP_NUM_THREADS=8 python3 tools/furnish_office.py original_export \
  furnished/textures/xvisio_office_mesh ./office_occlusion
```

Set `assets` to the absolute path of `furnished/textures` to test the result.

With the VioSim device enabled in Fast SLAM, run the same sequence through
RGB-textured ToF reconstruction from the Fast SLAM root:

```bash
slam-gui --v2 --realtime 0 --display 0 --rgb --mesh-tof --binary \
  --viosim third-party/viosim/examples/xvisio-fr-loop-walk.yaml --log output/xvisio-rgbd
```

RGB and ToF use the left camera's calibration and run at 15 Hz in this example.
`rgb_time_offset_ms` and `tof_time_offset_ms` set their acquisition times relative
to the corresponding fisheye capture. Positive values capture later and negative
values capture earlier. Both default to zero. The example uses illustrative
phases of +7 ms and +19 ms. Each exposure uses the trajectory pose at its own
timestamp. Captures outside the configured duration are skipped.

With the GPU mesh renderer, stereo, RGB and ToF reuse the calibrated rays and
mesh acceleration structure. Coincident RGB and ToF captures also share one ray
trace. At distinct acquisition times each stream has its own render job and
deadline. CPU rendering is available with `renderer: cpu`. Use `--realtime 1`
for paced live capture and `--realtime 0` to record every sample. Replay the
recording with `--dataset output/xvisio-rgbd` in place of `--viosim ...` and
choose a different log directory.

`straight` travels forward by `size` metres during `period` seconds,
after `warmup` seconds stationary and before at least `cooldown` seconds
stationary. Use `viosim --help`, `viosim list-scenes`, and
`viosim list-trajectories` for the complete option list.

`figure8` and `figure8_forward` are near-planar eights with a third-harmonic
height oscillation: `figure8_height: 0.06` gives +/-6 cm at `size: 1`.
This height is independent of the two horizontal harmonics, so the path is not
contained in a tilted plane. Set `figure8_height: 0` for a planar control.
`figure8_forward` has `motion_reference_camera` (default 0)
looking along the full 3D motion tangent, including during smooth startup. The IMU
attitude and angular velocity follow the selected camera's calibrated extrinsics.
Pitch follows the vertical tangent; `roll_deg` adds a small optical roll
(default +/-4 degrees) without changing the forward direction. For this mode,
the independent `yaw_deg` and `pitch_deg` sweep options are unused.
Set `figure8_shape: bernoulli` with `figure8_forward` for rounded, vertically
stacked lobes and a transverse center crossing. The default `gerono` retains
the original horizontal-harmonic curve. The Bernoulli curve uses analytic
position, velocity, acceleration and tangent derivatives, including for the
gyroscope. It has no stop or heading discontinuity at the crossing.
`examples/b50.yaml` uses this rounded shape, a 12-second lap, a 2-second startup
ramp, +/-1.4 cm height excursion, and +/-2 degrees optical roll.
`examples/office_figure8_forward_3laps.yaml` runs three complete laps in
37.5 seconds, including the initial stationary second and startup ramp.
This example uses the camera-to-IMU rotations and translations from the
`v5/maps1` dataset, with optical axes near IMU +Z and camera up near IMU -Y.

For legacy trajectories, `yaw_turn_start`, `yaw_turn_duration`, and
`yaw_turn_deg` apply one smooth extra heading turn. The angle and angular
velocity enter both rendered camera poses and IMU ground truth. For example,
`yaw_offset_deg: 155`, `yaw_turn_start: 8`, `yaw_turn_duration: 3`, and
`yaw_turn_deg: -155` start facing away and reach the original heading at 11 s.

### Two-device AprilTag replay

`office_tag` adds one fixed `tag36h11`, ID 0, to the office's rear wall.
`office_tag_near` keeps that scene and tag, but moves the trajectory anchor
from `[0, 1.6, 1.25]` to `[-0.25, 3.0, 1.25]` m for a range comparison.
Visibility and background geometry change with the viewpoint; check both
devices' tag detection counts when comparing the variants.
Its center is `[-1.7, 7, 2]` m in the shared world, facing `-Y`.
The black-border side length used for pose estimation is **0.8 m**; the full
square including the white margin is 1 m. These tag properties are also saved
in `scene.json`. The marker uses the vendored AprilTag ID 0 pattern and the
normal scene renderer, including camera projection, occlusion, blur and noise.

### Long deterministic motion

`trajectory: random_long` selects the collision-aware streaming generator. Its
six modes are `rectilinear`, `circular`, `scanner`, `xr_headset`, `controller`,
and `mower`. Keep the recording duration and sensor rates in the dataset YAML;
put the motion limits and planning parameters in a dedicated file:

```yaml
scene: lab_room
trajectory: random_long
motion_mode: scanner
motion_seed: 1234
motion_config: motion/scanner.yaml
duration: 120
camera_hz: 50
imu_hz: 500
```

Relative `motion_config` paths are resolved from the dataset YAML directory.
The six complete profiles are under `examples/motion/`, and
`examples/lab_room_random_long_scanner.yaml` is ready for offline or live use.
The `examples/warehouse_random_long_*.yaml` files exercise every profile in the
warehouse scene.
`motion_seed` is a full-width unsigned integer and is independent of `seed`,
which continues to control image and IMU noise. The dataset-level
`motion_mode` and `motion_seed` override `mode` and `seed` from the motion file.

The motion file exposes start pose, kinematic bounds, primitive timing and
extent, collision margins, pauses, planner budgets, circular/controller and
mower parameters. Angles there are radians. Camera lever arms always come from
the current rig. `motion_reference_camera` selects the physical camera whose
center and optical axis define outward circular motion; it also orients the
initial IMU pose so that this camera looks forward during the static prefix.
Its `R_BC` calibration remains unchanged, so IMU data keeps the calibrated IMU
axes. `-1` uses a virtual center and the configured body optical axis.

The generator certifies complete primitives against the current room and every
scene box. It keeps bounded planning history, so its memory does not grow with
recording length. VioSim uses independent chronological cursors for camera and
IMU states; camera poses are prepared in bounded chunks before parallel image
rendering. Existing trajectories retain the meanings of `period`, `size`,
`warmup`, and `ramp`. For `random_long`, the host `warmup` initializes the
motion profile; an explicit `warmup` in `motion_config` overrides it. The fixed
distance convenience preset uses the host `warmup` unconditionally. Generated datasets record `motion_resolved.yaml`, the
exact accepted primitive sequence in `motion_primitives.csv`, the algorithm
version, the full motion seed, the scene snapshot and a trajectory fingerprint.

`lab_room` models a 7.6 × 8.8 × 3.15 m laboratory with lockers, cupboards,
rear shelving and a clear central aisle. Its optional `lab_reflections` switch
adds approximate view-dependent floor highlights; `lab_vignette` controls radial
attenuation from 0 to 0.95. These settings do not affect other scenes, geometry,
poses, IMU data or timestamps. The `lab_room_*.yaml` files provide ready-to-run
appearance and difficulty presets.

An inspection application renders three fixed stereo viewpoints through the
same CPU renderer used by dataset generation:

```bash
/tmp/slam_build_viosim/standalone/apps/viosim_lab_preview /tmp/viosim-lab-inspection
```

## Camera rigs

By default, `imu_frame: camera` uses IMU axes aligned with the first fisheye:
**X right, Y down, Z forward**. The standard stereo rig has `R_BC0 = I`;
`baseline`, `right_yaw_deg`, and `right_roll_deg` configure its geometry.
At rest with an upright forward camera, specific force is along IMU **-Y**.
The world frame remains Z-up. Camera views and world trajectories retain their
orientation; body rotations, gyroscopes and accelerometers use the IMU axes.

Use `imu_frame: legacy_z_up` explicitly for scenarios requiring the original
IMU axes (X right, Y forward, Z up; specific force along +Z at rest).
This option is included in exported configurations. Explicit camera extrinsics
are always used as supplied; they are never silently rotated or recentered.
For `random_long`, explicit motion-file body axes and initial rotations remain
available with `motion_reference_camera: -1`.

An explicit rig contains
exactly two, four or six cameras:

```yaml
camera_count: 4
cam0_rotation_bc: [1, 0, 0, 0, 1, 0, 0, 0, 1]
cam0_translation_bc: [-0.04, -0.03, 0]
# ... cam1 through cam3 ...
```

Each rotation is a row-major `R_BC`; each translation is `t_BC` in metres.
Together they map camera coordinates into the IMU/body frame. Every camera must
provide both values, and rotations are checked for orthonormality and a
determinant of +1. See `examples/office_quad.yaml` for a complete four-camera
configuration.

## Output format

```text
sequence/
├── cam0/data.csv
├── cam0/data/<timestamp_ns>.png
├── cam1/data.csv
├── cam1/data/<timestamp_ns>.png
├── cam*/...                    # cam2 through cam5 for a six-camera rig
├── imu.csv
├── imu_clean.csv
├── groundtruth.csv
├── camera_poses.csv
├── calibration.yaml           # reported
├── calibration_groundtruth.yaml
├── groundtruth/targets.json   # optional
├── groundtruth/aprilgrid_corners.csv
├── config_used.yaml
├── motion_resolved.yaml       # random_long only
├── motion_primitives.csv      # random_long only
├── scene.json
├── manifest.json
└── debug/preview.png
```

Timestamps are integer nanoseconds. `imu.csv` stores
`timestamp_ns,wx,wy,wz,ax,ay,az,bgx,bgy,bgz,bax,bay,baz`; `imu_clean.csv` omits
the bias columns. Angular rates are rad/s, positions are metres, and the
accelerometer reports specific force in m/s². `T_BC` in `calibration.yaml` maps
camera coordinates into the IMU/body frame.

At the default 640×400 resolution, VioSim emits synchronized 50 Hz stereo images
and 500 Hz IMU data with a 0.08 m baseline, 120 degree horizontal FOV and SEUCM
parameters `alpha=4/9`, `beta=1`. An eight-second recording contains 400 camera groups and
4,001 IMU samples.



### VioSim benchmark presets and live ground truth

The additional `test-*` presets cover accuracy, fast motion, degraded images,
online recalibration, known IMU biases, moving initialization, camera blackout,
map budgets and two/four-camera throughput. `viosim list-benchmarks` lists descriptions; `viosim config --preset NAME`
prints the effective flat YAML without generating images.

New flat YAML / CLI options:

```yaml
initial_gyro_bias: [0.005, -0.003, 0.002] # rad/s; overrides difficulty, including ideal
initial_accel_bias: [0.08, -0.06, 0.04]  # m/s²; same rule
# White noise and bias random walk remain independently configurable.
gravity: 9.80665                       # m/s², historical default remains 9.81
motion_time_offset: 4                  # random_long: start inside the motion (seconds)
motion_time_scale: 1                   # random_long: v scales by s, a by s²
truth_output: /tmp/run-truth           # optional LIVE export; empty/new directory
reported_focal_scale: 1.03             # reported calibration; physical fx/fy unchanged
reported_baseline_scale: 1             # reported translations; physical rig unchanged
reported_u0_offset: 5                  # reported principal point shift in pixels, all cameras
reported_v0_offset: -5                 # SEUCM eu/ev remain unchanged
reported_right_yaw_deg: 0.2            # cam1 local Y rotation
reported_time_offset_ms: 1.5           # camera -> IMU shift in calibration metadata
blackout_start: 12                     # camera images become black; IMU is unaffected
blackout_duration: 2                   # seconds; zero disables the blackout
```

`truth_output` is independent of `output`, which is the offline dataset path.
The live truth file uses the actual output timestamp and the unmodified
simulation timestamp for each IMU sample. It contains the exact bias realization,
not an independently regenerated random sequence. No images are stored.
The `reported_*` settings affect the live calibration and offline
`calibration.yaml`. Physical poses, rendered pixels, timestamps and
`calibration_groundtruth.yaml` stay unchanged. `motion_time_scale` also scales the initial static interval;
the primitive tape remains in generator time, with the offset/scale recorded
in `config_used.yaml`. The benchmark presets use 9.80665 m/s² to avoid confusing
a gravity-reference discrepancy with an estimated accelerometer bias.

## Known-view and new-view recovery

`test-camera-blackout-known` repeats an already observed view after cameras are
black from 12 to 14 s. `test-camera-blackout-new` follows the same initial motion
but turns 180 degrees during the blackout, exposing previously unseen surfaces.
Both last 24 s with ideal sensors; IMU sampling continues during image blackout.
The `viosim_recovery` test checks prior visibility by projecting and ray-tracing
sampled world points, including occlusion, in both stereo cameras. These are
controlled visual-loss cases; they do not guarantee recovery by any SLAM system.

## Multiple floors and a crouching control

`multilevel` contains twenty 15 cm risers with 30 cm treads and a landing
3 m above the lower floor. `multilevel_tables` adds ten 80 cm high tabletops;
`flat_tables` retains the tables on a single floor. Stair/landing tops use
isotropic world-space texture coordinates rather than stretching one texture
across each narrow tread.

Use `multilevel_walk` for the two-level scenes and `tables_walk` for the flat
control. These deterministic trajectories require warmup 2 s, period 70 s,
and duration 72 s. The multilevel path climbs at 14–26 s, visits the upper
landing, descends at 42–54 s, then revisits the lower floor. The flat path
instead crouches by 55 cm at 18–24 s. Both include lateral viewpoint diversity.
Analytic velocity, acceleration and angular rate remain consistent with the
rendered body pose; the regression test also checks physical rig clearance.

With the built `viosim` executable on PATH, from the VioSim source directory:

```bash
viosim generate --config examples/multilevel_tables.yaml \
  --output /tmp/viosim_multilevel_offline
```

With FastSLAM `slam-gui`, combining `--viosim` (or `--viosim-preset`) and
`--optitrack PATH_TO_EVALUATE_OPTITRACK` automatically exports
`viosim_groundtruth.csv` in `--log`, or in the current directory without `--log`.
It contains ideal IMU poses as `timestamp,x,y,z,qx,qy,qz,qw`, with timestamps in
seconds on the published device clock and positions in metres. The evaluator
runs after replay and writes `optitrack_result.txt` in the same directory.
Synchronization and sensor-extrinsic fitting are disabled for simulated truth;
the evaluator still aligns the SLAM world frame with the reference world frame.
No `truth_output` setting or generated image dataset is needed.

For FastSLAM's live simulator adapter, add `truth_output: /tmp/new-empty-truth`
to a copy of the configuration. The live truth writer exports `floor_truth.csv`
alongside `groundtruth.csv`: actual device-clock `timestamp_us`, simulation-clock
`simulation_ns`, physical `floor_z`, `kind` (1 floor/landing, 2 tread), and body
clearance. Both clocks include their configured origin. Scene annotations exclude
tables from this evaluation truth. The detector receives camera images, IMU and
calibration, never these annotations or truth files.

The scenes are deterministic, static and synthetic. The supplied example uses
ideal sensor noise; it does not model people, movable furniture, stair nosings,
handrails, lighting changes or photorealistic appearance.

### Four fixed tags in three rooms, visited twice

[`examples/three_tag_visits.yaml`](examples/three_tag_visits.yaml) defines three
separate alcoves with 36h11 IDs 1, 2, 3, 4 and a 198-second two-tour trajectory
visiting **1 → 2 → 3 → 1 → 2 → 3**. IDs **2 + 4** share the central room and are visible together. The door geometry hides tags in the other rooms. See [the scenario notes](examples/three_tag_visits.md) for generation,
live streaming, dimensions and validation.
