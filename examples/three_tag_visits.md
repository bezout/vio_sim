# Four fixed tags in three rooms, two tours

Use `three_tag_visits.yaml`: `scene: three_tag_rooms`,
`trajectory: three_tag_visits`. A textured room contains three separate alcoves
behind narrow openings and dividing walls. The tags are 36h11 IDs **1, 2, 3, 4**,
black-border side **0.8 m** (1 m including the white margin). Their centers in
the simulator's Z-up world are `[-4.5, 7, 1.5]`, `[0, 7, 1.5]`, `[4.5, 7, 1.5]`
metres for IDs 1–3; ID 4 is at `[1.2, 7, 1.5]`, next to ID 2 in the central room. All face world -Y. The ID patterns use the vendored AprilTag family.

The camera approaches each tag, holds for three seconds, turns around, exits,
and moves to the next doorway. It makes two tours in room order **1, 2, 3, 1, 2, 3**, with simultaneous IDs **2 + 4** in room 2.
There is a two-second initial hold. The whole motion lasts 198 seconds and
covers 105 m. Position/rotation use smooth quintic transitions, with analytic
velocity, acceleration and gyro signals. The camera faces its direction of
travel during translation. The final hold faces away from tag 3, avoiding an
extra return to tag 1. `period: 196` scales the complete two-tour motion tape;
`warmup: 2` and `duration: 198` retain both complete tours.

The example renders 640x400 stereo images at 20 Hz, IMU at 200 Hz, with an
8 cm stereo baseline and `easy` sensor/image noise. Door geometry hides the
tags in other rooms during each visit, including while travelling in the aisle. Only the pair 2+4 is co-visible.

From the fast_slam source root, stream the scenario directly:

```bash
ninja -C /tmp/slam_build_v24x -j10 slam-gui slam-fixed-frame
/tmp/slam_build_v24x/apps/slam_gui/slam-gui \
  --viosim "$PWD/third-party/viosim/examples/three_tag_visits.yaml" \
  --v2 --motion-init 1 --realtime 1 --display 1
```

For the multi-tag Raw/Filtered comparison:

```bash
/tmp/slam_build_v24x/apps/slam_gui/slam-fixed-frame \
  --viosim "$PWD/third-party/viosim/examples/three_tag_visits.yaml" \
  --v2 --motion-init 1 --realtime 1 --display 1 \
  --apriltag-ids 1 2 3 4 --apriltag-size 0.8 --apriltag-hz 10
```

The correctors learn fixed references by ID in common output coordinates.
`slam-fixed-frame` now rejects poorly conditioned tag poses by default before
reference learning and updates; use `--apriltag-quality-gate 0` for a control.
Unknown tags inherit the existing correction when registered. Known co-visible
tags infer device poses, robustly fused into one temporal update per frame.
A disagreement between two known tags holds the last correction. The first
visits learn references; they do not provide surveyed absolute tag positions.
`--apriltag-id 1` retains the legacy anonymous single-tag behavior. The GUI projects every currently detected learned tag reference in each fisheye and shows all learned anchors in 3D. IDs 2+4 are displayed together in room 2.

To export images, IMU, calibration and truth with the standalone generator:

```bash
cmake -S third-party/viosim -B /tmp/viosim_three_tags -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ninja -C /tmp/viosim_three_tags -j10 viosim test_viosim_three_tags
/tmp/viosim_three_tags/apps/viosim generate \
  --config "$PWD/third-party/viosim/examples/three_tag_visits.yaml" \
  --output /tmp/viosim_four_tags_dataset
ctest --test-dir /tmp/viosim_three_tags -R viosim_three_tags --output-on-failure
```

The geometric test checks collision clearance, IMU derivatives, camera
heading, cross-room occlusion, simultaneous IDs 2+4 on both tours and ordered stereo visits over the complete
motion.
