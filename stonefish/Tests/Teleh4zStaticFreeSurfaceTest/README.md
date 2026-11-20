# Teleh4z static free-surface sweep

Build and run the default deployed-arm sweep:

```bash
cmake -S . -B build
cmake --build build --target Teleh4zStaticFreeSurfaceTest -j2
./build/Tests/Teleh4zStaticFreeSurfaceTest --headless
```

Defaults are ENU `z=-1..+1 m`, `0.01 m` spacing, pitches `0,+10,-10`
degrees, zero roll/yaw, and three settling physics steps per point. CSV files
are written under this test's `csv/` directory.

For a short smoke run:

```bash
./build/Tests/Teleh4zStaticFreeSurfaceTest --headless \
  --z-start -1 --z-stop 1 --z-step 1 \
  --pitch-deg 0,10,-10 --settle-steps 3 \
  --output /tmp/stonefish_static_smoke.csv
```

Omit `--headless` for the graphical application. The test fixes both arms in
their deployed configuration and continuously enforces the commanded pose.
All four air propellers remain neutral; their CSV ratios are unfiltered
geometric submersion values.
