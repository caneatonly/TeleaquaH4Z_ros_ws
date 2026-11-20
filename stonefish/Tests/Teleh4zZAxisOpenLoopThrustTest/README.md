# Teleh4z Z-Axis Open-Loop Constant-Thrust Test

Build:

```bash
cmake --build build --target Teleh4zZAxisOpenLoopThrustTest -j2
```

Run headless:

```bash
./build/Tests/Teleh4zZAxisOpenLoopThrustTest --headless --z0 -1.0 --z-stop 0.7 --t-sum 18.0 --duration 20
```

CSV coordinates use water-surface-relative ENU semantics: `z_m < 0` is underwater and `z_m > 0` is air. Force columns are positive upward.
