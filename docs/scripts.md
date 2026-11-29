# Host-side scripts

These are optional utilities. The kernel driver, including the air mouse, works
without them.

## Dependencies

Core capture/visualization dependencies are in `requirements.txt`. Optional
AHRS and 3D-cube dependencies are in `requirements-viz.txt`.

## Raw IMU capture

The IMU input device is registered only when the module is loaded with
`imu_evdev=1`:

```bash
sudo modprobe -r lg_magic
sudo modprobe lg_magic imu_evdev=1
python3 scripts/capture_imu.py samples.csv
```

`51-lgimu.rules` grants non-root access to the IMU event device. Install it
under `/etc/udev/rules.d/` if needed.

The CSV starts with `counter,dt,ax,ay,az,gx,gy,gz` (what `calibrate.py`
expects) and adds a local `seq` and `host_time`. Type a label and press Enter
while recording to write it to `<base>.marks.csv` at the current sample; use
`--no-mark` for an unattended capture. Ctrl-C stops the capture.

The IMU evdev values are the raw gyro and accelerometer counts, so a capture
can be replayed through the kernel air-mouse math without the remote.

## Calibration

`calibrate.py` extracts the gyro bias and the accelerometer bias/matrix from a
captured CSV and records the median report period as `dt`. `convert_calib.py`
always writes the 108-byte v2 kernel blob. A JSON file with an `accel` section
gets per-unit gyro and accelerometer matrices; a
gyro-only JSON becomes v2 with a zero accelerometer matrix, which the kernel
treats as "no accelerometer calibration". The converter upgrades the old v1
blob (detected by its `LGC2` magic) and the eight-float legacy format. The blob
workflow is described in
[docs/airmouse.md](airmouse.md#optional-per-unit-calibration).

```bash
python3 scripts/calibrate.py --gyro still.csv calib_gyro.json
python3 scripts/calibrate.py --accel samples.csv calib_accel.json
python3 scripts/convert_calib.py calib.json lg_magic_calib.bin
```

`gyro.scale` is deg/s per count by default; `--scale-unit rad` converts JSON
input. `gyro.matrix` (rad/s per count) may be supplied instead. When only
`gyro.scale` is present, the converter assumes the gyro remap equals the
accelerometer remap and applies that rotation to the scale vector. Both
matrices are reconstructed as rotation times per-axis scales, which is what
the kernel validates. Non-finite and out-of-range values, non-positive scales
and reflections are rejected. An optional top-level `dt` sets the report
period in seconds (1..100 ms); omitting it or setting 0 writes the 10 ms
default. `--from-legacy` selects the old eight-float blob.

## Visualization

`display_imu.py` prints raw IMU data, and with `--calib` can show AHRS Euler
angles or a 3D orientation cube:

```bash
python3 scripts/display_imu.py
python3 scripts/display_imu.py --calib calib.json --ahrs
python3 scripts/display_imu.py --calib calib.json --cube
```

The `--mouse` option and `uinput_mouse.py` are a historical uinput experiment.
They are not a product or debug path; the kernel driver is the only air mouse
implementation. `python-uinput` is not a core dependency.

## Packet analyzer

`lg_magic.py` is the original HIDRAW-level packet analyzer, kept for
historical debugging.

## Tests

```bash
python3 scripts/test_convert_calib.py
make -C tests check
```

The first covers the blob formats, units and upgrade paths; the second covers
the kernel air mouse math and both parsers.
