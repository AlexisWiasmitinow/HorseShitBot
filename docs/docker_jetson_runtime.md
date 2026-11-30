# Jetson Robot Runtime Container

This is the implementation proposed by
[PR #39](https://github.com/AlexisWiasmitinow/HorseShitBot/pull/39) for the
Jetson half of [Issue #19](https://github.com/AlexisWiasmitinow/HorseShitBot/issues/19).
It is **not activated by the existing production scripts or systemd**.

## Inspected target

Read-only inspection of `horseshitbot01` on 2026-11-30 found:

- Ubuntu `22.04.5` ARM64;
- JetPack/L4T `R36.5.0`;
- kernel `5.15.185-tegra`;
- Docker CLI `29.4.0`, Compose `5.1.2`, and NVIDIA Container Toolkit `1.16.2`;
- the Docker socket exists but was not accessible to the implementation
  session, so an on-Jetson image build was not completed;
- the host ROS stack was active and remained untouched;
- Intel RealSense D415 (`8086:0ad3`);
- CH340 MKS adapter (`/dev/mksbus -> ttyUSB0`);
- CP210x LiDAR (`/dev/lidar -> ttyUSB1`);
- IMU configured on `/dev/i2c-7`;
- TFT configured on `/dev/spidev0.0` plus GPIO chips;
- Xbox/gamepad input through `/dev/input/event*`; and
- no `/dev/odrive` at inspection time.

The default image base is NVIDIA L4T `r36.4.0`, the closest published JetPack 6
base selected for an R36.5 host. This pairing and every hardware interface are
still subject to supervised validation.

## Files

- `docker/jetson-runtime/Dockerfile`: multi-stage ROS 2 Humble ARM64 build,
  production runtime, and test target.
- `docker/jetson-runtime/compose.yaml`: hardware-free validation service.
- `docker/jetson-runtime/compose.hardware.yaml`: explicit Jetson device,
  persistent storage, NVIDIA runtime, D-Bus, input, and USB integration.
- `docker/jetson-runtime/compose.odrive.yaml`: optional ODrive device override.
- `docker/jetson-runtime/.env.example`: non-secret platform configuration.
- `docker/jetson-runtime/prepare-state.sh`: non-overwriting state initializer.
- `docker/jetson-runtime/build.sh`: image build only.
- `docker/jetson-runtime/validate.sh`: Compose/static checks and optional
  hardware-free image tests.
- `docker/jetson-runtime/run.sh`: guarded validation/up/down commands.
- `docker/jetson-runtime/import-model-artifact.sh`: checksum-verifies and
  imports only portable ONNX artifacts.
- `docker/jetson-runtime/build-tensorrt-engine.sh`: creates a target-specific
  FP16 engine on the intended Jetson.

## Safety properties

- Default `ROBOT_MODE=validate` starts no ROS nodes.
- Hardware mode requires both `ROBOT_MODE=run` and
  `ALLOW_HARDWARE_RUNTIME=yes`.
- The host launcher requires `--confirm-safe-stop`, refuses to stop a host
  stack, refuses to start while one is present, and checks whether
  `/dev/mksbus` already has an owner.
- A host-mounted `flock` prevents two container revisions from owning the MKS
  bus.
- Compose has `restart: "no"`; a health failure cannot automatically clear or
  recycle a hardware runtime.
- The image is read-only, drops all capabilities, and uses
  `no-new-privileges`. Hardware access is added only by the explicit override.
- Shutdown uses `SIGINT` and a 30-second grace period so ROS launch and MCAP
  writers can exit normally.
- No script resets a checkout, deletes recordings, force-kills nodes, clears
  E-STOP, or sends a motor/actuator command.

These controls complement, but do not replace, the physical emergency stop,
motor-power cutoff, wheel watchdog, and acknowledged controller recovery.

## Persistent state

Run the initializer before a future deployment:

```bash
cd docker/jetson-runtime
./prepare-state.sh
```

It creates missing files only and preserves existing values:

- `~/.local/share/horseshitbot-container/config`;
- `~/.local/share/horseshitbot-container/calibration`;
- `~/.local/state/horseshitbot-container/log`;
- `~/.local/state/horseshitbot-container/lock`; and
- `~/rosbags` and `~/models`.

The container mounts the current battery calibration and controller mapping
from the state directory. Review their diff against the intended release before
deployment. Recordings and calibration must never be stored only in a container
writable layer.

## Build and hardware-free validation

Copy the template without committing `.env`:

```bash
cd docker/jetson-runtime
cp .env.example .env
docker compose -f compose.yaml config
./validate.sh
```

On a Jetson with Docker access:

```bash
./validate.sh --build
```

This builds the runtime and test targets, runs the installed-package smoke
check, and runs the container configuration regressions without passing any
hardware device. It does not start the robot launch file.

If the target cannot access NVIDIA's L4T registry or the `r36.4.0` tag is not
compatible with the installed R36.5 release, select an approved JetPack 6 base
through `L4T_BASE_IMAGE` and record that exact digest.

## ROS 2 networking

The validation service uses host networking but defaults
`ROS_LOCALHOST_ONLY=1`. Hardware mode defaults it to `0` for the currently used
remote dashboard/diagnostic workflow. If no cross-host ROS participants are
needed, set it back to `1`.

The runtime pins:

- `ROS_DOMAIN_ID` (default `42`);
- `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`; and
- host networking.

Before production, verify DDS discovery on the actual interfaces and firewall.
PowerAIBox ML services should not join this control domain.

## Model handoff

The PowerAIBox export must contain `manifest.json`, `SHA256SUMS`, and the ONNX
file named by the manifest. Import it without trusting an x86 TensorRT engine:

```bash
MODEL_DIR=$HOME/models \
  ./import-model-artifact.sh /path/to/checksummed-export
```

The manifest requires `artifact_id`, `format: onnx`, `model_file`,
`source_commit`, and `dataset_version`. The importer verifies every listed
checksum, rejects path traversal and non-ONNX formats, and never overwrites an
existing artifact.

Build the engine on the target Jetson/JetPack:

```bash
MODEL_DIR=$HOME/models ./build-tensorrt-engine.sh ARTIFACT_ID
```

The resulting engine directory records the ONNX checksum, source commit,
dataset version, target architecture/kernel, `trtexec` version, and engine
checksum.

## Future supervised activation

Do not run these commands while the host stack is active. The operator must
first follow the existing safe shutdown procedure, confirm zero motion,
physical E-STOP and independent motor-power cutoff, then:

```bash
cd docker/jetson-runtime
./prepare-state.sh
./run.sh up --confirm-safe-stop
```

The command runs in the foreground. ODrive support is opt-in:

```bash
./run.sh up --confirm-safe-stop --odrive
```

The launcher will still refuse if `/dev/odrive` is absent.

## Verification gates before production

With motor power isolated:

1. Verify the image digest, L4T compatibility, mounted config checksums, and
   persistent paths.
2. Verify exactly one ROS node of each expected type.
3. Verify MKS ownership without sending writes.
4. Verify LiDAR, IMU, RealSense, TFT, dashboard, gamepad input, battery status,
   and both recorders.
5. Verify the dashboard on port `8080`, DDS scope, and no duplicate host graph.
6. Gracefully stop and confirm MCAP files close.
7. Test container failure and host reboot while actuators remain inhibited.

Only then, under onsite supervision, validate wheel zero state, E-STOP,
acknowledged Resume, and controlled movement. Bluetooth service restart from
inside the container is not verified; ordinary evdev input and D-Bus access
must be tested separately.

## Rollback

Keep the previous image by immutable digest and never delete persistent state.
To roll back:

1. secure the robot and stop the container normally:
   `./run.sh down --confirm-safe-stop`;
2. set `ROBOT_IMAGE` in the uncommitted `.env` to the known-good digest;
3. run hardware-free validation for that digest;
4. start it only through the same supervised activation gates; and
5. verify commit, image digest, config checksums, zero-command state, ROS graph,
   and hardware health.

Rollback changes the selected image, not source history or data volumes.

## Current validation status

| Check | Status |
|---|---|
| Static Compose and regression tests | Implemented; run in PR validation |
| ROS 2 package build in Dockerfile | Implemented |
| ARM64 image build on target Jetson | **NOT VERIFIED** until Docker socket access is available |
| Container smoke/test targets | Implemented; execution depends on image build |
| MKS, wheel driver, LiDAR, IMU | **NOT VERIFIED in container** |
| RealSense USB/video | **NOT VERIFIED in container** |
| TFT SPI/GPIO | **NOT VERIFIED in container** |
| Xbox evdev/Bluetooth reconnect | **NOT VERIFIED in container** |
| GPU/CUDA/TensorRT inference | **NOT VERIFIED in container** |
| Battery shared-service behavior | **NOT VERIFIED in container** |
| E-STOP, shutdown, restart, rollback | **Requires supervised physical validation** |

Refs #19.
