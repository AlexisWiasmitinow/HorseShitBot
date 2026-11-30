# Issue #19 — Docker Architecture Assessment

**Issue:** [#19 — Move everything into a docker container](https://github.com/AlexisWiasmitinow/HorseShitBot/issues/19)

**Assessment scope:** Architecture decision and migration proposal. This document
does not implement, deploy, or validate a containerized production robot or ML
platform.

## Executive recommendation

Use **two purpose-built environments**, not one image for every machine:

1. **Jetson robot runtime:** an ARM64, JetPack-compatible ROS 2 image containing
   the robot nodes, sensor integrations, motor interfaces, dashboard, TFT, and
   recording software. Keep host-level udev, Docker/systemd supervision, storage
   mounts, networking, and the independent physical emergency-stop system
   outside the container.
2. **PowerAIBox ML environment:** x86_64 NVIDIA containers for CVAT, Segment
   Anything Model (SAM), PyTorch/Ultralytics training, evaluation, and model
   export. Keep datasets, CVAT state, training outputs, and model artifacts in
   persistent host storage.

The two environments should exchange immutable data and model artifacts, not
share a single mutable runtime. The existing SSH/rsync rosbag transfer pattern
is a suitable starting boundary.

## Existing implementation inventory

### Containerized today

The repository contains one Dockerfile:

- `docker/lidar-mapping/Dockerfile`
  - base: `osrf/ros:humble-desktop`;
  - dependencies: NumPy, SciPy, Matplotlib, YAML, SLAM Toolbox, Nav2 map server,
    and rosbag2 MCAP support;
  - purpose: offline October 1 LiDAR replay, geometry analysis, SLAM, and RViz;
  - isolation: `ROS_DOMAIN_ID=77` and `ROS_LOCALHOST_ONLY=1`.

The associated launchers are:

- `scripts/run_oct1_mapping_container.sh`;
- `scripts/run_oct1_rviz_container.sh`; and
- `scripts/run_oct1_mapping.sh`, which runs inside the image.

The non-GUI launcher uses strong analysis-oriented isolation: no network,
read-only repository and bag mounts, no exposed devices, all Linux capabilities
dropped, `no-new-privileges`, a read-only root filesystem, temporary writable
filesystems, and a dedicated output bind mount. The RViz launcher additionally
mounts X11 and a scoped Xauthority file read-only.

This image is an **offline engineering tool**, not a robot runtime. It does not
own motors or sensors and does not provide production startup, health checks,
deployment, or rollback.

### Running directly on the Jetson today

The deployed architecture is host-installed ROS 2 Humble plus a colcon
workspace. `scripts/start.sh`, `scripts/buildstart.sh`, and
`src/horseshitbot/launch/robot_launch.py` directly start:

- the single-owner MKS Modbus bus and battery monitor;
- wheel, lift, brush, and bin-door control;
- ODrive support;
- gamepad input;
- RealSense camera;
- LiDAR and static transform;
- ICM-20948 IMU;
- the ILI9341 TFT;
- FastAPI ROS dashboard on port `8080`; and
- perception and mapping MCAP recorders under `~/rosbags`.

The host also supplies ROS packages, Python dependencies, udev symlinks,
user/group device permissions, NetworkManager permissions, Bluetooth recovery,
SPI/GPIO/I2C access, and RealSense support through `scripts/install.sh`.
TensorRT engines are currently generated directly on a Jetson-compatible host
by `scripts/convert_yolo_tensorrt.sh`.

The checked-in `systemd/robot-web.service` is a legacy Raspberry Pi web service
for a different checkout and port. It is not the current ROS stack supervisor.
There is no production robot Dockerfile, Compose file, or container systemd
unit in the repository.

### PowerAIBox and ML workflow today

`scripts/sync_rosbags.sh` copies verified, closed MCAP bags from
`/home/hsb/rosbags` to SSH host `aibox`, defaulting to
`~/data/robotics/raw_bags`. It uses non-destructive rsync, refuses conflicting
files, and verifies SHA-256 checksums.

The repository documents local Ultralytics training and Jetson TensorRT export,
but it contains no PowerAIBox Dockerfile or Compose definition for:

- CVAT;
- SAM-assisted annotation;
- PyTorch/Ultralytics training;
- experiment tracking;
- dataset/model versioning; or
- an NVIDIA GPU runtime.

Therefore, the repository proves a data-transfer path to the PowerAIBox but not
a reproducible ML deployment there. Any existing machine-local CVAT, SAM, or
training setup is outside version control and was not audited by this
assessment.

## Recommended architecture

### 1. Jetson robot runtime

Build a dedicated ARM64 robot image from an NVIDIA JetPack/L4T-compatible base.
Install the selected ROS 2 distribution and repository dependencies in the
image, build the workspace in a reproducible build stage, and run the existing
`robot_launch.py` as the application entry point.

Initially keep all tightly coupled robot ROS nodes in one runtime container.
This preserves current launch ordering and intra-process assumptions while
avoiding DDS discovery and lifecycle complexity across many containers. Split a
node into another container only when it has a clear ownership, security, or
release-cycle benefit.

Host responsibilities should remain:

- NVIDIA driver, JetPack, container runtime, Docker/Compose, and systemd;
- udev rules and stable device names such as `/dev/mksbus`, `/dev/lidar`, and
  `/dev/odrive`;
- physical device discovery, permissions, and USB hotplug;
- persistent recordings, models, configuration overrides, and logs;
- network configuration, Tailscale, time synchronization, and firewalling;
- production image selection and rollback; and
- the independent physical emergency stop and motor-power cutoff.

The runtime container should receive only the devices it needs. Expected
integration points include:

- MKS and ODrive serial devices;
- LiDAR serial device;
- RealSense USB/video devices;
- ICM-20948 I2C device;
- TFT SPI and required GPIO character devices;
- gamepad evdev devices and, if required, narrowly scoped Bluetooth access; and
- the NVIDIA GPU through the NVIDIA container runtime.

Avoid `--privileged`. Exact `--device`, group, read-only `/sys`, USB, GPIO, and
Bluetooth requirements must be measured on the Jetson during a non-actuating
hardware-enumeration stage before finalizing Compose.

Use host networking initially for ROS 2 DDS and the dashboard. Pin
`ROS_DOMAIN_ID`, RMW implementation, and participant behavior. If no remote ROS
nodes are required, keep the ROS graph local and expose only dashboard/API
ports. If cross-host ROS is required, explicitly test multicast/unicast DDS
discovery, interface selection, firewall rules, and loss/reconnection behavior;
do not expose the control graph broadly by default.

### 2. PowerAIBox ML environment

Use a separate x86_64 Compose project with independently versioned services:

- upstream CVAT services and their database/cache dependencies;
- a SAM-assisted annotation service or CVAT-compatible SAM integration;
- a pinned PyTorch/Ultralytics training image;
- optional evaluation/export jobs; and
- an artifact handoff job for ONNX or other portable model formats.

Run GPU services with NVIDIA Container Toolkit. Pin the CUDA user-space version
to one supported by the installed PowerAIBox NVIDIA driver. Do not copy a
Jetson L4T/TensorRT stack into the x86_64 environment.

Recommended persistent host paths or named volumes:

- immutable raw bags;
- extracted images and source datasets;
- CVAT database and uploaded assets;
- versioned labels and dataset manifests;
- training runs, metrics, and checkpoints; and
- approved model artifacts.

Back up CVAT state and dataset/model manifests separately from replaceable
container images. Record source commit, dataset version, training configuration,
framework/CUDA versions, and checksums with each promoted model.

Train on the PowerAIBox and export a portable model such as ONNX. Build the
final TensorRT engine on the target Jetson (or an identical Jetson/JetPack
builder), because TensorRT engines are tied to architecture, TensorRT/CUDA
versions, and GPU capabilities.

### 3. Data and model boundary

Keep the machines loosely coupled:

- Jetson writes closed MCAP recordings to a persistent host mount.
- A controlled sync verifies and copies recordings to PowerAIBox immutable raw
  storage.
- PowerAIBox creates versioned datasets and approved portable models.
- Promotion copies a checksummed model into a Jetson staging directory.
- A deployment manifest records model checksum, code commit, image digest, and
  required runtime versions.
- The robot is switched to the staged model only during a controlled,
  reversible deployment.

CVAT and training services should never have motor-control authority. The robot
must remain safe and operable if the PowerAIBox is offline.

## Architecture and platform considerations

### ARM64 versus x86_64

The Jetson and PowerAIBox cannot safely share one prebuilt image:

- Jetson is ARM64 with JetPack/L4T, Jetson-specific CUDA/TensorRT libraries, and
  embedded hardware integrations.
- PowerAIBox is x86_64 with a discrete NVIDIA GPU and a conventional
  driver/CUDA container stack.
- ROS and Python source can be shared, but native packages, binary wheels,
  camera libraries, CUDA libraries, and TensorRT engines may differ.

Use separate Dockerfiles or clearly separated build targets, lock dependencies
per platform, and build/test images on their target architecture. Multi-platform
manifests may provide a common tag, but they must still resolve to independently
validated images.

### ROS 2 networking

ROS 2 DDS discovery is sensitive to container networking, multicast support,
interface selection, and domain IDs. Host networking is the lowest-risk first
step for the single Jetson runtime. The offline LiDAR container should retain
its current isolated domain and network policy.

The PowerAIBox usually does not need to join the live robot ROS graph. Prefer
SSH/rsync for bags and a controlled artifact channel for models. If remote ROS
diagnostics are later required, use a dedicated ROS domain or DDS discovery
configuration with explicit firewall and read-only/operator access controls.

### Hardware access

Serial, USB, I2C, SPI, GPIO, evdev, and Bluetooth behave differently in
containers:

- stable udev links are created on the host and then passed into the container;
- hotplugged RealSense and gamepad devices may require device-cgroup or
  supervisor handling;
- I2C/SPI/GPIO need exact device and group mappings;
- GPIO libraries may need a limited read-only view of host platform metadata;
- Bluetooth may require access to host D-Bus and should not receive broader host
  privileges; and
- `/dev/mksbus` must still have exactly one owner.

A container boundary does not remove these hardware requirements; it makes
their permissions explicit.

### GPU and CUDA

The Jetson image must match the installed JetPack/L4T release and NVIDIA
container runtime. The PowerAIBox training image must match its host driver
compatibility range. Pin versions and test:

- CUDA visibility and compute capability;
- PyTorch/Ultralytics compatibility;
- RealSense and OpenCV behavior;
- ONNX export; and
- target-Jetson TensorRT conversion and inference.

Never promote an unversioned `.engine` file between unlike GPUs or JetPack
releases.

### Persistent state

Do not store irreplaceable data in container writable layers. Bind-mount or use
managed volumes for:

- `/home/hsb/rosbags`;
- maps and approved models;
- runtime logs and deployment metadata;
- calibration/configuration overrides;
- PowerAIBox raw bags, datasets, CVAT state, and training runs.

Define ownership, quotas, backup, retention, checksum, and restore procedures.
Container replacement and rollback must not delete recordings or datasets.

### Safety and lifecycle

Container stop, process death, or a Docker health-check failure is **not** an
emergency stop. The physical emergency stop and independent motor-power cutoff
remain authoritative.

The robot runtime must preserve these properties:

- desired wheel and actuator commands initialize to zero;
- no stale command is replayed after restart;
- MKS bus ownership remains singular;
- controller recovery remains acknowledged and fail-closed;
- startup refuses a duplicate robot stack;
- shutdown commands zero motion and waits for orderly node exit;
- recorders close MCAP files before container termination where possible;
- loss of gamepad, DDS, or critical nodes inhibits motion; and
- an automatic restart cannot clear E-STOP or resume movement.

Use a host supervisor with explicit startup dependencies and bounded shutdown
timeouts. Do not enable unconditional restart until boot/restart behavior has
been validated with motor power isolated. Health checks should report failure;
they should not silently cycle a hardware-owning container during operation.

### Deployment and rollback

Production deployment should use immutable image digests tagged with the Git
commit and build metadata. Keep at least one known-good image locally. A release
procedure should:

1. build and test without hardware;
2. inspect the image and configuration diff;
3. stage without replacing the active runtime;
4. stop the robot through the safe procedure;
5. start with motor power isolated and verify identity, devices, ROS graph, and
   zero-command state;
6. perform supervised hardware validation; and
7. promote or roll back by selecting the previous digest.

Persistent volume formats and configuration must remain backward compatible or
have tested migrations. Rollback must not require resetting a source checkout
or deleting data.

## Comparison with one large container

### One image for Jetson and PowerAIBox

Apparent benefits are one build definition and one version label. In practice it
would combine ROS/hardware runtime, annotation web services, databases, SAM,
training frameworks, and two incompatible GPU/CPU platforms. The image would be
large, slow to build, difficult to patch, privileged beyond necessity, and
nearly impossible to validate as one release. Training changes could destabilize
robot control, and robot hardware dependencies would burden every ML service.

This option is not recommended.

### Separate robot and ML environments

Separate environments provide:

- platform-correct ARM64 and x86_64 dependencies;
- smaller security and failure domains;
- independent robot and ML release cycles;
- clear ownership of hardware versus datasets;
- reproducible model promotion;
- simpler rollback; and
- the ability to keep training/CVAT offline without affecting robot operation.

The cost is maintaining two build definitions and an explicit artifact contract.
That cost is justified by safety, GPU compatibility, and maintainability.

## What is already implemented

- Hardened, network-isolated Docker workflow for offline LiDAR/SLAM analysis.
- Read-only source bag handling and persistent analysis outputs.
- Host-based integrated robot launch with duplicate-stack guards.
- Shared MKS serial-bus ownership and fail-closed E-STOP recovery.
- Host-level udev/device setup and one-command ROS build/start scripts.
- Persistent MCAP recording under `~/rosbags`.
- Verified, non-destructive rosbag sync to host alias `aibox`.
- YOLO/PyTorch workflow documentation and Jetson TensorRT conversion script.

These are useful building blocks, but they do not constitute a containerized
production robot or PowerAIBox ML platform.

## What remains to be implemented

1. Inventory exact Jetson/PowerAIBox OS, architecture, GPU, driver, JetPack,
   CUDA, TensorRT, ROS, and storage versions.
2. Define supported version matrices and dependency lock files.
3. Build and scan a Jetson ARM64 robot-runtime image.
4. Create Jetson Compose/systemd supervision with exact devices, groups,
   volumes, networking, health reporting, and immutable image selection.
5. Implement safe container entrypoint, signal handling, zero-command startup,
   shutdown ordering, and duplicate ownership protection.
6. Create PowerAIBox Compose definitions for CVAT and persistent backing
   services.
7. Create pinned SAM and PyTorch/Ultralytics training images with GPU tests.
8. Define dataset, model, and deployment manifests plus backup/restore.
9. Add CI for both architectures, dependency/security scanning, offline tests,
   and image metadata.
10. Validate RealSense, LiDAR, IMU, TFT, gamepad, serial buses, recorders,
    dashboard, GPU inference, ROS DDS, E-STOP, and rollback on hardware.
11. Document operator deployment and incident-recovery procedures.

## Proposed migration stages

### Stage 0 — Baseline and acceptance criteria

Record machine versions, devices, active services, storage paths, ROS graph,
network interfaces, and known-good host-runtime behavior. Define pass/fail
criteria for startup, shutdown, E-STOP, recording, inference, and rollback.

### Stage 1 — Containerize PowerAIBox ML services

Start with CVAT and its persistent dependencies, then add pinned SAM and training
jobs. This is lower risk because it does not control robot hardware. Import a
copied dataset, test backup/restore, and produce a checksummed portable model.

### Stage 2 — Build Jetson image without hardware access

Cross-build or natively build the ARM64 image, run unit tests, inspect
dependencies, and launch ROS nodes with hardware disabled or mocked. Confirm
that the image identity is traceable to a Git commit.

### Stage 3 — Read-only Jetson hardware integration

With motor power isolated, validate device enumeration, RealSense, LiDAR, IMU,
TFT, gamepad, dashboard, and recording. Confirm one ROS graph and one owner per
device. Do not enable actuators yet.

### Stage 4 — Supervised safety and motion validation

Under the existing physical safety prerequisites, verify zero-command startup,
watchdogs, E-STOP, acknowledged Resume, graceful shutdown, container failure,
host reboot, and rollback. Movement testing requires explicit onsite approval.

### Stage 5 — Controlled production adoption

Install the host supervisor, pin the approved digest, retain the previous image,
document deployment verification, and monitor the first releases. Keep the
known-good host deployment available until container operation and rollback are
proven.

### Stage 6 — Optional service separation

Only after stable operation, evaluate whether dashboard, recording, perception,
or navigation merit separate containers. Do not split the hardware bus owner or
introduce cross-container control dependencies without a measurable benefit and
new safety validation.

## Conclusion and Issue #19 recommendation

Issue #19 asked whether HorseShitBot should use one container everywhere or
separate robot and training containers. The recommended decision is:

> Maintain separate Jetson robot-runtime and PowerAIBox ML environments, with
> an explicit bag/dataset/model handoff. Do not create one cross-platform
> all-in-one container.

This assessment resolves the architecture question but **does not complete the
container migration**. The repository still needs the implementation and
hardware-validation work listed above.

The issue owner may close Issue #19 after approving this architecture **only if
the issue's acceptance criterion is the requested research and recommendation**.
If Issue #19 is intended to track the actual migration implied by its title, it
should remain open (or be converted into an implementation epic with scoped
follow-up issues) until the Jetson and PowerAIBox environments are deployed and
validated.
