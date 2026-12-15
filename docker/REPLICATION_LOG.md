---
venue: IROS
year: 2024
repo: google-deepmind__barkour_robot
url: https://github.com/google-deepmind/barkour_robot
commit: e7c0f6f
paper: The Design of the Barkour Benchmark for Robot Agility
languages: C++, C, Python (Bazel)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/Dockerfile.firmware, docker/run_firmware_tests.sh
base_image: ubuntu:22.04 (firmware image FROM osrr/google-deepmind__barkour_robot:demo)
gpu_required: "no"
data: none
demo: Bazel 7.1.2 build + unit tests of the host-side EtherCAT stack, then the motor-control example run 5 s at 1 kHz on the fake EtherCAT host (2 simulated drivers); optional second image builds the STM32H755 M4/M7 firmware and runs its host unit tests
run_command: docker build --progress=plain -t osrr/google-deepmind__barkour_robot:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/google-deepmind__barkour_robot:demo
result: partial
result_detail: "hardware-free only: ethercat_host 9/9 gtests pass, fake-host 1 kHz control loop 5 s on 2 simulated drivers with clean SIGINT shutdown and 0 cycle overruns; firmware m4/m7 ARM images built (m4.bin 228872 B, m7.bin 102500 B) and 17/17 host tests pass (10 on-target skipped); paper agility-course scores need the physical robot"
fixes: "no upstream fix needed; EtherLab stable-1.5 pinned to b46bf55 and configured with --disable-kernel only to generate config.h; bazelisk with USE_BAZEL_VERSION=7.1.2; demo stops the infinite 1 kHz loop with SIGINT (timeout -s INT, exit 124 accepted as clean when 'Disconnecting from EtherCAT' is logged)"
image_size: 945 MB (demo), 6.35 GB (firmware)
build_minutes: 5 (demo) + 11 (firmware)
work_minutes: 120
date: "2026-12-15"
---

## Summary

`barkour_robot` is the open-hardware release of the Google DeepMind Barkour vB quadruped that
accompanies the IROS 2024 paper on the Barkour agility benchmark: CAD links, PCBA design files,
cable drawings, BOM and assembly guides, plus two pieces of software: the host-side EtherCAT
motor-control library (`actuator/ethercat_host`, with a fake EtherCAT host) and the STM32H755
motor-driver firmware (`actuator/firmware`, Pigweed + FreeRTOS + SOES). Both were built with
Bazel 7.1.2 in Docker on CPU and all their host tests pass: 9/9 host-stack unit tests, the
documented `ethercat_example --fake_ethercat_host` 1 kHz control loop on 2 simulated drivers, and
17/17 firmware host tests (10 on-target tests skipped by Bazel), with the M4/M7 ARM firmware
images cross-compiled. The paper's own results (robot agility scores on the physical obstacle
course) need the robot hardware and are not reproducible here, and the benchmark course/scoring
code is in other repositories (brax, mujoco_menagerie). Hence `partial`.

## Repository

- Bazel workspaces: root `WORKSPACE` (bzlmod disabled in `.bazelrc`; Pigweed `c4cf469`, CIPD
  Fuchsia clang host toolchain, GNU Arm 10-2020-q4, FreeRTOS 10.5.1, SOES, STM32CubeH7, mbedtls,
  protobuf 24.4, nanopb) for the firmware; `actuator/MODULE.bazel` (bzlmod: abseil 20240116.1,
  googletest 1.14) for the host EtherCAT stack.
- `actuator/ethercat_host`: `EthercatHost` interface, `EtherlabEthercatHost` (needs an EtherLab
  `stable-1.5` checkout in `ethercat_host/etherlab`, configured once to generate `config.h`),
  `FakeEthercatHost`, CANopen/DS301/DS402 object dictionaries, DS402 state machine, 9 gtest
  targets, `ethercat_example` (configures drivers, 1 kHz loop holding joints and wiggling alias 1,
  clean shutdown on SIGINT).
- `actuator/firmware`: M4 (FOC current control, control modules, EtherCAT slave, bootloader) and
  M7 targets, 27 test targets (17 host, 10 on-target).
- No Dockerfile, no ROS, no neural networks; ~270 MB of hardware design files.

## Steps

1. Read README, `docs/motor_control.md`, `docs/firmware.md`, BUILD files. No data and no GPU needed.
2. `Dockerfile` (root): Ubuntu 22.04, build-essential/autotools, bazelisk v1.20.0 with
   `USE_BAZEL_VERSION=7.1.2`, non-root user `barkour`, `MAKEFLAGS=-j3`. Copies only `actuator/`
   (a `.dockerignore` excludes `.git`, `hardware/`, `docs/images`). Clones EtherLab
   (`gitlab.com/etherlab.org/ethercat`, `stable-1.5` pinned to `b46bf55`) into
   `actuator/ethercat_host/etherlab`, `./bootstrap && ./configure --disable-kernel
   --disable-8139too --enable-generic` (only `config.h` is needed, no kernel headers), then
   `bazel build/test --jobs=3 --cxxopt=-std=c++17 -c opt //ethercat_host:all` at build time.
   First build: OK (the build itself ~2 min, the apt download from a slow security mirror took
   longer); 9/9 tests passed.
3. `docker/run_demo.sh`: reruns the tests without cache and runs `ethercat_example
   --fake_ethercat_host --stderrthreshold=0` under `timeout -s INT ${DEMO_SECONDS:-5}`.
   Fixes in my own files: the first `COPY docker/ docker/` landed under the `actuator` WORKDIR
   (`run_demo.sh: No such file`), changed to an absolute destination; the first run reported FAIL
   because `timeout` exits 124 after delivering SIGINT even though the example shut down cleanly,
   so 124 is accepted when `Disconnecting from EtherCAT` is logged.
4. Firmware: first tried interactively in the demo image on a copy of the repo:
   `bazel test --jobs=3 //actuator/firmware/...` from the root workspace: all ~1 GB of external
   deps (Pigweed, CIPD clang, Arm GCC, STM32CubeH7 with submodules, ...) fetched without login;
   169 targets built including `m4`/`m7` ARM firmware (M7 link: FLASH 102500 B / 512 KB, RAM 29384
   B / 128 KB), 17 tests passed, 10 on-target tests skipped (27 min with cold downloads). Wrapped
   this as `docker/Dockerfile.firmware` (FROM the demo image, copies the root Bazel files, builds and
   tests at build time, ~11 min) + `docker/run_firmware_tests.sh`. The first version of that script
   listed the 165-byte Bazel symlinks instead of the binaries; it now resolves them with `stat -L`
   and requires all four m4/m7 `.elf`/`.bin` files to exist.
5. All containers ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`; Bazel `--jobs=3
   --local_test_jobs=3`, `MAKEFLAGS=-j3` (CPU only: GPU containers fail on this host right now, and
   none is needed).

## Result

Demo image (`docker run ... osrr/google-deepmind__barkour_robot:demo`, ~10 s):

```
//ethercat_host:canopen_test                    PASSED in 0.0s
... (9 targets)
Executed 9 out of 9 tests: 9 tests pass.
[demo] unit tests: 9 passed, 0 failed (bazel exit 0)
[demo] step 2: ethercat_example --fake_ethercat_host for 5 s
I1215 ethercat_example.cc:555] Found device on the bus: EthercatDeviceInfo[bus_position=0, station_alias=1, vendor_id=8665, product_code=105689, serial_number=37, name=device_0]
I1215 ethercat_example.cc:555] Found device on the bus: EthercatDeviceInfo[bus_position=1, station_alias=2, ...]
I1215 ethercat_example.cc:246] Rated torque (Nm): 18
I1215 ethercat_example.cc:273] Encoder resolution (ticks/rad): 10430.4
I1215 ethercat_example.cc:292] Gear ratio: 5
I1215 ethercat_example.cc:139] Enabling torque.
I1215 ethercat_example.cc:175] Motor 0: position 0, velocity 0, torque 0, torque_setpoint -4
I1215 ethercat_example.cc:175] Motor 1: position 0, velocity 0, torque 0, torque_setpoint -0
I1215 ethercat_example.cc:219] Received shutdown request
I1215 ethercat_example.cc:681] Disconnecting from EtherCAT
[demo] fake host: 2 motor drivers found, loop exit code 124, clean shutdown=1, motor status prints (5 Hz)=25, cycle-overrun warnings=0
[demo] RESULT: PASS
```

Firmware image (`docker run ... osrr/google-deepmind__barkour_robot:firmware`, ~1 min):

```
//actuator/firmware/barkour/common:foc_math_test                         PASSED in 0.0s
//actuator/firmware/barkour/common/motor_control_modules:current_control_module_test PASSED in 0.1s
//actuator/firmware/barkour/m4:ds402_state_machine_and_drive_test        PASSED in 0.0s
... (17 passed; 10 on-target tests such as realtime_foc_test, ecat_device_test SKIPPED)
Executed 17 out of 27 tests: 17 tests pass and 10 were skipped.
[firmware] firmware images:
  barkour/m4/m4.elf (9522012 bytes)
  barkour/m4/m4.bin (228872 bytes)
  barkour/m7/m7.elf (6459748 bytes)
  barkour/m7/m7.bin (102500 bytes)
[firmware] host tests: 17 passed, 0 failed, 10 skipped (on-target)
[firmware] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/google-deepmind__barkour_robot.git
cd google-deepmind__barkour_robot
# Host EtherCAT stack: unit tests + motor-control example on the fake EtherCAT host
docker build --progress=plain -t osrr/google-deepmind__barkour_robot:demo .
docker run --rm --cpus=3 osrr/google-deepmind__barkour_robot:demo      # DEMO_SECONDS=5
# Optional: motor-driver firmware build (M4/M7) + host unit tests (~1 GB downloads)
docker build --progress=plain -f docker/Dockerfile.firmware --build-arg BASE_IMAGE=osrr/google-deepmind__barkour_robot:demo -t osrr/google-deepmind__barkour_robot:firmware .
docker run --rm --cpus=3 osrr/google-deepmind__barkour_robot:firmware
```

On hosts whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`.

## Limitations / notes

- This is a hardware release; the paper (benchmark design: obstacle course, agility score, robot
  results) reports results measured on the physical robots. Nothing in this repo computes the
  benchmark score; the scoring script (`brax/experimental/barkour/score_barkour.py`) and the
  course/robot MuJoCo models live in brax and mujoco_menagerie and were not part of this
  replication. Policy training via MJX is out of scope (no NN training).
- The fake EtherCAT host only stores object-dictionary values; it does not simulate motor
  dynamics, so positions/velocities stay 0 while the example computes setpoints (motor 0 at the
  -4 Nm saturation of its wiggle/hold controller). Real EtherCAT (EtherLab kernel module, motor
  drivers) and flashing (J-Link/FoE) were not exercised; `etherlab_ethercat_host_test` only checks
  that `Connect()` returns NotFound without the kernel module.
- The 10 skipped firmware tests are on-target tests (need the STM32H755 board).
- The firmware build fetches the Pigweed CIPD clang and Arm GCC toolchains and STM32CubeH7 with
  submodules; all were available without login on 2026-12-15. EtherLab is pinned to the
  `stable-1.5` head of that date (`b46bf55`).
- `.dockerignore` (excludes `.git`, `hardware/`, `docs/images`) is an added root file.

## Reviewer note (2026-12-15)
Partial confirmed. This is mainly a hardware release. Its software built and its tests passed: the host EtherCAT library (9/9 gtests, plus a 1 kHz fake-host control loop) and the STM32 firmware (M4/M7 images, 17/17 host tests). No paper number was compared, because the agility-course scores need the physical robot, and the fake EtherCAT host simulates no motor dynamics.
