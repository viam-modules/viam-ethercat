# viam-ethercat

A SOEM-based EtherCAT master library and a Viam `rdk:component:motor` module for
CiA402 servo drives. The module runs a phase-locked 1 kHz real-time loop with
Distributed-Clocks (SYNC0) support and exposes the standard Viam motor API
(`go_to`, `go_for`, `set_rpm`, `stop`, …) in output revolutions.

Three motor models and a gantry model ship in one module:

| Model | Use for |
|---|---|
| `viam:ethercat:servo` | any conformant CiA402 EtherCAT servo drive |
| `viam:ethercat:a6-servo` | ANCTL A6-EC series drives (adds the A6's vendor fault-reset, sync-fault code, and position-stability move-completion, since the A6 ties statusword bit 10 high) |
| `viam:ethercat:yaskawa-servo` | Yaskawa Sigma-X (SGDXS) drives (pins the drive's user-unit ratios, defaults to `profile`, and can read the hardwired safety chain through `safety_inputs`; see [Yaskawa Sigma-X servo](#yaskawa-sigma-x-servo)) |
| `viam:ethercat:gantry` | one linear axis driven by one of the motors above (`rdk:component:gantry`) |

## Requirements

- Linux with a dedicated NIC wired to the EtherCAT segment.
- **Realtime scheduling.** The module needs SCHED_FIFO for its cycle thread and
  fails at load with an actionable error if the host does not allow it: run
  viam-server as root or grant it realtime permission (systemd
  `LimitRTPRIO=99`, or an `rtprio` entry in `/etc/security/limits.d`). A
  PREEMPT_RT kernel is strongly recommended. `CAP_NET_RAW` is required for the
  raw EtherCAT socket. To evaluate without realtime (development only), set
  `"require_realtime": false`.

### CPU isolation

SCHED_FIFO alone does not guarantee the cycle its CPU: on a shared CPU a burst of other work can
hold the thread off for several milliseconds. A drive that misses a few SYNC0-aligned cycles in a
row then raises a sync alarm and drops out of OP, which ends the run with a bus fault (Yaskawa
Sigma-X: alarm A.12 / `0x603F = 0x0A12`). The module logs these stalls as `RT cycle overrun`
(5 ms and longer). To give the cycle a CPU of its own:

1. Reserve a physical core (both hyperthreads) on the kernel command line, e.g. in
   `/etc/default/grub`, then `update-grub` and reboot:
   `isolcpus=managed_irq,domain,14-15 nohz_full=14-15 rcu_nocbs=14-15`.
   On hybrid Intel CPUs pick a performance core (`lscpu --extended`; the siblings are in
   `/sys/devices/system/cpu/cpuN/topology/thread_siblings_list`).
2. Set `"rt_cpu": 14` on the motor.
3. Move the EtherCAT NIC's interrupts to the sibling: write `15` to
   `/proc/irq/<n>/smp_affinity_list` for each IRQ in `grep <interface> /proc/interrupts`.
   This does not survive a reboot, so apply it from a boot-time unit.
4. Optionally run the reserved core at full clock (`performance` governor).

## Configuration and usage

Add a motor component with one of the models above.

### Attributes

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `interface` | string | **Required** | — | EtherCAT NIC name (e.g. `enp3s0`). |
| `max_rpm` | float | **Required** | — | Clamp on commanded speed. Like the rest of the motor API it is in output revolutions, so it equals the motor's nameplate speed only when `gear_ratio` is `1`. |
| `counts_per_rev` | float | **Required** | — | Encoder counts per motor revolution. |
| `motor_rated_current_amps` | float | **Required** | — | Nameplate rated current. |
| `slave` | int | Optional | `1` | 1-based position of the drive on the bus. |
| `control_mode` | string | Optional | `csp` (`profile` for `a6-servo` and `yaskawa-servo`) | `csp`: cyclic synchronous position, master-side trajectory, needs `use_distributed_clocks`. `profile`: PP for `go_to`/`go_for`, PV for `set_rpm`, the drive generates the trajectory. |
| `gear_ratio` | float | Optional | `1.0` | Motor revolutions per output revolution. |
| `position_tolerance_counts` | int | Optional | `counts_per_rev`/720 | "Reached/stopped" stability band. |
| `loop_rate_hz` | int | Optional | `1000` | Cycle rate (1..1000). |
| `use_distributed_clocks` | bool | Optional | `false` | DC/SYNC0 sync; required by DC-only drives. |
| `sync_cycle_granularity_ns` | int | Optional | `0` | The drive's SYNC0 cycle granularity; a bad `loop_rate_hz` is then rejected at config time. |
| `require_realtime` | bool | Optional | `true` | Hard-fail at load without SCHED_FIFO. |
| `rt_priority` | int | Optional | `80` | SCHED_FIFO priority (1..99). |
| `rt_cpu` | int | Optional | unpinned | CPU the cycle thread is pinned to. Use a CPU reserved with the `isolcpus` kernel parameter (see [CPU isolation](#cpu-isolation)); pinning to a shared CPU still lets other work preempt the cycle. The module refuses to start if the pin is refused. |
| `max_acceleration_rpm_per_s` | float | Optional | `max_rpm` per second | Ramp acceleration of the master-side trajectory in `csp`; ignored in `profile`. |
| `quick_stop_decel_rpm_per_s` | float | Optional | `0` (not configured) | Deceleration written to the drive's 0x6085: its quick stop, its E-stop input ramp, and the ramp the module uses when it shuts down or is reconfigured mid-move; in `profile` mode the drive must hold 0x605A = 2. Left at `0`, a shutdown mid-move removes drive power and the axis coasts. `stop()` does not use this ramp, see [Behavior notes](#behavior-notes). |
| `emergency_stop_fault_code` | string or int | Optional | none | 0x603F value the drive reports while its emergency-stop input is engaged (e.g. `"0xFF3A"`). While present, `status` reports `emergency_stop: true`, motion calls fail with "emergency stop engaged", and no automatic fault-reset edges are sent (the `fault_reset` do_command still works, for a drive that latches the stop). |
| `absolute_encoder` | object | Optional | none | Declares the drive object that says the encoder retains position, and the 0x603F codes that mean it lost it: `{"index": "0x2A9C", "sub": 4, "type": "u16", "equals": 2, "invalid_codes": ["0xFF3C", "0xFF3D", "0xFF0F"]}`. Read by the `is_abs_enc_valid` verb and by `homed`. |
| `homing` | object | Optional | none | Everything one homing run needs; without it `home` is refused. See [Homing](#homing). |

### Control mode

`control_mode` picks the CiA402 mode family and, with it, the driver-defined PDO map:

- `csp` (default): cyclic synchronous position. The driver runs a trapezoidal trajectory on the
  master and streams the target position every cycle; `max_acceleration_rpm_per_s` sets the ramp.
  Requires `use_distributed_clocks: true`.
- `profile`: profile position for `go_to`/`go_for` and profile velocity for `set_rpm`, switched at
  runtime; the drive generates the trajectory. Default for the `a6-servo` model.

The mode is selected on the drive by SDO at start. A drive that does not implement it fails to
start with an error naming the refused mode; the running mode is reported as `motion_mode` in the
`status` do_command. There is no PDO-map configuration: the driver defines one CiA402 map per
control mode.

### Generic CiA402 servo

```json
{
  "name": "servo",
  "api": "rdk:component:motor",
  "model": "viam:ethercat:servo",
  "attributes": {
    "interface": "enp3s0",
    "slave": 1,
    "max_rpm": 3000.0,
    "counts_per_rev": 8388608.0,
    "motor_rated_current_amps": 2.5,
    "gear_ratio": 1.0
  }
}
```

### ANCTL A6-EC servo

The A6 supports only DC sync (it refuses free-run) and accepts SYNC0 cycles in
250 µs multiples, so `use_distributed_clocks` and the granularity declaration
matter:

```json
{
  "name": "servo",
  "api": "rdk:component:motor",
  "model": "viam:ethercat:a6-servo",
  "attributes": {
    "interface": "enp3s0",
    "slave": 1,
    "max_rpm": 3000.0,
    "counts_per_rev": 131072.0,
    "motor_rated_current_amps": 2.5,
    "gear_ratio": 1.0,
    "use_distributed_clocks": true,
    "sync_cycle_granularity_ns": 250000,
    "loop_rate_hz": 1000
  }
}
```

### Yaskawa Sigma-X servo

`viam:ethercat:yaskawa-servo` takes the attributes above plus `safety_inputs`.

The drive scales every reference object through its user-unit ratios, and the model pins position
and velocity (2701h, 2702h) at 64/1. One count is therefore 64 encoder increments, so set
`counts_per_rev` to the encoder's increments per revolution divided by 64: `1048576` for a 26-bit
encoder, `262144` for a 24-bit one. A value copied from a drive with a different encoder gives a
scale error.

`safety_inputs` declares which bits of the drive's digital inputs (0x60FD) carry the hardwired
safety chain. Which pin lands on which bit, and which level means safe, is wiring, so both are
declared and never inferred:

```json
"safety_inputs": {
  "quick_stop": {"require_high_bits": [19]},
  "stop": {"require_low_bits": [20]}
}
```

| Name | Type | Inclusion | Description |
|------|------|-----------|-------------|
| `quick_stop` | object | Optional | While any `require_high_bits` bit reads 0 or any `require_low_bits` bit reads 1, the module holds CiA402 quick stop: the drive ramps at 0x6085 while it still has power. |
| `stop` | object | Optional | Same shape; while engaged the module holds CiA402 Shutdown, for a chain that has already removed torque. |

A tier that is not declared never engages. Without `safety_inputs` the module cannot tell a
safety-chain trip from any other reason the drive left Operation Enabled, and a move in flight
waits until the drive returns or `stop` is called.

### Homing

One `homing` object holds everything a run needs, so `home` takes no arguments and a dependent
component (the gantry) configures nothing about it:

```json
"homing": {
  "method": -1,
  "speed_rpm": 20,
  "acceleration_rpm_per_s": 100,
  "torque_object": {"index": "0x6072", "sub": 0, "type": "u16", "units_per_percent": 10},
  "torque_percent": 20,
  "timeout_s": 120
}
```

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `method` | int | **Required** | — | The 0x6098 homing method. CiA402 leaves the negative methods to the manufacturer, so they differ per drive and cannot be defaulted: the A6-EC homes into a hard stop with -1 (reverse) and -2 (forward), an Applied Motion M56S with -4 and -3. The drive is asked for it and the value is read back, so a method it does not support fails the `home` call before anything moves. |
| `speed_rpm` | float | **Required** | — | Approach speed, written to 0x6099:01. |
| `zero_speed_rpm` | float | Optional | `0` (the drive's own) | Index-pulse search speed, written to 0x6099:02. |
| `offset_counts` | int | Optional | `0` (the drive's own) | Home offset in counts, written to 0x607C. |
| `save_zero_after_home` | bool | Optional | `true` | Save the encoder zero the run found, so a drive with an absolute encoder keeps the reference across a restart. |
| `acceleration_rpm_per_s` | float | Optional | `0` (the drive's own) | Written to 0x609A. |
| `torque_object` | object | Optional | none | Drive object that bounds motor current during the run, and so sets the contact threshold for a hard-stop method: `{"index", "sub", "type", "units_per_percent"}`. The type and scale are the drive's own -- read the object first, a wrong width is refused. A limit-switch method (1, 2, 17, 18, …) needs none. |
| `torque_percent` | float | Optional | `0` (the drive's own) | Contact threshold in percent of rated current; needs `torque_object`. The object is saved before the run and written back after it, so a drive whose only torque limit is the global one is not left clamped. |
| `timeout_s` | float | Optional | `120` | The run fails if the drive has not attained home by then. |

`{"home": true}` blocks for the run and replies
`{"homed": true, "counts": 131749, "revolutions": 1.005}`, or `{"homed": false, "error": "..."}`
when the drive reports a homing error or the run times out. `counts` is the actual position at the
cycle the drive attained home -- the axis reference, with whatever back-off the method performed
already in it, so nothing downstream has to model the back-off. `status` carries `homed`,
`homed_by`, `homing`, the same `home_counts`/`home_revolutions`, and after a failure `homing_error`.

`homed` is true once a run has succeeded, or when the `absolute_encoder` object says the drive kept
its reference across the restart (`homed_by` says which). The encoder-mode read is cached until the
bus drops, since a drive that lost control power may have lost a battery-backed count with it.

### Behavior notes

- `stop()` is a CiA402 Halt: the motor ramps to standstill and **holds position
  energized**. Use the `disable` do_command to de-energize (coast). In `profile` mode the ramp is
  the drive's own halt ramp (0x605D selects it, normally the profile deceleration 0x6084), which
  the module does not write; in `csp` it is the master-side ramp at `max_acceleration_rpm_per_s`.
  `stop()` returns once the halt is commanded, not once the axis is at rest.
- In `profile` mode a move is complete when the drive reports target reached (statusword bit 10).
  The window behind that bit is the drive's 0x6067 and 0x6068, which the module does not write.
- Cancelling a `go_to` or `go_for` call from the client (or dropping the connection) stops the axis
  the way `stop()` does, and the call returns its cancellation error only once the axis is at rest
  -- or, after 10 s, an error saying it may still be moving. A `go_to` or `go_for` on a drive that
  is not energized fails at once. The gantry's `move_to_position` turns a
  cancel into the motor's `stop` and waits for rest the same way. A `home` call, on the motor or the
  gantry, is still not cancellable from the client: cancelling it leaves the run going, and only a
  `stop()` ends it.
- A drive fault is recovered the standard CiA402 way: the module presents fault-reset edges
  (controlword bit 7) every `fault_reset_window_cycles` until the drive leaves Fault, then re-enables.
  `last_error` names the fault code meanwhile; the `fault_reset` do_command requests an edge at once.
- On bus loss (cable pull, NIC down) the module stays alive: reads return
  fail-safe values, motion calls return a clear error, and the next motion call
  after the link returns rebuilds the connection automatically.
- Log verbosity follows the component's log level in the machine config
  (`"log_configuration": {"level": "debug"}` on the motor). `debug` traces every SDO (object,
  payload, decoded abort) and AL state request during bring-up; `info` prints one line per
  bring-up phase and one per fault-code change.
- `{"is_abs_enc_valid": true}` answers whether the drive's absolute encoder is set to retain position
  and still holds it: `{"valid": true, "configured": true, "mode": 2, "fault_code": "0x0000", "warning": false}`, or
  `valid: false` with a `reason`. Needs the `absolute_encoder` attribute; without it the answer is
  false with that as the reason. The codes it treats as a lost reference are warnings on some drives,
  so they never raise the fault bit and are read from the live 0x603F instead.
- Raw SDO access for commissioning: `{"sdo_read": {"index": "0x6085", "sub": 0, "type": "u32"}}`,
  `{"sdo_write": {"index": "0x2A9C", "sub": 4, "type": "u16", "value": 2}}`. **Reads** reach any
  object, so a drive-side setting this module does not model can be inspected; **writes** are limited
  to manufacturer-specific objects (0x2000-0x5FFF) and 0x1010 (store parameters), since the driver
  owns the standard objects. Types `u8 i8 u16 i16 u32 i32 string bytes`; values are numbers or
  `"0x.."` / hex-byte strings. A drive refusal returns
  `{"ok": false, "abort_code": "0x06090030", "error": "..."}`; writes are refused while the motor moves.
- `do_command` verbs: `status`, `fault_reset`, `enable`, `disable`, `home`, `is_abs_enc_valid`,
  `get_motor_voltage`, `get_motor_current_actual_value`,
  `get_motor_drive_modes`.

## Single-axis gantry

`viam:ethercat:gantry` turns one of the motors above into a linear axis: it owns the travel
length, the millimetre scale and the bound that keeps a move inside the axis, and drives the
motor through the standard motor API. It depends on the motor component and never opens the bus
itself. It refuses to build if its dependency is not a `viam:ethercat` servo, since it needs this
module's homing contract.

Homing belongs to the motor: the axis asks for it and keeps the answer. The position the drive
ended the run at is 0 mm, whatever back-off the homing method performed, so there is nothing to
subtract from `length_mm` and nothing about homing to configure here. `get_position` and
`move_to_position` are refused until the motor reports `homed` -- which is also true when its
absolute encoder kept the reference across a restart, in which case 0 mm is the drive's retained
zero and no run is needed.

### Attributes

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `motor` | string | **Required** | — | Name of the axis motor (also list it in `depends_on`). |
| `length_mm` | float | **Required** | — | Travel length of the axis, measured from the home reference. |
| `mm_per_rev` | float | **Required** | — | Linear travel per revolution of the motor component, which counts output revolutions: per motor shaft revolution only when the motor's `gear_ratio` is `1`. |
| `gantry_mm_per_sec` | float | Optional | `0` | Default speed when a move does not give one. |
| `travel_direction` | string | Optional | `positive` | Which way motor revolutions run as the axis travels away from its home end. Set it to `negative` when homing moves the motor in the positive direction. |
| `kinematics_file` | string | Optional | — | Path to an SVA kinematics JSON file on the machine, served to the frame system as is. |

```json
{
  "name": "x-axis",
  "api": "rdk:component:gantry",
  "model": "viam:ethercat:gantry",
  "attributes": {
    "motor": "x-motor",
    "length_mm": 500,
    "mm_per_rev": 40,
    "gantry_mm_per_sec": 50,
    "travel_direction": "positive",
    "kinematics_file": "/etc/viam/x-axis.json"
  },
  "depends_on": ["x-motor"]
}
```

### Kinematics

Without `kinematics_file` the frame system sees the axis as a fixed frame: nothing attached to
it moves with the carriage, and motion planning cannot drive it. Point it at a
[Viam SVA kinematics file](https://docs.viam.com/operate/reference/kinematic-chain-config/)
with one prismatic joint; the module serves the file unchanged and the RDK builds the model.
The file must exist when the component is configured, and its joint must match the axis: `min`
of `0` and `max` equal to `length_mm`, since the gantry's millimetre position is the joint value,
and `axis` set to the real travel direction, which is described nowhere else. The module does
not check the file against `length_mm`.

```json
{
  "name": "x-axis",
  "kinematic_param_type": "SVA",
  "links": [
    { "id": "base", "parent": "world", "translation": { "x": 0, "y": 0, "z": 0 } },
    { "id": "carriage", "parent": "x-axis_joint", "translation": { "x": 0, "y": 0, "z": 0 },
      "geometry": { "x": 25, "y": 25, "z": 10, "translation": { "x": 0, "y": 0, "z": 10 } } }
  ],
  "joints": [
    { "id": "x-axis_joint", "type": "prismatic", "parent": "base", "axis": { "x": 1, "y": 0, "z": 0 }, "min": 0, "max": 500 }
  ]
}
```

## Third-party code

The CSP trajectory generator is built on a vendored, lightly modified copy of WPILib's
`TrapezoidProfile` (BSD 3-Clause), kept apart from project code in `src/third_party/wpilib/`
with its own license file. See `THIRD_PARTY_NOTICES.md` for that and for the build-time
dependencies (SOEM, Viam C++ SDK).

## Building

Local development build (CMake + FetchContent, clang or gcc ≥ 13):

```sh
make build          # library + module
make test           # offline test suites
```

Release packaging (Conan, linux/amd64 — what CI ships):

```sh
./bin/setup.sh      # one-time: exports the C++ SDK recipe, adds the viamconan remote
./bin/build.sh      # produces module.tar.gz
```

If you have not used conan before, create a default profile with `conan profile detect` first.

`bin/setup.sh` exports the Viam C++ SDK recipe into your conan cache (the SDK is not on conancenter) and adds the `viamconan` remote to your conan configuration. That remote hosts prebuilt binaries of the SDK and its heavy dependencies (gRPC, Protobuf, Boost, Abseil, OpenSSL), so `bin/build.sh` downloads them instead of compiling them, and finishes in a few minutes. Any dependency without a matching prebuilt binary is compiled from source. To skip the remote and build everything from conancenter sources (about an hour the first time), run `VIAM_CONAN_NO_REMOTE=1 ./bin/setup.sh` instead.

`bin/build.sh` only runs on Linux and uses `etc/conan/linux.profile` (gcc 13). The prebuilt binaries are built with gcc 13 on Ubuntu Noble, so to match CI, build inside the C++ SDK's conan image:

```sh
docker run --rm -it --platform linux/amd64 --volume .:/src -w /src ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:noble-2026-11.02 bash -c "./bin/setup.sh && ./bin/build.sh"
```

Prebuilt binaries are only used when the dependency versions exactly match the ones the SDK release was built with; `conan.lock` pins those versions. When bumping `viam-cpp-sdk` in `conanfile.py`, regenerate it inside that image, starting from the `conan.lock` attached to the SDK release on GitHub:

```sh
gh release download releases/v<version> -R viamrobotics/viam-cpp-sdk -p conan.lock -O sdk.lock
conan lock create . <the profile and settings from bin/build.sh> --lockfile=sdk.lock --lockfile-partial --lockfile-out=conan.lock
```

Also update `etc/conan/linux.profile` if the SDK changed the toolchain it publishes with.
