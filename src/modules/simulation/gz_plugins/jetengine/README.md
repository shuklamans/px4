# JetEngine Gazebo Plugin

A Gazebo (`gz-sim`) system plugin that simulates a jet/turbine engine. It
reads a throttle-to-thrust lookup table from a CSV file and applies the
interpolated thrust as a body-frame force on a specified link. Throttle
commands are received over `gz-transport` as `gz::msgs::Actuators`, using a
configurable actuator channel index.

## Files

| File | Purpose |
|---|---|
| `CMakeLists.txt` | Build definition for the `JetEnginePlugin` shared library |
| `JetEngineSystem.hpp` | Plugin class declaration (`jet_engine::JetEngineSystem`) |
| `JetEngineSystem.cpp` | Plugin implementation |

## How it works

1. **Configure** — On load, the plugin reads its SDF parameters, resolves the
   target link, loads the thrust curve from CSV, and subscribes to the
   actuator command topic.
2. **OnActuatorCmd** — Each incoming `Actuators` message is read at the
   configured `actuator_number` index, normalized against
   `max_actuator_value`, clamped to `[0.0, 1.0]`, and stored atomically as the
   current throttle.
3. **PreUpdate** — Every simulation step, the current throttle is
   interpolated against the thrust curve to get a thrust in Newtons. That
   thrust is published on `/model/<model_name>/thrust_applied` and applied as
   a world-frame wrench on the target link (the body-frame `direction`
   vector is rotated into world frame using the link's current orientation).

## CSV thrust curve format

```csv
throttle,thrust
0.0,0.0
1.0,2000.0
```

- A header row is optional — it's auto-detected and skipped if the first line
  contains `throttle`/`Throttle`/`thrust`/`Thrust`.
- Lines starting with `#` and blank lines are ignored.
- Rows are sorted ascending by throttle after loading.
- Throttle values outside the CSV's range are clamped to the nearest
  endpoint's thrust.

## SDF configuration

```xml
<plugin filename="libJetEnginePlugin.so" name="jet_engine::JetEngineSystem">
    <link_name>base_link</link_name>
    <actuator_number>0</actuator_number>
    <topic>/my_plane/command/motor_speed</topic>
    <thrust_csv>/path/to/engine_data.csv</thrust_csv>
    <direction>1 0 0</direction>          <!-- body-frame thrust direction -->
    <max_actuator_value>1000.0</max_actuator_value>
</plugin>
```

| Parameter | Required | Default | Description |
|---|---|---|---|
| `link_name` | Yes | — | Link the thrust force is applied to |
| `thrust_csv` | Yes | — | Path to the throttle→thrust CSV file |
| `actuator_number` | No | `0` | Index into the `Actuators` velocity array to read |
| `topic` | No | `/<model>/command/motor_speed` (matches gz_bridge's `GZMixingInterfaceESC`; note no `model/` segment, unlike servo topics) | Actuator command topic to subscribe to |
| `direction` | No | `1 0 0` | Body-frame unit vector thrust is applied along (auto-normalized) |
| `max_actuator_value` | No | `1.0` | Value the raw actuator command is divided by to normalize to `[0,1]` |

## Build

This plugin follows the standard PX4 `gz-sim` plugin pattern and expects to
be built as part of a CMake project that already provides the `gz-plugin`,
`gz-sim`, and `gz-transport` CMake config packages (e.g. inside
`px4_gz_plugins`). It installs to `lib/px4_gz_plugins`.

```bash
mkdir build && cd build
cmake ..
make
```

## Notes on current code

- `max_actuator_value_` default was changed from `1000.0` to `1.0` (the old
  value is left commented out in both files for reference). Double-check
  this matches your actuator message convention before using it — if your
  `Actuators` messages send raw values scaled to something other than
  `[0, 1]`, you'll want to set `max_actuator_value` explicitly in the SDF
  rather than relying on the default.
