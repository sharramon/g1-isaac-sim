# Sensor Class Refactor

Decision record and progress log for restructuring the sensor classes in `Scripts/Sensors/`. Update the status table and decision log as each part is done or decided.

## Status

| Phase | Goal | Status |
|---|---|---|
| 0 | Baseline tests pass before any change | Done 2026-11-19: lifecycle 7/7, g1_sensors 12/12 |
| 1 | Move shared glue into `SensorBase` and give it render-product creation (old 1 + 1b, one ordered plan, no bridge) | Done 2026-11-22: all three children converted; lifecycle 7/7, g1_sensors 12/12, ros2 8/8. Annotator names and lidar `render_vars` match the old readers (checked by eye). Leftover: guide comments (`# was start(...)`, `# prepare_outputs dropped`) in the D435 and lidar files. Guide: [phase1_code_changes.html](temp_diagrams/phase1_code_changes.html) |
| 1c | Products-only start mode for ROS (no annotators) | Not started; changes the manager-facing files on purpose |
| 2 | Children supply annotator names; readers stop knowing sensor kinds | Merged into Phase 1 (2026-11-21) |
| 3 | `read()` returns timestamped `Sample` objects | Not started |

## Decision

Adopted 2026-11-19: keep the `Sensor` Protocol, add one thin `SensorBase` class, and keep the readers as a separate object that each sensor holds (composition).

Reasons:

- `__init__`, `products`, `validate`, `read`, and `close` are identical in all three sensor classes; only `start()` differs.
- `sensor_readers.py` hardcodes the annotator for each sensor kind, plus a lidar-only special case. That knowledge belongs to each sensor.
- A future IMU has no render product. With composed readers it can swap in different readers instead of overriding base methods.
- One level of inheritance with hooks is easy to follow. Deep chains or mixins are not.

Alternatives considered: Protocol only (today; causes copy-paste) and a pure base class (forces the IMU to fight a render-product base).

## Roles in plain English

- **Base (`SensorBase`)**: runs the same steps in order for every sensor (check, set up, read, shut down), and turns each camera on (creates and destroys its render product).
- **Child (`RgbDepthSensor`, `StereoRgbSensor`, `RotaryLidarSensor`)**: places the sensor in the scene once, and names the annotator for each output (`annotator_name()`).
- **Readers (`SensorReaders`, later possibly `RenderReaders`)**: the live part. Plugs a CPU annotator into each existing render product, pulls data every frame, and unplugs on close. Never creates render products.

## Target structure

```python
class SensorBase:
    READERS = SensorReaders          # a child may swap this

    def __init__(self, settings): ...    # self.products = {} (plain attribute, owned here)
    def validate(self, stage, robot): ...
    def start(self, stage, robot, *, attach_readers=True): ...   # author_prims, create_products, attach annotators
    def read(self): ...
    def close(self): ...                 # readers first, then destroy products

    def author_prims(self, stage): ...   # hook: what to put in the scene
    def create_products(self): ...       # default: one render product per output; an IMU overrides to do nothing
    def product_options(self, output): ...  # hook: extra render_product options; default {}, lidar overrides
    def annotator_name(self, output): ...   # hook, no default: which annotator reads this output


@dataclass(frozen=True)
class Sample:                            # phase 3
    time: float
    data: object
```

## Plan

### Phase 1: SensorBase owns the render products

Step-by-step guide: [phase1_code_changes.html](temp_diagrams/phase1_code_changes.html). Background: [render_product_coupling.html](temp_diagrams/render_product_coupling.html).

1. Readers: rename `attach` to `attach_annotators(products, annotator_names)`, delete all render-product code and the hardcoded `annotator_names` table. Tests go red on purpose: lifecycle 5/7 and g1_sensors 1/12 fail with `AttributeError: ... no attribute 'attach'`; ros2 stays 8/8.
2. Base: replace the `products` property with an attribute; add `create_products()`, `product_options()`, `annotator_name()`, and the new `start()` and `close()`. Copy the product code from `git show eee2f3d:Scripts/Sensors/sensor_readers.py` (the version before this phase).
3. Convert `RgbDepthSensor` (rename `start` to `author_prims`, delete the shared methods, add `annotator_name()`). Review by reading, because tests are still red.
4. Convert `StereoRgbSensor`, then `RotaryLidarSensor` (both add `annotator_name()`; the lidar also overrides `product_options()`). All tests green again: the full plan was run on a copy 2026-11-21, 7/7, 12/12, 8/8. No test checks the annotator names or `render_vars`; compare them with the original by eye.

### Phase 1c: products-only mode for ROS

Let ROS start sensors with render products but no annotators. This changes `sensor.py`, `sensor_manager.py`, `g1_sensors.py`, and `g1_ros2.py` on purpose. See the open question on the `attach_readers` boolean.

### Phase 2: reader specs

Merged into Phase 1 on 2026-11-21: each child's `annotator_name(output)` replaced the planned `reader_specs()` and `ReaderSpec`.

### Phase 3: timestamps

1. Add `Sample`; make `read()` return `{name: Sample}`.
2. Decide where simulation time comes from.
3. `tests/check_sensor_lifecycle.py:131` will fail on purpose; update it.

## Test commands

Run from this workspace:

```bash
cd ~/g1-isaac-sim
E=~/miniforge3/envs/unitree_sim_env
export LD_LIBRARY_PATH=$E/lib/python3.11/site-packages/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:$E/lib
$E/bin/python tests/check_sensor_lifecycle.py
$E/bin/python tests/check_g1_sensors.py
$E/bin/python tests/check_g1_sensor_ros2.py
```

These paths are specific to this machine.

## Files that should not change

`sensor.py`, `sensor_manager.py` (including `SENSOR_TYPES`), `sensor_usd.py`, `g1_sensors.py`, `g1_ros2.py`, and everything in `tests/`. Editing one of them means the refactor has drifted. Phase 1c changes the first five on purpose.

## Open questions

- Should the lidar's `product_options()` (or another hook) carry the render-product resolution, replacing the fixed `(128, 128)` in `sensor_config.py:206`?
- Rename `SensorReaders` to `RenderReaders` now, or only when a second readers type exists?
- Phase 3: where should the simulation time come from?
- Phase 1c: what replaces the `attach_readers` boolean once there are three modes (prims only, products, products and annotators)?
- Should `prepare_outputs` stop hardcoding a USD schema per sensor kind (`sensor_usd.py:43-48`), with each child declaring its own?

Other review findings, not part of this refactor: camera `output_rate_hz` is unused, the cleanup machinery is heavy, `sensor_config.py:193` is a dead check, the ROS TF tree is flat, and there is no IMU.

## Decision log

| Date | Decision | Reason |
|---|---|---|
| 2026-11-19 | Adopt Protocol + thin `SensorBase` + composed readers | Removes copy-paste; keeps readers independent of sensor kinds; leaves room for an IMU |
| 2026-11-19 | Keep the `Sensor` Protocol and `SensorManager` unchanged | The manager's contract already fits; limits the refactor's scope |
| 2026-11-19 | Do the work in three phases, testing after each | One idea per change makes failures easy to trace |
| 2026-11-19 | Keep timestamps (`Sample`) as a separate phase 3 | It changes the `read()` return type and breaks a test on purpose |
| 2026-11-19 | Fix the products/annotators coupling (Phase 1b) before converting the children | User's choice: settle the base and readers logic first |
| 2026-11-19 | Keep `products` as a property | Superseded 2026-11-20 (below) |
| 2026-11-20 | `SensorBase` creates and destroys render products; readers only attach annotators | Turning the camera on is part of being a render sensor; readers get one job; ROS gets products without touching readers |
| 2026-11-20 | Product creation is a default method in the base with one `product_options()` hook, not an abstract method | All render sensors switch on the same way; only the options differ. Abstract would copy the same lines into every child. An IMU overrides `create_products()` to do nothing |
| 2026-11-20 | `products` becomes a plain attribute on `SensorBase` | The base owns it now, so there is nothing to forward; the `Sensor` Protocol still matches |
| 2026-11-20 | Merge old Phase 1 and 1b into one ordered plan | One idea: the base owns render products |
| 2026-11-21 | No temporary bridge in `SensorReaders`; accept red tests until all three children are converted | User's choice: less throwaway code; the expected failures are known and listed |
| 2026-11-21 | Each child names its annotator through `annotator_name(output)`; delete the hardcoded table in the readers now, not in Phase 2 | User's choice: fix it in the same pass. The readers then know nothing about sensor kinds |
| 2026-11-21 | No `ReaderSpec` class; the hook returns a plain string | One field doesn't need a class. Add one when a second field (for example a device) appears |
| 2026-11-21 | Keep classes per sensor type (base → type); a new camera of an existing type is new settings, not a new class | Cameras mostly differ in numbers, which belong in settings. A device class per camera would copy `author_prims`. See section 4 of the architecture page |
| 2026-11-21 | Device-specific behaviour that changes data after capture (noise, dropout, delay) is a composed object the sensor holds and runs in `read()`; a one-off change to one device's scene setup is a thin subclass overriding one hook | Composition lets one noise model serve any camera and be tested without Isaac Sim; deep inheritance multiplies classes (device × behaviour). Build none of it until a real case appears, after Phase 3 |

## Related diagrams

Main diagram of the decided structure (update it if a decision changes):

- [architecture/sensor_target_structure.html](architecture/sensor_target_structure.html): roles timeline, class diagram, call sequence, skeleton, and where today's code moves, and where new cameras and behaviours go

Explainer pages in `docs/temp_diagrams/` (temporary background):

- [phase1_code_changes.html](temp_diagrams/phase1_code_changes.html): line-by-line guide for Phase 1 (what to move, delete, change)
- [base_class_vs_composition.html](temp_diagrams/base_class_vs_composition.html): the three options and why this one was chosen
- [sensor_code_review.html](temp_diagrams/sensor_code_review.html): strengths and weaknesses of the current code
- [sensor_class_flow.html](temp_diagrams/sensor_class_flow.html): how the JSON becomes sensor objects
- [sensor_pipeline_goal.html](temp_diagrams/sensor_pipeline_goal.html): where the sensors feed SLAM, fusion, and the Quest 3
