# RT-Control composer

The package provides offline composition, nine installed Draft 7 schemas,
renderer API 1 validation, and frozen comparisons with the old entry points.
ROS 2 Humble and Python 3.10 are the supported runtime.

`compose()` accepts `robot_variant`, `machine_unit`, `physical_profile`,
`control_scope`, `runtime_dir`, `use_mock_hardware`, `jtc_only` and `sync_mode`.
It loads machine data, deployment and explicit owner policies through package
shares. It is pure: `Composed.files` holds every output as text, with paths that
point into `runtime_dir`. It writes nothing, accesses no device and runs no preflight.

## Deploy-time artifacts

The explicit command below is the only writer. Run it once per deployed
selection, and again after changing any installed configuration:

```bash
ros2 run integ_composer compose_artifact --output /abs/dir \
  --robot-variant Alfa_V3 --machine-unit Alfa_V3-01 \
  --physical-profile arms_only --control-scope arms_only --mock
```

The directory receives the composed files and `artifact.yaml` (selection and
the file list). The command stages beside the target and swaps by rename.
It refuses to replace a directory that is not an artifact.

Runtime launch entries take `generated_dir:=/abs/dir` (default from
`RT_CONTROL_GENERATED_DIR`) and call `load_artifact()`. It rejects a missing or
older-schema manifest, a different selection, and a missing or extra file,
then returns the composition exactly as written (runtime parameter keys and owner
preflight topology are stored in `artifact.yaml`). It does not recompose: after any
installed configuration change, regenerate the artifact. Each rejection prints the
exact regeneration command. Launch writes no configuration.

Per-start values are not stored. A `runtime` parameter source records
`Composed.runtime_parameters`; launch supplies values with node-scoped
`--ros-args -p <controller>:<parameter>:=<value>` arguments. Missing values reject.

`preflight(composed)` invokes each selected owner's preflight once per merged
hardware system. Mock returns without invoking an owner. The caller must run
real preflight before constructing any ROS Node. This API is not authorization
to access hardware.

## Rolling P1：一次生成四档

只在轨迹作用域（`advantech_full_trajectory`、`chassis_trajectory`）使用。构建并加载本分支的安装环境后，在独立的新目录生成四套制品，不触发启动、上电或使能：

```bash
out="$HOME/rolling-p1-speeds"
ros2 run integ_composer compose_artifact --output "$out" \
  --robot-variant Alfa_V3 --machine-unit Alfa_V3-Advantech-01 \
  --physical-profile advantech_full --control-scope advantech_full_trajectory \
  --speed-profile all --real
```

`all` 拒绝覆盖已有目录；等命令成功退出再使用产物。仅需一档时用 `--speed-profile 2`，产物直接写入 `--output`。`--mock` 只生成 Mock 配置。未选档的原命令继续使用基础策略，不添加档号；不能用无档号启动参数加载已选档的制品。

| 档号 | 平移和轮面 m/s | 角速度 rad/s | 平移和向心加速度 m/s² | 角加速度 rad/s² | 等效 jerk m/s³ | 舵速 °/s |
|---|---:|---:|---:|---:|---:|---:|
| 1 慢速 | 0.6 | 0.75 | 0.125 | 0.500 | 0.500 | 30 |
| 2 适中 | 0.8 | 1.00 | 0.222 | 0.667 | 1.185 | 40 |
| 3 中快 | 1.0 | 1.25 | 0.347 | 0.833 | 2.315 | 50 |
| 4 快速 | 1.2 | 1.50 | 0.500 | 1.000 | 4.000 | 60 |

使用同一档号选择制品和校验值。例如适中档，把下列两个参数**一起**交给原 `rt_control_start --scope advantech_full_trajectory` 入口，保留原有机型、台套、物理配置、硬件模式和现场前检。`speed_profile` 只核对制品，启动时不改参数。

```bash
gear=2
printf 'generated_dir:=%s/%s speed_profile:=%s\n' "$out" "$gear" "$gear"
```

老候选的 `electrical_control_start.sh` 固定读取原制品，不会自动选档。现场封装须检查并传递所选目录与档号，不能只改目录或直接覆盖 `controllers.yaml`。如有对时确认覆盖，必须在现场确认后从同一份输入重新生成四档。切档前须停稳、失能、按现场流程退出导航和原栈；按授权重新启动，导航重新获取匹配的会话、配置和 `limits_version` 并重新规划。不可热切换或直接重发另一档的旧轨迹。

四档均保留轮面加速度与 jerk 能力、独立制动参数、交接和停稳保护；更低的速度上限也参与停车可行性校验。档位是上限，不是导航目标速度。选档不确认时钟，也不是实机操作授权。

## Data and ownership

- Machine data has no code API dependency. Consumers read installed assets.
- `owner_refs[transport]` chooses the protocol package dynamically.
- The registry validates the shared request envelope and XML result projection.
- Protocol owners validate private module/calibration facts and render fragments.
- Enable batches and numerical policies come from their explicit owner files.
- Policy batches are flattened to ROS parameter names/sizes without changing order.
- Motion arrays retain policy order; the composer does not derive tolerances.
- The machine safety policy is returned unchanged in `Composed.safety_policy`.
  Migrated entries do not add new safety-policy parameters to old output files.

The manifest's optional `policy_refs` identify a package, file and schema.
Scope `render_mode` and `controller_order` identify the output view and explicit
activation order. Scope `policies` lists the selected policies explicitly;
`jtc_only_excluded` declares the JTC-only view; `controller_file` selects an
owner file as the complete controller output. Request `deployment` separates bus/host data from calibration.
Result `actuator_groups` and opaque `resource_claims` support cross-file binding
and duplicate-resource checks without inspecting protocol-private fields.

## Declarative controller parameters

Each `controllers.yaml` entry lists ordered `parameters` sources and selection
`tags`. The composer contains no controller-type branches. Source kinds:

| Kind | Result |
| --- | --- |
| `yaml` | Subtree of an owner YAML file at `path`; optional `overlay: {package, file, path}` shallow-merges a second mapping (overlay wins within this source only), optional `exclude: [key, ...]` removes unused keys from that source, then optional `joint_order: {policy, path}` selects a joint-keyed mapping in policy order, requiring every selected joint |
| `policy` | Selected policy value: `path`, `overlay`, `keys_from`, `transform` (`flatten`, `lengths`) |
| `controllers` | Names of selected controllers with a `tag`: `first`, `all` or `any` |
| `owner_parameters` | Renderer `controller_parameters[controller]` |
| `topics` | `interface_naming` templates formatted with renderer `controller_context` |
| `runtime` | Per-start value, supplied at launch |
| `interface` | Public name from `config/interface_naming.yaml` |
| `model_limits` | Per-joint robot-model limit (`lower`, `upper`, `velocity` from the URDF; `acceleration` from its joint limits file) in the order of a policy joint list |

A selected controller may declare `speed_profiles` with a package-relative `file` and an
explicit `parameters` allowlist. The table must contain just these rows, each with three
positive, strictly increasing float caps below the base parameter (profile 4). Selection
precedes hardware binding. A request without exactly one eligible controller is rejected.

`{mode}` and `{controller}` expand in paths. `when_policy` skips a source when
that policy is not selected. Policy checks `match: managed_joints`,
`match: actuator_groups` and `partition` keep the previous consistency rules.
Two sources for one parameter, an unselected policy, a missing path or a
source without exactly one kind reject composition. Adding a controller type
adds data only.

The composer binds controller hardware facts through
`scope.controller_parameter_bindings`. Each parameter selects a module and a
public `parameter_exports` key. Keyed exports follow the scope's explicit
`instance_order`; they never follow EtherCAT enumeration or calibration file
order. Missing keys, duplicate facts in a controller policy, unknown resources,
and real-path `TBD` values are rejected before output files are written.

Chassis joint/encoder names, installed module x/y coordinates (metres, in the
controller's chassis coordinate frame) and effective wheel radii come from the
machine/unit data. Controller policy retains control limits and thresholds.
Unknown geometry remains `TBD`, including on the mock path. Mock composition
alone does not qualify the draft controller for activation.

Head joint names and control GPIO name come from the head module and are bound
to all three controller configurations. The protocol still supports the existing
two-motor/one-control-GPIO system; this change does not widen its motor count.
Force topic naming consumes the public `controller_context` result, not an
owner-private module `spec`.

The shared definitions and their consumers are in
`integ_composer/renderer_contract.md`. Schema references stay inside the
installed store. No network resolver or source-tree fallback is provided.

## Validation and runtime admission

```bash
ros2 run integ_composer validate_config_files.py \
  --share-package hwcfg_machines --schema manifest.schema.json \
  machines/Example/manifest.yaml
```

Use `--schema-package` for an owner-private schema. The machine/policy YAML
boundary rejects duplicate/merge keys, anchors/aliases, multiple documents,
non-finite numbers and package-share escape. Observation archives cannot be
referenced as runtime inputs. Protocol profiles retain their owner loader,
including permitted non-finite PDO defaults. Model files retain their owner
loader, including permitted anchors and merge keys.

Shape validation does not certify a real device. `draft`, `verified: false`
and `TBD` remain representable. On migrated scopes, the protocol owner applies
old entry checks plus its required fields. Manifest readiness is enforced only
for a manifest-validation request or a profile marked ready. Inactive draft
modules are not passed to a protocol renderer.

## Equivalence and verification limits

The six old outputs in `test/golden/` come from a separate, pinned old checkout.
They include runtime profiles, robot description, controller parameters and
spawner order. The manifest records the source commit, each case's output file list and exact
renames; content changes show in the golden files themselves.
After freezing, implementation differences must be fixed in the implementation.

Canonical comparison permits XML canonicalization, YAML key sorting, the
runtime-directory placeholder, and complete-value/file renames in that map.
It does not remove fields, reorder elements/lists or normalize numeric values.
Real fixtures use isolated test calibration and do not certify production data.

The four runtime launch entries (including the independent JTC-only arm view)
now use the composer by default after the user's stop-point approval. The
`use_composer`, old `calibration_file` and old `head_can_config` switches are
removed. Machine/unit assets own runtime selection and calibration; the signal
gate retains its shutdown sequence and chooses only an entry point.

The old builders and their tests are retired after freezing all ten outputs.
Head protocol parameters are recorded as user-confirmed; the direction/model
zero and other missing hardware facts remain explicit. Real arm calibration
still rejects when unverified. Mock verification, CI and real hardware
validation remain separate in the domain records.
