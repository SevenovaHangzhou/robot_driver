# robot_driver Agent 契约

本仓库是半人形拆码垛机器人的 **RT-Control 实时控制域**。开工前只需读两份文件：本文件和
[`ARCHITECTURE.md`](ARCHITECTURE.md)。架构、分层、编码与测试以 `ARCHITECTURE.md` 为准；
本文件管安全底线、授权和交付。两者冲突时，架构问题以 `ARCHITECTURE.md` 为准，安全与授权问题以本文件为准。

按需查阅：流程（分支、提交、PR、Issue、评审）见 [`.github/CONTRIBUTING.md`](.github/CONTRIBUTING.md)；
各类改动的验证命令见 [`tools/README.md`](tools/README.md)；容器、宿主与发布见
[`docker/README.md`](docker/README.md)、[`hostsetup/README.md`](hostsetup/README.md)。

## 1. 域边界

- RT-Control 只负责硬件适配、轨迹/速度/IO 执行、生命周期、故障处理和状态反馈。任务编排、感知、
  Nav2、MoveIt2、Gateway 属于外部域，本仓库不得实现或直接引用其内部库。
- 外部业务命令必须按公共契约经责任域到达 RT-Control，不得新增外部域直控硬件的旁路。实时控制环不得跨容器。
- 公共接口的权威源是独立 `robot_interfaces` 仓库，本仓库以 `deps.repos` 固定完整 SHA 导入，
  `src/interfaces/source-lock.yaml` 必须一致；禁止在本仓库复制或修改公共 schema。新跨域命令先改公共契约
  （调用方向、超时、取消、幂等、错误语义），再更新 pin。`rt_control_interfaces` 只供本域使用。
- 上述固定 SHA 用于正式版本、CI 和回退。现场联调和日常开发可以直接用共用工作树中的 `robot_interfaces` 与
  `robot_description` 源码（可含未提交改动）增量构建，不要求先更新 pin。用法见 [`tools/README.md`](tools/README.md)；
  须记录实际使用的提交和改动，不得把这类构建当作正式版本。合入 `main` 前仍按上述规则更新 pin。
- Robot Model 的权威源是独立 `robot_description` 仓库；`src/description/robot_description` 是构建副本，
  不得形成独立模型分支。link/joint 名称、TF、轴向、零位、限位、mesh 尺寸变更是破坏性公共变更。
- 删除、重命名或改变公共字段类型、单位、坐标系、终态与错误语义均为破坏性变更；没有消费者迁移和原子发布方案不得合并。

## 2. 事实与裁决

- 不得猜测硬件 ID、对象字典、单位/比例/方向、CPU 拓扑、标定、运动/安全阈值或现场路径。
  缺少权威事实时写 `TBD`，只阻塞受影响范围。
- `domains/rt_control/BLOCKED-questions.md` 记录阻塞问题和用户裁决，**写入前必须经用户确认**（格式见该文件）。
  其中已裁决项是本域权威约束；新需求与既有裁决冲突时停止相关实现并请求裁决，不得静默覆盖。
  2026-10-29 前的旧条目已清除，追溯旧裁决查 git 历史。

## 3. 实时与安全底线

- 1 kHz 及其他实时路径禁止无界循环、阻塞 IO、文件/网络访问、动态参数查询、日志刷屏，以及每周期不受控的
  内存分配、锁竞争或容器增长。非实时回调与实时更新之间用预分配、有界的通信方式。
- 以下裁决不得被变相恢复：
  - 不新增独立 `rt_watchdog` 包；
  - 不恢复 motion/autonomy 心跳、原始 CAN 旁路监听器或另一套独立总线超时判定；
  - 不做 CANopen 节点的自动局部 NMT 恢复，故障恢复走完整 rt-control 重启；
  - 不为 CPU 绑核、总线设备、对象字典或安全阈值提供猜测性默认值。
- 软件诊断不得代替急停、安全继电器、STO、驱动器保护和机械限位。
- 现场操作按第 5–6 节授权和分级。同一设备同一时刻只有一个执行者（操作台或 Agent），现场人员始终保有急停和接管权。
- 执行器相关变更必须检查 configure/activate/deactivate/cleanup/error、信号退出、通信中断和部分设备未就绪，
  最终状态必须可解释且保守。

## 4. 上游与补丁

- 上游源码只通过 `deps.repos` 的完整 commit SHA 锁定，禁止把上游仓库复制进本仓库。
- `patches/` 下每个补丁只解决一个问题，保持最小差异，能对冻结提交 `git apply --check`。
  不得借补丁重写 CiA 402、controller_manager 或 ros2_control 的通用行为。
- 更新上游 SHA 时重新验证全部相关补丁、构建和行为。不得直接编辑构建目录里的上游或生成文件。

## 5. 硬件与宿主授权

**普通只读诊断默认允许自主执行。** 任务目标明确且用户未限制访问时，Agent 可用已有普通权限登录目标工控机，
查看已发布的 ROS 话题（如 `/plc/io_state`）、网页后端状态、运行配置和已有日志（含重启前后），
无需另行请示或交接控制权。只读取任务所需信息，避免干扰实时运行，回报时隐去凭据。

**任务范围内的维护无需逐项请示。** 目标和影响明确时，可按需重启服务、修改配置、使用已有权限提权、
直接访问 PLC 或总线、读写 SDO。只读排查不包含写入、重启或改配置。按实际效果判断：若会触发下列受限动作，
仍须单独授权；影响不明时暂停该项并核实。

**受限现场操作**：写 IO、操作泵阀、上电、复位、使能、失能、运动、启停控制栈或总线、启动生产容器、
运行 `hostsetup` 及上述维护范围以外的宿主变更，均须用户针对本次目标和具体动作逐项明确授权。
例如，重启网页后端无需另行请示；重启会重新拉起控制栈的服务、通过 SDO 复位驱动器仍须单独授权。
急停可用不等于授权。

现场人员可指定 Agent 执行已授权的动作。执行前说明目标、动作和运动风险，确认执行权已交接、
本级前提满足。T3/T4 须现场人员在场监护、确认急停可用并亲自完成规定的人工确认；Agent 不代填、不绕过。
授权撤回、人员接管、监护或通信中断、结果异常或状态不明时，Agent 中止后续操作，由现场人员按预案接管。
停止发指令不代表设备已停稳。不得自动重试或恢复；再次执行须重新核实现场条件并取得授权。

生产容器必须以安装后的 `rt_control_start` 作为 PID 1；Compose 一律通过
`tools/rt_control_compose.sh` 调用，`RT_CONTROL_CPUSET` 与 `RT_CONTROL_START_CPUSET` 必须来自目标机验证，
不设仓库默认值。不得扩大 `privileged`、device、capability、网络暴露、宿主写权限或 Docker socket。

## 6. 验证分级

验证分 T0–T4 五级，定义（含每级允许的写动作）以
[`domains/rt_control/testing/README.md`](domains/rt_control/testing/README.md) 为准；开发记录与发布用例同用这一套（用户 2026-11-07）：

| 级 | 内容 |
| --- | --- |
| T0 | 静态：配置/schema 校验、门禁、构建、包测试；Docker/Compose 变更或人工封装/发布时含容器配置、镜像构建与无硬件启动 |
| T1 | `use_mock_hardware:=true` 的加载、生命周期和停机 |
| T2 | 实机只读：断动力或不使能的现场通信、总线观测、诊断快照 |
| T3 | 实机生命周期：启动、复位、使能、失能、停机，不产生运动 |
| T4 | 实机功能运动；须有急停、隔离区、限速、监护人和回退方案 |

验证按级升级，前一级失败不得进入后一级；每级结论只能写成该级。完整生产验收按发布门禁执行（同一 README）。
编译、mock、仿真和离线校验不得写成"实机验证通过"。

离线构建或测试失败时，可在已有授权内定位原因。对本次改动引入的问题或任务明确要求修复的问题，
若不触发第 8 节其他暂停条件，可在任务范围内自主修复，重跑原失败项及受影响的检查。记录失败原因、
修复和复验结果；不得削弱断言、跳过门禁或降低验收标准。此规则不授权任何现场操作或重试。

## 7. 提交与交付

**正式开发默认交付到 PR。** 用户直接委托实现、修复或重构，与指派 Issue 同样属于下文的“明确要求”。
咨询、讨论、审查或只读排查不构成开发委托；用户指定的“只改本地”“不要推送”等限制优先。

Agent 复用或创建并互链 Linear 和 GitHub Issue，在独立工作树实施、验证（可含与硬件隔离的 Mock），
提交、推送、开 PR、回填链接并跟进 CI 至可评审，无需逐步确认。

本次改动引入或任务明确要求修复的离线构建、测试和 CI 失败，可在任务范围内自主修复、复验并记录结果，不得削弱门禁。
第 8 节的失败暂停条件仅适用于实机验证失败、超出上述范围或无法修复、复验的情况。其他暂停条件仍然适用。

- 每次提交前：`git status --short --branch`、`git diff --check`、逐行审查 `git diff` 与 `git diff --cached`
  （含 `??` 未跟踪文件），再跑 `tools/quality_gate.sh`（含 `arch_check`）和 [`tools/README.md`](tools/README.md)
  中对应改动类型的命令；结构变更另附 `tools/arch_check.py compose --against origin/main` 的结果（`ARCHITECTURE.md` §7）。
- 每个交付任务（含架构规范及门禁工具）均须互链 Linear 和 GitHub Issue。分支名不含 Linear ID；
  commit 和 PR 写 Linear ID，PR 用 `Closes #<GitHub Issue>` 关闭对应任务（[协作指南](.github/CONTRIBUTING.md) §2、§6）。
- 提交、推送、开 PR 只在用户明确要求时执行。在任务系统里把 Issue 派给某个 agent，即视为授权它在自己的分支上
  提交、推送并开 PR。开发授权不含合并、打 tag、上传发布物、部署或第 5 节的受限现场操作。
- 合并由人完成；用户针对某个 PR 明确要求合并时，Agent 可在 CI 每个 workflow 的最新一次运行通过、本地
  `tools/quality_gate.sh` 通过后执行 squash 合并（用户 2026-11-07）。`safety_policy.yaml` 的改动仍须人工 approve。
- 禁止：直接推 `main`、`--no-verify`、force push、改写共享历史、擅自 amend 他人提交、把无关任务塞进一个提交；
  提交密钥、凭据、构建产物、日志、`__pycache__`、未解释的大文件；用 `git checkout --`、`git reset --hard`
  或清理工作树处理用户已有改动。
- 行为变更或硬件事实变更合并时，在 `domains/rt_control/docs/areas/<area>/records/` 新增一条记录
  （格式见该目录 `TEMPLATE.md`），实机验证还要在 `domains/rt_control/PROGRESS.md` 追加一行。纯结构/文档变更不记。
- 推送后报告远端分支、提交 SHA、实际验证和未验证项。PR 描述按 `.github/pull_request_template.md` 填写。

## 8. 必须暂停并请求裁决

以下情形只暂停受影响的工作，说明阻塞原因、已有证据和所需裁决：

- 新需求与本文件、`ARCHITECTURE.md`、冻结接口或已裁决问题冲突；
- 需要猜测硬件、标定、安全或资源分配事实；
- 破坏性修改 Robot Model 或跨域接口，但消费者、迁移和发布顺序不明；
- 需要扩大容器、设备、网络、Docker socket 或宿主权限；
- 需要第 5 节规定须单独授权且尚未获授权的动作；
- 用户已有改动与任务重叠且无法安全合并；
- 实机验证失败，或离线失败经排查不属于第 6 节的自主修复范围、无法修复或复验；
- 验证环境不足以支持当前完成声明。

**接口先冻结，责任边界不越界，证据可追溯，未验证就写未验证。**
