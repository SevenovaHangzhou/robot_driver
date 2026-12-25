# 原生生产候选与发布（D-004）

`main` 是稳定源码，不是已验收的发布物。CI 容器只验证源码。生产使用独立目录的原生安装、配套组合制品和证据，
不把开发用 symlink 工作区、历史主机参数或 CI 镜像作为候选。此页不授权封装、现场操作、发布或打 tag。

## T0：冻结源码与安装

1. 人工选定已经评审的 `main` 完整 SHA，核对远端 `origin/main`、干净检出和匹配的 ROS Humble 环境。
   使用新的外部绝对路径 `RT_CONTROL_NATIVE_WS`，不得加载其他工作区的 overlay，不覆盖运行中或回滚目录。
   按 [tools](../../../tools/README.md) 通过质量、包测试、冻结补丁与接口检查；记录所有上游 SHA 和构建日志。
2. 获得封装授权后，在该检出中执行 `tools/bootstrap_native_dev.sh release-build "$SOURCE_SHA"`。
   该入口核对主线、IgH 装机记录、vendor 与补丁，以非 symlink 方式构建，验证安装包与 QoS 后写入源 SHA。
   它不安装系统依赖、不启停控制栈。Web 单独构建和升级，不作为控制进程的依赖。
3. 加载候选 `install/setup.bash`，显式指定 variant、unit、profile 和 scope，用安装的 `integ_composer compose_artifact`
   分别生成正式和 Mock 目录，除 Mock 开关及路径外选择保持一致。只做离线组合，不启动正式制品。
   正式制品使用 `--real`，隔离验证只用 `--mock`。不手改生成物。核对模型、台套标定、接口消费方及部署记录。
4. 从该台套的已验证配置分别提供 `RT_CONTROL_CPUSET`（允许核）、`RT_CONTROL_START_CPUSET`（housekeeping）、
   `RT_CONTROL_ECAT_STARTUP_CPU`（隔离核）、`RT_CONTROL_ECAT_STARTUP_PRIORITY`（ELECTRI-97 的 80）。
   `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，`ROS_DOMAIN_ID` 为 0–232 的规范十进制整数，未设置按原约定取 0；
   各域一致，不把 Domain 当安全隔离。按现场已验证的总线时序、权限、进程环境和 CPU 布局逐项复核，不从其他台套推导。
5. 在目标机候选环境记录清单。清单和证据必须在源码、安装和组合制品目录以外，禁止夹带凭据。使用只读安装及
   `PYTHONDONTWRITEBYTECODE=1`，避免运行引入缓存。示例中的变量均指本次核实过的路径：

```bash
candidate=(python3 tools/release_test_runner.py native --install "$RT_CONTROL_NATIVE_WS/install"
           --artifact "$REAL_ARTIFACT" --manifest "$ARCHIVE/manifest.json")
"${candidate[@]}" --record
```

`--record` 只新建清单，并给出其 SHA-256，**不判定通过**。清单绑定源码、模型树和版本、接口与 vendor 锁、
IgH 版本和补丁、实际 Python 与关键系统包（`python3-jsonschema` 实装与加载版本一致且为 3.2.x，不锁 apt 修订号）、
CPU/Domain 配置、台套文件、安装和正式组合制品的逐文件清单。安装链接不得逸出目录。
人工核对其他运行库及内核、部署路径、配置、标定版本，并独立归档清单和证据摘要；哈希不能代替来源审查。

## 无硬件检查、Mock 和有序退出

- 无硬件检查：核对安装依赖、入口、运行配置和制品来源。隔离总线、设备、网络与生产 DDS，使用单独的本机测试域。
  只有 T0 通过后才执行 T1；不要把真实制品当 Mock 启动。按 [域入口](../README.md) 使用安装的
  `lib/integ_bringup/rt_control_start` 和 Mock 制品，显式 `use_mock_hardware:=true`，禁止原始 launch 绕过停机逻辑。
- 记录全图加载、健康、接口类型/QoS 与 `contract/views/rt_control.md` 核对结果。正常退出时只向受管主进程送
  SIGINT 或 SIGTERM，等待 `scope_shutdown` 停运动控制器、失能、静默其他控制器、退出硬件，再转发信号。
  记录完整日志、终态和退出码。出现 `UNCLEAN_SHUTDOWN`、超时、崩溃或终态未知不能仅凭退出码判通过。
  生产必须保留经验证的停机等待预算，禁止强杀、自动恢复、绕过主进程或直接向全组同时发信号。
- `RT_CONTROL_CPUSET` 只记录允许范围，**不自动限制进程**。宿主服务须实际限制可用核、隔离实时线程、约束
  housekeeping、IRQ 与 IgH，复核调度/内存锁上限及运行用户的最小权限。保留原设备、capability、网络、文件写入边界，
  不以 root、附加设备、额外权限或 Docker socket 替代。核对实效记录，不从环境变量推断已隔离。
- 保存原生上一个已验证版本的完整目录、标定、配置、依赖、清单和回滚步骤。先做无硬件回滚演练；
  经授权切换时先按原版本完成有序退出，核实资源释放后整体切换，不混用两个版本，不并行操作同一设备。
  旧容器回退须保留其原 release 工具、镜像、配置与规程，不在新仓库恢复生产容器路径。

## 候选证据复核与正式放行

`$ARCHIVE/review.yaml` 由实际验收人填写 `manifest_sha256` 和 `checks` 映射。必需键为 `build`、`no_hardware`、
`mock_start`、`mock_shutdown`、`cpu_permissions`、`rollback`，每项提供 `status`、`operator`、`date`（YYYY-MM-DD）
和 `sha256`（同目录对应 `<键>.log` 的 SHA-256）。逐项记录对应制品、命令、结果、时间与原始日志位置；
Mock 证据须包含测试域、Mock 制品身份及选择。身份漂移、缺项、无有效证据或非 PASS 均阻塞候选。

```bash
"${candidate[@]}" --evidence-dir "$ARCHIVE"
```

工具复算清单、核对人工记录和日志完整性，拒绝带 `UNCLEAN_SHUTDOWN` 的 Mock 停机日志，不执行日志、不代替现场判读或人工确认。
返回成功**仅代表候选证据核验通过**。正式发布仍需平台/集成和受影响域评审，逐级按[发布前测试体系](README.md)完成
适用的 T2–T4、目标机时序、整机验收和跨域同版本验证；无证据标记 UNVERIFIED，不得放行。`run --gate v010` 只是历史报告。

发布从选定的 `main` SHA 冻结功能。版本号 `vMAJOR.MINOR.PATCH`：破坏性接口、Robot Model 或域边界调整升 MAJOR，
新增兼容能力升 MINOR，修复与文档升 PATCH，可加 `-rc1` 等阶段后缀。另获授权后方可打不可变 tag 并归档发布清单、
构建与验收证据、未验证项及回滚版本。
