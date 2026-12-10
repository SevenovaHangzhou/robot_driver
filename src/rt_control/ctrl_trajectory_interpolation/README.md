# Prepared trajectory interpolation

控制层 C++17 求值库。提供四个独立准备入口、同一个实时 `sample(t, output)` 接口：

| 入口 | 输入 | 准备阶段 | 实时求值 |
| --- | --- | --- | --- |
| `PreparedTrajectory::linear` | 时间戳及完整 q，v/a 必须为空，float64 | 校验点间隔、计算线性系数 | 寻段、求 q 及实际分段斜率 v，段内 a=0 |
| `PreparedTrajectory::cubic` | 时间戳及完整 q/v，a 必须为空，float64 | 校验点间隔、计算归一化三次 Hermite 系数 | 寻段、Horner 求实际曲线的 q/v/a |
| `PreparedTrajectory::quintic` | 时间戳及完整 q/v/a，float64 | 校验点间隔、计算归一化五次系数 | 寻段、Horner 求 q/v/a |
| `PreparedTrajectory::timeopt` | 原三次 B 样条 Q(s)、x(s)，进度网格 | 等价换基、检查 x>0、构建时间表 | 固定 8 次 Newton、16 点 Gauss 反解 s(t)，求 q/v/a |

100 Hz 是点轨迹的输入配置：传 `max_interval_seconds=0.01`。允许末段短于 10 ms，也允许更密的有效点；
时间戳必须从零开始、严格递增。模块不自行重新采样，不用 float32 中间字段。
TimeOpt 入口直接使用完整函数，没有“100 Hz 的输入点”这一要求；内置数值流程对应已验证的 continuous 模式。

本包可由 ament/colcon 构建并导出链接目标，也能以独立 CMake 项目构建。它没有 ROS 节点、消息接收器、
硬件接口或控制器插件。本库不定义 JTC/Rolling 运行配置和公共消息，接入契约由控制器适配层维护。

## 接入 C++ 调用方

```cmake
find_package(ctrl_trajectory_interpolation REQUIRED)
target_link_libraries(your_controller PRIVATE
  ctrl_trajectory_interpolation::ctrl_trajectory_interpolation)
```

在非实时线程准备对象和输出内存；`limits` 来自调用方明确配置的资源预算：

```cpp
namespace ci = ctrl_trajectory_interpolation;
// points / original_function are decoded and axis-mapped by the owning adapter.
ci::PreparedTrajectory prepared = use_quintic
  ? ci::PreparedTrajectory::quintic(points, 0.01, limits)
  : ci::PreparedTrajectory::timeopt(original_function, limits);
std::vector<double> q(prepared.joints()), v(q.size()), a(q.size());
ci::StateView output{q.data(), v.data(), a.data(), q.size()};

// Existing update loop supplies elapsed seconds; no timer or frequency is owned here.
const auto status = prepared.sample(elapsed_seconds, output);
if (status == ci::SampleStatus::Ok) {
  // Pass q/v/a to the owning controller's already validated command path.
} else {
  // Discard output; let that controller's established stop/fault policy handle status.
}
```

- 输入全部是 double。q/v/a 和 B 样条系数均按点/系数优先、轴其次排列；输出和输入的轴顺序一致。
  库不猜关节名、单位或左右臂顺序，调用方完成公共轴名映射。
- `ResourceLimits` 的四项分别限制轴数、点数、每条样条的系数数量、合并样条节点后的时间网格点数。
  没有机型资源默认值。线性、三次、五次点轨迹入口使用前两项，TimeOpt 入口使用轴数与后两项。
- 三种点轨迹入口都返回所构造曲线的实际导数，不会将缺少的导数输入简单补零作为输出。
  线性位置连续，但节点速度可以跳变；段内 a=0 不表示节点没有速度突变。三次 q/v 连续，
  节点加速度可以跳变；五次 q/v/a 连续。内部节点取右段，最终端点取左段，不隐式归零端点导数。
  输入点满足限值不代表段内极值满足限值，连续曲线准入仍由调用方负责。
- `TimeOptTrajectory` 的 `path.dimensions` 是轴数，`squared_speed.dimensions` 必须为 1；
  完整节点向量长度是系数数量 + 4，定义域需覆盖 s∈[0,1]。不接受会降低 C2 连续性的重复内部节点。
  进度网格从 0 到 1，时间样条节点由准备阶段合并进去。
- 当前数值方法要求 x(s) 在闭区间内严格为正，检查包括每个三次段的内部极值。
  x=0 的奇异时间积分轨迹会被拒绝，不用夹紧 x 或假造速度绕过。
- `time_tolerance_seconds` 是调用方给定的数值误差要求，非运动限值。准备阶段以分半积分检查网格精度；
  执行阶段检查固定次数反解后的残差，超差返回 `NumericalFailure`，不会增加无界迭代。
- 准备失败抛 `std::invalid_argument`，内存不足可抛 `std::bad_alloc`。先构造新对象再交接，失败不替换旧对象。
- 实时 `sample()` 无分配、锁、IO 或异常；循环由已验证的资源预算和固定积分/迭代次数约束。
  输出三个缓冲区必须有效、互不重叠、容量足够，且 `output.joints == prepared.joints()`。
- `t=0` 和 `t=duration()` 均有效；不做越界外推，也不把端点导数强制改成零。越界返回 `OutsideDomain`，
  NaN/Inf 返回 `InvalidTime`，空/移走对象返回 `NotPrepared`。失败时输出可能部分写入，必须整体弃用。
- 对象准备后不可变，多个线程可同时只读求值；构造、移动、替换、销毁均属于非实时操作。
  控制器负责预分配的有界交接及退休对象回收，不能在实时周期里销毁拥有内存的对象。
- `storage_bytes()` 返回对象拥有的 Impl 与各 vector 容量占用，空/移走对象返回 0；
  不包含 `sizeof(PreparedTrajectory)`、分配器开销和准备过程临时对象。队列适配器可据此统计
  已接受任务的存储预算，不能将其当作进程总内存上限。
- `point_critical_times(PointSegmentView, joint, output)` 直接从实际段系数返回该轴 q/v/a 的极值时刻，
  包括精确的段首、段末，排序并去除相同时刻；与连续极值检查复用同一个根求解器，不重新拟合曲线。
  输出 `PointCriticalTimes` 使用固定 49 项缓冲，除数学根外保留近零驻点候选，不分配、不抛异常；
  无效输入返回 false 并清零 `count`。调用方可在段内时间网格之外审核这些时刻的耦合力矩，
  但这些采样不构成连续动力学保证。跨段可能存在加速度跳变，须用各自的段视图分别审核节点两侧。

队列框架的调用映射、运控下发 Topic 建议和公共契约边界见
[框架与运控输入适配](docs/pipeline-input-contract.md)。新增 Topic 是待冻结建议，当前包没有 ROS 接收节点。

## 框架接入范围

当前交付是控制层库及离线验证器。上线执行前的职责仍属于相应控制器/适配层：

1. 非实时侧做完整轨迹准入、关节名映射、单位和 q/v/a 限值检查，再交接已准备对象。
2. TimeOpt 函数参数的跨域传输需在独立 `robot_interfaces` 冻结公共契约后再更新 pin；
   不能把本包的 C++ 类型或测试文本当作新增公共消息。
3. 当前 JTC 的加速度准入仍使用三次 q/v 估计；本包的五次求值不会自动修正该准入逻辑。
   Rolling 的现有 q/v 点协议也不会自动变成 q/v/a 或函数参数协议。
4. 生命周期、取消、故障停机、轨迹切换连续性、起始状态衔接、硬件限值继续由现有执行框架负责。
   本库通过数值检查不代表载荷、碰撞或连续动态限值通过，也不提供隐式停止策略。

## 离线构建和测试（T0）

无需 ROS 的构建：

```bash
cmake -S src/rt_control/ctrl_trajectory_interpolation -B /tmp/interpolation-build \
  -DINTERPOLATION_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/interpolation-build -j 2
ctest --test-dir /tmp/interpolation-build --output-on-failure
```

框架构建：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select ctrl_trajectory_interpolation
colcon test --packages-select ctrl_trajectory_interpolation
colcon test-result --verbose
```

用已导出的 TimeOpt 包验证实际 C++ 模块；`CASE_DIR` 指向含 `trajectory.json` 和
`trajectory_function.py` 的包，`PYTHON` 选择已安装 NumPy/SciPy 的解释器：

```bash
PYTHONDONTWRITEBYTECODE=1 "$PYTHON" src/rt_control/ctrl_trajectory_interpolation/test/verify_case.py \
  --case "$CASE_DIR" --executable /tmp/interpolation-build/interpolation_offline \
  --output /tmp/interpolation-case-results
```

验证器按 `position_units == rad` 选择旋转轴并保存轴名，100 Hz 点保留精确末点并将时间量化到 ns。
它对照独立 SciPy 五次曲线和提供的 TimeOpt 原函数，检查 q/v/a 误差，统计同一个 1 ms 加速度差 RMS 比值 R，
输出 `validation.json`、`evaluated.csv` 和 `benchmark.log`。采样峰值不是连续极值证明；
样条和轨迹积分的细节保存在输入文件中，测试文件不会注册成控制接口。

自包含测试覆盖线性/三次/五次及原函数解析曲线、三次段内位置和速度极值、节点两侧与非零端点导数、
短末段、非法输入和容量、反向查询、移走对象、不同轴数、实际 sample 的零分配以及并发只读求值。
外部案例验证另外覆盖多段非均匀原始样条。
