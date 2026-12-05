# 前哨站固定模式离线回归

此目录单独构建生产 Target、OutpostHeight、Aimer、Planner/TinyMPC、EKF 和弹道代码，并编译检查 Tracker。无需相机、OpenVINO、ROS、串口设备或顶层工程配置。

依赖：C++17、CMake、Eigen3、OpenCV（core/imgproc/calib3d）、yaml-cpp、fmt、spdlog；可选普通目标双版本比较需要 Python 3 和 Git。Windows 可在已安装这些依赖的 WSL 中运行。

在仓库根目录执行：

```sh
cmake -S tests/outpost -B tests/outpost/build -DCMAKE_BUILD_TYPE=Release
cmake --build tests/outpost/build -j3
ctest --test-dir tests/outpost/build --output-on-failure
```

GNU/Clang 默认启用 `_GLIBCXX_ASSERTIONS`；检查使用抛异常的 `require`，Release 下仍执行。未定义行为检测可以使用单独构建目录：

```sh
cmake -S tests/outpost -B tests/outpost/build-ubsan -DOUTPOST_SANITIZE=ON
cmake --build tests/outpost/build-ubsan -j3
ctest --test-dir tests/outpost/build-ubsan --output-on-failure
```

覆盖范围：

- 三假设使用独立时间戳；同帧多板、重复检测、旧帧和非法值不增加证据；未决不可瞄准。
- 三种固定物理模式、配置角速度、初始观测误导造成的误判撤销与恢复、错误预测超出关联门限后的纠错。
- 模式确认后的精确角速度、相位观测校正、完整协方差正定、真实 Tracker 含零方差 P0 的有限逆诊断；相对中心平移继续估计。
- 8/12 Hz 的孤立 yaw 异常抵抗；固定 102 mm 层级的全部首见次序、同帧冲突、异常板隔离与恢复。
- 三种物理状态始终固定时，300 ms 时效边界、超时禁瞄和重新观测恢复；不包含物理减速过程，也不据此宣称 300 ms 最优。
- 独立时间域 RK4 验证同一含阻力解的 pitch/time 落点；逐板拦截保持物理 ID、高度与到弹时朝向；Aimer/Planner 模式和时效门控。

默认角速度沿用历史 `0.8π rad/s`，并非新的实测确认。测试夹具显式使用 `outpost_drag_coefficient: 0.01903` 检验非零阻力路径，这个数值仅为测试输入，不能作为部署标定值；生产缺省阻力仍为 0。

可只读导出当前 Git HEAD 作为普通目标基线。导出脚本只写入本测试目录下的构建目录，不切换分支、不覆盖源码，也不修改历史测试结果：

```sh
python3 tests/outpost/export_baseline.py
cmake -S tests/outpost -B tests/outpost/build \
  -DOUTPOST_BASELINE_ROOT="$PWD/tests/outpost/build/baseline-source"
cmake --build tests/outpost/build -j3
ctest --test-dir tests/outpost/build --output-on-failure
```

也可将已保存的原始源码副本路径传入 `OUTPOST_BASELINE_ROOT`。同一探针比较普通三板/四板目标在静止、正转、反转时的 EKF 状态、协方差、板号、Aimer 输出及 Planner 输出，数值容差 `1e-10`。HEAD 基线不代表未提交的用户改动，因此仍需结合代码差异审阅。

这些测试验证合成观测和数学模型；实际视频、相机标定、弹速/阻力标定及实弹效果仍应使用队伍现有流程验证。

## 本次验证结果（2026-12-04）

WSL Ubuntu 22.04、Release：5/5 CTest 通过，最终一轮耗时 0.62 s。前哨站包含高度 3 组、模式 8 组、弹道/瞄准 4 组回归；Tracker 生产源码编译检查通过。普通目标基线探针对比 45,864 个状态、协方差、瞄准及 Planner 数值，全部在 1e-10 容差内一致。`git diff --check` 通过。没有运行完整硬件工程或实弹验证，也没有将可选 UBSan 命令记作已执行检查。
