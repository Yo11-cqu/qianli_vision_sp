# Gitee main 与本地前哨站修改融合记录

融合日期：2026-11-10。所有操作仅在本地进行，没有 push。

## 来源与保留位置

- Gitee：`https://gitee.com/Kepler123-yby/qianli_vision.git`
- 拉取分支：默认分支 `main`，提交 `b806db5efdcc0923aa9c1d65d05ac7a65e86ff79`（高速目标仅瞄准旋转中心）。
- 原本地分支：`outpost`，原提交 `857944c8b9bfba68c79ee6ecb679c0d628d6f682`，保持不变。
- 原代码连同 9 个未提交修改文件、2 个新增文件的完整快照：`backup/outpost-before-gitee-20261110`，提交 `19c1a5e`。
- 融合分支：`merge/gitee-main-outpost-20261110`。
- 额外备份：`logs/merge-backup-20261110-01/`，包括已验证的 `repository.bundle`、原工作区文件、二进制补丁和 SHA256 清单。该目录已由原有 logs 规则忽略。

两边 Git 历史没有共同祖先，Gitee 又已重组目录。因此以 Gitee main 为基底，按功能迁入本地相对原 main 的最终变化，避免 unrelated-histories 合并造成大量同名文件冲突与旧目录残留。

## 融合结果

- 原 `tasks/auto_aim/outpost_height.*` 原样迁至 `tasks/auto_aim/target/outpost_height.*`，保留 102 mm 层间距、逐帧确认、同帧冲突拒绝、异常屏蔽与恢复、板号层级固定、单板异常隔离和高度不确定度门限。
- Target 保留本地前哨站平面/高度解耦、匹配门限、120 ms 观测新鲜度、已确认板选取，并取消旧固定 ±2.51 rad/s 转速钳制；保留远端普通车连续 yaw、固定几何、高低板匹配及 8 参数构造。
- Aimer 保留远端实际弹速、普通车高速旋转中心瞄准及 pitch 约定；前哨站走本地高度/朝向/新鲜度与弹道收敛检查。
- Planner 保留远端 MPC 和五次多项式两种求解器；前哨站使用固定物理板号生成轨迹，两条求解路径均检查 2 * DT 后的开火资格。
- Tracker 迁入前哨站无效位姿拒绝和独立高度协方差初始化；CMake 注册新的高度实现。
- 模拟 Target 构造函数保留并补齐默认初始化；保留远端双板候选数量边界处理，兼容现有 planner 测试。

## 验证

- `git diff --check` 通过；11 个原始工作区备份的 SHA256 校验通过；新目录的 OutpostHeight 两文件与原文件完全一致。
- 独立 Release 离线回归：2/2 CTest 通过。第一套包含 8 类高度/Target 行为检查，第二套检查 Aimer、MPC、五次多项式与普通车中心瞄准。
- 完整工程：CMake 配置通过，所有当前启用目标均构建成功（100%，退出码 0），包括 standard、mt_standard、standard_mpc、hero 系列、uav、auto_buff、planner_test、planner_test_offline 等。当前配置缺少完整 ROS2 环境，按原项目逻辑跳过 ROS2 目标；这些目标尚未验证。第三方 Eigen / TensorRT 出现弃用警告，无编译错误。
- 未运行相机、串口、云台或发射机构；未进行实车验证。

在 Ubuntu / WSL 项目目录内执行：

```bash
cmake -S . -B build/gitee-outpost-20261110 -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build/gitee-outpost-20261110 --parallel 4
cmake -S tests/outpost_merge -B build/outpost-merge-regression -DCMAKE_BUILD_TYPE=Release
cmake --build build/outpost-merge-regression --parallel 2
ctest --test-dir build/outpost-merge-regression --output-on-failure
```

硬件实测需使用对应机器人配置、相机、IMU 和串口；离线回归不替代实车命中率验证。
