# 第三方源码说明

本复现包为了在同款泰山派上离线构建，随包保存了以下第三方 ROS 1 源码快照：

| 目录 | 包版本 | 上游项目 | 许可证 |
| --- | --- | --- | --- |
| `src/rplidar_ros` | 2.1.5 | `Slamtec/rplidar_ros` | BSD；目录内含 `LICENSE` |
| `src/rf2o_laser_odometry` | 1.0.0 | `MAPIRlab/rf2o_laser_odometry` | GPL-3.0；目录内含 `LICENSE` |
| `src/hector_mapping` | 0.5.2 | `tu-darmstadt-ros-pkg/hector_slam` | BSD；许可声明保留在源码中 |
| `src/hector_map_tools` | 0.5.2 | `tu-darmstadt-ros-pkg/hector_slam` | BSD；许可声明保留在源码中 |
| `src/hector_nav_msgs` | 0.5.2 | `tu-darmstadt-ros-pkg/hector_slam` | BSD；许可信息见 `package.xml` |

根目录 `LICENSE` 适用于本项目编写的 `lidar_pose_ros`、部署文件和文档，不替代上述第三方项目各自的许可证。分发或修改第三方源码时，应继续遵守对应目录中的许可证及源码版权声明。

当前文件夹不包含原上游仓库的 `.git` 历史，因此只能由包元数据确认上述版本，不能从本复现包单独还原精确的上游提交哈希。若需要长期发布或可审计供应链，应在重新获取上游源码时记录提交哈希。
