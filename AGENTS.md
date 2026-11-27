# 工位仓库工作约定

先读 README.md、docs/architecture.md 与 docs/contracts.md。本站是第二层；机器人 SDK、运动学、固件控制和通用视觉算法属于外部依赖。

公共运行能力放在 templates/station_reference 的独立参考包；现场配方、任务与标定归本站。不要复制依赖源码，不要修改相邻仓库以绕过本站配置问题。依赖路径经 config/dependencies.json 解析；不得提交用户绝对路径、凭据或运行记录。

当前只实现自检与只读 ROS 接入。board_to_board 和 battery_install 必须保持 planned，直到对应计划的实施条件完成；不要用 mock 成功声称硬件成功。实现新运动功能时，先完成控制权、互锁、停止与恢复语义。启动或导入本站不自动使能或启动机器人。

修改后运行 bash scripts/test.sh；改变 ROS 接入还需按 docs/testing.md 运行隔离 DDS 测试；改变打包需构建、在仓库外验证安装。记录实际通过和未验证的范围。
