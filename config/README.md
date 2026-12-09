# 工位配置

`workstation.json` 是统一工位配置的唯一源码，随 Git 提交。设备清单、ROS namespace、
话题对应关系、控制台端口、相机采集规格、共享参数及状态服务配置都在此维护。
当前控制台端口为 8098；launch 的模式仍默认 `sim`，文件位置不自动授权硬件操作。

`ros_domain_id` 是本站唯一默认 domain，当前为 42。`source install/setup.bash` 的本站环境 hook 读取它；
显式 `ROS_DOMAIN_ID` 可覆盖用于隔离测试。子模块不得设置 domain，单个机器人
`environment` 也不得覆盖它。每台机械臂的 `namespace` 和控制 API `ports` 必须唯一，
控制器与独立 Dashboard 的部署方式见[运行身份契约](../docs/runtime_identity.md)。

`robots[].dashboard` 配置该机械臂网页的客户端 `module`；端口通过 launch 参数指定。
`robot.launch.py ... dashboard_port:=8090` 同时启动控制服务与网页；不指定端口就不启动网页。
`robot_dashboard.launch.py ... dashboard_port:=8090` 只连接已有控制服务，同样没有默认端口。
Piper 可用 8090，Nero 可用 8091；均与工位界面 8098 分开，网页退出不关闭控制器。

每台相机的独立 dashboard 在 `sensors[].parameters` 中配置 `server_host` 和
`server_port`，相机 launch 时一同启动。目前均绑定本机回环地址：

| 相机 | Dashboard |
| --- | --- |
| wrist（腕部） | http://127.0.0.1:8010 |
| fixed（固定） | http://127.0.0.1:8011 |
| overview（全景 USB） | http://127.0.0.1:8012 |
| board_view_1（标定板视角 1，192.168.1.122） | http://127.0.0.1:8013 |
| board_view_2（标定板视角 2，192.168.1.124） | http://127.0.0.1:8014 |

所有 RTSP 的 `parameters.decoder_threads: 1` 避免解码器帧线程缓存；
`parameters.publish_hz: 0.0` 覆盖清单/已保存的限速值，每个新帧即可发布 ROS，
`stream_fps: 60.0` 设置 Web 上限，新帧到达即唤醒预览，不积压逐帧队列。
不会改变相机编码、曝光或原图尺寸。

新增视角使用 `/stream0`，账号和密码分别放在被忽略的
`config/local/board_view_1_camera.env`、`config/local/board_view_2_camera.env`，
变量前缀为 `MMC_BOARD_VIEW_1_CAMERA`、`MMC_BOARD_VIEW_2_CAMERA`。
原图 topics 为 `/mmc_coin_battery/cameras/<相机 ID>/image_raw`，另有 `/compressed`；
节点、光学 frame_id 和设备目录 ID 均独立，标定控制台自动列出新增相机。
接入画面不意味着已经完成这两个视角的内参或外参标定。

新增相机时在同一配置文件中分配未占用且不重复的端口。端口修改需重启节点；
设置为 0 会关闭该相机的独立 dashboard。

在仓库环境中：

```bash
source install/setup.bash
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=sim
```

环境脚本将 `MMC_STATION_CONFIG` 默认设为本文件的绝对路径；显式 `config:=FILE`
优先于该默认值。所有启动组应使用同一份配置。配置文件不会自动热重载；修改后需
重新 launch 相应服务，不能用修改文件代替 ROS 在线参数事务。

`ros2/mmc_coin_battery_station/config/workstation.json` 仅为指向此文件的相对符号链接，
供现有 ROS 安装布局使用，不维护第二份内容。colcon/pip 安装后，配置内容位于
`share/mmc_coin_battery_station/config/workstation.json`，无需原仓库也可运行。
复制包目录单独打包时须保留仓库目录关系，或解引用符号链接；标准 sdist 会带上文件内容。

以下内容不提交到统一配置：

- RTSP 账号、密码等私密值：使用 `config/local/*.env`，配置只记录环境变量名。
- 用户主目录、运行目录的绝对路径：由启动入口或明确的环境变量解析。
- Redis 参数快照、反馈与日志：保存在用户状态目录或 `.runtime/`。

Redis 快照默认保存到 `$XDG_STATE_HOME/robot_status/<prefix>/parameters.json`；
未设置 XDG 时使用 `~/.local/state`。瞬时反馈不写入快照。
`dependencies.json` 继续负责依赖路径解析；原生驱动保留其专用配置。

当前 Piper 的真机反馈仍使用只读观察入口；机器人故障和控制驱动接管条件见
[启动说明](../docs/startup.md)。统一配置不清除故障、不使能或移动机器人。
