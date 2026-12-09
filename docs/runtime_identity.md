# 工位 domain、机械臂 namespace 与独立 Dashboard

工位仓库拥有 ROS domain；控制器、相机和工具库只继承调用方环境，不选择 domain。
本站在 `config/workstation.json` 设置 `ros_domain_id: 42`，由 `install/setup.bash` 的本站环境 hook 和工位
launch 传给所有子进程。显式环境变量优先，便于隔离测试；局域网中每个工位应分配
不同 domain。配置解析和 source 环境脚本不启动设备，不使能或移动机械臂。

同一工位中的不同机械臂共用 domain，每台机械臂使用独立且非根的 namespace。
本站当前声明如下，设备 ID 与控制 namespace 的对应关系由配置确定：

| 设备 ID | 控制 namespace | 真机控制 API |
| --- | --- | --- |
| `arm_piper` | `/piper` | ROS `/piper/control` |
| `arm_nero` | `/mmc_coin_battery/robots/arm_nero` | `http://127.0.0.1:8093` |

新增第二台 Piper 时，复用 `piper_control` 依赖和模块，分配新的设备 ID、namespace，
并让 `--config` 指向该台机械臂的独立 YAML 配置。Piper 硬件配置中的原生驱动
namespace 和 CAN 接口也必须唯一；控制 namespace 与底层驱动 namespace 是显式
绑定的两个入口。不能只改浏览器标签，也不能让两套控制器共用同一个 CAN 写入者。
配置拒绝重复 namespace 和端口，启动核对 CLI namespace 与声明一致，已有状态发布者
会阻止重复启动。子模块 setup 若改变工位传入的 domain，启动在连接硬件前失败。

Piper 的硬件适配节点、持久保持节点以及原生双边示教接口均在对应机械臂的
namespace 内。需要两臂共享双边示教时，由工位显式 ROS remap 到同一个组；默认
不使用全局 `/bilateral_teaching/*` 通道。

## 控制器与界面独立运行

`python -m piper_control` 默认启动纯 ROS headless 控制器，不监听 HTTP 端口。
Piper Dashboard 直接调用 ROS 控制事务并订阅状态 topic。Nero 仍保留原 HTTP 网关。控制循环、控制权、物理按钮抢占、超时、停止和恢复都由控制器负责。
未打开任何网页也可通过 ROS 或 Python 客户端独立操作。

独立 Dashboard 是普通网络客户端，不构建控制器或驱动。打开网页不使能设备、不申请控制权；
Piper 网页在首次写入操作时申请独立租约，续约、释放均通过 ROS，断线到期保持。它将浏览器请求和控制令牌传给相同公开接口，不重试未知
结果。关闭 Dashboard 不关闭控制器；该界面发出的实时流或租约仍受控制器原有超时
规则约束。其他客户端的任务不因界面退出而被取消。

```bash
# 工位终端：domain 只在这里设置
source install/setup.bash
ros2 launch mmc_coin_battery_station robot.launch.py mode:=sim id:=arm_piper dashboard_port:=8090

# 控制器已单独启动时，只启动网页客户端
ros2 launch mmc_coin_battery_station robot_dashboard.launch.py mode:=sim id:=arm_piper dashboard_port:=8090
```

以上两种网页启动方式二选一；重复占用网页端口会失败，已有控制服务不受影响。
真机改用 `mode:=hardware`，Piper 使用 `/piper/control`，网页使用 8090。
`dashboard_port` 默认为空，不指定就不启动机械臂网页。客户端模块来自
`robots[].dashboard`；Nero 对应 `nero_control.dashboard`，可指定端口 8091。
Dashboard 端口必须与控制 API 及工位网页端口不同。
Piper 网页后台继承工位 ROS domain；多臂通过 namespace 选择。

工位总启动按「状态服务 → 传感器 → 控制器」检查真实就绪条件；Dashboard 并行启动，
其启动失败或进程退出不关闭控制器。单独的 `robot.launch.py` 和 `robots.launch.py`
也不依赖 Dashboard。显式结束整个 bringup 仍会关闭它拥有的进程，按控制器原有保持
交接语义退出；这与关闭网页客户端是不同操作。

## 验证边界

隔离 DDS 测试启动两台同款仿真控制器，验证 namespace、状态、租约和目标隔离，
不同机械臂的令牌拒绝，HTTP/Dashboard 提交的任务可由持权 ROS 客户端停止。
独立网页进程退出、重新连接和 WebSocket 超时均不改变另一台机械臂。
工位集成测试还注入 Dashboard 端口占用，验证传感器和控制器仍可就绪。
原生驱动测试使用 MockArm 和私有虚拟 CAN，不将软件双臂验证视为两台实物的验收。
