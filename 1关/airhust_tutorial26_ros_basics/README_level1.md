# 第一关任务报告

> **姓名**：李轩
>
> **工作空间**：`1关/airhust_tutorial26_ros_basics`

---

## 一、问题与修复记录

### 1.1 汇总表

| # | 现象 / 报错 | 根因 | 修改 | 涉及知识 |
|---|---|---|---|---|
| 1 | `catkin_package() the catkin package 'geometry_msgs' has been find_package()-ed but is not listed as a build dependency in the package.xml` | `CMakeLists.txt` 里 `find_package` 了 `geometry_msgs`、`std_msgs`，但 `package.xml` 没声明 | `package.xml` 增加 `<depend>geometry_msgs</depend>`、`<depend>std_msgs</depend>` | 两个清单文件的一致性检查 |
| 2 | `Could NOT find drone_backend (missing: drone_backend_DIR)` | 后端是预编译包，放在 `install/` 空间，当前 shell 没加载它的环境 | `source install/setup.zsh`，并写入 `~/.zshrc` | install 空间 / devel 空间 / `CMAKE_PREFIX_PATH` |
| 3 | `Cannot locate node of type [flight_node] in package [drone_bringup]` | `CMakeLists.txt` 只编了 `example_listener`，没有 `flight_node` 目标 | 增加 `add_executable(flight_node ...)` + `target_link_libraries(flight_node ${catkin_LIBRARIES})` | 源码 → 可执行文件的构建规则 |
| 4 | 编译成功，但日志一直是 `链路=失效`，且输出 `example_listener ready` | `add_executable(flight_node src/example_listener.cpp)` —— **源文件写错**，编出来的“飞行节点”其实是监听节点 | 改为 `src/flight_node.cpp` | `type` 与可执行文件的对应关系 |
| 5 | 链路仍失效、高度不涨 | `flight_node.cpp` 内 5 处 TODO 未按接口实现 | 见 1.2 | 心跳、频率、消息字段、条件判断 |

### 1.2 `flight_node.cpp` 的 5 处修改

| 位置 | 修改前 | 修改后 | 理由 |
|---|---|---|---|
| 频率 | `ros::Rate rate(1.0)` | `ros::Rate rate(10.0)` | 飞控心跳 500 ms，发送间隔必须小于 500 ms，即 ≥ 2 Hz；10 Hz 留足余量 |
| 障碍话题 | `nh.subscribe("/drone", 10, obstacle_cb)` | `nh.subscribe("/drone/sensor/obstacle_distance", 10, obstacle_cb)` | 接口表规定：传感器 → 你，类型 `std_msgs/Float32`（米） |
| 目标高度 | `setpoint.pose.position.z = 0.0` | `= 1.5` | 2A 要求 altitude 升到 1.5 m |
| 停止条件 | `if (distance < 0.0)` | `if (distance < 0.5)` | 距离不可能为负，原条件永不成立；2B 要求 < 0.5 m 降落 |
| 消息内容 | `stamp = ros::Time(); publish(fakepoint);` | `stamp = ros::Time::now(); publish(setpoint);` | 发的是空消息 + 时间戳为 0，后端判定为无效指令 |

---

## 二、思考路径

1. 先看编译错误，定位到 `package.xml` 缺依赖。
2. 补完后出现“找不到 drone_backend”，用 `find ~ -type d -name "drone_backend"` 发现它在 `install/` 里。
3. `mission.launch` 报“找不到 flight_node”，于是检查 `add_executable`。
4. 节点起来后一直 `链路=失效`，于是依次用 `rosnode list`、`rostopic list`、`rostopic info /drone/setpoint` 排查，
   并结合日志里的“没收到 flight_node 的指令”，逐层排除三种可能：
   - 节点没起；
   - 节点起了但没发布；
   - 发了，但消息内容无效。
5. 最终发现 `add_executable` 指向的 `.cpp` 文件名写错了，修正后链路正常。

---

## 三、涉及的知识点整理

### 3.1 Catkin 工作空间结构

```text
工作空间/
├── src/      源码（自己写的包）
├── build/    编译中间产物（不要手改）
├── devel/    编译产物 + 环境脚本（source 这个）
└── install/  安装空间（catkin_make install 的产物）
```

### 3.2 `package.xml` 与 `CMakeLists.txt` 的分工

| 文件 | 作用 |
|---|---|
| `package.xml` | 包的身份 + **依赖清单**（给 rosdep / rospack / catkin 检查用） |
| `CMakeLists.txt` | **编译规则**（编什么、链接什么、导出什么） |

一致性要求：`find_package` 的每个包，`package.xml` 必须有对应依赖；
`catkin_package(CATKIN_DEPENDS ...)` 里的包必须能被下游使用（format 2 用 `<depend>`）。
