# 平板 app 连接协议 v1

## 平板断开与板子独立运行（2026-10-04）

自主路线不依赖平板 WebSocket 心跳。断开连接只释放该会话正在使用的手动控制，不再因该会话先前开过车而发送能打断 NAVIGATION 的零速指令；摇杆零速与超时零速也只作用于 MANUAL。

`tel.pump.connection_independent: true` 表示水泵由板子保持。操作者明确开启后，板子每 0.5 秒检查底盘安全状态并续租输出进程；平板断开时只释放水泵会话归属，不关闭输出，重新连接后可关闭或调整压力。平板退出、后台和重连不得自动发送关泵指令。急停、故障、推行、底盘状态过期和输出进程中断仍关泵，不自动重开。缺少该字段的旧服务保留原平板续租行为。

本轮按用户要求不运行测试或实车验证。

车端实现：`radar_system/app_link.py`（编码/校验）＋ `radar_system/radar_web_server.py`（端口 8088）。
平板端实现：独立工程，不在本仓库里（本机路径 `~/Desktop/app/follow-cockpit`）。协议版本不兼容时 `hello.v` 加一。

协议样例的基准在 `tests/fixtures/app_protocol/`，`tests/test_app_link.py` 检查它与车端编码器一致。改了字段后，用 `python3 radar_system/tools/export_app_fixtures.py --out <安卓工程>/app/src/test/resources` 重新生成并同步到安卓工程，安卓端的单元测试解析的就是这份样例。

## 手动推行模式（Gen5）

上行 `{"type":"push","enabled":true,"id":"p1"}` 进入，`enabled:false` 退出。`enabled` 必须是布尔值。
Web 服务调用底盘 `/motion/push`（SetBool），返回 `ack.cmd="push"`；是否已经放空以遥测为准。
支持的底盘在 `tel.motion` 报告 `push_mode` 与 `push_released`；旧底盘省略，两项不依赖 App 本地缓存。

进入、退出都要求新鲜静止反馈和健康底盘，不允许从导航、跟随、急停或故障中切换。
进入后持续电流置零，不发速度或心跳；读取轮速仍继续，人推动车轮不会恢复零速闭环。
车端拒绝摇杆、IMU 直行及自动驾驶接管；退出撤销旧代次，App 重新锁定手动，旧动作不恢复。
平板断线、切页和车轮总线重连保留状态；急停退出推行并恢复零速制动。底盘进程重启后默认关闭推行。

## 起步与继续的航向确认

2026-10-04 起步航向规则：开始、继续、补画与场地作业都要求可信双天线测向；
仅 `gyro_only` / `gyro_hold` 维持航向不能起步，申请控制权后仍会复查。
拒绝沿用 `rtk_not_confirmed` 及已有航向原因代码，不增加协议字段。
IMU 仍补充卫星测向之间的转动；作业中途的限时维持保持有效。遮挡后卫星连续质量通过后可平滑重新接管，
不会仅因与旧推算差超过 0.3°而无限等待；卫星数量达到 38 也不单独视为可用许可。

## 手动 IMU 维持测试

Gen5 行驶中的路线任务可以发送 `{"type":"route","action":"imu_hold","id":"唯一指令标识","route_rev":3,"job_id":"当前任务 id"}`。服务转发 `route_imu_hold`，执行结果仍在 `line.last_result`。车端核对任务、路线版本、NAVIGATION 控制权及新鲜 IMU，并要求当前 RTK 位置确认可用；不启动新任务。

测试时暂时屏蔽 GNSS 位置、双天线测向、GNSS 速度与副天线观测，按 IMU 航向和轮速推算，5 秒后自动恢复。测试期迟到 GNSS 不回放。相同 id 幂等，不同 id 在测试中拒绝，不能续时。误差预算与传感器中断检查保留；暂停、停止、控制权中断或跟踪器暂停/结束时取消测试并恢复接收观测。

单天线流动站（`rtk.antenna_mode` 为 `single`）没有测向，车头 = IMU 航向角 + 偏移，偏移按卫星位移对 IMU + 轮程推算位移的夹角定、作业中每走 1 m 修一次（不要求走直，见 `docs/GNSS_FUSION.md`）；停稳只看轮子（没有卫星地速）。车头还没定（`pose.reasons` 有 `heading_uninitialized`）时，连线路线 `start` / `start_current` 被接受后车先往前直走约 0.5 m（`line.phase` 为 `ORIENTING`，`line.orient.distance_m` 已走多远），定出车头后渐停，再照常规划、申请控制权、起步。场地作业要先按车头规划，App 先发 `{"type":"route","action":"orient","id":"…"}`（服务转发 `route_orient`）：车往前直走定出车头后停下、交还控制权，结果在 `line.last_result` 和 `line.message`。双天线时 `orient` 被拒绝；走 1.5 m 还没定出（卫星不是固定解或定位跳动）、或位置不是固定解时停车并在 `message` 里说明。

支持此功能时 `line.imu_hold_test` 包含 `state`（idle/running/done/cancelled）、`duration_s:5`、`remaining_s`、`id` 与 `reason`，不支持时省略。App 显示车端倒计时；`pose.reasons` 增加 `imu_hold_test`，推算位姿显示为 `DEAD_RECKONING`，不可当作独立 RTK 真值。

## 找到车

| 方式 | 说明 |
|---|---|
| UDP 广播 | 车每秒向各网卡广播地址发 `{"magic":"rk3588-follow","v":1,"name":…,"port":8088,"profile":…}` 到 UDP **48620** |
| 车载热点 | 手机连车的热点时，手机网关就是车。app 先 `GET http://网关:8088/app/beacon`（内容与 UDP 广播相同），`magic` 对上才列出，家里路由器之类的网关不会误列成车 |
| 平板串口转发 | UM982 接在平板（cpdevice 工业平板）串口上时，app 连车的 TCP **48622**（`rtk_node` 监听，`RK3588_RTK_TABLET_PORT` 可改，0 不监听），把串口收到的字节原样发给车。单向：车不往平板写；差分由平板 app 用本机保存的 CORS 账号自己连、直接写进串口，这时车端暂停自己的 CORS（同一账号两处登录会互相顶掉，遥测 `rtk.ntrip.paused` 为 `tablet`），换回 USB 串口再连。副天线日志 `BESTNAVHA` 车不发（USB 串口时车连上就发 `BESTNAVHA 0.05`），由 app 按串口波特率和主天线日志频率补上，免得 115200 的平板串口被 20 Hz 挤满。没有握手、没有分帧，就是一根通过 Wi-Fi 的串口线。一次只接一个平板，新连接顶替旧的。车上 USB 串口和平板两路都在听：正在出数据的那一路一直用，它 2 s 没数据才换另一路，两路数据不混用。和其他接口一样不鉴权 |
| 平板蓝牙转发 | 同一份串口字节也可以走经典蓝牙（RFCOMM），平板不用连车的 WiFi，差分照旧走平板的 4G：`rtk_node` 向 BlueZ 注册服务 UUID `5254b2c1-4d1e-4a7b-9f3e-6c2a8d0e4b71`、RFCOMM 通道 **22**（`RK3588_RTK_BT_CHANNEL` 可改，0 不开；`gnss_bridge.BluetoothSerialServer`），平板 app 用这个 UUID 连（insecure RFCOMM）。不鉴权、不授权、不用配对；单向、不分帧、一次一台，和 WiFi 那一路规矩一样。WiFi、蓝牙、USB 三路都在听，只用正在出数据的那一路（平板两路都连着时同一份数据来两遍，也只用一路），它 2 s 没数据才换；用蓝牙那一路时车端 CORS 同样暂停（`paused` 为 `tablet`） |
| 平板 CAN 转发 | 同一份串口数据也可以走 CAN：平板（cpdevice SPRING2_MIX）MCU 的 CAN1 或 CAN2 接车的 `can0`，**500 kbit/s**，与 OID 驱动器、IMU 同一条总线（`gnss_bridge.CanSerialBridge`，`RK3588_RTK_CAN_CHANNEL` 改接口，空字符串不收）。标准帧 `0x7F3`（平板 → 车）：第 0 字节帧序号 0–255 循环（车按它数丢帧），1–7 字节是串口原始字节；车收到数据时每 0.5 s 回一帧 `0x7F4`（车 → 平板，5 字节小端）：这 0.5 s 收到的帧数 u16、累计丢帧 u16、车在不在用这一路 u8。`0x7F0–0x7F7` 是标准帧里优先级最低的一段，驱动器、IMU 的帧总是先发；OID 驱动和 IMU 的套接字装了反向过滤器，收不到这一段。CAN 带宽有限，平板只发车用的 BESTPOSA / HEADINGA（照接收机频率，最高 20 Hz）、BESTVELA / BESTNAVHA（最多 5 Hz）和 GGA（1 Hz），总量限 12 KB/s（约占总线 40%）。规矩和蓝牙那一路一样：单向数据、不鉴权、只用正在出数据的一路、2 s 没数据才换，用 CAN 那一路时车端 CORS 暂停（`paused` 为 `tablet`） |
| 平板 USB 线转发 | 同一份串口数据也可以走 USB 数据线：平板 USB-A 经 A 转 C **数据线**插板子 **J17**（USB3.1 Type-C 1，只能当从机的那个口；J16 是 adb / 烧写口，不用），板子当 USB 设备。`rtk_node` 启动时 `usb_gadget.ensure` 在 J17 的控制器 `fc400000.usb` 上建 CDC-ACM 虚拟串口（gadget `um982_relay`，VID/PID `1d6b:0104`，不存闪存、每次启动重建；控制器被别的功能占着就不动、状态里写明），读 `/dev/ttyGS<N>`（`gnss_bridge.TabletUsbSerial`，`RK3588_RTK_USB_DIRECT` 改：`auto` 默认、`/dev/ttyGSN` 只读这个节点、空字符串不开；`RK3588_RTK_USB_UDC` 改控制器）。平板「UM982 转发」1.5.0 起在「RK3588 车」里选「经 USB 数据线发送」，原样写串口字节。单向、不鉴权；USB 不丢帧，**车停着**（接收机测的水平速度 < 0.05 m/s）且 USB 已连续出数据 1 s 时从 WiFi / 蓝牙 / CAN 换到 USB，车动着不换（换路要重来钟差）；USB 2 s 没数据照常换回别的路。用 USB 那一路时车端 CORS 暂停（`paused` 为 `tablet`）。状态在 `/gnss/status` 的 `tablet_usb`：`device`、`open`、`connected`、`udc`、`opens`、`hangups`（平板拔线次数）、`bytes_in`、`error`、`rtcm_lines`（收到的 CORS 改正数行数，用 USB 那一路时才计）、`rtcm_age_s`（最近一行改正数到现在的秒数，没收到为 null）、`raw_error`（录原始字节出错的原因，没出错为 null）。**录原始数据（2026-11-26）**：接收机 COM2 常开原始观测（OBSVMB / OBSVHB 5 Hz）和星历，只走这根 USB 线（CAN 不转）；平板 1.5.0-can500k-921600-rtcm 起还把自己连 CORS 收到的改正数每帧编成一行 `$RTCM3,<大写十六进制>\r\n` 插进这根线的字节流，只插在接收机一条消息的末尾（不劈开接收机的帧和行），车端解析器只计数不解析。`rtk_node` 把 USB 线收到的全部原始字节攒 0.1 s（或 16 KB）发 `/gnss/usb_bytes`（`std_msgs/UInt8MultiArray`），作业记录录这个话题并多留开始前 120 s；`radar_system/tools/usb_raw_extract.py <segNN>` 拆成 `um982.bin`（接收机原样字节）、`base.rtcm3`（基站改正数，CRC24Q 校验过）和 `summary.json`，事后精算用。车端现在不用原始观测和这些改正数定位 |
| 手动 | 输入 IP，记住上次成功的地址 |
| 车自己发热点 | 车可以切成自己发 WiFi 热点（`radar_system/car_network.py`，参考 SWOZI）：热点名 `RTKCAR-XX-XX`（WiFi 网卡 MAC 末两字节）、开在 5 GHz 36 信道（车上 WiFi 和蓝牙是同一块芯片，避开平板蓝牙转发用的 2.4 GHz；5 GHz 起不来自动退回 2.4 GHz 并在 `tel.network.error` 写明原因，`RTK_HOTSPOT_BAND`=`bg`/`a`、`RTK_HOTSPOT_CHANNEL` 可改；平板要支持 5 GHz WiFi 才连得上）、WPA2-CCMP、不开 PMF（有的平板 WiFi 驱动连不上 PSK-SHA256），每辆车一个固定密码，不写在代码里（仓库公开）：运行环境 `RTK_HOTSPOT_PSK`（8–63 位）设了就用它，没设就沿用车上已有热点配置的密码，新车第一次建热点时随机生成 10 位（不含 i l o 0 1）；车端服务起来时会把已有的热点配置对齐到这个密码、加密方式和频段、车的地址固定 **192.168.42.1**，热点不通外网，平板差分用自己的 4G 连 CORS。名字、密码、地址在 `hello.network` 里。切换用上行 `network` 指令，见下文「切换车的 WiFi 方式」 |

车名来自环境变量 `RK3588_CAR_NAME`，缺省为主机名。

## 通道

| 通道 | 用途 |
|---|---|
| `ws://车:8088/ws` | 双向 JSON 文本帧：下行 `hello` 一次＋`tel` 10 Hz；上行指令 |
| `POST /api/motion/stop` | 急停的第二条路：WebSocket 卡住时 app 同时走 HTTP |
| `GET /app/beacon` | 返回与 UDP 发现广播相同的 JSON，只读；app 探测网关是不是车 |
| `GET /app/jobs` | 作业记录列表（`radar_system/job_files.py`，记录本身见 `job_recorder.py`）：`jobs` 新的在前，每条 `name`、`id`、`label`、`created`、`result`（作业结束才有）、`segments`、`open`（还有段没收尾）、`bytes`、`updated`（job.json 修改时刻，作业暂停后继续会追加新段，app 据此重新下载）。只读 |
| `GET /app/jobs/<name>.tar` | 整个作业目录打成 tar（里面的 bag 已 zstd 压缩，tar 不再压），`Transfer-Encoding: chunked` 边打包边发，结尾 0 长度块到了才算完整。app 在车空闲时把结束的作业下载到平板（`Android/data/com.rk3588.follow/files/jobs/`），不连车也能拿去分析；目录里的 `README.md` 说明每个文件和话题 |
| `DELETE /app/jobs/<name>?updated=<updated>` | App 确认后删除车上的一个原始作业目录，平板副本保留。`name` 按 UTF-8 URL 编码；`updated` 必须等于列表值。返回 `{"ok":true,"deleted":"<name>"}`；拒绝浏览器 Origin（403）、无效版本（400）、不存在/软链接/非法路径（404）、正在记录/已更新/车辆非静止/有未结束任务（409），存储失败为 500。App 批量依次发请求，中途失败报告已完成数；下载和删除互斥 |
| `GET /app/upgrade` | 车端升级（`radar_system/upgrade_http.py`，打包、验签、激活见 `deployment/upgrade.py`）：`current`、`previous`（各带 `release_id`、`source_commit`）、`releases`（车上已有的发布，新的在前）、`supported`（当前版本带升级公钥才能用 app 升级）、`running`（升级临时单元在跑）、`last`（上一次升级：`state` = queued / checking / activating / health / done / failed / rolled_back，`message`、`error`、`release`、`from_release`） |
| `POST /app/upgrade/package` | 请求体是 `.rkup` 原样（必须给 `Content-Length`，≤ 64 MB）。`.rkup` 是 zip：`info.json`（显示用）、`release.tar.gz`（发布目录）、`release.sig`（Ed25519 签名）。车用**当前版本**里 `deployment/upgrade_pub.pem` 验签，通过才解包、按清单校验、放进 `/opt/rk3588/releases/<release_id>`，不激活。回 `release_id`、`source_commit`、`current`（是否就是现在的版本）；签名或内容不对回 400 `invalid_package` |
| `POST /app/upgrade/apply` | `{"release_id": "…"}`：车空闲（底盘在线、静止、运动模式 IDLE / ESTOP、没在作业，同差分账号）才开始，不然 409 `vehicle_not_idle`。由 `systemd-run` 起临时单元 `rk3588-upgrade`：冒烟测试 → 切换版本、重启全部服务（app 会断开 30–60 s）→ 服务全部在跑、网页能应答并稳住 10 s 才算成功，60 s 内做不到自动回到原版本再启动。回 202 后 app 轮询 `GET /app/upgrade` 看 `last` |
| `POST /app/upgrade/rollback` | `{}`：回到上一版本（`previous`），条件和过程同 apply |
| `GET /api/rtk/cors` | CORS 配置摘要、连接开关能力及运行状态，不返回密码 |
| `POST /api/rtk/cors` | 保存账号，或以 `action: disconnect / connect` 断开／重新连接车端 CORS |

## 下行

`hello`：`v`、`name`、`session`、`car`（`front_m`/`rear_m`/`half_width_m`/`wheelbase_m`/`track_m`/`max_steer_deg`/`min_turn_radius_m`/`drive`（车端现在只发 `differential`：两后轮差速、能原地转，`min_turn_radius_m` 是跟踪圆弧的最小半径、没有前轮转角；`ackermann` 前轮转向是 2026-11-23 删掉的旧车，App 仍认）/`nozzle_x_m`、`nozzle_right_m` 水泵（喷头）在后轴前、车中线右多少米，车体系原点后轴中心、x 前 y 左；差速车所有作业都按它压线，app 的「对准点」优先）、`speed_tiers`（手动三档 m/s）、`straight`（IMU 定向直行：`speed_mps` 固定车速 0.8、`tolerance_deg` 目标精度 1、`abort_deg` 偏差超过就停车 5；旧车端没有这一项，app 不显示直行）、`network`（车热点：`hotspot_ssid`、`hotspot_psk`、`hotspot_ip`；车上没有 WiFi 网卡或旧车端为 null，app 不显示「车的网络」切换）。

`tel`（10 Hz）：

| 字段 | 内容 |
|---|---|
| `seq`, `t` | 序号、车端单调时钟 |
| `link` | `chassis_age_s` 底盘状态多久没更新、`chassis_ok` 底盘连着且没在保持零速 |
| `battery` | `v`、`pct` |
| `motion` | 仲裁 `mode`（IDLE/MANUAL/NAVIGATION/FAULT/ESTOP；底盘仲裁仍保留 FOLLOW 来源，本项目不用）、`healthy`、`fresh`、`reason`、`faults`、`waiting_stationary` |
| `drive` | 实测 `speed`（m/s）、`yaw_rate`、`manual` 是否手动中、`steer_deg` |
| `straight` | IMU 定向直行（`radar_system/heading_hold.py`，只用 `/imu/data` 偏航角，RTK 不参与）：`imu_ok` IMU 偏航 0.2 s 内有更新、`yaw_deg` 当前 IMU 偏航（相对值，上电为 0）、`state`（`idle` 从没开过 / `running` / `stopped`）、`session` + `run` 这次作业是哪个连接的第几次开始（app 用 hello 的 `session` 认自己的）、`reason` 停车原因（`user` 点了停止、`no_imu` 开始时没有 IMU 航向、`imu_stale` IMU 中断、`deviation` 偏差超过 `abort_deg`、`command_timeout` 0.75 s 没收到 go、`estop`、`manual` 摇杆或网页接管、`disconnected` 平板断线、`chassis` 底盘不收指令）、`target_deg` 锁定的目标偏航、`error_deg` 当前偏差（左偏为正）、`max_error_deg` 这次最大偏差、`within_pct` 偏差在 `tolerance_deg` 内的时间占比、`elapsed_s`、`speed`/`wz` 此刻发给底盘的车速和角速度。车端没有这个功能时不带这一项 |
| `rtk` | RTK 接收机（`rtk_node`）：`fix`（FIXED/FLOAT/SINGLE/NONE，与融合的取舍一致：FIXED 只指 `NARROW_INT`，`WIDE_INT`/`L1_INT` 归 FLOAT；解算状态不是 `SOL_COMPUTED` 按 NONE）、`sats`、`diff_age`（秒，无差分为 null）、`sigma_h`（米，接收机报的水平 1σ；单天线取接收机 `$GNGST` 的纬经度精度，没有 GST 时为 null）、`heading_ok`（双天线测向整周固定，且测向基线长度 `baseline_m` 在 0.35–0.45 m 之内（`um982.HEADING_BASELINE_MIN_M`/`MAX_M`）；不要求两根天线的位置也是 RTK 固定解；范围外——室内转发器几毫米、模糊度固定错的长度——不算）、`baseline_m`（测向长度）、`receiver_ok`、`antenna_mode`（`dual` UM982 双天线 / `single` 平板转来的单天线流动站：收到 `$INS.NAVI` 认出，定位取它 5 Hz 的 `$INS.NAVI`（固定 / 浮点看同一台接收机的 GGA），装在右天线位置，没有测向；`antennas.ant1.source` 为 `INS.NAVI`；精度取接收机 GST，没开 GST 时 `sigma_h` 为 null）、`pdop`（接收机 GSA 报的 PDOP，2 s 内没有为 null；单天线 PDOP 小于 3 才可信，3 及以上车端不用这帧定位，`line.pose.reasons` 最前面是 `pdop_high`，没收到 PDOP 是 `pdop_missing`，App 按它说真实原因）、`source`（接收机数据从哪来：`usb` 车上串口 / `tablet` 平板经 WiFi 转发 / `bluetooth` 平板经蓝牙转发 / `can` 平板经 CAN 转发 / `tablet_usb` 平板经 USB 数据线转发（板子 J17，见 `gnss_bridge.TabletUsbSerial`），见上文「平板串口转发」「平板蓝牙转发」「平板 CAN 转发」；旧 RTK 节点为 null）、`tablet_connected`（平板转发连着，WiFi、蓝牙、CAN 或 USB 线）、`ntrip`（`configured`/`connected`/`error`/`age_s`/`paused` 车端 CORS 暂停的原因：`tablet` 数据来自平板、差分由平板自己连，没暂停为 null）、`antennas`（`ant1` 主天线 BESTPOS、`ant2` 副天线 BESTNAVH：`sol`/`fix`/`sats_used`/`sats_tracked`/`age_s`；`ant2` 另有 `offset_m` 两天线固定解的平面实时距离（东、北，不算高差）、`consistent` 保留为 null）、`heading`（测向解：`sol`/`fix`/`sats_used`/`sats_tracked`/`length_m`/`pitch_deg`/`sigma_deg`/`ref_m` 两天线固定解的平面实时距离（只作显示，不参与判定）/`valid`（同 `heading_ok`）/`yaw_deg` 双天线测出的车头方向，度，东为 0、逆时针为正，已扣安装偏差，与 `/gnss/heading` 同一换算；只在 `valid` 为 true 时有值，否则 null，app 不得显示无效测向的角度） |
| `line` | RTK 走直线（`line_node`）：`phase`（IDLE/ORIENTING 单天线定车头/SELECTING/RUNNING）、`antenna_mode`（融合正在按哪种天线算）、`message`、`cruise`、`motion_mode`、`points`（原来是定点画线的 A/B 点，2026-11-22 删了，恒为空对象）、`pose`（`x`/`y`/`yaw_deg`（东为 0 逆时针）/`speed`/`quality`/`usable`/`sigma_xy`/`sigma_yaw_deg`/`reasons`）、`track`（`state`/`reason`/`e` 横偏米（行进方向的左侧为正）/`heading_err_deg`/`s` 沿线米/`length`/`v_cmd`（倒车为负）/`rms`/`max`/`gear` forward 或 reverse/`section` 第几段/`sections` 共几段/`switching` 在换向点等车停稳/`pivoting` 差速车正在原地转向）、`last_result`（上一条 line/route 指令的执行结果，按 `id` 对应）；走路线另见下一行 |
| `line`（路线） | `task`（route = 当前或最近一次跑的是路线；还没跑过为 line）、`origin`（本地坐标原点的 [纬度, 经度]，融合还没有有效定位时为 null；`line_node` 每次启动取第一次有效定位，原点会变，路线存经纬度所以照样对得上）、`antenna`（主天线最近一次定位：`x`/`y` 本地米、`sol`、`sigma` 米；超过 2 s 没更新为 null。融合位姿不可用时 app 用它画车的位置）、`route`（车上存的路线，换算到当前本地坐标：`kind` points/circle、`points` [[x,y]…]、`closed`、`center`、`radius`、`clockwise`、`laps`、`turn_radius`、`cruise`、`turn`（同 route 指令）、`rev` 版本号、`length` 路线长度米（不含接入段；连线路线是连线本身）、`problem` 画不成的原因（null 表示可以跑）、`cover` 连线路线才有：`drive_m` 压过全部连线实际要开的路程（含倒车补角，不含接入段）、`cusps` 换向次数、`corners` 掉头补角的拐角数；画不成为 null）、`route_limits`（`min_radius` 能稳定跟踪的最小转弯半径、`max_points`、`max_laps`、`max_entry_m`、`body` 连线路线压线用的车身 [后轴中心到车头, 到车尾, 半宽] 米、`drive` 同 hello、`nozzle_x`、`nozzle_right` 差速车按水泵压线时水泵在后轴前、车中线右多少米（共享配置 `drive.nozzle_x_m`、`drive.nozzle_right_m`，app 没带对准点时用它；阿克曼车为 null，仍按车身中心）、`turns` 差速车连线路线急弯可选的转法 `["pivot", "arc"]`（阿克曼车和旧车端为 null / 没有，app 不显示「急弯转法」）、`route_nozzle` 差速车为 true：开始作业、补画预览可以带 `nozzle`（水泵可以在侧面，见 route 指令；旧车端没有这一项，app 照旧按 `nozzle_x`）。`start_ends` `["auto", "first", "last"]`：开始作业可以带 `start_end`、场地规划的 `job.start_end` 车端认（旧车端没有这一项，app 不显示「从哪头开始」）。差速车的 `cover` 另有 `pivots` 原地转向次数，`corners` 是原地转向的拐角数、`cusps` 是倒车换向次数） |
| `line`（诊断） | `diag`：`kappa_cmd` 下发曲率、`kappa_act` 车实际走出的曲率（融合角速度 / 车速，车速 < 0.05 m/s 为 null；车头坐标左转为正，1/m）、`yaw_rate` rad/s、`rtk_along_m` / `rtk_left_m` 最近一次 RTK 固定解与融合在同一时刻推算的主天线位置之差（车体系沿车头 / 向左，米；超过 1 s 没有新的固定解为 null）、`position_outliers` 融合里位置离群（降权或拒绝）次数、`position_resets` 位置重置次数、`jumps` 本次开机以来的定位跳动次数。只读，app 的诊断页画曲线用 |
| `line`（定位跳动） | `rtk_events`：最近 20 次定位跳动（RTK 固定解与融合推算差 3 cm 以上，间隔不到 1 s 的算同一次）：`id` 这次开始的时刻（车上单调时钟，同一次在每帧里重复出现）、`x`/`y` 车当时的本地坐标、`lat`/`lon`、`d` 最大差值米、`left` 向左分量、`dur` 持续秒、`age_s` 距今秒。只在融合本来是固定解、可用于控制时记。app 按经纬度累计，在地图上标出反复跳动的地点 |
| `line`（车身姿态） | `attitude`：`roll_deg` 横滚、`pitch_deg` 俯仰、`yaw_deg` IMU 偏航，度，ROS REP-103 车体系（x 车头、y 左、z 上）：横滚左侧抬起（右侧压低）为正，俯仰车头压低为正，偏航左转为正（−180…180）；`source` 为 `imu_madgwick`（旧车：`imu` 组件是 ROS 2 `imu_filter_madgwick`，gain 0.01，读底盘原始 `/imu`，发 `/imu/data`）或 `hda536t`（Gen5：`imu` 组件是瑞芬 HDA536T 驱动，姿态是传感器自己算的，偏航上电为 0），这一项只给 app 显示（填了天线高度时融合用同一份横滚俯仰做倾斜补偿，见下一行）；0.5 s 没有新姿态或车端没有 `imu` 组件时为 null。没有磁力计，`yaw_deg` 没有绝对参考：0 大致是 `imu` 组件启动时的车头方向，随陀螺零偏漂移（实测静止约 3°/分钟），组件重启归零；旧车端没有这一项。绝对航向：`rtk.heading.yaw_deg`（双天线，只在固定时有）、`pose.yaw_deg`（RTK 融合，控制用）|
| `line`（倾斜补偿） | `tilt`：融合按 IMU 横滚俯仰把 ANT1 的三维杠杆臂投到水平面（`docs/GNSS_FUSION.md`「倾斜补偿」）。`height_m` 天线相位中心离地高度（`~/rtk/fusion.json` 的 `antenna_height_m`，0 表示没填、不补）、`active` 这会儿在不在补、`reason` 没补的原因（`no_height` 没填高度 / `attitude_stale` 0.2 s 没有新姿态 / `too_steep` 横滚或俯仰超过 15° / `imu_mismatch` IMU 已不用 / `receiver` 单天线：接收机输出的坐标已按它自己的杆长做过倾斜补偿，车端不补，`blocked` 同时挡住坡度开关），`active` 时再给用的 `roll_deg` / `pitch_deg`（度，REP-103）和补偿量 `forward_m` / `left_m`（天线水平位置比平地时偏了多少，车体系前、左，米），不在补时这四项为 null。没补只降级：`pose.reasons` 加 `tilt_uncompensated`（没填高度时不加），不影响 `usable`。旧车端没有这一项（null） |
| `line`（实时推算） | `estimation`：只读透传融合与直线/圆弧控制器的实时推算来源（旧车端没有这一项）。融合层：`rtk_trusted` 双固定且基线合格、`position_antenna`（`main` / `second` 融合是否切副天线）、`antenna_corrected_m` 直线切副天线时的挪回量、`hold_age_s` / `hold_limit_s` 断星推算维持已用秒数与上限、`speed_source`（`wheel` / `gnss_doppler`）、`yaw_source`（`imu` / `wheel`）。行驶中（非切换、非原地转）另带 `straight`（直线 IMU 为主：`active`/`law`/`weight`/`mode`（`rtk` 或跳点冻结 `imu`）/`locked`/`rtk_accepted`/`rtk_gate`（卫星门槛原因：`ok`/`precise`/`sigma_high`/`sats_low`/`pair_high`/`low_sats_pair`/`baseline_out`/`quality_settling`/`not_fixed`/`position_untrusted`/`quality_gate`）/`rtk_precise`（σ ≤ 2 cm 精度必用）/`poor_sky` 楼下信 IMU 模式/`poor_sky_exit`/`grass` 草地模式/`ground_a`/`position_follow`/`pull_boost`/`antenna` 主或副天线/`source` 开头换算来源（`learned` 这条线开头按融合车头攒够样本学的 / `partial` 车头还靠测向、测向基线不对时用这条线已攒的；不借别的线，没有跨线记忆）/`baseline_ok`/`fast`/`e_imu_m`/`e_rtk_m`/`diff_m`/`beta_deg`/`crab_deg`/`err_deg` 内环偏角/`bias_deg` 外环掰角/`fit_points` 拟合点数/`fit_sigma_deg` 拟合角度误差/`imu_only_s`/`jumps`/`sigma_lp_cm`）或 `arc`（圆弧 IMU 为主：`active`/`weight`/`partial`/`radial_source`（`rtk_paired` / `rtk_slow` / `imu_hold`）/`radial_rtk_weight`/`good_sky`/`holding`/`rtk_ok`/`e_imu_m`/`e_rtk_m`/`jumps`） |

`network`（车的 WiFi 方式，`car_network.CarNetwork.status`，每秒查一次）：`mode`（`hotspot` 车自己发热点 / `client` 连存着的 WiFi / null 没有 WiFi 网卡或查不到）、`ssid` 现在的 WiFi 名（车热点时是热点名）、`hotspot_ssid`、`hotspot_ip`、`busy` 正在切、`error` 上一次切换没成功或自动切回的原因、`revert_to` + `revert_in_s` 刚切过去、等平板连上来（这么多秒内没有新的 app 连接就切回 `revert_to`）。不含热点密码。旧车端没有这一项。

`rtk` 超过 2 s、`line` 超过 1.5 s 未更新时只发 `{"stale": true}`，界面不得显示旧的定位等级或偏差。

`ack`：`{"type":"ack","id":…,"cmd":…,"ok":…,"message":…}`；`pong`：原样带回 `t`。不认识的指令（包括已去掉的 `follow`、`select_target`）回 `ok=false`。

## 上行

| 指令 | 字段 | 车端处理 |
|---|---|---|
| `drive` | `throttle`、`steer`（-1..1）、`tier`（low/med/high）、`seq` | 按档位与共享运动学换算成 vx/wz，走与网页相同的 `apply_manual`；比例小于 2%（`STICK_DEADBAND`）当 0；乱序旧指令丢弃。app 1.9 起不分档：固定发 `high`，油门、方向已按摇杆行程过曲线（刚出死区约 0.025，推一半约 0.2，推满 1） |
| `straight` | `action`（go/stop）、`run`（app 每点一次开始换一个，≥0 整数）、`seq`、stop 可带 `id` | IMU 定向直行：go 每 50 ms 发一次；新的 `run` 按那一刻的 IMU 偏航定目标，车速按 0.5 m/s² 升到 `hello.straight.speed_mps`，方向按延迟补偿（Smith 预估：底盘转向延迟 0.44 s）后的预估偏差算，`kp` 2.2、`ki` 1.0、`kd` 0.4，限 ±0.35 rad/s，细节见 `heading_hold.py`；车端自己的 web 进程卡住时先等 IMU 回调追上 0.15 s 再判 IMU 中断。走 MANUAL 控制权和 `apply_manual`（与摇杆同一条路，乱序旧指令丢弃），0.75 s 没收到 go 就停；停了同一个 `run` 不会自己再开，要换 `run` 重新开始。stop 回 ack，停车原因看遥测 `straight.reason`。摇杆、网页方向键的手动指令一来就接管（`manual`）。go 只在出错时回 ack |
| `estop` | — | 先清零手动，再锁存 ESTOP，不等其他操作的锁 |
| `reset` | — | 健康且停稳时复位 |
| `ping` | `t` | 回 `pong`，app 用来量往返延迟 |
| `network` | `mode`（`hotspot` 车自己发热点 / `client` 连存着的 WiFi）、`id` | 切换车的 WiFi 方式，见下文「切换车的 WiFi 方式」。车在行驶（NAVIGATION/MANUAL）、有作业（`line.phase` 不是 IDLE）、IMU 直行中、车速 > 0.05 m/s 时回 `ok=false` 和原因；已经是这种方式、正在切也回 `ok=false` |
| `route` | `action`（set/start/start_current/clear）、`route`（set 必带，start 可带：带了就先保存再开始）：`kind`（`path` 连线路线，app 默认：操作员点的点按连线顺序走直线，没连回起点就走一遍不绕圈；`circle`；旧版 `points` 自动圆弧过弯）、`points`（≤400 个，本地 ENU 米）、`closed`、`center`、`radius`、`clockwise`、`laps`（1–10，开放路线只跑一次）、`turn_radius`（米，1–20）、`cruise`（0.1–1.0 m/s）、`turn`（差速车连线路线急弯的转法：`pivot` 停车原地转向、倒车助跑回拐角；`arc` 圆弧掉头（2026-11-27 起没有这个字段时是它），只往前、不停车，按 `turn_radius` 绕过去接到下一条边上，见 docs/DIFFERENTIAL_DRIVE.md；阿克曼车、圆不管）、`entry_turn`（差速车进线转法，开始作业、从起点开始、续画 / 补画都按它：`arc` 圆弧，按 `turn_radius` 只往前开上线、不停车，没带也是它；`pivot` 原地转向对准助跑起点；车已顺着线时两种都直着进）、`entry_space`（米，0–50：车停在助跑起点时车尾后方有多少空地；不带或 0 当无限长；2026-11-28 起不影响走法，照存照回传）、`entry_runup`（米，1–5，默认 2：圆弧进线后的直线助跑；圆弧掉头尽量在场内一侧转、转完接上它）、`nozzle`（start / start_current 可带，差速车：`{"forward": 前, "right": 右}` 米 = app 的「对准点」即喷头位置，|forward| ≤ 1.5、|right| ≤ 1.0，超出直接拒绝；连线路线、圆都按它压线、记进任务（续画、补画照用）。喷头在侧面时喷头沿连线走、正好压线：缓弯不停车，后轴被喷头拖着走（往喷头那侧拐约 58° 以内、往另一侧约 14° 以内，按后轴曲率不急过 `min_radius` 算；app 的两点弧线就是这样一段开到底），急弯停车「原地转 → 直线挪 → 原地转」到下一条边的助跑起点；差速车连线路线的最后一个点喷头正好停在点上（不再多走 5 cm，最后一段停车容差 5 mm，同拐角）；圆的后轴半径 √(R²−前²) ± 右。不带用共享配置的水泵（`route_limits.nozzle_x`、`nozzle_right`），也记进任务）、`start_end`（只有 start_current 可带，2026-11-29：开放路线从哪头画：`auto` 车端按接入用时挑（不带也是它）、`first` 从第 1 个点画到最后一个点、`last` 从最后一个点反着画到第 1 个点；圆、闭合路线带 first / last 回「圆和闭合路线没有端点」；选的记进任务，接入时偏离重新接入照用；车端认不认看 `route_limits.start_ends`） | 转发 `/line/command`（`route_set`/`route_start`/`route_clear`），结果同样看 `line.last_result`。车上把路点换算成经纬度存进 `~/rtk/route.json`。几何见 `radar_system/route_plan.py`：`path` 要让车身中心（车长中点，后轴前 (front−rear)/2）压过全部连线：缓弯（车身中心离拐角 ≤ 5 cm）直接转过去；急弯掉头补角——车身中心开过拐角 5 cm，整车开出拐角（车尾也过 5 cm）后倒车一次、车头摆向下一条边，再往前开上下一条边，三段都可打方向，在"前进-倒车-前进"里按 Reeds-Shepp 取最短（90° 多开 R·π/2 ≈ 3.0 m、换向 2 次），不要求拐角两边的线有多长；起步用 Reeds-Shepp 最短路径（可以倒车）开到第一段延长线上、车身中心到第 1 个点前 0.5 m 对正，已压在延长线上就直接开过去（app 用同一算法画预览、做仿真）。`points` 拐角按 `turn_radius` 圆弧过渡，圆从最南点出发，二者用 Dubins 接入段（只前进，最长 30 m）。然后申请 NAVIGATION；跑完停在终点。`start_current`（app 的「开始作业」）不分起点终点：从离车最近的地方开始、跑完整条路线（圆和闭合路线绕完整圈回到起步处；开放路线两头各按真要走的进线估时，从省时的那一头画到另一头，一样快挑离喷头近的，2026-11-29 起，原来只看哪头近），差速车进线按 `entry_turn`（车已顺着线就直着开进来 / 直着倒到助跑起点，要转的圆弧或原地转），见 `route_plan.plan_current`、docs/DIFFERENTIAL_DRIVE.md。NAVIGATION 默认不经过雷达防撞（底盘驱动参数 `navigation_uses_lidar`，遥测 `motion.nav_lidar`）。运行中停止用 `line` 的 stop；定位丢失暂停后，定位连续可用 1 s 自动从暂停处继续（`line.message`「定位恢复，自动继续」），也可以再发 route start。测向浮点（无效）时航向靠陀螺维持：主、副天线都是固定解、航向 1σ ≤ 2° 就照样走，`line.pose.reasons` 带 `gyro_hold` |
| `line` | `action`（只有 stop）| 转发 `/line/command`，停止当前任何任务（路线、场地作业、定车头）；ack 只表示已转发，执行结果看遥测 `line.last_result`。原来的 A→B 定点画线 mark/start/clear 2026-11-22 删了，发了回「line.action 必须是 stop」；遥测 `line.points` 保留为空对象 |

## 切换车的 WiFi 方式

用 NetworkManager：车热点是单独一个连接配置 `rtk-car-hotspot`（2.4 GHz、`ipv4.method shared`、地址 192.168.42.1/24，没有就建），其它 WiFi 配置（pattern、手机热点……）一律不动。

1. app 发 `{"type":"network","mode":"hotspot"}`，车先回 ack（`ok=true`），1.5 s 后才动网卡，平板来得及收到回复。
2. 切到热点：打开 `rtk-car-hotspot` 的自动连接、启用它；切回 WiFi：关掉它的自动连接、停用它，让 NetworkManager 按优先级连存着的 WiFi。自动连接跟着方式走，车重启后还是上次选的方式。
3. 切换要断网 10–30 s。切好以后 120 s 内要有新的 app 连接（`/ws`），否则自动切回原来的方式，不会把人锁在车外面；`tel.network` 带倒计时，自动切回后 `error` 写原因。切换失败（比如网卡不支持热点）立即切回，`error` 写 nmcli 的报错。
4. 车载屏幕的「网络」一行写现在的方式和热点名，切换中另起一行写倒计时。

平板这边：连车热点时平板没有外网（差分用 4G），安卓会把默认网络放在 4G 上，发给车的连接（app 的 `/ws`、HTTP，平板串口转发的 TCP 48622）要绑到 WiFi 上才到得了车；CORS 照旧走默认网络。

## 安全约定

### CORS 连接开关

`GET /api/rtk/cors` 的 `actions: ["disconnect", "connect"]` 表示支持连接开关；旧服务没有此字段时 App 禁用开关。`configured` 表示车端保留有效账号，`enabled` 表示持久配置是否启用连接，`revision` 标识配置版本。`ntrip` 是 RTK 节点实际状态，`rtk_stale` 为真时不得用它确认操作已完成。

断开请求体仅为 `{"action":"disconnect"}`，重新连接仅为 `{"action":"connect"}`。这两种请求不带密码，不接受额外配置字段，不替换账号。未配置账号返回 `400 / not_configured`。仍沿用停车检查：底盘在线且数据新鲜、速度绝对值 ≤ 0.02 m/s、运动模式 IDLE／ESTOP、没有自动任务；不满足返回 `409 / vehicle_not_idle`。携带浏览器 `Origin` 的请求仍返回 403。

车端在同一个权限 600 的 `ntrip.env` 中原子写入 `NTRIP_ENABLED=0/1`。省略此项的旧账号默认启用；主动断开后 RTK 热重载停止当前 NTRIP socket 和重试，保留串口读取、GNSS 原始数据与账号，服务重启也不自动重连。重复相同开关操作不改 revision、不重启客户端。重新应用完整账号配置会设为启用。

HTTP 200 的 `status: pending_reload` 只表示请求已保存。App 要等新鲜遥测里的 `rtk.ntrip.config_revision` 与回执一致，且 `enabled=false`、`connected=false`、`config_error=null`，才显示已断开。重新连接要等同版本 `enabled=true` 确认加载，随后继续区分连接中与已连接。旧 RTK 节点没有上报 `enabled` 时编码器省略此字段，不将缺失字段当作主动断开；原有 WebSocket 协议版本保持 v1。

### 车辆操作

- 摇杆按住时 app 以 50 Hz 发 `drive`；松手立即发一次 0。车端 0.75 s 收不到新指令自动停。
- IMU 定向直行开着时 app 以 50 Hz 发 `straight` go（不用按住），点停止发 stop；平板断线、0.75 s 收不到 go、急停、摇杆接管都会停，IMU 中断或偏差超过 5° 车端自己停。保证的是 IMU 读数稳在 ±1°，IMU 零偏漂移会让真实车头跟着偏（2026-09-30 实车 HDA536T 静止 84 s 漂 0.02°）。
- WebSocket 断开时，若该会话开过车，车端立即清零。3 s 收不到任何上行消息（app 每秒 ping）即判断线。
- 急停同时走 WebSocket 与 HTTP。复位必须单独操作，急停不会被任何指令自动解除。
- 所有速度、转角上限由车端共享配置决定，app 只发比例。
- 走直线、走路线运行中：定位不可用立即停车并暂停，定位连续可用 1 秒后自动继续；人工暂停、重启恢复和控制权中断必须明确继续，急停/故障还须先复位。指令超时仍作用于 NAVIGATION，雷达防撞是否参与由 `motion.nav_lidar` 表示。融合在丢失固定解后还会用陀螺和轮速推算 0.5 s 才判定不可用，0.5 m/s 时从失锁到停稳约 0.4 m。


## 路线人工暂停、续画、补画（App 1.7.0）

`line.operations.actions` 为新能力开关。旧节点不发此字段时，App 禁用新增操作。`operations` 还包含 `durable`、`spray_supported`、`error`、`job`、`history`、`elements`、`preview` 和 `execution`（本次实际执行路径）。过期 `line` 不携带这些状态。

新增 `route.action`：

- `pause`：带 `route_rev`、`job_id`。人工暂停独立于定位故障恢复，phase 先为 `PAUSING`，持续零速，停稳后 `PAUSED` 并释放 NAVIGATION。
- `preview`：带 `route_rev` 和 `operation`。resume 需 `job_id`、可选 `overlap_m`（0–0.5）；rework 需 `element`、`from_m`、`to_m`（按所选元素的方向起算，至少 0.2 m；圆从起点（最南点）顺着画的方向量）。差速车连线路线、圆的 rework 按水泵压线，可带 `nozzle`（同 route start）；没带用原任务记的水泵，再没有用共享配置的水泵。水泵在侧面时后轴与边平行横移、水泵正好压过所选范围，接入与开始作业相同（水泵离起点 0.5 m 内倒车助跑，更远原地转开过来），助跑与补画段接成一段、起点处不停车。预览不驱动车。
- `resume` / `rework`：带 `route_rev`、`preview_token`；resume 另带 `job_id`。车端核对原点、路线/任务、车辆参数、停稳/定位和车辆位置；预览有效 60 秒，移动超过 0.10 m 或转动超过 5° 须重算。重复 token 不重复启动。

ack 仍仅表示转发，执行结果用 `line.last_result.id` 关联。预览通过 `operations.preview.request_id` 关联请求，返回 token、目标范围、接入路径和长度；接入最长 30 m。执行时的路径通过 `operations.execution.sections` 给 App 显示。

`job` 包含 ID、kind（route/rework）、state、reason、cursor_m、total_m、can_resume。任务路径及方向按经纬度持久化到 `route_path + '.task.json'`，每秒及状态转换时原子保存；重启恢复待继续状态。人工暂停和中断任务禁止被 set/clear/start 覆盖，需显式继续或结束。`line stop` 结束当前任务；结束补画会恢复原任务的待继续断点。完成与恢复父任务在一次原子写入中提交，最近 20 次结果保留在 history。

当前 `spray_supported=false`，cursor_m 是车辆规划路径进度，含原路线接入/掉头，不是已喷漆长度；重新接入不重复增加原任务进度。新功能没有新增泵阀驱动或自动避障能力。突然掉电可能重走最后一秒未落盘的范围，恢复后不自动开车。写入失败不会阻止停车，确认续画/补画时写入失败不会申请控制权。

### 整场断点内局部补画（App 1.9.1）

沿用 `preview/rework/resume`，能力标识 `operations.actions` 增加 `field_rework` 和 `end`。新整场任务将完整原图纸保存为经纬度快照，保留原图形 ID、折线边编号和圆弧起角方向。升级前没有图纸快照的任务仍可按原路径续行，但不宣告局部补画能力。当前补画子任务不再接受嵌套补画。

暂停整场且确认停稳后，`operations.elements` 提供 `id`、`name`、`length_m`、`kind`（polyline/circle/arc）、`source_element_id`、`source_edge_index` 和图纸采样 `points`；`operations.context` 给出完整原图背景。`id` 仅供界面列表使用，执行以原图形及边编号为准。选边任务可显式补画原图其他线，父任务的选择范围及原执行路径保持不变。

```json
{"type":"route","action":"preview","operation":"rework","route_rev":7,"job_id":"原整场任务 ID","element_id":"boundary","edge_index":0,"from_m":5,"to_m":10}
```

`edge_index` 是折线边的零起始编号；圆和圆弧使用 null。`from_m/to_m` 按原图纸方向及喷头目标线长度量取，区间至少 0.2 m；全圆从图纸起角沿正向起算。车端先裁切目标图形，再按原喷头安装偏移重算后轴路径，并用原边界和真实车身参数规划接入。不能把后轴路径长度直接当圆弧的补画米数。

预览沿用 token、request_id、entry、target、sections、长度与 max_outside_m，另带 `field_plan:true`、完整 `context` 和捕捉车位 `start:[x,y,yaw_rad]`。确认时 `rework` 必须带原 `job_id`、路线版本和 token，外伸需 `allow_outside:true`。任务、原图或车辆参数改变、原点改变、车移动超过 0.10 m / 5°、超过 60 秒或停车条件不满足时拒绝。预览本身不申请控制权。

接受补画前原子保存独立子任务和完整父断点；`job.parent_job_id` 指向父任务。补画的转场为 transit，目标区间为 paint，停车、转向和暂停均不报告 painting。完成或结束补画后原子保存历史并恢复原父任务为待继续，不自动驾驶；操作员再明确预览并确认 resume。补画中暂停、急停、故障或重启保留子任务和父断点。接受状态写入失败不启动，父断点恢复写入失败继续停车并保留可恢复状态。

`route.end` 带 `route_rev` 和明确的 `job_id`，只结束该任务。若结束子补画的请求迟到，而子任务已完成并恢复父任务，则幂等回应且不停止或取消父任务。整场插入补画要求同时支持 `field_rework` 和 `end`；旧端的通用 `line stop` 保持原语义，急停仍无条件生效。


## 整场内场优先规划（App 1.8.0）

`POST /api/field/plan` 为只读规划接口。请求例子：

```json
{"origin":[30,120],"nozzle":[0.30,0.24],"paint_speed":0.5,"transit_speed":0.8,"job":{"boundary":[[0,0],[30,0],[30,20],[0,20]],"elements":[{"id":"edge","name":"边线","kind":"polyline","points":[[1,1],[29,1]],"closed":false}]}}
```

`nozzle` 依次为后轴前伸和向右偏移，来自 App 既有设置；边界与图形均为已定位 ENU 米坐标。支持 `polyline`、`circle`（`center`、`radius`）、`arc`（另加 `start_deg`、`sweep_deg`）和人工 `point`（`center`）。当前需要凸形边界、差速底盘、新鲜可用定位和停车状态。

可选 `job.start_end`（2026-11-29，同 route 指令的 `start_end`）：图纸只有一条线或一段弧（如 app「两点画虚线」）时可以选 `first` 从图形起点（折线第 1 个点、弧的起角）画、`last` 反着画；不带或 `auto` 由规划挑方向。多条线、整圆带 first / last 回「只有一条线或一段弧的图纸能选从哪头开始」；喷头在侧面、弧只能往一边转时选了转不过来的那头回「不能从这头画」。虚线照旧按图形起点量，反着画开泵的位置不变。结果里 `start_end` 回传用的是哪种。

可选 `turn`：转场的掉头方式（`field_planner.TURN_STYLES`）。`pivot` 原地转；`arc` 圆弧（2026-11-27 起不带就是它）——只往前开、按 `turn_radius`（米，不小于车的最小转弯半径，app 给 1.0 / 1.5 / 2.0，默认 1.0）绕弧线接到下一条线，场外 2 m 空地放不下时倒一把；`lock` 方向打满——按车能稳定跟踪的最小半径（`route_limits.min_radius`）前进 / 倒车弧线掉头（Reeds–Shepp，可三点掉头）。`arc` / `lock` 不原地转；弧线最后先沿下一条线直线摆正 0.8 m（场边放不下缩到 0.4 m 或不加，`TURN_ALIGN_M`），往前开进线的那段与助跑 + 刷线合成一段不停车（`paint_from` 相应后移）；实在放不下才在那一处用原地转。`arc` 进圆弧（角球弧等）时另有一种走法：从上一条线的终点只往前开出去、与弧同向按 `turn_radius` 绕一圈，切进这条弧自己的圆，沿圆先转 ≥ 0.6 m 再喷（`field_planner.loop_entry`：先直行、转弯、再直行，切入点按路程最短取）；原来的转场要倒车或原地转、或绕圈更省时就用它，整段一笔不停车。足球场角球弧水泵在右侧只能右转画，于是每个角都是边线画到头 → 继续往前、右转绕一圈 → 接上角球弧接着画（2026-10-03 用户手绘）。这段绕圈的外伸在 `LOOP_SPACE_M`（4 m，用户：「不用担心右边空间」）以内按空地以内排序，R1.0 时车身伸出场地约 2.1 m，`max_outside_m` 照实报告。返回的 `plan` 带 `turn`、`turn_radius`（`pivot` 为 null）、`pivot_count`（原地转次数）、`reverse_count`（倒车段数）；老车端不认 `turn` 时结果里没有这几项、实际按原地转，app 据此提示。

成功返回 `{ok:true,plan:{...}}`。`plan` 包含 token、当前 `start:[x,y,yaw_rad]`、原点和路线版本、划线顺序、车行预览、人工点位、预计时间、`inside` 与 `max_outside_m`。`preview[].outside_spans` 标识有车身外伸的区段；`outside[].body` 是外廓示意。连续曲线及转向的最大外伸通过解析检查求出，预览位置与外场时间为采样估计。每条刷线段在线头前带一段助跑（`field_planner.RUN_IN_M`，1.2 m，同路线作业倒车助跑），助跑不喷；圆弧的助跑后一半沿同一个圆先转起来（`PRE_ARC_FRACTION`），到线头时已是稳态转弯；助跑朝场外时车身最多伸出场地 `Settings.run_in_outside_max`（2 m，需场外空地、拔掉角旗），放不下缩短到 2/3、1/3 或不接；车端内部的 `motions[].paint_from` 是段内从第几米起喷，图形带 `dash`（App「划线线型」）时 `motions[].paint_spans` / `preview[].paint_spans_m` 是这一段要喷的各截，车端只在各截内开泵（见 `docs/FIELD_DASH.md`），`preview` 的车行轨迹包含助跑。预计时间计入每段起步慢走、段间停车与原地转（按 Gen5 实车标定仿真校准）。车身伸出场地不超过场外可用空地 `field_planner.OUTSIDE_SPACE_M`（2 m，用户确认场外有 2 m 空地、作业前拔掉角旗）的走法优先，空地以内的外伸只轻罚、不为几十厘米绕远；超出的仍按原来的重罚，`inside` / `max_outside_m` 照常如实报告。划线顺序从车的当前位置排起：最近邻（从车位置、离车最近的几条线、图纸原顺序分别起手）+ 按顺序选方向的 DP + or-opt / 2-opt 局部搜索（`field_planner.ORDER_EVALS` 次近似评估，按次数不按时间，同样输入在车上和电脑上排出同一顺序），排序估算里每次原地转都计停稳时间；再用真实转场代价细调，车在场外起步时换离车近的线打头比较。足球场上角球弧在画到那个角时顺路画，不会四条边画完再回来补。

```json
{"type":"route","action":"field_start","preview_token":"服务端返回的 token","allow_outside":true}
```

客户端不提交运动路径，Web 服务从短期缓存取得已算路径后转发 `route_field_start`。token 有效期 60 秒，车端再次核对车位（0.10 m / 5°）、原点、路线版本、尺寸和运动状态；需要外场空间的规划要求 `allow_outside:true`。开始前持久保存完整路径、分段速度及场地边界，然后申请控制权。HTTP 计算不会启动车辆。

任务状态增加 `job.field_plan` 和 `job.current_role`（`paint` / `transit`，表示规划用途，不代表喷头已工作；一条线画完后停车、原地转向、等停稳时段号还停在这条线上，此时报 `transit`），以及 `job.painting`（true = 刷线段、过了线头前的助跑、行驶中、正在跟线，不在换段 / 原地转、没暂停；以后喷头开关只按它；助跑期间 `current_role` 也报 `transit`）。暂停与续走沿用版本化断点；整场恢复接入使用同样的内场优先策略，断点在刷线段上时在断点前接同样的直线助跑，水泵回到断点时车已在走，`preview.max_outside_m` 提示接入及剩余路线的外伸，存在外伸时 `route.resume` 也要求 `allow_outside:true`。

此功能不考虑压湿线，不提供障碍物或坑洼地图，也不宣称全局最优。喷头驱动尚未接入，`spray_supported:false`。最小半径、车身外廓、转向速度、加速度和弯道限速来自实际车端配置；允许必要外场，但对外场暴露增加规划代价。


### 选边作业（App 1.8.1）

保持 `job.boundary` 与 `job.elements` 为原始整场图形，使用可选的 `job.selected_strokes` 过滤本次执行范围：

```json
{"selected_strokes":[{"element_id":"boundary","edge_index":2},{"element_id":"centre-circle","edge_index":null}]}
```

折线的边从 0 开始编号；闭合折线最后一边连接末点和首点。圆、圆弧以 `edge_index:null` 选择整个图形，人工点位不可选择为自动作业边。选择在可行性计算前过滤，因此未选中的紧圆弧不会阻止其他边执行。一次可选择 1–80 条；省略 `selected_strokes` 表示整场，显式 null、空列表、未知编号、重复项和错误类型均拒绝，不能回退为整场。

响应增加 `selection_mode:all/selected`，每个 `order` 项增加 `selection:{element_id,edge_index}`。原始图形编号和边编号组成唯一标识，不受重排、反向和圆形起点选择影响。App 核对返回集合与请求一致，旧版忽略选择并返回整场的服务不可用于选边启动。

缓存路径、启动及断点仅包含所选边和必要转场。任务标签为「选边作业 · N 条」，`job.selected_strokes` 保留选择以便检查；原场地边界仍用于接入和续走规划。执行完所选部分即结束，不自动续做其他边。执行中的任务或保留断点不被新选边任务覆盖。

### 作业顺序（`job.execution_order`）

可选的 `job.execution_order`：`optimized`（默认，省略同它）由车端按内场优先、用时排序，每条边的方向也由规划挑；`drawing` 照 `job.elements` 给的先后一条条画、每条按图纸方向（折线按点序，圆弧按 `sweep_deg` 的方向），车端只在中间接转场，不重排、不反向。图纸方向跟不了的边（如喷头在右、逆时针的小半径角弧，后轴半径小于最小半径）直接报「当前喷头/底盘尺寸无法准确跟踪」，不改成反向画。可以和 `selected_strokes` 一起用（只画选中的边，先后仍照图纸）。

`corner` 用于「直角＋角弧」：完整流程为一条直角边 → 内侧角弧 → 另一条直角边，
按当前喷头到两个外端的距离选择从哪侧进入，两边可整体反向；角弧选择底盘可跟踪的方向，尺寸与划线范围不变。
图形 ID 为 `corner-leg-1`、`corner-arc`、`corner-leg-2`，两条边各一段；选边时只执行所选部分，角弧不会排在两边之后。
圆弧转弯模式的接入与转场只向前，不悄悄改为长距离倒车或三点掉头；真实外伸仍随预览报告，并沿用 `allow_outside` 确认。
角弧图纸边界不当作行驶禁区：原有空地偏好范围内优先短用时连接；都必须进一步外伸时，在最小外伸附近 10 cm 内比较用时，
避免最大外伸相同却为降低外场停留罚分而选择左侧大绕行。仍完整画到直角顶点，不通过跳过线头来缩短接入。
已有旧版「直角＋角弧试跑」图纸由 App 在请求规划时转换为 `corner`，保留原文件及已保存的选边范围。
其他顺序取值报「作业顺序无效」。

响应带 `execution_order`（实际用的顺序模式），`drawing` 时每个 `order` 项的 `reversed` 都是 false。App 请求 `drawing` 时核对响应的 `execution_order` 和 `order`，旧车端忽略这个字段、照旧自己排序的不能用来开始固定顺序作业。

App 请求 `corner` 时核对实际模式、选边、两边之间的角弧位置和方向；圆弧转弯还核对没有倒车或原地转向。
不接受旧车端的 `drawing` / `optimized` 响应。协议样例 `field_corner_sample.json` 由 `export_app_fixtures.py` 从两侧实际规划生成。

## 手动水泵

主页可设置压力 1–100 并手动开关水泵。默认 HC-08 后端将压力作为单片机右下限幅百分比，通过既有 BB15 参数指令设置，BB C1 开启/停止；GPIO 后端可显式选择。上行 pump/set 与 pump/keepalive、下行 tel.pump 沿用现有字段；开启与调压等 MCU 回读确认，续租中断、后台、断连、急停、故障均停止且不自动重启。字段、指令与配置详见 [PUMP_CONTROL.md](PUMP_CONTROL.md)。

## 运行中切换划线巡航速度（2026-10-04）

车端 `line.operations.actions` 包含 `speed` 时，App 可发送：

```json
{"type":"route","action":"speed","id":"speed-001","route_rev":7,"job_id":"当前任务 ID","cruise":0.5}
```

`cruise` 必须是 0.1–1.0 m/s 的有限数字；`id` 为 1–32 字符字符串。要求当前任务、路线版本匹配，任务正在 RUNNING、持有 NAVIGATION 控制权且定位可用。暂停、已结束、急停、任务变更或存档失败均拒绝，不会替操作员恢复或重新开始任务。

WebSocket ack 只表示转发；执行结果继续看 `line.last_result`，已接受的目标从 `line.cruise` 确认。它是巡航目标，不是当前车速。实际速度仍受转弯、倒车、定位保护和加减速限制。

车端先原子保存目标，再在原控制器上平滑调整，保持任务 ID、路线版本、路径、积分状态及进度。场地划线段与开始作业的规划同一规则（`field_planner.speed_for`）：按喷头几何换算后轴速度，再按转向角速度、弯道加速度封顶；转场速度和合并接入段的 `entry_speed` 不改变。目标保存在当前任务中，暂停续行和重启恢复保留；补画子任务改速不改父任务的目标。不会修改下次新任务使用的图纸默认速度。

App 提供 0.3、0.5、0.8、1.0 m/s 四档；旧车端没有 `speed` 能力时禁用入口。共享样例为 `tel_live_cruise_sample.json`。


圆作业喷线扩展（源码待部署）：`operations.job` 增加 `paint_phase`（所在刷线阶段）、`painting`（该位置的喷线资格）、`paint_geometry_allowed`（定位及几何资格）、`paint_blocked`、`nozzle_deviation_m`、`paint_offset_limit_m`。`spray_repair` 包含 `stage`、`extra_added`、`max_extra_laps=1`、`pending_windows`（从圆正东点、按画法方向归一化到 0–1 的欠喷窗口）、`lap_remaining_m`、`error`。字段不证明实际出料；未启用真实自动水泵。

开/关喷标记（2026-10-07）：`operations.job.paint_marks = {"run": "a1b2c3d4", "items": [{"seq": 7, "on": true, "x": 12.3456, "y": -3.21}, …]}`。车端每个控制周期（50 Hz）按发给水泵的同一个喷线资格（`/line/trace` 的 `paint.painting`）找开/关变化，记下那一拍的实际喷头位置（本地坐标，与 `pose` 同一原点，米）；暂停、结束、中止那一拍记「关」。只保留本作业最近 16 条，换作业清空；`seq` 在车端进程内递增，`run` 每次车端进程启动换一个。没有位姿或喷头配置时 `x`、`y` 为 null。App 的喷涂线按「开」点起、「关」点止，不受 `/line/status` 5 Hz 和网络延迟影响；第一次看到（中途连上、`run` 变了、换作业）不画已有的旧标记。只用于显示，不证明实际出料。

## 走向滞后：地图状态栏显示、手动改上限（2026-11-28）

转弯后车走的方向要按里程约 1.5 m 才跟上车头（走向滞后）；车端按模型补（融合按卫星位移对车头、直线推算、目标车头超前三处），
模型滞后角最多 `max_deg`，出厂 0.5°（`user_rules.TRACK_LAG_MAX_DEG`）。

下行 `tel.line.track_lag`（旧车端没有为 `null`）：

| 字段 | 说明 |
|---|---|
| `deg` | 此刻的模型滞后角（走向 − 车头，度，带符号）。作业中按跟踪器全程跟踪的，不在作业按融合的；还没算过为 `null` |
| `max_deg` | 正在用的上限，度 |
| `saved_max_deg` | 车上存着的上限；和 `max_deg` 不同表示作业中改了、这次作业结束后换上 |
| `follow_m` | 跟上距离，米 |
| `min_deg` / `max_allowed_deg` | 手动能改的范围（0.1 / 1.0） |

App 在地图状态栏显示 `deg` 和 `max_deg`（`saved_max_deg` 不同时提示「结束后改为 …」），点它可以改上限：

```json
{"type":"route","action":"track_lag","id":"lag-001","max_deg":0.7}
```

`max_deg` 必须是 0.1–1.0 的有限数字（超出拒绝，不夹），`id` 为 1–32 字符。车端存到 route 状态同一目录的 `track_lag.json`，
重启照旧用。没有作业（`line.phase` IDLE、没有暂停着的作业）时马上生效，融合、直线推算、超前三处一起换；作业中（含暂停）
改的先存着，这次作业结束后换上。WebSocket ack 只表示转发，结果看 `line.last_result`（「已生效」/「这次作业结束后生效」），
数值从 `line.track_lag` 确认。共享样例 `tel_route_sample.json`（`deg` 0.31、`max_deg` 0.5、`saved_max_deg` 0.7）。

## 水泵提前开、推迟关（2026-11-29）

作业中真实模式的水泵原来照图纸喷线区间开关（`/line/trace` 的 `paint.painting`）。现在车端另算 `paint.pump`（水泵开不开），
web 端真实水泵按它开关（旧 line_node 没有 `pump` 时按 `painting`）：

- 提前开 `lead_s` 秒：车在这条线的助跑上、按此刻车速离喷线起点不到 `lead_s` 秒就开；定位可信、车在动、喷头离这条线延长线
  的横偏不到起喷门槛（5 cm）才开。
- 推迟关 `lag_s` 秒：这一截正常喷完后再开这么久；只在同一段、车还在往前开（≥ 0.05 m/s）时。暂停、急停、卫星断等保护停喷
  不推迟；转去下一段或车停下就关。直线线尾后只有约 0.4 m 开出段，推迟关实际最多到车开出这段停下。
- 虚线的空白处同样提前开、推迟关（空白变短）。喷线资格 `painting` 本身（起喷门槛、欠喷检查、补喷）照旧按图纸；
  `operations.job.paint_marks`（地图喷涂线）改按水泵记开 / 关点。

下行 `tel.line.pump_timing`（旧车端没有为 `null`）：`lead_s`、`lag_s` 正在用的秒数，`max_s` 可设上限（3），`step_s` 步长（0.1）。
App 改：

```json
{"type":"route","action":"pump_timing","id":"pt-001","lead_s":0.5,"lag_s":0.3}
```

两项都必须是 0–3 的有限数字（超出拒绝，不夹），`id` 为 1–32 字符。车端存到 route 状态同一目录的 `pump_timing.json`，
重启照旧用，马上生效（作业中也是）。结果看 `line.last_result`，数值从 `line.pump_timing` 确认。出厂都是 0（照图纸开关）。

## 坡度开关与四向原地旋转 IMU 标定

App「车辆状态 → 定位与姿态」提供「开启 / 关闭坡度补偿」和「旋转标定」（标定进行中显示「停止标定」）。

- 上行 `{"type":"tilt","enabled":false,"id":"t1"}`：停稳确认后原子保存 `~/rtk/fusion.json` 的 `tilt_compensation_enabled`，保留原标定与天线高度。
- 上行 `{"type":"imu_zero","id":"z1"}`（或带 `"action":"start"`）：车端经 `NAVIGATION` 通道执行四向停稳原地旋转标定（`0° → 90° → 180° → 270° → 转回 360° 原朝向`）。每个方向停稳后采集约 0.8 s 静止姿态，按实测 IMU 转角进行一阶谐波最小二乘拟合，自动分离并抵消地面坡度、交叉校验四向是否处于同一平面（正交对偶差超过 0.6° 判为地面坑包并拒绝覆盖），最后转回起始朝向停稳并原子保存 `~/rtk/imu_zero.json`（格式 `{"version":1,"roll_deg":2.0,"pitch_deg":-1.0}`，单位为度）。
- 上行 `{"type":"imu_zero","action":"stop","id":"z2"}`：中途立即停止旋转标定、归零角速度并释放 `NAVIGATION` 控制权，原保存零点保持不变。
- 标定进行中 `line.tilt` 报 `calibrating=true` 及实时阶段文字 `calibration_progress`；完成后 `calibrating=false`，最终结果写进匹配 id 的 `line.last_result`。
- 保存的零点同时修正 `line.attitude.roll_deg/pitch_deg` 和融合坡度补偿。IMU 航向、陀螺、双天线航向及原始 `/imu/data` 保持原接口。
- 配置写入失败或地面不平校验未过时不改变当前零点，回报失败；保存文件损坏时服务仍可启动，通过 `zero_save_error` 提示操作员重新标定，显式标定可修复文件。
- 仅 IDLE / MANUAL、运动状态新鲜健康、无控制指令、实测底盘轮速连续停稳 0.3 s、无运行 / 暂停待续任务、且有 0.2 s 内新鲜 IMU 姿态（含航向）时接受。不依赖 RTK 固定解或融合位姿初始化。
- `line.tilt` 的 `zero_persistent=true` 明确声明永久保存；`zeroed` 表示已应用零点，`zero_roll_deg/zero_pitch_deg` 为已应用的原始零点角度，`zero_save_error` 为保存文件读取错误或 null。缺少新字段的旧车仍按临时标定显示。开关能力及 `blocked/zero_blocked` 保持原接口。

## 驱动器参数（App 1.11.41，2026-11-16）

App「更多 → 工程调试 → 驱动器参数」。Gen5 两台欧艾迪驱动器都接 CAN 时，可以改闭环最大电流、配置表和速度环加减速。范围、存盘和重发规则见 `oid_protocol/README.md`。

- 上行：`{"type":"driver_tune","id":"dt1","max_current_a":15.0,"config_table":1,"accel_mps2":null,"decel_mps2":null}`。
  - 四项都要带，整份覆盖。
  - null 表示不设：最大电流、配置表用驱动器自己保存的，加减速用 oid.yaml。
  - `config_table` 是 0–3，对应上位机的 1–4 号。
- ack `forwarded` 只表示网页服务已转发。没停稳或有作业时直接回 `ok=false`。
- 最终结果在遥测 `drivers.result`，按 id 对应：`ok=null` 正在下发，`true` 已发给两台驱动器，`false` 被拒绝（附原因）。
- 遥测 `drivers`：只在驱动节点 3 s 内报过状态时出现，旧车端没有这一段。字段如下：
  - `supported`：两台都接 CAN 并核对过。
  - `limit_a`：最大电流上限。
  - `values`：车端保存的四项。
  - `defaults`：oid.yaml 的加减速。
  - `sent`：这次连上驱动器后已经按 `values` 发过。
  - `reapplied`：驱动器断电重启后重发的台次。
  - `error`：保存文件读不出来等原因。
