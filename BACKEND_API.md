# 采集后端 API v1（前端尚未开始）

用 `teleop_v2.py --mode hardware ... --api-port 8765` 显式开启。
只监听 `127.0.0.1`，默认不启动；没有网页、没有自动武装。
每次进程生成新的 bearer token 和 session_id，token 写入该 run 目录下 `api-token`（权限0600）。
HTTP所有路由都要求 `Authorization: Bearer <token>`，令牌不放 URL，不打印在日志。
从远程电脑访问时可使用 SSH 端口转发，后端不直接暴露到局域网。

## 路由

| 方法/路径 | 内容 |
|---|---|
| GET `/v1/status` 或 `/v1/snapshot` | 会话状态、采集状态、最新遥测、每路画面URL、时间戳、新鲜度、实际相机模式及命令处理结果 |
| GET `/v1/events` | SSE `snapshot` 事件，约10 Hz；同样需要 bearer header，浏览器应用应使用支持header的fetch流 |
| GET `/v1/cameras/camera_0/color.jpg?sample=N` | 对应快照N的彩色JPEG；camera_1同理 |
| GET `/v1/cameras/camera_0/depth.npy?sample=N` | 对应快照N的uint16深度（毫米），NumPy格式；不使用pickle |
| POST `/v1/commands` | 有界队列接受采集开始/结束或软件暂停；202表示入队，不表示完成 |

快照保留最近8份，单/双相机对应同一个 `sample`，客户端应使用快照给出的URL，
避免分别取“最新”图像造成界面错配。快照过期返回410，应重新取快照。
相机数据或遥测缺失/陈旧时显示 `fresh=false` 或空值，禁止把旧画面展示成当前状态。
所有快照带 `backend_fresh`，用于检测状态采样线程停止。
单视角时 `camera_mode=single`、`cameras`仅含camera_0；双视角为dual；没有配置相机则none。

`kind=control_sample` 的画面引用与遥测来自同一控制记录tick，保留各自源时间戳。
`kind=idle_preview` 表示暂停时的观察数据，不是已提交的运动目标。
`camera_pair_skew_s` 是主机接收时间差，不是相机硬件时钟同步精度。
API发布和图像编码在后台/请求线程；预览允许跳帧，录制不静默丢帧。

## 命令格式与效果

```json
{"session_id":"从当前快照读取","epoch":3,"request_id":"client-unique-id","action":"capture_start"}
```

- `capture_start`：仅在现场已通过终端 `r` 进入ARMED后开始保存。不能通过API启动机械臂。
- `capture_stop`：停止后续采集入队，已经入队的数据继续写完，实时发布继续；**不暂停机器人**。
- `pause`：请求软件暂停；同时结束当前运动/采集。不是硬件急停或物理停稳确认。

采集命令必须使用当前session_id/epoch，一秒内未处理即拒绝；状态变化后不重放旧命令。
通过快照 `commands` 查看请求为queued/applied/rejected和错误原因。最近128个request_id去重；
相同ID不可用于不同命令。请求队列最多16条，满时429；客户端不能把202当成功。
`arm`/`ready`/`clear_fault`/夹爪动作不是API支持的命令。

默认沿用 `r` 开始运动时自动采集；`--manual-capture` 改为r只开始运动，等待API开始采集。
停/启采集仍属于同一episode，行内 `capture_segment` 区分片段；暂停重武装才新建episode。
进程 `--no-recording` 时仍可发布预览和遥测，capture_start会被拒绝。
停止采集仅确认不再入队，最终数据完整写出和本地导出需退出后检查summary。

## 后续前端接入

页面从一个快照构建相机布局，展示实际关节/目标/速度、相机年龄与帧间差、采集状态和故障。
单/双视角按camera_mode切换。采集按钮发送命令后等待applied，并检查真实状态变化。
相机切换涉及USB资源重建，本版通过退出并用另一个camera-mode重新启动，未实现运动中热切换。
部署时前端可在受控服务端代理下对接本地API；本轮未实现代理或页面。
