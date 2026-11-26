# 被动 RGB-D 记录接线源码

此目录是独立候选源码，保留 `baseline/` 中的已封口准备版，以及 `production_baseline/` 中逐文件冻结的生产分支来源。`candidate_ws/` 承载生产调用点修改。没有将这些文件覆盖到实际工作树、构建目录或在用节点，也没有修改 `camera.yaml`。运行结果、日志、模拟证据与验收结论另见外盘运行 README：

`/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/rgbd_passive_wiring_20261027T062204Z/README.md`

`passive_recording.defaults.json` 的 `enabled=false`。未配置或关闭时，bootstrap 返回 `None`，相机工厂返回原 `RealSenseManager`；不创建记录器、附加订阅或读回设备参数。当前在用代码未接入这些候选文件。

## 接线

`wire_candidate.py` 只从本目录冻结来源生成候选文件，不部署。它修改相机节点、manager 的既有编码器资格结果观察点、区域滤波的准确 process/reset 点，以及原异步发布 worker。`passive_owner.py` 借用实际相机 owner 的继承路径：原 `read()` 算法、滤波实例、门限、输入、返回值和异常继续由生产代码决定。观察器异常经 notice 隔离，不能替换生产异常。

`passive_runtime.py` 管理显式请求、owner/epoch、源端阶段、配置快照、读回引用与上下文。高级参数仅在未来明确启用并接受一次请求后，由原采集线程在开始/结束边界调用已有 advanced 对象的 `serialize_json()`；不创建 SDK 设备，不设置参数。生命周期切换封口不增加设备读回，结束参数保持未知。配置与版本文件记录为独立证据。

`passive_phases.py` 记录 enter/complete/error、首次异常、最终异常和清理 reset。`filter_processed=true` 只表示至少一个 SDK 阶段完成；`false` 要有完整且未进入滤波的轨迹；进入后未完成或丢失轨迹为 `null`。另有 `filter_entered`、`filter_completed` 和历史可能更新标记，不能用一个布尔值代替这些阶段。可能更新不等于证明更新，更不等于泄漏证据。

`passive_sink.py` 使用有限队列，在观察回调里冻结输入，在独立 writer 中落盘。源端事件先于发布选择记录，成功输入六平面独立保存；出错时仍保留已取得的原生帧、SDK 行和阶段。不合成 SDK 未返回的中间输出。整包封口只证明文件身份及完整性，`capture_accepted` 另外判断是否满足显式请求。

源端计数只覆盖在截止时刻前获准纳入记录的 owner read；在途 read 仍记录结束。到达预算、故障或停止条件后，发布排空期间生产相机正常继续的 read 不属于此采样窗口，数量未知，不用这些 read 凑齐预算。该截止与排空时间分别登记。

## 文件职责

| 文件 | 职责 |
|---|---|
| `CONTRACT.md` | 字段、计数、证据等级和历史规则 |
| `FUTURE_FIXED_VIEW.md` | 后续一次固定视角只采不动的前置条件、命令和停止条件 |
| `fixed_view_plan.pending.json` | 未确认的预算；30+150 仅为建议，不参与选择 |
| `request_fixed_view_once.py` | 仅向已启用的同机 owner 写录制票据；不启用/部署，不发 ROS 或运动命令 |
| `tests/` | 冻结来源和模拟边界的离线验收 |
| `worker_runner.py` / `offline_guard.py` | 外盘独立写域、硬件/模型导入和网络/子进程拒绝守卫 |
| `export_passive_examples.py` | 保存带 `synthetic_fixture` 标记的阶段故障示例 |
| `production_source_manifest.json` | 原路径、原 SHA256 和原身份 |

`live_once.py`、`producer_events.py` 等是保留的准备版接口及兼容性测试对象，不是本次生产侧入口。旧 `producer_events_v1` 对 read_error 的窄 schema 不适用于本次 v2 阶段证据；生产接线不调用它来重写故障。`reference/NEXT_CODEX_zh.txt` 是历史来源，当前执行范围以本轮用户的离线限制为准。

离线复验从本目录执行，结果始终写入 context.json 指定的外盘新目录：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 nice -n 10 /usr/bin/python3 -I -B run_offline_suite.py --name NEW_UNIQUE_OFFLINE_RUN
```

这不是整个机器人仓库回归或真实设备验收。复验前仍须检查当次资源预算。不要为重复已通过检查而无故重跑。
