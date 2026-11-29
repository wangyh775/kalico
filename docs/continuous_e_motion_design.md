# 连续 E 轴运动接口设计（D2）

关联：wangyh775/klipper-filament-force#10。本 PR 只实现纯计算轨迹规划及测试，
不注册 G-code、不修改现有运动行为、不提供 filament_force_motion 生产后端。

## 现有约束

当前 Kalico 的 Move.calc_junction 对纯 E 轴非运动学运动直接返回，
所以不能假设相邻 G1 E 指令保留速度。toolhead.drip_move 会保留
原 E 坐标，_drip_load_trapq 只向 XYZ trapq 添加运动；不能直接复用。
motion_queuing.drip_update_time 虽然分段生成步进，但退出后仍有
kin_flush_delay，且后台 flush 恢复与队列清理顺序需要重新验证。
直接 wipe_trapq 不代表已经发送给 MCU 的步进可以取消。

## 轨迹规划

新增 ContinuousEPlan。正向 E 轴轨迹分为加速、恒速、减速三个阶段，
每个 Segment 共享前段终点速度及位置；正常分段没有强制停顿。
规划器记录 planned、executed、velocity 和停止锁存。executed 必须是
保守的已执行命令距离下界，不是耗材实际进给反馈。

设已规划距离 P，已执行距离下界 X，速度 v，允许减速度 a，
总距离上限 L，未执行量上限 B：

- 预留减速距离 R = v²/(2a)；
- P + R <= L；
- P - X + R <= B。

每次提交新段之前，按新段末端速度重新计算 R 并检查两个不等式。
收到停止请求后锁存，仅允许提交已预留的减速段，再等待实际排空。
不需要撤销已经生成的步进。无新执行进度时，不继续提交普通段。

## 后续底层接入约束（尚未实现）

1. 独占 E 运动事务；要求打印已暂停、其他运动排空、热端允许挤出、
   固定工具与 XYZ。复用 extruder.check_move 限速、限加速度、限距离。
2. 使用专用 E trapq 连续轨迹，不改变普通打印的 Move.calc_junction。
   按打印时钟逐段生成，禁止后台 flush 超前穿越未提交段。
3. 把步进量化误差、MCU 时间同步误差、步进生成/传输最小提前量、
   反应器调度延迟纳入 pending 预算；否则拒绝运动。
4. 必须在队列耗尽前提交减速段。规划器返回 None 不是等待任意长时间
   的许可；若无法维持提前量，需要安全停止并禁止恢复。
5. 停止请求优先，校验传感器失效、超时、取消、异常退出；任何不确定
   坐标或未排空队列不得恢复打印。不能仅凭 host 计时器宣称立即停止。
6. 完整同步 extruder.last_position、toolhead.commanded_pos 及
   gcode_move 的逻辑 E 基准，保留原暂停状态和其他轴；不得用
   未实际执行的目标位置作为结束坐标。
7. 先完成 mock/仿真与 MCU 命令记录测试，再于监督条件下验证真实
   停止时延、残余进给和坐标同步。通过后才注册 api_version=1 后端。

本阶段不提供可运行的硬件配置。上述规划器测试仅验证数学与状态机，
不验证实际步进生成、传输或物理停止距离。
