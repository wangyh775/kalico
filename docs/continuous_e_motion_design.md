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


## D2.2：真实 C trapq 编码与生成时间边界（已实现）

新增 ContinuousEQueue，它在实际 CFFI trapq 中编码规划段，采用与
PrinterExtruder.process_move 一致的 E 坐标语义：x 为耗材位置，
axes_r=(1, 0, 0)，其中 y=0 表示该段不启用压力提前。加速、恒速、
减速分别映射到 trapq_append 对应阶段，减速传入正的加速度幅值。

追加时验证段起点位置、速度、加速度、终点速度及时间连续性；
异常追加后禁止继续使用失效队列。尚未封尾时，步进生成时间上界为
已提交轨迹末端减去前向运动扫描时间；只有终点速度为零时才能封尾，
之后才允许生成至静止扫描尾部。该检查同时接入 motion_queuing._advance_flush_time 的统一生成入口：
若未来独占事务安装 fence，则在 flush 回调与 C 步进生成之前检查实际
生效的 step_gen_time；扫描时间增加时使该队列失效。默认 fence 为 None，
现有普通运动不受影响。目前尚无运行时安装 fence 的入口。

测试使用真实 C trapq，通过 trapq_extract_old 检查时间、位置、
速度、加速度及压力提前标记，并把 D2.1 规划器的停止段接入实际
队列编码。它们验证的是轨迹编码，不是实际电机运动。

当前 trapq 是独立分配、未注册到 PrinterMotionQueuing 的队列，
没有连接任何步进电机。没有修改普通打印路径，不开放 G-code，
不注册 filament_force_motion。下一阶段才实现独占运动事务、后台 flush 调度与 fence 生命周期，验证 MCU 传输提前量、量化误差、断流
及异常退出；仍不得部署诊断运动。
