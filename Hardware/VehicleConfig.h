#ifndef VEHICLE_CONFIG_H
#define VEHICLE_CONFIG_H

/* ===== 我们的车参数（2026-11-15）=====
   电机换成 JGB37-520 减速电机，标定值必须实测，下面带 ★ 的都要核对。 */
#define VEHICLE_WHEEL_DIAMETER_MM 65.0f /* ★ 实测车轮直径（游标卡尺） */
#define VEHICLE_TRACK_WIDTH_MM 171.0f /* ★ 两轮中心距；H题限宽150mm，注意超限 */
#define VEHICLE_MOTOR_MODEL "JGB37-520"
/* JGB37-520 编码器常见为电机轴 11 线（AB 双通道）；★ 按您的具体型号核对 */
#define VEHICLE_ENCODER_PPR 11U
#define VEHICLE_ENCODER_DECODE_FACTOR 4U /* TIM_EncoderMode_TI12. */
#define VEHICLE_GEAR_RATIO 30.0f /* ★ JGB37-520 常见 1:30，也常见 1:45/60/90，按铭牌填 */

/* Nominal conversion from the supplied specs, NOT a measured wheel calibration.
   13 PPR per motor-shaft channel * 4 edges * 28 = 1456 counts/wheel turn.
   Confirm against a multi-turn wheel test before distance-controlled driving. */
#define VEHICLE_NOMINAL_COUNTS_PER_WHEEL_REV \
    (VEHICLE_ENCODER_PPR * VEHICLE_ENCODER_DECODE_FACTOR * VEHICLE_GEAR_RATIO)
/* ★ 实测标定值（2026-11-15）：
   目标 1000mm，实际只走 550mm → 真实每圈计数 = 1320 × 1000/550 ≈ 2400。
   2400 反推：2400/4 = 600 电机轴脉冲/轮圈，若减速比 1:60、编码器 11 线，
   则 11×4×60 = 2640，与实测 2400 同量级，说明铭牌减速比/线数与实物有出入。
   ★ 改完后再跑一次：若实际距离仍差，按 新值 × (目标/实测) 继续微调。 */
#define VEHICLE_LEFT_COUNTS_PER_WHEEL_REV 2400L
#define VEHICLE_RIGHT_COUNTS_PER_WHEEL_REV 2400L
#define VEHICLE_WHEEL_CALIBRATION_VERIFIED 1

/* Initial PI tuning values, not measured/optimized motor parameters.
   Bench tests only: 100 mm/s nominal, 3 s, maximum 30% duty. */
#define VEHICLE_SPEED_TEST_MM_S 100.0f
#define VEHICLE_SPEED_TEST_DURATION_MS 3000U
/* PWM 全局占空比上限（千分比）。原来是 300 = 30%，那是给旧车 513X 设的。
   JGB37-520 扭矩大意味着减速比大、空载转速低，30% 占空比常常跑不到目标速度，
   速度环会一直顶在限幅上 → 表现为“车很慢、怎么调参数都没用”。
   ★ 改成 600 = 60%。若仍偏慢可到 700~800，但每次加完都要摸一下 TB6612 和电机温度，
     持续发烫就退回上一档；堵转保护（500ms）必须保持有效。 */
#define VEHICLE_SPEED_TEST_PWM_LIMIT 600
#define VEHICLE_SPEED_RAMP_MM_S2 400.0f /* 提速后目标爬升要跟上；200 时 250mm/s 要 1.25s，起步太肉 */
#define VEHICLE_SPEED_KP 0.8f  /* per-mille PWM / (mm/s) */
#define VEHICLE_SPEED_KI 1.5f  /* per-mille PWM / (mm/s * s) */
#define VEHICLE_SPEED_FILTER_ALPHA 0.25f
/* 堵转判定：起步阶段 PWM 还没爬过电机死区时，编码器可能几百毫秒无计数。
   500ms 太紧，提到 800ms，避免“刚起步就报 STALL 停车”。 */
#define VEHICLE_SPEED_STALL_TIMEOUT_MS 800U
#define VEHICLE_SPEED_STALL_PWM_THRESHOLD 100
#define VEHICLE_SPEED_HEARTBEAT_TIMEOUT_MS 100U
#define VEHICLE_SPEED_MAX_TARGET_MM_S 150.0f

/* Next commissioning step, NOT a measured course calibration. User reported
   the previous driver/speed tests normal; no numerical logs were supplied. */
#define VEHICLE_STRAIGHT_DISTANCE_MM 500.0f
#define VEHICLE_STRAIGHT_ARM_MS 1000U /* 首段准备 1 秒：够放手，又不再白等 */
#define VEHICLE_STRAIGHT_TIMEOUT_MS 10000U
#define VEHICLE_STRAIGHT_CRUISE_MM_S 100.0f
#define VEHICLE_STRAIGHT_MIN_MM_S 50.0f
#define VEHICLE_STRAIGHT_SLOW_ZONE_MM 100.0f
#define VEHICLE_STRAIGHT_HEADING_KP 2.0f /* mm/s per degree, initial value. */
#define VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S 25.0f
#define VEHICLE_STRAIGHT_MAX_ERROR_CDEG 3000L

/* A->B movement commissioning: 1 m from the supplied task diagram.
   Keep the speed/heading gains that passed the user's 50 cm test.
   2 s preparation + 12 s movement timeout = 14 s nominal total upper bound;
   actual successful completion time still needs on-board measurement. */
#define VEHICLE_AB_DISTANCE_MM 1000.0f
#define VEHICLE_AB_TIMEOUT_MS 12000U

/* Front-mounted array confirmed by the user; its axle offset is UNKNOWN.
   Position uses sensor-index units, NOT mm: left to right = -7,-5,...,+7.
   These are initial commissioning gains/guards, not measured tuning results. */
/* 5 路灰度阵列：位置范围只有 -2..+2 个索引单位（8 路是 -3.5..+3.5），
   同样 KP 下纠偏力只剩 2/7，所以 KP 由 4.0 提到 10.0 补回。
   ★ 实车调试：半圆摆动就降到 7~8；跟不上弯就升到 12~14。
   线宽 18mm、5 路探头间距 15~18mm 时，正常压线 1~2 路，超过 3 路视为路口/斜穿。 */
#define VEHICLE_LINE_MAX_BLACK_COUNT 3U
/* 5 路只有 5 档位置，KP 太大时每跳一档差速就突变，表现为车身“一顿一顿”。
   10 → 8 略微 soften，配合 KD 0.05→0.10 形成阻尼，转弯明显更圆滑。
   ★ 若入弯跟不上（压不住线），KP 回 10；若左右小幅摆动，KP 降到 6~7。 */
#define VEHICLE_LINE_KP 8.0f /* mm/s differential correction per index unit. */
#define VEHICLE_LINE_KD 0.10f
#define VEHICLE_LINE_FILTER_ALPHA 0.25f
#define VEHICLE_LINE_CORRECTION_LIMIT_MM_S 45.0f
#define VEHICLE_LINE_MIN_WHEEL_MM_S 35.0f
/* 丢线宽限期：全白持续这么久才判 LOST。5 路阵列窄（约 60~70mm），
   线宽 18mm，车身稍有起伏就会短暂全部照不到。原来 100ms 太紧
   （150mm/s 只走 15mm），放宽到 300ms，期间按“最后偏差方向”继续找线。 */
#define VEHICLE_LINE_BAD_GRACE_MS 300U

/* Independent half-circle tests only. Radius 400 mm comes from the supplied
   course diagram. Nominal center path is pi*400 ~= 1257 mm. This low test
   speed is NOT a solution to the complete-lap 30/40-second requirements. */
#define VEHICLE_ARC_RADIUS_MM 400.0f
#define VEHICLE_ARC_ARM_MS 2000U
#define VEHICLE_ARC_TIMEOUT_MS 20000U
#define VEHICLE_ARC_CRUISE_MM_S 100.0f
#define VEHICLE_ARC_MIN_MM_S 60.0f
#define VEHICLE_ARC_SLOW_ZONE_MM 150.0f
#define VEHICLE_ARC_MIN_DISTANCE_RATIO 0.85f
#define VEHICLE_ARC_MAX_DISTANCE_RATIO 1.15f
#define VEHICLE_ARC_ABORT_DISTANCE_RATIO 1.25f
#define VEHICLE_ARC_WRONG_WAY_CDEG 1500L
#define VEHICLE_ARC_MAX_YAW_STEP_CDEG 3000L
/* A front sensor can leave the finite arc before the axle reaches its end.
   ONLY in the final angle/distance window, allow a bounded, slow, nominal
   curvature tail on all-white. This is NOT an endpoint detector or a measured
   sensor offset. Ambiguous/split/all-black patterns never authorize a tail. */
#define VEHICLE_ARC_TAIL_START_CDEG 15500L
/* 末段全白的滑行上限。原来 180mm/2500ms 太小：5 路在弧尾很容易短暂全灭，
   会在这里被误判 LOST 停车，表现为“第二段弧线跑一半停了”。
   放宽到 400mm/5000ms，让它有机会滑到 180° 正常结束。 */
#define VEHICLE_ARC_TAIL_MAX_MM 240.0f
#define VEHICLE_ARC_TAIL_MAX_MS 5000U
/* Opt-in finite-line endpoint mode for task 3: late-arc guards only;
   neither distance nor 180 degrees is an arrival trigger in this mode.
   ★ 原来 150°/75%，5 路在中途丢线时会在离终点还有 200~300mm 的地方
     被判“出弯完成”，表现是“D→A 还差一点就停了”。抬到 168°/90%，
     相当于只允许最后 12°（约 260mm 弧长）内的全白才算出弯。 */
#define VEHICLE_ARC_WHITE_END_MIN_CDEG 16800L
#define VEHICLE_ARC_WHITE_END_MIN_DISTANCE_RATIO 0.90f
#define VEHICLE_ARC_WHITE_END_CONFIRM_MS 50U

/* Task 2 route commissioning: reuse the verified 1 m and right-half-circle
   profiles unchanged, including their 2 s preparation at EVERY segment.
   This is a low-speed handoff test, NOT the <=30 s competition solution.
   2*(2+12) + 2*(2+20) = 72 s maximum child budgets; global bound is 80 s. */
#define VEHICLE_ROUTE2_TIMEOUT_MS 80000UL

/* Next-stage commissioning settings, NOT measured/validated on this car yet.
   Explicit fast entries only: scale the verified straight/line wheel commands
   by 2 (200 mm/s nominal); retain the PI, 30% PWM cap and acceleration ramp.
   Ordinary entry points keep their 150 mm/s bound and original commands.
   Arc all-white tail still uses the original 60 mm/s and original guards. */
/* 时间账（实测修正后）：第2问一圈 4514mm，若按 180mm/s 跑，四段理论 25s，
   加上每段加减速各约 0.8s、准备 1.2s、三次交接 0.6s → 约 31s，会超 30s 限时。
   提到 200mm/s（=100*2.0）后约 27.6s，留 2.4s 余量。
   ★ 前提是 5 路灰度在 200mm/s 下半圆不甩线；若出现 LOST/脱线，立刻回退到 1.8。 */
#define VEHICLE_FAST_SPEED_SCALE 2.0f
/* 快速档单轮上限。提到 350 是为了给“斜线 250mm/s + 纠偏”留够余量：
   (100+25)×2.5 = 312.5，若还卡在 300 会被 ValidTargets 拒绝并报 CFG。 */
#define VEHICLE_FAST_MAX_TARGET_MM_S 350.0f
#define VEHICLE_FAST_SPEED_TEST_DURATION_MS 4000U
/* 段间交接准备时间。原来 200ms，车在弧线入口会“停一下再走”，体感很卡；
   AB 见线时已经停过一次，这里再等 200ms 完全是浪费。压到 50ms，
   只留机械回弹的余量。★ 校验要求 10~2000ms。 */
#define VEHICLE_FAST_HANDOFF_MS 50U
/* ★ 必须 <= 30000：Route2Control.c:114 有硬校验 `route_timeout_ms > 30000UL`
   → 超过就直接判 BAD_CONFIG，屏幕显示 CFG、电机一行 PWM 都不发。
   这正是 30 秒限时本身，跑到 30s 自行停车属正常。 */
#define VEHICLE_ROUTE2_FAST_TIMEOUT_MS 30000UL

/* Initial in-place turn commissioning for the diagonal/arc junctions.
   Angle is derived from the supplied course geometry, not a fitted value.
   These turn-specific gains/tolerances still need physical validation. */
#define VEHICLE_TURN_ARM_MS 2000U
#define VEHICLE_TURN_TIMEOUT_MS 6000U /* Includes settling, excludes preparation. */
#define VEHICLE_TURN_START_BOOST_PWM 160 /* 16% startup floor, turn mode only. */
#define VEHICLE_TURN_START_BOOST_MS 200U
#define VEHICLE_TURN_MAX_WHEEL_MM_S 120.0f
#define VEHICLE_TURN_MIN_WHEEL_MM_S 10.0f
#define VEHICLE_TURN_KP 3.0f /* Wheel mm/s per remaining yaw degree; faster turn commissioning value. */
#define VEHICLE_TURN_STOP_ERROR_CDEG 50L
#define VEHICLE_TURN_SETTLE_MS 200U
#define VEHICLE_TURN_MAX_YAW_STEP_CDEG 3000L
#define VEHICLE_TURN_WRONG_WAY_CDEG 500L
#define VEHICLE_TURN_MAX_CENTER_DRIFT_MM 20.0f
#define VEHICLE_TURN_TRAVEL_RATIO_MAX 2.0f
#define VEHICLE_TURN_TRAVEL_MARGIN_MM 20.0f
#define VEHICLE_TURN_MIN_TRAVEL_RATIO 0.3f

/* First diagonal integration test: right turn, A->C, align to C->B tangent.
   Keep the tested fast straight and in-place turn gains. Pause 2 s at each
   handoff for observation; this is not the complete task-3 timing profile. */
#define VEHICLE_DIAGONAL_TIMEOUT_MS 15000U /* Straight movement only. */
#define VEHICLE_DIAGONAL_HANDOFF_MS 2000U
#define VEHICLE_DIAGONAL_ROUTE_TIMEOUT_MS 35000UL /* All preparation included. */
/* Direct AC/BD: optical arrival near the endpoint, not fixed-distance arrival.
   Nominal diagonal geometry sets heading and slowdown; max is a failure bound. */
#define VEHICLE_DIRECT_SPEED_SCALE 2.5f /* 第三/四问斜线 250mm/s；允许 1.0~3.0 */
/* ★ 半圆循迹专用速度档（ArcControl 里所有 fast 档都用它）。
   5 路阵列窄，弯道跟不上 200mm/s：R400 在 200mm/s 下需要 28.6°/s 的转向角速度，
   5 路的分辨率和纠偏力都吃紧，实测一点就脱线。降到 150mm/s 后需求降到 21.5°/s。
   稳定后可 1.5 → 1.7 → 2.0 逐步加，每加一档重测半圆。
   2.0 = 200mm/s：与直行同速，一圈半圆约 6.3 秒。
   需求角速度 28.6°/s，是 5 路阵列的上限区，若出现脱线就退回 1.8。
   2.2 = 220mm/s：第四问提速用，需求 31.5°/s。★ 这是 5 路的极限附近，
   一旦 CB/DA 开始画龙或反复全白，立刻退回 2.0。 */
#define VEHICLE_ARC_SPEED_SCALE 2.2f
/* ★ 第2问 CD 段航向偏置（BC 出弯后的机械零点补偿）。
   CD 是白地盲走（靠陀螺仪锁 AB+180°），车身结构和探头安装会让实际航向
   偏离精确的 -180°，如果不补，走到 D 点就偏出弧线入口。
   符号约定：JY60 的 Yaw「左转为正」→ 往左修 = 正值，往右修 = 负值。
   ★ 实测记录：填 -200（右偏）时车仍然往右偏，说明需要反向补偿，故改 +200。
   范围建议 ±50~±500（0.5~5°）；超过 5° 说明是半圆出口姿态/轮距/计数标定
   的问题，先别硬补角度。 */
#define VEHICLE_CD_HEADING_OFFSET_CDEG 200L
#define VEHICLE_B_HANDOFF_MS 50U /* CB->BOUT->BD. */
#define VEHICLE_BOUT_STOP_STABLE_MS 50U /* Encoder-still window before reversing a wheel. */
#define VEHICLE_BOUT_STOP_TIMEOUT_MS 500U /* Brake first; never start if still rolling. */
#define VEHICLE_REPEAT_AC_ANGLE_CDEG 3500L /* R4 laps 2..4: clockwise from original A->B. */
#define VEHICLE_DIRECT_BD_ANGLE_CDEG 3000L /* From C->D direction towards course interior. */
/* ★ 第三问（8字）适配 5 路阵列。
   AC 斜线 1281mm；5 路阵列只有 60~70mm 宽，比 8 路窄，
   所以把“允许开始找线”的距离从 1000 提前到 900，多给 100mm 的扫线机会。
   （不能更早：起步附近如果有杂线会被误触发） */
#define VEHICLE_DIRECT_ENTRY_MIN_MM 900.0f
#define VEHICLE_DIRECT_APPROACH_MAX_MM 1500.0f
#define VEHICLE_DIRECT_TANGENT_MAX_MM 300.0f
#define VEHICLE_DIRECT_TANGENT_TIMEOUT_MS 6000U
#define VEHICLE_DIRECT_LAP_TIMEOUT_MS 150000UL
/* After CB white end: face A, then advance this trial compensation distance. */
#define VEHICLE_B_ADVANCE_DISTANCE_MM 230.0f
#define VEHICLE_B_ADVANCE_SPEED_SCALE 1.2f /* 120 mm/s cruise, 60 mm/s final base. */
#define VEHICLE_DIRECT_HANDOFF_MS 100U /* 段间交接 0.1s；首段仍用 STRAIGHT_ARM_MS */
#define VEHICLE_B_ADVANCE_TIMEOUT_MS 4000U

/* A->M, seek C's line, follow C->B. M is the CD midpoint. AM uses the
   fast profile; search uses the normal profile. Includes all preparation;
   this is not the full task-3 time limit. */
#define VEHICLE_MIDPOINT_APPROACH_TIMEOUT_MS 10000U
#define VEHICLE_MIDPOINT_ROUTE_TIMEOUT_MS 75000UL /* Includes C->B arc. */
#define VEHICLE_MIDPOINT_SEARCH_MAX_MM 800.0f /* Failure bound, not C target. */
#define VEHICLE_MIDPOINT_SEARCH_TIMEOUT_MS 12000U
#define VEHICLE_MIDPOINT_LINE_CONFIRM_MS 30U
/* AC SEEK/CB entry only: bit 0..4 = physical left probes 1..5. */
#define VEHICLE_MIDPOINT_ENTRY_MASK 0x1FU
/* User-requested AM command distance, not a change to the course geometry
   or a verified wheel-scale calibration. Final approach is sensor-triggered. */
#define VEHICLE_MIDPOINT_AM_DISTANCE_MM 870.0f
/* B->M->D commissioning: independent BM initial setting, not calibrated.
   Right probes 4..8 find D; stop on confirmation, do not start D->A yet. */
#define VEHICLE_BD_MIDPOINT_DISTANCE_MM 870.0f
#define VEHICLE_BD_ENTRY_MASK 0x1CU /* 5 路里的右 3 路（原 8 路的 0xF8=右5路） */
#define VEHICLE_MIDPOINT_TO_D_TIMEOUT_MS 120000UL /* Entire A->C->B->D test. */
#define VEHICLE_MIDPOINT_LAP_TIMEOUT_MS 150000UL /* A->C->B->D->A commissioning. */
/* FACE only: reduce approach speed. All turns record the final yaw error
   without rejecting it; settling, timeout and feedback checks remain. */
#define VEHICLE_MIDPOINT_FACE_MAX_WHEEL_MM_S 70.0f
#define VEHICLE_MIDPOINT_FACE_MIN_WHEEL_MM_S 6.0f
#define VEHICLE_MIDPOINT_FACE_KP 1.5f

/* User added a low-active buzzer on PA15; status LED is still absent. */
#define VEHICLE_HAS_BUZZER 1
#define VEHICLE_HAS_STATUS_LED 0

#endif
