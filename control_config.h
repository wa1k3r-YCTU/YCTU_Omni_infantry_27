#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H
/* 整车唯一调参文件（UTF-8），两块板共同包含。修改后编译、配套烧录。
 * P：偏差出现时立即纠正；过大易振荡。I：补足稳态托举/摩擦；过大易过冲。
 * D/速度阻尼：运动越快刹车越强；过大变慢，噪声大时易抖。
 * 扭矩限幅是允许峰值，不是持续输出；切勿修改协议TMAX来代替限幅。
 * 这里仅集中实际控制/可调约束，CAN编号、协议量程与驱动内部校准不在此调。 */

/* ===== Pitch4310P：角度P→IMU速度PI，单位rad、rad/s、N·m。满杆速度不等于纠偏速度。 ===== */
#define PITCH_MANUAL_ANGLE_KP 35.00f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define PITCH_MANUAL_SPEED_KP 0.85f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define PITCH_MANUAL_SPEED_KI 0.10f // 积分：补稳态负载，过大累积易回摆
#define PITCH_MANUAL_RC_SPEED (60.0f*0.01745329251994f) // 满杆目标角速度60度/秒，调大手动更快
#define PITCH_MANUAL_CORRECTION_SPEED (270.0f*0.01745329251994f) // 跟踪纠偏速度上限270度/秒
#define PITCH_MANUAL_ACCEL (90.0f*0.01745329251994f) // 杆量加减速90度/秒平方，调大更跟手
#define PITCH_MANUAL_TORQUE_LIMIT 3.00f // 软件输出峰值N·m；不改变电机协议换算量程
#define PITCH_MANUAL_RATE_FILTER_RAD_S 94.2477796077f // 15Hz低通；调小更平滑但延迟增加
#define PITCH_MANUAL_LIMITS_CALIBRATED 1U
#define PITCH_MANUAL_MIN_RAD (-0.6754813790f) // 世界俯仰软件端点rad（已按用户姿态只读标定）
#define PITCH_MANUAL_MAX_RAD 0.6550873518f // 世界俯仰软件端点rad（已按用户姿态只读标定）

/* ===== Pitch水平与回水平时长：IMU随枪口俯仰；编码器历史值仅作诊断。 ===== */
#define PITCH_HORIZONTAL_CALIBRATED 1U
#define PITCH_HORIZONTAL_ENCODER_RAD (-0.5628671646f)
#define PITCH_HORIZONTAL_IMU_RAD (-0.1140213758f)
#define PITCH_HORIZONTAL_RETURN_TIME_S 1.00f // 秒；目标轨迹时长不保证负载实际到位时间
#define PITCH_HORIZONTAL_ARRIVAL_RAD (0.01f*0.01745329251994f)

/* ===== 4340P升降：运动PID、到位保持PD、7N·m上限、1秒目标轨迹；到位角阈值不是目标误差补偿。 ===== */
#define LIFT_FOLDED_RAD 0.7337684631347656f
#define LIFT_DEPLOYED_RAD (-0.8875026702880859f)
#define LIFT_RETURN_TIME_S 1.0f // 秒；目标轨迹时长不保证负载实际到位时间
#define LIFT_ANGLE_KP 20.00f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define LIFT_SPEED_KP 1.50f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define LIFT_SPEED_KI 0.10f // 积分：补稳态负载，过大累积易回摆
#define LIFT_CORRECTION_SPEED (270.0f*0.01745329251994f)
#define LIFT_TORQUE_LIMIT_NM 7.0f // 软件输出峰值N·m；不改变电机协议换算量程
#define LIFT_RATE_FILTER 94.2477796077f
#define LIFT_ARRIVAL_RAD (10.0f*0.01745329251994f)
#define LIFT_ARRIVAL_RATE (2.0f*0.01745329251994f)
#define LIFT_LEVEL_ARRIVAL_RAD (10.0f*0.01745329251994f)
#define LIFT_LEVEL_ARRIVAL_RATE (5.0f*0.01745329251994f)
#define LIFT_ARRIVAL_DWELL_MS 200U
#define LIFT_MOVE_KD_NM_PER_RAD_S 0.30f // 阻尼：抑制速度/过冲，过大动作发闷
#define LIFT_HOLD_KP_NM_PER_RAD 60.0f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define LIFT_HOLD_KD_NM_PER_RAD_S 3.0f // 阻尼：抑制速度/过冲，过大动作发闷
#define LIFT_HOLD_KI_NM_PER_RAD_S (LIFT_SPEED_KI*LIFT_ANGLE_KP) // 积分：补稳态负载，过大累积易回摆
#define LIFT_HOLD_BLEND_TIME_S 0.25f // 进入保持的混合时间秒；调大切换更柔和
#define LIFT_HOLD_ENTRY_RAD (10.0f*0.01745329251994f)
#define LIFT_HOLD_ENTRY_RATE (30.0f*0.01745329251994f)
#define LIFT_PITCH_RELEASE_RAD (10.0f*0.01745329251994f)
#define LIFT_PITCH_RELEASE_RATE (10.0f*0.01745329251994f)
#define LIFT_PITCH_RELEASE_DWELL_MS 200U

/* ===== Yaw收纳位与补偿：手动瞄准速度独立于补偿速度；收纳方位相对底盘。 ===== */
#define MATCH_YAW_CALIBRATED 1U
#define MATCH_YAW_FOLD_RAD (-0.4015026092529297f)
#define MATCH_YAW_HOME_KP YAW_WORLD_ANGLE_KP // 回正共用摇杆的角度P；速度PI原本即共用Yaw速度环
/* 回正速度=实际满杆上限的一半：当前满杆设定10但总限幅6，所以回正上限3rad/s。 */
#define MATCH_YAW_HOME_SPEED (0.5f*((YAW_MANUAL_RATE_RAD_S<MATCH_YAW_MAX_RATE)?YAW_MANUAL_RATE_RAD_S:MATCH_YAW_MAX_RATE))
#define MATCH_YAW_MAX_RATE 6.0f
#define MATCH_YAW_HOME_TOL (5.0f*0.01745329251994f)
#define MATCH_YAW_SETTLE_RATE (10.0f*0.01745329251994f)
#define MATCH_BODY_STOP_RATE 0.10f

/* ===== 枪口跟随与底盘IMU（不改变电机正反转） =====
 * 现场反馈：Yaw顺时针转时，原前进方向逆时针偏转，故平移变换角取反。
 * 陀螺仪轴/符号须按底盘板实际安装验证；默认正面朝上、板面水平。
 * IMU采用现有安装矩阵后的角速度，X/Y旋转不影响水平安装的Z轴。
 * 编码器/补偿使用Yaw电机正方向；本车观察约定顺时针为正，Z右手正方向取反。
 */
#define CHASSIS_GUN_TRANSFORM_SIGN (-1.0f) // 只影响随枪口平移，+1/-1；不改Yaw电机方向
#define CHASSIS_IMU_RATE_AXIS 2U // 0=X、1=Y、2=Z；水平安装用Z轴
#define CHASSIS_IMU_RATE_SIGN (1.0f) // 用户反馈补偿方向反，2026-12-20反转IMU补偿映射
#define CHASSIS_WHEEL_BODY_RATE_SIGN (1.0f) // 轮速备用映射同步反转，避免IMU/轮速切换时补偿反向
#define CHASSIS_IMU_RATE_FILTER_RAD_S 125.6637061436f // 20Hz，调小更平滑但补偿滞后
#define CHASSIS_IMU_TIMEOUT_MS 20U // 只认新陀螺样本；超时回退轮速
#define CHASSIS_IMU_WARMUP_SAMPLES 1000U // 有效采样满约1秒后使用
#define CHASSIS_IMU_MAX_RATE_RAD_S 20.0f // 超出此范围或NaN判无效

/* ===== 底盘几何/轮速/斜坡/小陀螺：保持当前实测符号，2秒一圈；加速度越大起停越快。 ===== */
#define CONTROL_STICK_DEADBAND 10
#define CONTROL_GEAR_RATIO (268.0f/17.0f)
#define CONTROL_WHEEL_RADIUS_MM 70.0f
#define CONTROL_ARM_MM 205.0f
#define CONTROL_REFERENCE_TO_RPM (CONTROL_GEAR_RATIO/(19.0f*CONTROL_WHEEL_RADIUS_MM))
#define CONTROL_INPUT_LIMIT (330000.0f*CONTROL_REFERENCE_TO_RPM)
#define CONTROL_STICK_GAIN (CONTROL_INPUT_LIMIT/660.0f)
#define CONTROL_KEY_SPEED (165000.0f*CONTROL_REFERENCE_TO_RPM)
#define CONTROL_REMOTE_FULL_RPM (660.0f*CONTROL_STICK_GAIN)
#define CONTROL_ACCEL (CONTROL_REMOTE_FULL_RPM / 0.6f)
#define CONTROL_DECEL (2.0f * CONTROL_ACCEL)
#define CONTROL_SPIN_PERIOD_S 2.0f // 秒/圈，调大降低小陀螺速度
#define CONTROL_SPIN_TARGET (60.0f*CONTROL_GEAR_RATIO*CONTROL_ARM_MM/(CONTROL_SPIN_PERIOD_S*CONTROL_WHEEL_RADIUS_MM))
#define CONTROL_SPIN_SLEW (CONTROL_SPIN_TARGET / 0.8f)
#define CONTROL_TRANSLATION_SHARE 0.70f
#define CONTROL_WHEEL_LIMIT (4500.0f*CONTROL_GEAR_RATIO/19.0f*77.5f/CONTROL_WHEEL_RADIUS_MM)
#define CONTROL_Q_BIT (1U << 6)

/* ===== 底盘功率管理：无裁判数据60W；模型系数需实测，不是电机PID。 ===== */
#define CHASSIS_POWER_DEFAULT_W 60.0f
#define CHASSIS_POWER_CURRENT_COEF 1.23e-7f
#define CHASSIS_POWER_SPEED_COEF 1.453e-7f
#define CHASSIS_POWER_IDLE_W 4.081f
#define CHASSIS_POWER_MECH_COEF ((20.0f/16384.0f)*0.3f/CHASSIS_GEAR_RATIO/9.549296586f)

/* ===== 拨弹M2006：射频Hz、电调原始电流、堵转判据及反转时长；保留36:1和8发/圈。 ===== */
#define LOADER_REDUCTION_RATIO 36.0f
#define LOADER_POCKETS 8.0f
#define LOADER_N_RATE_HZ 25.0f
#define LOADER_S_RATE_HZ 100.0f
#define LOADER_MAX_RATE_HZ 25.0f
#define LOADER_DIRECTION 1.0f
#define LOADER_CURRENT_LIMIT 5000.0f
#define LOADER_FEEDBACK_TIMEOUT_MS 20U
#define LOADER_COMMAND_TIMEOUT_MS 20U
#define LOADER_JAM_CURRENT 1800.0f
#define LOADER_JAM_SPEED_RPM 200.0f
#define LOADER_STARTUP_MS 250U
#define LOADER_JAM_MS 80U
#define LOADER_REVERSE_MS 120U
#define LOADER_PAUSE_MS 40U
#define LOADER_FORWARD_MS 180U
#define LOADER_COOLDOWN_MS 300U
#define LOADER_MAX_ATTEMPTS 3U

/* ===== 摩擦轮：目标deg/s、原始电流限幅、速度P与电流反馈P。 ===== */
#define FRICTION_PROTOCOL_VERSION 1U
#define FRICTION_LINK_TIMEOUT_MS 50U
#define FRICTION_FEEDBACK_TIMEOUT_MS 20U
#define FRICTION_TARGET_DPS 27500.0f
#define FRICTION_TARGET_RPM (FRICTION_TARGET_DPS/6.0f)
#define FRICTION_READY_RATIO 0.10f
#define FRICTION_READY_HOLD_MS 100U
#define FRICTION_CURRENT_LIMIT 15000.0f
#define FRICTION_SPEED_KP 20.0f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define FRICTION_CURRENT_KP 0.7f // 比例：调大响应/刚度增强，过大易过冲或抖动

/* ===== Yaw4310P：外层世界角P，底盘侧相对速度PI；初值套用Pitch，独立调节 ===== */
#define YAW_WORLD_ANGLE_KP 3.0f // 单位1/s，角度误差先转rad再乘P
#define YAW_SPEED_KP 0.85f // 速度误差rad/s转N·m
#define YAW_SPEED_KI 0.10f // 积分N·m/(rad/s·s)，补摩擦与偏载
#define YAW_TORQUE_LIMIT_NM 3.0f // Yaw与Pitch各自±3N·m，互不叠加
#define YAW_RATE_FILTER_RAD_S 94.2477796077f // 速度反馈15Hz低通
#define YAW_MANUAL_RATE_RAD_S 4.0f // 手动满杆瞄准速度，不因陀螺补偿放大
/* 折叠态为车体相对位置保持，不套用升降对齐的±5度死区。
 * 2Nm是双向输出上限，零误差不强制输出固定扭矩；P调大更抗偏移，D调大更抑摆。 */
#define YAW_FOLDED_TORQUE_LIMIT_NM (YAW_TORQUE_LIMIT_NM*(2.0f/3.0f))
#define YAW_FOLDED_HOLD_KP_NM_PER_RAD 35.0f
#define YAW_FOLDED_HOLD_KD_NM_PER_RAD_S 0.85f
/* 手动Yaw恢复原有航向来源及使能条件；不以新增IMU条件封锁左右摇杆。
 * 附加的云台世界速度纠偏已撤回，先使用目标速度减底盘角速度的单路补偿。 */
#define YAW_COMMAND_PERIOD_MS 4U // 云台->底盘指令更新周期，不改变电机4ms控制节拍
#define CHASSIS_WHEEL_SPEED_KP 5.3f // 实际M3508速度环P，原始电流/RPM
#define CHASSIS_WHEEL_SPEED_KI 0.02f // 原离散PID每拍累加，不能照搬达妙连续I
#define CHASSIS_WHEEL_SPEED_KD 2.5f // 原离散PID差分项
#define CHASSIS_WHEEL_CURRENT_LIMIT 16000.0f // DJI电调原始电流指令
#define CHASSIS_WHEEL_INTEGRAL_LIMIT 2000.0f
#define LOADER_SPEED_KP 10.0f // 拨弹实际速度环P
#define LOADER_SPEED_KI 0.0f
#define LOADER_SPEED_KD 0.0f

/* 以下为原舵全框架残留初始化参数，不用于当前四全向轮主闭环。
 * 保留便于追溯；不要误调这些来改变现车轮速。 */
#define LEGACY_STEER_SPEED_PID {60.0f,0.36f,0.0f}
#define LEGACY_STEER_ANGLE_PID {5.3f,0.0f,0.06f}
#define LEGACY_FOLLOW_ANGLE_PID {2.36f,0.0f,5.0f}
#define LEGACY_FOLLOW_SPEED_PID {16.0f,0.01f,1.0f}
#define LEGACY_SPIN_SPEED_PID {3.0f,0.0f,0.0f}
#define LEGACY_BUFFER_PID {3.5f,0.0f,1.0f}
#endif
