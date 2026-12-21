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
#define PITCH_MANUAL_TORQUE_LIMIT 3.50f // 4310P手册额定3.5Nm，按额定扭矩限幅；协议TMAX仍为10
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

/* ===== 4340P升降：运动PID、到位保持PD、9N·m额定扭矩上限、1秒目标轨迹；到位角阈值不是目标误差补偿。 ===== */
#define LIFT_FOLDED_RAD 0.7337684631347656f
#define LIFT_DEPLOYED_RAD (-0.8875026702880859f)
#define LIFT_RETURN_TIME_S 1.0f // 秒；目标轨迹时长不保证负载实际到位时间
#define LIFT_ANGLE_KP 20.00f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define LIFT_SPEED_KP 1.50f // 比例：调大响应/刚度增强，过大易过冲或抖动
#define LIFT_SPEED_KI 0.10f // 积分：补稳态负载，过大累积易回摆
#define LIFT_CORRECTION_SPEED (270.0f*0.01745329251994f)
#define LIFT_TORQUE_LIMIT_NM 9.0f // 4340P手册额定9Nm，按额定扭矩限幅；发送按实际读回TMAX编码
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
#define YAW_TORQUE_LIMIT_NM 3.5f // 4310P手册额定3.5Nm，Yaw/Pitch各自限幅，不叠加
#define YAW_RATE_FILTER_RAD_S 94.2477796077f // 速度反馈15Hz低通
#define YAW_MANUAL_RATE_RAD_S 4.0f // 手动满杆瞄准速度，不因陀螺补偿放大
/* 折叠态为车体相对位置保持，不套用升降对齐的±5度死区。
 * 折叠保持与正常Yaw共用额定3.5Nm上限，不再按比例降额；实际出力由PID决定。 */
#define YAW_FOLDED_TORQUE_LIMIT_NM YAW_TORQUE_LIMIT_NM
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
/* ===== 升起态掉电恢复：不按跌落方向猜状态，以Flash中最后意图为准 ===== */
#define LIFT_RESTORE_LEVEL_CENTER_RAD (-50.0f*0.01745329251994f) // 仅恢复放行窗口中心；4340最终目标仍是原标定-50.850157度
#define LIFT_RESTORE_LEVEL_WINDOW_RAD (5.0f*0.01745329251994f) // 进入-55到-45度后才允许Pitch回水平
#define LIFT_RESTORE_LEVEL_DWELL_MS 40U // 在窗口连续停留毫秒；调大更保守，调小更早放行

/* ===== 键鼠独立响应；N挡摇杆原参数不变。先调斜坡/灵敏度，再调角度P，最后速度环 ===== */
#define PITCH_MOUSE_DEG_PER_COUNT 0.05f // 鼠标Y每计数目标角度；调大相同鼠标位移转得更多
#define PITCH_MOUSE_RATE_RAD_S (120.0f*0.01745329251994f) // 鼠标目标速度上限，调大快速甩动更快；仍受270度/秒纠偏上限约束
#define PITCH_MOUSE_ACCEL (720.0f*0.01745329251994f) // 鼠标斜坡度/秒平方，调大起停更跟手；原摇杆仍90
#define PITCH_MOUSE_ANGLE_KP PITCH_MANUAL_ANGLE_KP // 目标角跟随P，调大角误差消除更快，过大抖动/过冲
#define PITCH_MOUSE_SPEED_KP PITCH_MANUAL_SPEED_KP // 速度环P，调大加力更快，过大高频抖动
#define PITCH_MOUSE_SPEED_KI PITCH_MANUAL_SPEED_KI // 速度环I，补持续负载；不宜用它消除鼠标输入延迟
#define PITCH_MOUSE_RATE_FEEDFORWARD 1.0f // 目标角速度直接前馈，1先跟目标速度再修角误差；调小更柔和
#define YAW_MOUSE_DEG_PER_COUNT 0.05f // 鼠标X每计数角度，调大提高灵敏度，方向不变
#define YAW_MOUSE_ANGLE_KP YAW_WORLD_ANGLE_KP // 世界角纠偏P，调大更快跟随，过大来回摆；速度PI仍共用底盘环
#define CONTROL_MOUSE_TIMEOUT_MS 30U // 无新鼠标帧时目标速度清零；不是人为延迟，勿大幅增加

/* ===== 移动中保持：有限刚度并非机械锁。先小幅增加P，振荡则退回并检查速度反馈 ===== */
#define YAW_FOLDED_HOLD_KI_NM_PER_RAD_S 2.0f // 补持续外力，减少稳态偏移；对突发冲击不可能提前消除偏差
#define YAW_FOLDED_INTEGRAL_LIMIT_NM 0.50f // 折叠Yaw积分上限；总输出仍受折叠上限约束，防止松手/停车后反冲
/* YAW_FOLDED_HOLD_KP_NM_PER_RAD：折叠Yaw刚度；每次加5~10，D抑制回摆；达到折叠扭矩上限后再加P不增加力。
 * LIFT_HOLD_KP_NM_PER_RAD：4340到位后的刚度；每次加5~10；LIFT_HOLD_KD_NM_PER_RAD_S抑制扰动速度。
 * LIFT_HOLD_KI_NM_PER_RAD_S：缓慢补足偏载，不适合靠猛加I解决起步偏移；总输出仍限额定9Nm。 */

/* ===== 总线发送节拍：闭环仍1ms计算，仅减少重复轮电流帧，给Yaw和反馈留带宽 ===== */
#define MOTOR_TX_MAX_DEFERRED_CYCLES 3U // 4ms控制拍连续3次入队失败才停机；单次邮箱忙保留积分，反馈超时/故障仍立即退出
#define CHASSIS_MOTOR_TX_PERIOD_MS 2U // 每组500Hz；停机零电流不等待该节拍
/* ===== 摩擦轮低加速助力：只在有效使能、双轮新鲜反馈时，短时使用原15000电流上限 ===== */
#define FRICTION_BOOST_ENABLE 1U // 0关闭助力恢复原控制；未实车验证的有界候选
#define FRICTION_BOOST_SPEED_RATIO 0.80f // 低于目标80%才判定明显掉速；不是就绪阈值
#define FRICTION_BOOST_MIN_ACCEL_RPM_S 1500.0f // 正向加速度不足此值持续一段时间才助力，调大更容易触发
#define FRICTION_BOOST_QUALIFY_MS 80U // 低速/低加速持续毫秒，避免一帧抖动误触发
#define FRICTION_BOOST_SAMPLE_MS 20U // 差分加速度的采样窗口，调大更平滑但检测更慢
#define FRICTION_BOOST_MAX_MS 160U // 单次最大电流助力最长毫秒，禁止无限堵转
#define FRICTION_BOOST_COOLDOWN_MS 1500U // 两次助力最小间隔，反复按键也不绕过此间隔
#define FRICTION_BOOST_MAX_ATTEMPTS 2U // 每次持续使能最多两次；超过后掉速锁停，松开再开才恢复
#define FRICTION_BOOST_FAIL_SPEED_RATIO 0.50f // 满时仍低于目标50%认为未脱困，两轮归零并锁停
#endif
