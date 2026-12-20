> 2026-12-08 V27候选：完整整车联动与标定已接入，取消仅底盘模式。只读标定Yaw收纳编码器-0.401502609rad，Pitch相对水平下俯32.17/上仰44.07度。停车/Yaw回零/Pitch回平后才升降，折叠Yaw主动保持，鼠标Pitch/软限位/轮速自旋补偿接入。用户要求两颗4310P各限3Nm：Yaw改用位置P35和速度PI0.85/0.10，Pitch峰值3Nm，升降7Nm不变。根目录control_config.h为带中文单位/效果说明的双板共享调参入口，纳入双板固件哈希。CAN1摩擦轮0x44B/C保留，恢复状态迁移0x44D、归位停稳0x44E解决原编号重叠，本版必须配套更新双板。双板编译0错误、生产函数离线测试通过，未烧录/未发送使能运动，尚待架空整车验收。固定命令firmware.ps1不变。详见`集中调参与整车联动V27_2026-12-08.md`。

> 2026-12-05 固定入口：以后统一使用 `firmware.ps1 -Action Build`、`firmware.ps1 -Action FlashGimbal`、`firmware.ps1 -Action FlashChassis`，不再更换版本号命令。双板已由固定入口构建0错误，离线烧录前检查通过；未实际烧录。详情见 `固定编译烧录命令.md`。

# Climber 四全向轮双 C 板控制工程

成功Build后的烧录文件固定在 **`build/firmware/`**：`gimbal.hex`是云台，`chassis.hex`是底盘，可直接用于USB DFU或SWD工具。同目录提供BIN（起始地址`0x08000000`）及AXF/MAP调试文件。原编译、烧录命令不变。

以原Climber框架改造，双板均使用RoboMaster C板。保留整车框架，底盘为四全向轮，遥控使用VT03；云台包含Yaw4310P、Pitch4310P和4340P升降连杆。

- 当前源代码：**V25升降阻尼/位置保持候选**，完成构建及逻辑测试；不能视为已完成实车验证。
- [当前项目状态](当前项目状态_2026-12-04.md)：硬件、参数、实测与待验证项。
- [整车控制逻辑与接线](Climber整车控制逻辑与接线手册.md)。
- [V25修改与验证步骤](升降阻尼与位置保持V25_2026-12-04.md)。
- [GitHub与CLion协作流程](GitHub与CLion协作流程.md)。

## 目录

| 路径 | 用途 |
|---|---|
| `2026_Steer-Omni_infantry_gimbal/2026_Steer-Omni_infantry_gimbal` | 云台固件源工程 |
| `2026_Steer-Omni_infantry_chassis/2026_Steer-Omni_infantry_chassis` | 底盘固件源工程 |
| `codex-build-verification/*.py` | 构建及调试脚本；历史脚本可能依赖原机目录/历史样本 |
| `4340P升降位置标定.json` | 暂定折叠/升起端点及来源记录 |

## 当前构建方式

Windows、本机Keil MDK/UV4及Python。CLion用于编辑、Git与审查，当前仍由Keil编译固件；此仓库没有完成GCC/CMake工具链迁移。

```powershell
Set-Location 'D:\codex-project\climber-control'

# 编译双板
.\firmware.ps1 -Action Build

# 烧录云台板
.\firmware.ps1 -Action FlashGimbal

# 烧录底盘板
.\firmware.ps1 -Action FlashChassis
```

依赖的编译工具路径目前沿用原机配置，见协作文档。首次克隆先Build，生成本机产物记录，再执行手动烧录。底盘已有配套V24时，V25只需更新云台。**自动构建不得绑定自动烧录或实车动作。**

原有源码含不同编码及换行风格，使用Git时保留字节，不进行全仓库UTF-8转换或格式化。原工程和第三方库已有版权/许可证文本继续保留。
