#ifndef CHASSIS_DEBUG_CONFIG_H
#define CHASSIS_DEBUG_CONFIG_H

/* 1: wheel-only commissioning. Use the folded, fixed chassis frame even when
   lift/Pitch/Yaw feedback is absent. VT03, C/pause/link-loss and wheel feedback
   gates still apply. Yaw and continuous spin remain disabled.
   Restore 0 and rebuild the CHASSIS before integrated vehicle operation.
   VT03 remains connected to the powered gimbal board; CAN1 forwarding is needed. */
#ifndef CHASSIS_ONLY_DEBUG
#define CHASSIS_ONLY_DEBUG 0U
#endif

#endif
