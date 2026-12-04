#ifndef PITCH_HORIZONTAL_CALIBRATION_H
#define PITCH_HORIZONTAL_CALIBRATION_H
/* User-declared horizontal pose, passive SWD read, 2026-12-03.
   Encoder was NOT zeroed on the motor. Lower link was fixed during calibration. */
#define PITCH_HORIZONTAL_CALIBRATED 1U
#define PITCH_HORIZONTAL_ENCODER_RAD (-0.5628671646f)
#define PITCH_HORIZONTAL_IMU_RAD (-0.1140213758f)
/* Startup return only; the user's normal stick/PID parameters are unchanged. */
#define PITCH_HORIZONTAL_RETURN_TIME_S 1.00f
#define PITCH_HORIZONTAL_ARRIVAL_RAD (0.01f*0.01745329251994f)
#endif
