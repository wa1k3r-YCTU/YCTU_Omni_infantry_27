#include "communication.h"
#include "vehicle_mode.h"
#include "loader_control.h"
#include "chassis_optimization.h"
extern VehicleControl vehicle_control;
#include <string.h>
#include <stdint.h>
#include <usart.h>
#include <stdarg.h>



// 全局缓冲区定义
uint8_t vofa_buffer[VOFA_BUFFER_SIZE];

// 核心发送函数
void Vofa_Send_Multi_Clean(float values[], uint8_t count)
{
    if (count == 0 || count > VOFA_MAX_CHANNELS) {
        return;
    }
                                        
    // 将浮点数数组直接拷贝到缓冲区
    memcpy(vofa_buffer, values, count * sizeof(float));
    
    // 添加结束标志
    const uint8_t end_marker[4] = {0x00, 0x00, 0x80, 0x7F};
    memcpy(&vofa_buffer[count * sizeof(float)], end_marker, 4);
    
    HAL_UART_Transmit_DMA(&huart1, vofa_buffer, count * sizeof(float) + 4);
}

// 包装函数：发送单个值
void Vofa_Send_1(float value)
{
    float data[1] = {value};
    Vofa_Send_Multi_Clean(data, 1);
}

// 包装函数：发送两个值
void Vofa_Send_2(float value1, float value2)
{
    float data[2] = {value1, value2};
    Vofa_Send_Multi_Clean(data, 2);
}

// 包装函数：发送三个值
void Vofa_Send_3(float value1, float value2, float value3)
{
    float data[3] = {value1, value2, value3};
    Vofa_Send_Multi_Clean(data, 3);
}
// 包装函数：发送四个值
void Vofa_Send_4(float value1, float value2, float value3, float value4)
{
    float data[4] = {value1, value2, value3, value4};
    Vofa_Send_Multi_Clean(data, 4);
}

// 包装函数：发送五个值
void Vofa_Send_5(float value1, float value2, float value3, float value4, float value5)
{
    float data[5] = {value1, value2, value3, value4, value5};
    Vofa_Send_Multi_Clean(data, 5);
}

// 包装函数：发送六个值
void Vofa_Send_6(float value1, float value2, float value3, float value4, float value5, float value6)
{
    float data[6] = {value1, value2, value3, value4, value5, value6};
    Vofa_Send_Multi_Clean(data, 6);
}

// 包装函数：发送七个值
void Vofa_Send_7(float value1, float value2, float value3, float value4, float value5, float value6, float value7)
{
    float data[7] = {value1, value2, value3, value4, value5, value6, value7};
    Vofa_Send_Multi_Clean(data, 7);
}

// 包装函数：发送八个值
void Vofa_Send_8(float value1, float value2, float value3, float value4, float value5, float value6, float value7, float value8)
{
    float data[8] = {value1, value2, value3, value4, value5, value6, value7, value8};
    Vofa_Send_Multi_Clean(data, 8);
}



#include <stdio.h>
#include "CAN_receive.h"

/* Sole UART2 TX producer in this build. Static storage remains valid during DMA. */
void Yaw_Diagnostic_Service(void)
{
    static uint32_t last_print;
    static uint8_t banner_sent;
    static CAN_YawDiagnostic d;
    static char text[2560];
    static const char *const reasons[] = {
        "ENABLED", "RC_STOP", "TARGET_STOP", "NO_FEEDBACK", "MOTOR_FAULT", "WAIT_ENABLE", "WAIT_FEEDBACK", "FOLDED_STOP"
    };
    uint32_t now = HAL_GetTick();
    int length;
    if (huart1.gState != HAL_UART_STATE_READY || now - last_print < 500U)
        return;
    if (!banner_sent)
    {
        static uint8_t banner[] =
            "\r\nYAW_DIAG_V12 UART2=USART1 TX=PA9 115200 8N1\r\n"
            "CAN2 Yaw slave=0x03 master=0x13 MIT QUERY_DLC=4 START_WITHOUT_FEEDBACK=1 YAW_RESERVED_MAILBOX=1 BASIC_CONTROL=1 WHEEL_FAIR_TX=1 WHEEL_FEEDBACK_TIMEOUT_MS=50; counts=queued, not bus ACK\r\n";
        if (HAL_UART_Transmit_DMA(&huart1, banner, sizeof(banner) - 1U) == HAL_OK)
        {
            banner_sent = 1U;
            last_print = now;
        }
        return;
    }
    CAN_get_yaw_diagnostic(&d);
    length = snprintf(text, sizeof(text),
        "[CHASSIS] v_mmps=%ld,%ld spin_mradps=%ld mix_permille=%ld,%ld,%ld power_mW=%ld/%ld budget_mW=%ld ref_mW=%ld fresh=%u,%u sat=0x%X\r\n"
        "[LOADER] en=%u feed=%u fresh=%u age=%lu state=%u tries=%u rate_mHz=%ld/%ld target_rpm=%ld actual_rpm=%ld current=%ld cmd=%ld\r\n"
        "[FRICTION] en=%u ready=%u flags=%u age=%lu token=%u rpm=%d,%d tx=%lu/%lu\r\n"
        "[VEHICLE] state=%u requested=%u block=%u requests=%lu\r\n"
        "[YAW] t=%lu rc=%u mode=%u pause=%u wait=%s target=%u target_age=%lu rate=%d\r\n"
        "[CAN2] rx=%lu last=0x%03lX dlc=%lu rx13=%lu bad13=%lu fb=%lu seen=%u fresh=%u age=%lu status=0x%X\r\n"
        "[TX] query=%lu/%lu enable=%lu/%lu disable=%lu/%lu mit=%lu/%lu last=%lu\r\n"
        "[BUS] ESR=0x%08lX TEC=%lu REC=%lu LEC=%lu BOFF=%lu pending=%lu HAL=0x%08lX\r\n"
        "[STOP] phase=%lu reason=%lu fb_age=%lu periodic_deferred=%lu\r\n"
        "[STOP_LATCH] count=%lu tick=%lu rc_age=%lu peer_age=%lu target_age=%lu status=%lu state=%lu crc=%lu frag=%lu ESR1=%08lX ESR2=%08lX mit=%lu/%lu max_gap=%lu\r\n"
        "[RC] valid=%lu crc=%lu fragments=%lu [RX13] %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
        (long)(chassis_debug.body_vx_mps*1000.0f),(long)(chassis_debug.body_right_mps*1000.0f),
        (long)(chassis_debug.body_spin_radps*1000.0f),
        (long)(chassis_debug.translation_scale*1000.0f),(long)(chassis_debug.spin_scale*1000.0f),
        (long)(chassis_debug.wheel_scale*1000.0f),
        (long)(chassis_debug.estimated_requested_w*1000.0f),
        (long)(chassis_debug.estimated_applied_w*1000.0f),(long)(chassis_debug.power_budget_w*1000.0f),
        (long)(chassis_debug.referee_measured_w*1000.0f),
        chassis_debug.status_fresh,chassis_debug.power_fresh,chassis_debug.saturated_mask,
        loader_control.enabled,loader_control.feeding,loader_control.fresh,
        (unsigned long)loader_control.feedback_age_ms,loader_control.state,loader_control.attempts,
        (long)(loader_control.requested_rate_hz*1000.0f),(long)(loader_control.effective_rate_hz*1000.0f),
        (long)loader_control.target_rpm,(long)loader_control.actual_rpm,
        (long)loader_control.actual_current,(long)loader_control.command_current,
        friction_link.enabled,friction_link.ready,friction_link.flags,
        (unsigned long)friction_link.age_ms,friction_link.token,
        friction_link.rpm[0],friction_link.rpm[1],
        (unsigned long)friction_link.tx_ok,(unsigned long)friction_link.tx_fail,
        vehicle_control.state,vehicle_control.requested_state,vehicle_control.blocked_reason,
        (unsigned long)vehicle_control.request_count,
        (unsigned long)d.now, d.rc_active, d.rc_mode, d.rc_pause,
        reasons[d.wait_reason <= 7U ? d.wait_reason : 4U], d.target_enabled,
        (unsigned long)d.target_age_ms, (int)d.target_rate_mrad_s,
        (unsigned long)d.can2_rx, (unsigned long)d.last_rx_id, (unsigned long)d.last_rx_dlc,
        (unsigned long)d.rx13, (unsigned long)d.bad13, (unsigned long)d.feedback_count,
        d.feedback_seen, d.feedback_fresh, (unsigned long)d.feedback_age_ms, d.motor_status,
        (unsigned long)d.query_ok, (unsigned long)d.query_fail,
        (unsigned long)d.enable_ok, (unsigned long)d.enable_fail,
        (unsigned long)d.disable_ok, (unsigned long)d.disable_fail,
        (unsigned long)d.mit_ok, (unsigned long)d.mit_fail, (unsigned long)d.last_tx_result,
        (unsigned long)d.esr, (unsigned long)((d.esr >> 16) & 0xFFU),
        (unsigned long)((d.esr >> 24) & 0xFFU), (unsigned long)((d.esr >> 4) & 7U),
        (unsigned long)((d.esr >> 2) & 1U), (unsigned long)d.pending, (unsigned long)d.hal_error,
        (unsigned long)d.phase, (unsigned long)d.stop_reason,
        (unsigned long)d.stop_feedback_age, (unsigned long)d.periodic_deferred,
        (unsigned long)d.stop_count,(unsigned long)d.stop_tick,(unsigned long)d.stop_rc_age,
        (unsigned long)d.stop_peer_age,(unsigned long)d.stop_target_age,(unsigned long)d.stop_status,
        (unsigned long)d.stop_state,(unsigned long)d.stop_crc,(unsigned long)d.stop_fragments,
        (unsigned long)d.stop_can1_esr,(unsigned long)d.stop_can2_esr,
        (unsigned long)d.stop_tx_ok,(unsigned long)d.stop_tx_fail,(unsigned long)d.max_service_gap,
        (unsigned long)d.rc_valid_count, (unsigned long)d.rc_crc_errors,
        (unsigned long)d.rc_fragment_errors,
        d.feedback_data[0], d.feedback_data[1], d.feedback_data[2], d.feedback_data[3],
        d.feedback_data[4], d.feedback_data[5], d.feedback_data[6], d.feedback_data[7]);
    if (length > 0 && (unsigned)length < sizeof(text) &&
        HAL_UART_Transmit_DMA(&huart1, (uint8_t *)text, (uint16_t)length) == HAL_OK)
        last_print = now;
}
