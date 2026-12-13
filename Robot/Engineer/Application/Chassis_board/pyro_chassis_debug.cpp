/**
 * @file pyro_chassis_debug.cpp
 * @brief Engineer 底盘调试任务：腿部角度/力矩 JustFloat 观测输出（UART1）
 *
 * 当前调试通道固定为 4 个 float（10 ms/帧，小端）：
 *   CH1  current_leg_theta[0]   左腿校准后角度 q_L，rad
 *   CH2  current_leg_torque[0]  左腿实际输出力矩反馈，q 帧 N·m
 *   CH3  current_leg_theta[1]   右腿校准后角度 q_R，rad
 *   CH4  current_leg_torque[1]  右腿实际输出力矩反馈，q 帧 N·m
 *
 * 本任务只通过 UART1 发送观测数据，不参与控制闭环。
 */

#include "pyro_engineer_chassis.h"
#include "pyro_bsp_uart.h"

#include "FreeRTOS.h"
#include "task.h"
#include <cstring>

using namespace pyro;

static constexpr uint8_t  DEBUG_VAR_COUNT  = 4;
static constexpr uint32_t DEBUG_PERIOD_MS  = 10;

static const uint8_t JCOM_FRAME_TAIL[4] = {0x00, 0x00, 0x80, 0x7F};

static uart_drv_t         *s_debug_uart = nullptr;
static engineer_chassis_t *s_chassis    = nullptr;
static uint8_t s_send_buf[DEBUG_VAR_COUNT * sizeof(float) + sizeof(JCOM_FRAME_TAIL)];

// 不占 JustFloat 通道；可在调试器中观察，用于判断 UART 写入是否失败。
static volatile uint32_t s_debug_frame_seq      = 0;
static volatile uint32_t s_debug_uart_error_cnt = 0;

static void jcom_send(const float *vars)
{
    uint8_t offset = 0;
    memcpy(s_send_buf + offset, vars, sizeof(float) * DEBUG_VAR_COUNT);
    offset += sizeof(float) * DEBUG_VAR_COUNT;
    memcpy(s_send_buf + offset, JCOM_FRAME_TAIL, sizeof(JCOM_FRAME_TAIL));
    offset += sizeof(JCOM_FRAME_TAIL);

    ++s_debug_frame_seq;
    if (s_debug_uart &&
        s_debug_uart->write(s_send_buf, offset, 100) != PYRO_OK)
    {
        ++s_debug_uart_error_cnt;
    }
}

static void debug_thread(void *argument)
{
    (void)argument;

    vTaskDelay(pdMS_TO_TICKS(100));
    s_chassis    = engineer_chassis_t::instance();
    s_debug_uart = &bsp_uart::get_uart1();

    float vars[DEBUG_VAR_COUNT]{};

    while (true)
    {
        if (s_chassis)
        {
            const auto &ctx = s_chassis->get_ctx();
            const auto &d   = ctx.data;

            // 校准后的 q 帧角度与 DM 实际力矩反馈；左右顺序与 LEG_MOTOR_SIGN 一致。
            vars[0] = d.current_leg_theta[0];
            vars[1] = d.current_leg_torque[0];
            vars[2] = d.current_leg_theta[1];
            vars[3] = d.current_leg_torque[1];

            // 若要观测控制器最终下发的指令力矩，将对应通道改为：
            // vars[1] = d.out_leg_torque[0];
            // vars[3] = d.out_leg_torque[1];
            jcom_send(vars);
        }

        vTaskDelay(pdMS_TO_TICKS(DEBUG_PERIOD_MS));
    }
}

extern "C" void chassis_debug_init()
{
    xTaskCreate(debug_thread, "chassis_debug", 512, nullptr,
                configMAX_PRIORITIES - 4, nullptr);
}
