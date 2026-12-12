#include "pyro_engineer_chassis.h"

namespace pyro
{

// 左拨杆 MID：右摇杆直接力矩，用于力矩—角度测试。
// 原重力补偿逻辑完整保留在下方注释中；UP 档 VMC 不受影响。
// 当前档位阻尼、限幅和力矩斜率限制仍作为安全边界。
void engineer_chassis_t::leg_state_pid_gravity_t::enter(owner *chassis)
{
    for (int i = 0; i < 2; ++i)
    {
        chassis->_leg_enter_active_mode(
            i, chassis->_ctx.data.current_leg_theta[i]);
    }
}

void engineer_chassis_t::leg_state_pid_gravity_t::execute(owner *chassis)
{
    for (int i = 0; i < 2; ++i)
    {
        const float q             = chassis->_ctx.data.current_leg_theta[i];
        const float qdot          = chassis->_ctx.data.current_leg_radps[i];
        const float manual_torque = chassis->_ctx.cmd->leg.manual_torque;

        chassis->_ctx.data.target_leg_theta[i] = q;
        chassis->_ctx.data.target_leg_radps[i] = 0.0f;

        // 本档不再计算和显示重力前馈，避免遥测残留上一档数据。
        chassis->_leg_clear_feedforward(i);
        chassis->_ctx.telemetry.leg_tau_manual[i]   = manual_torque;
        chassis->_ctx.telemetry.leg_control_mode[i] = 3.0f;

        // 力矩—角度测试：只输出遥控器直接给定的 q 帧力矩。
        const float raw_torque                      = manual_torque;
        chassis->_leg_apply_common_output(i, raw_torque, qdot);

        // -----------------------------------------------------
        // 原 MID 重力补偿版本，暂时保留，不参与编译和输出。
        // 恢复时注释掉上方 raw_torque，并启用以下代码。
        // -----------------------------------------------------
        // const float pitch = chassis->_ctx.data.imu_pitch;
        //
        // const auto ff = chassis->_leg_calc_feedforward(
        //     i, q, qdot, pitch, false, 0.0f, 0.0f);
        //
        // chassis->_ctx.data.leg_tau_attitude[i] = ff.attitude_tau;
        // chassis->_ctx.data.out_leg_gravity_torque[i] = ff.gravity_tau;
        // chassis->_ctx.telemetry.leg_alpha[i] = ff.theta_xt;
        // chassis->_ctx.telemetry.leg_j_dynamic[i] = ff.j_dynamic;
        // chassis->_ctx.telemetry.leg_ff_scale[i] = 1.0f;
        // chassis->_ctx.telemetry.leg_gravity_valid[i] = ff.gravity_valid;
        //
        // const float raw_torque = manual_torque + ff.gravity_tau;
        // chassis->_leg_apply_common_output(i, raw_torque, qdot);
    }
}

void engineer_chassis_t::leg_state_pid_gravity_t::exit(owner *chassis)
{
    (void)chassis;
}

} // namespace pyro
