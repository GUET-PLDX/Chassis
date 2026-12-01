#pragma once

// clang-format off
/* MODULE MANIFEST */
// clang-format on

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>

#include "CMD.hpp"
#include "Motor.hpp"
#include "PowerControl.hpp"
#include "Referee.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "timebase.hpp"
#include "transform.hpp"

#define M3508_NM_TO_LSB_RATIO 52437.5f /* 3508 转子扭矩到电机控制值的比例 */

#define OMNI_MOTOR_MAX_OMEGA 52 /* 全向轮输出轴最大角速度 rad/s */

#define OMNI_CHASSIS_MAX_POWER 100 /* 裁判系统离线时的默认功率上限 W */

template <typename ChassisType>
class Chassis;

class Omni {
 public:
  struct ChassisParam {
    float wheel_radius = 0.0f;
    float wheel_to_center = 0.0f;
    float reduction_ratio = 0.0f;
    float wheel_resistance = 0.0f; /* Wheel-side resistance torque, N*m. */
    float error_compensation =
        0.0f; /* Full-compensation wheel speed, rad/s; zero disables ramping. */
    float mass_kg = 0.0f;
    float length = 0.0f;
    float width = 0.0f;
    float rotor_speed_scale =
        1.0f; /* 旋转模式转速缩放比例，降低可给平移留出更多功率 */
    float rotor_omega_min_scale = 0.55f; /* 功率受限时旋转最小转速比例 */
    float rotor_buffer_low_j = 35.0f;    /* 缓冲能量低阈值 J */
    float rotor_buffer_high_j = 70.0f;   /* 缓冲能量高阈值 J */
    float rotor_scale_lpf_alpha = 0.2f;  /* 动态缩放一阶低通系数 */
    /* 底盘前馈限幅；0 关闭对应分量。 */
    float ff_max_force_n = 0.0f;
    float ff_max_torque_nm = 0.0f;
  };

  struct ChassisVelocity {
    float vx_mps;
    float vy_mps;
    float wz_rad_s;
  };

  enum class ChassisMode : uint8_t {
    RELAX,
    INDEPENDENT,
    ROTOR,
    FOLLOW,
    NAVIGATION,
    NAVIGATION_ROTOR = 6,
    HOLE = 7,
  };

  /**
   * @brief 构造函数，初始化全向轮底盘控制对象
   * @param cmd 控制命令引用
   * @param motor_wheel_0 第0个驱动轮电机指针
   * @param motor_wheel_1 第1个驱动轮电机指针
   * @param motor_wheel_2 第2个驱动轮电机指针
   * @param motor_wheel_3 第3个驱动轮电机指针
   * @param motor_steer_0 第0个舵向电机指针（本底盘未使用）
   * @param motor_steer_1 第1个舵向电机指针（本底盘未使用）
   * @param motor_steer_2 第2个舵向电机指针（本底盘未使用）
   * @param motor_steer_3 第3个舵向电机指针（本底盘未使用）
   * @param task_stack_depth 控制线程栈深度
   * @param chassis_param 全向轮底盘参数
   * @param pid_follow 跟随控制PID参数
   * @param pid_velocity_x X方向速度PID参数
   * @param pid_velocity_y Y方向速度PID参数
   * @param pid_omega 角速度PID参数
   * @param pid_wheel_omega_0 轮子0角速度PID参数
   * @param pid_wheel_omega_1 轮子1角速度PID参数
   * @param pid_wheel_omega_2 轮子2角速度PID参数
   * @param pid_wheel_omega_3 轮子3角速度PID参数
   * @param pid_steer_angle_0 舵机0角度PID参数（本底盘未使用）
   * @param pid_steer_angle_1 舵机1角度PID参数（本底盘未使用）
   * @param pid_steer_angle_2 舵机2角度PID参数（本底盘未使用）
   * @param pid_steer_angle_3 舵机3角度PID参数（本底盘未使用）
   */
  Omni(Motor* motor_wheel_0, Motor* motor_wheel_1, Motor* motor_wheel_2,
       Motor* motor_wheel_3, Motor* motor_steer_0, Motor* motor_steer_1,
       Motor* motor_steer_2, Motor* motor_steer_3, CMD* cmd,
       PowerControl* power_control, Referee* referee, uint32_t task_stack_depth,
       ChassisParam chassis_param, LibXR::PID<float>::Param pid_follow,
       LibXR::PID<float>::Param pid_velocity_x,
       LibXR::PID<float>::Param pid_velocity_y,
       LibXR::PID<float>::Param pid_omega,
       LibXR::PID<float>::Param pid_wheel_speed_0,
       LibXR::PID<float>::Param pid_wheel_speed_1,
       LibXR::PID<float>::Param pid_wheel_speed_2,
       LibXR::PID<float>::Param pid_wheel_speed_3,
       LibXR::PID<float>::Param pid_steer_angle_0,
       LibXR::PID<float>::Param pid_steer_angle_1,
       LibXR::PID<float>::Param pid_steer_angle_2,
       LibXR::PID<float>::Param pid_steer_angle_3,
       LibXR::PID<float>::Param pid_steer_speed_0,
       LibXR::PID<float>::Param pid_steer_speed_1,
       LibXR::PID<float>::Param pid_steer_speed_2,
       LibXR::PID<float>::Param pid_steer_speed_3,
       LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH,
       ChassisTopicNames topic_names = {})
      : PARAM(chassis_param),
        /* 电机布局：
         *  wheel0   ▲ y  wheel3
         *      ↙    │     ↖
         *           │
         *  ─────────┼────────▶x
         *           │
         *      ↘    │     ↗
         *  wheel1   │    wheel2 */
        wheel_{.motor = {motor_wheel_0, motor_wheel_1, motor_wheel_2,
                         motor_wheel_3}},
        pid_follow_(pid_follow),
        pid_velocity_x_(pid_velocity_x),
        pid_velocity_y_(pid_velocity_y),
        pid_omega_(pid_omega),
        pid_wheel_speed_{pid_wheel_speed_0, pid_wheel_speed_1,
                         pid_wheel_speed_2, pid_wheel_speed_3},
        cmd_(cmd),
        power_control_(power_control) {
    UNUSED(motor_steer_0);
    UNUSED(motor_steer_1);
    UNUSED(motor_steer_2);
    UNUSED(motor_steer_3);
    UNUSED(pid_steer_speed_0);
    UNUSED(pid_steer_speed_1);
    UNUSED(pid_steer_speed_2);
    UNUSED(pid_steer_speed_3);
    UNUSED(pid_steer_angle_0);
    UNUSED(pid_steer_angle_1);
    UNUSED(pid_steer_angle_2);
    UNUSED(pid_steer_angle_3);

    for (int i = 0; i < 4; i++) {
      wheel_.command[i].mode = Motor::ControlMode::MODE_TORQUE;
      wheel_.command[i].reduction_ratio = chassis_param.reduction_ratio;
      wheel_.command[i].torque = 0.0f;
      wheel_.command[i].position = 0.0f;
      wheel_.command[i].velocity = 0.0f;
      wheel_.command[i].kp = 0.0f;
      wheel_.command[i].kd = 0.0f;
    }

    topic_names_ = topic_names;
    thread_.Create(this, ThreadFunction, "OmniChassisThread", task_stack_depth,
                   thread_priority);
    /* 本底盘类型无裁判系统 UI，referee 参数仅为与共享外壳签名一致而保留 */
    UNUSED(referee);

    auto start_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Omni* omni, uint32_t event_id) {
          ASSERT(!in_isr);
          if (in_isr) return;
          UNUSED(event_id);
          omni->mutex_.Lock();
          omni->chassis_event_ = ChassisMode::RELAX;
          omni->mutex_.Unlock();
        },
        this);

    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Omni* omni, uint32_t event_id) {
          ASSERT(!in_isr);
          if (in_isr) return;
          UNUSED(event_id);
          omni->mutex_.Lock();
          omni->chassis_event_ = ChassisMode::RELAX;
          omni->LostCtrl();
          omni->mutex_.Unlock();
        },
        this);

    cmd_->GetEvent().Register(CMD::CMD_EVENT_START_CTRL, start_ctrl_callback);
    cmd_->GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
  }

  /**
   * @brief 全向轮底盘控制线程函数
   * @param omni Omni对象指针
   * @details 控制线程主循环，负责接收控制指令、执行运动学解算和动力学控制输出
   */
  static void ThreadFunction(Omni* omni) {
    omni->mutex_.Lock();

    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> cmd_suber(
        omni->topic_names_.chassis_cmd);
    LibXR::Topic::ASyncSubscriber<Referee::ChassisPack> referee_suber(
        omni->topic_names_.chassis_ref);
    /* 底盘倾角直接取自本板 AHRS，不再跨板取云台板 IMU 姿态做反推 */
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> chassis_euler_suber(
        omni->topic_names_.gimbal_euler);
    LibXR::Topic::ASyncSubscriber<float> yawmotor_angle_suber("yawmotor_angle");

    cmd_suber.StartWaiting();
    referee_suber.StartWaiting();
    chassis_euler_suber.StartWaiting();
    yawmotor_angle_suber.StartWaiting();
    omni->last_online_time_ = LibXR::Timebase::GetMicroseconds();
    auto last_time = LibXR::Timebase::GetMilliseconds();
    omni->mutex_.Unlock();

    while (true) {
      const auto cycle_start = LibXR::Timebase::GetMicroseconds();
      /* 取数只碰订阅者私有数据，放在锁外，避免与 topic 内部同步形成嵌套锁 */
      const bool command_available = cmd_suber.Available();
      CMD::ChassisCMD topic_command{};
      if (command_available) {
        topic_command = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }

      if (referee_suber.Available()) {
        omni->referee_chassis_pack_ = referee_suber.GetData();
        referee_suber.StartWaiting();
      }

      if (chassis_euler_suber.Available()) {
        omni->motion_.euler = chassis_euler_suber.GetData();
        chassis_euler_suber.StartWaiting();
      }

      if (yawmotor_angle_suber.Available()) {
        omni->motion_.yawmotor_angle = yawmotor_angle_suber.GetData();
        yawmotor_angle_suber.StartWaiting();
      }

      /* 锁只保护与其他上下文共享的状态机与 PID：算完即解锁 */
      omni->mutex_.Lock();
      if (command_available && !omni->coherent_control_) {
        omni->cmd_data_ = topic_command;
        omni->last_cmd_time_ = LibXR::Timebase::GetMicroseconds();
      }
      omni->Update();
      omni->UpdateCMD();
      omni->SelfResolution();
      omni->InverseKinematicsSolution();
      omni->DynamicInverseSolution();
      omni->CalculateMotorCurrent();
      omni->PowerControlUpdate();
      omni->OutputToDynamics();
      omni->mutex_.Unlock();

      omni->timing_.cycle_time_us =
          (LibXR::Timebase::GetMicroseconds() - cycle_start).ToMicrosecond();
      omni->timing_.max_cycle_time_us = std::max(
          omni->timing_.max_cycle_time_us, omni->timing_.cycle_time_us);
      const auto now = LibXR::Timebase::GetMilliseconds();
      const uint32_t elapsed_ms = (now - last_time).ToMillisecond();
      if (elapsed_ms >= CONTROL_PERIOD_MS &&
          elapsed_ms < std::numeric_limits<uint32_t>::max() / 2U) {
        ++omni->timing_.overrun_count;
        omni->timing_.missed_periods += elapsed_ms / CONTROL_PERIOD_MS;
        last_time = now;
      }
      omni->thread_.SleepUntil(last_time, CONTROL_PERIOD_MS);
    }
  }

  /**
   * @brief 更新电机状态
   * @details 获取当前时间戳并更新所有驱动轮电机的状态
   */
  void Update() {
    auto now = LibXR::Timebase::GetMicroseconds();
    dt_ = (now - last_online_time_).ToSecondf();
    last_online_time_ = now;

    for (int i = 0; i < 4; i++) {
      const bool WHEEL_UPDATE_OK =
          wheel_.motor[i]->Update() == LibXR::ErrorCode::OK;
      wheel_.feedback[i] = wheel_.motor[i]->GetFeedback();
      wheel_.online[i] = WHEEL_UPDATE_OK && wheel_.feedback[i].state != 0U;
    }
  }

  /** @brief 在互斥保护下读取实际模式，供双板链路确认切换结果。 */
  ChassisMode GetMode() {
    LibXR::Mutex::LockGuard lock(mutex_);
    return chassis_event_;
  }

  /** @brief 轮速正解算的车体系实测速度快照（与 setpoint
   * 同轴同号），供双板回传。 */
  struct MeasuredState {
    ChassisVelocity velocity{};
    bool wheel_online[4]{};
    ChassisMode mode = ChassisMode::RELAX;
    LibXR::MicrosecondTimestamp sample_time_us = 0; /* 0 表示尚未解算 */
  };

  MeasuredState GetMeasuredState() {
    LibXR::Mutex::LockGuard lock(mutex_);
    MeasuredState state{};
    state.velocity = motion_.measured;
    for (int i = 0; i < 4; i++) {
      state.wheel_online[i] = wheel_.online[i];
    }
    state.mode = chassis_event_;
    state.sample_time_us = measured_time_us_;
    return state;
  }

  /**
   * @brief 设置底盘模式 (由 Chassis 外壳调用)
   * @param mode 要设置的新模式
   */
  void SetMode(uint32_t mode) {
    LibXR::Mutex::LockGuard lock(mutex_);
    SetModeLocked(static_cast<ChassisMode>(mode));
  }

  bool ApplyControlCommand(ChassisMode mode, const CMD::ChassisCMD& command) {
    LibXR::Mutex::LockGuard lock(mutex_);
    coherent_control_ = true;
    cmd_data_ = command;
    last_cmd_time_ = LibXR::Timebase::GetMicroseconds();
    if (chassis_event_ == mode) return false;
    SetModeLocked(mode);
    return true;
  }

 private:
  void SetModeLocked(ChassisMode mode) {
    chassis_event_ = mode;
    pid_omega_.Reset();
    pid_velocity_x_.Reset();
    pid_velocity_y_.Reset();
    pid_follow_.Reset();
    for (int i = 0; i < 4; i++) {
      pid_wheel_speed_[i].Reset();
    }
  }

 public:
  /**
   * @brief 更新底盘控制指令状态
   * @details 从CMD获取底盘控制指令，并转换为目标速度
   */
  void UpdateCMD() {
    const float max_v =
        PARAM.wheel_radius * static_cast<float>(OMNI_MOTOR_MAX_OMEGA);

    /* 先生成目标角速度 */
    switch (chassis_event_) {
      case ChassisMode::RELAX:
        motion_.setpoint.wz_rad_s = 0.0f;
        break;

      case ChassisMode::INDEPENDENT:
        motion_.setpoint.wz_rad_s =
            max_v * cmd_data_.wz / PARAM.wheel_to_center;
        break;

      case ChassisMode::ROTOR:
        motion_.setpoint.wz_rad_s =
            -static_cast<float>(max_v / PARAM.wheel_to_center);
        break;

      case ChassisMode::NAVIGATION_ROTOR: {
        const float max_yaw_rate = max_v / PARAM.wheel_to_center;
        motion_.setpoint.wz_rad_s =
            std::clamp(cmd_data_.wz, -max_yaw_rate, max_yaw_rate);
      } break;

        /* 正方向跟随云台 */
      case ChassisMode::FOLLOW:
      case ChassisMode::HOLE:
        motion_.setpoint.wz_rad_s =
            -pid_follow_.Calculate(chassis_event_ == ChassisMode::HOLE
                                       ? static_cast<float>(LibXR::PI) / 4.0f
                                       : 0.0f,
                                   motion_.yawmotor_angle, dt_);
        break;

      case ChassisMode::NAVIGATION:
        motion_.setpoint.wz_rad_s = cmd_data_.wz;
        break;

      default:
        break;
    }

    /* 再生成目标平移速度 */
    switch (chassis_event_) {
      case ChassisMode::RELAX:
        motion_.setpoint.vx_mps = 0.0f;
        motion_.setpoint.vy_mps = 0.0f;
        break;
      case ChassisMode::ROTOR:
      case ChassisMode::FOLLOW: {
        float beta = motion_.yawmotor_angle;
        float cos_beta = cosf(beta);
        float sin_beta = sinf(beta);
        motion_.setpoint.vx_mps =
            (cos_beta * cmd_data_.vx * max_v - sin_beta * cmd_data_.vy * max_v);
        motion_.setpoint.vy_mps =
            (sin_beta * cmd_data_.vx * max_v + cos_beta * cmd_data_.vy * max_v);
      } break;
      case ChassisMode::INDEPENDENT: {
        /* 独立模式用菱形限幅适配摇杆边界 */
        float s = fabsf(cmd_data_.vx) + fabsf(cmd_data_.vy);
        float k = (s <= 1.0f) ? max_v : (max_v / s);
        motion_.setpoint.vx_mps = SQRT2 * k * cmd_data_.vx;
        motion_.setpoint.vy_mps = SQRT2 * k * cmd_data_.vy;
      } break;
      case ChassisMode::NAVIGATION:
      case ChassisMode::NAVIGATION_ROTOR:
      case ChassisMode::HOLE:
        motion_.setpoint.vx_mps = cmd_data_.vx;
        motion_.setpoint.vy_mps = cmd_data_.vy;
        break;
      default:
        break;
    }

    /* 旋转模式按平移输入和功率状态动态压低转速 */
    float rotor_translation_scale = 1.0f;
    if (chassis_event_ == ChassisMode::ROTOR ||
        chassis_event_ == ChassisMode::NAVIGATION_ROTOR) {
      float translation_magnitude =
          sqrtf(motion_.setpoint.vx_mps * motion_.setpoint.vx_mps +
                motion_.setpoint.vy_mps * motion_.setpoint.vy_mps);
      float translation_ratio = 0.0f;
      if (max_v > 1e-3f) {
        translation_ratio =
            std::clamp(translation_magnitude / max_v, 0.0f, 1.0f);
      }
      rotor_translation_scale =
          1.0f - (1.0f - PARAM.rotor_speed_scale) * translation_ratio;
      motion_.setpoint.wz_rad_s *=
          rotor_translation_scale * motion_.rotor_dynamic_scale;
    }
  }

  /**
   * @brief 前馈死区软限幅
   * @param x 输入值
   * @param dz 死区范围
   * @return 软限幅后的输出
   */
  float SoftDeadzone(float x, float dz) {
    if (fabs(x) < dz) {
      return 0.0f;
    } else {
      return (fabs(x) - dz) * (x > 0.0f ? 1.0f : -1.0f);
    }
  }

  /* Calculate wheel-side resistance compensation torque in N*m. */
  float ResistanceTorque(float target_omega) const {
    constexpr float RESISTANCE_EPSILON = 1e-6f;
    if (PARAM.wheel_resistance <= RESISTANCE_EPSILON ||
        fabsf(target_omega) <= RESISTANCE_EPSILON) {
      return 0.0f;
    }

    if (PARAM.error_compensation > RESISTANCE_EPSILON) {
      return PARAM.wheel_resistance *
             std::clamp(target_omega / PARAM.error_compensation, -1.0f, 1.0f);
    }

    return copysignf(PARAM.wheel_resistance, target_omega);
  }

  /**
   * @brief 计算车体系坡度补偿合力 {Fx, Fy}，单位 N。
   * @details 整车重力由 mass_kg*9.81 推导，按本板 AHRS 的 Roll/Pitch
   * 计算抗下滑力， 保留 PI/50 的软死区，由 DynamicInverseSolution
   * 以零偏航力矩分配。
   * @warning 实车使用前须确认 AHRS 轴向和补偿力方向。
   */
  std::array<float, 2> FeedForward() {
    const float GRAVITY = PARAM.mass_kg * 9.81f;
    if (!std::isfinite(GRAVITY) || GRAVITY <= 0.0f ||
        !std::isfinite(motion_.euler.Roll()) ||
        !std::isfinite(motion_.euler.Pitch())) {
      return {};
    }
    const float K = static_cast<float>(LibXR::PI / 50.0);
    return {GRAVITY * SoftDeadzone(sinf(motion_.euler.Roll()), sinf(K)),
            GRAVITY * SoftDeadzone(sinf(motion_.euler.Pitch()), sinf(K))};
  }

  /**
   * @brief 全向轮底盘正运动学解算
   * @details 根据四个全向轮的角速度，解算出底盘当前的运动状态
   */
  void SelfResolution() {
    motion_.measured.vx_mps =
        -(wheel_.feedback[0].omega / PARAM.reduction_ratio -
          wheel_.feedback[1].omega / PARAM.reduction_ratio -
          wheel_.feedback[2].omega / PARAM.reduction_ratio +
          wheel_.feedback[3].omega / PARAM.reduction_ratio) *
        SQRT2 * PARAM.wheel_radius / 4.0f;

    motion_.measured.vy_mps =
        -(wheel_.feedback[0].omega / PARAM.reduction_ratio +
          wheel_.feedback[1].omega / PARAM.reduction_ratio -
          wheel_.feedback[2].omega / PARAM.reduction_ratio -
          wheel_.feedback[3].omega / PARAM.reduction_ratio) *
        SQRT2 * PARAM.wheel_radius / 4.0f;

    motion_.measured.wz_rad_s =
        (wheel_.feedback[0].omega / PARAM.reduction_ratio +
         wheel_.feedback[1].omega / PARAM.reduction_ratio +
         wheel_.feedback[2].omega / PARAM.reduction_ratio +
         wheel_.feedback[3].omega / PARAM.reduction_ratio) *
        PARAM.wheel_radius / (4.0f * PARAM.wheel_to_center);
    measured_time_us_ = last_online_time_;
  }

  /**
   * @brief 全向轮底盘逆运动学解算
   * @details 根据目标底盘速度（vx, vy, ω），计算四个全向轮的目标角速度
   */
  void InverseKinematicsSolution() {
    const float VX = motion_.setpoint.vx_mps;
    const float VY = motion_.setpoint.vy_mps;
    const float WZ = motion_.setpoint.wz_rad_s;
    output_.omega_setpoint[0] =
        (-INV_SQRT2 * VX - INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
    output_.omega_setpoint[1] =
        (INV_SQRT2 * VX - INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
    output_.omega_setpoint[2] =
        (INV_SQRT2 * VX + INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
    output_.omega_setpoint[3] =
        (-INV_SQRT2 * VX + INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
  }

  /**
   * @brief 计算 PID 输出电流
   */
  void CalculateMotorCurrent() {
    if (chassis_event_ == ChassisMode::RELAX) {
      LostCtrl();
    } else {
      /* 轮速 PID 输出（仅本函数写读，局部化，不入实例） */
      float speed_pid_output[4];
      for (int i = 0; i < 4; i++) {
        speed_pid_output[i] = pid_wheel_speed_[i].Calculate(
            output_.omega_setpoint[i],
            wheel_.feedback[i].omega / PARAM.reduction_ratio, dt_);
      }

      /* 合成轮侧动力学扭矩、轮速反馈和阻力补偿 */
      for (int i = 0; i < 4; i++) {
        output_.torque_output[i] =
            output_.force_setpoint[i] * PARAM.wheel_radius +
            speed_pid_output[i] + ResistanceTorque(output_.omega_setpoint[i]);
      }
    }
  }

  /**
   * @brief 功率控制更新
   */
  void PowerControlUpdate() {
    for (int i = 0; i < 4; i++) {
      power_.motor_data_.rotorspeed_rpm_3508[i] = wheel_.feedback[i].velocity;
      power_.motor_data_.output_current_3508[i] =
          wheel_.feedback[i].torque * M3508_NM_TO_LSB_RATIO;
    }

    power_control_->SetMotorFeedback3508(power_.motor_data_.output_current_3508,
                                         power_.motor_data_.rotorspeed_rpm_3508,
                                         4, wheel_.online);

    float wheel_speed_error[4];
    for (int i = 0; i < 4; i++) {
      wheel_speed_error[i] = output_.omega_setpoint[i] -
                             wheel_.feedback[i].omega / PARAM.reduction_ratio;
      power_.motor_data_.output_current_3508[i] =
          std::clamp(output_.torque_output[i] * M3508_NM_TO_LSB_RATIO /
                         PARAM.reduction_ratio,
                     -16384.0f, 16384.0f);
    }

    power_control_->SetMotorData3508(power_.motor_data_.output_current_3508,
                                     power_.motor_data_.rotorspeed_rpm_3508,
                                     wheel_speed_error, 4, wheel_.online);

    power_control_->SetBoostRequested(cmd_data_.self_define ==
                                      CMD::ChasStat::BOOST);
    power_control_->OutputLimit();
    power_.limited = power_control_->GetPowerControlData();

    float req_current_abs_sum = 0.0f;
    float lim_current_abs_sum = 0.0f;
    for (int i = 0; i < 4; i++) {
      float req_current_abs = fabsf(power_.motor_data_.output_current_3508[i]);
      float lim_current_abs =
          power_.limited.is_power_limited
              ? fabsf(power_.limited.new_output_current_3508[i])
              : req_current_abs;
      req_current_abs_sum += req_current_abs;
      lim_current_abs_sum += lim_current_abs;
    }

    float power_limit_ratio = 1.0f;
    if (req_current_abs_sum > 1e-3f) {
      power_limit_ratio =
          std::clamp(lim_current_abs_sum / req_current_abs_sum, 0.0f, 1.0f);
    }

    float buffer_scale = 1.0f;
    if (power_.limited.referee_energy_buffer_online) {
      float buffer_range =
          std::max(PARAM.rotor_buffer_high_j - PARAM.rotor_buffer_low_j, 1.0f);
      float referee_buffer_j =
          static_cast<float>(referee_chassis_pack_.power_buffer);
      float buffer_norm = std::clamp(
          (referee_buffer_j - PARAM.rotor_buffer_low_j) / buffer_range, 0.0f,
          1.0f);
      buffer_scale = PARAM.rotor_omega_min_scale +
                     (1.0f - PARAM.rotor_omega_min_scale) * buffer_norm;
    }

    float limit_scale =
        power_.limited.is_power_limited
            ? std::clamp(power_limit_ratio, PARAM.rotor_omega_min_scale, 1.0f)
            : 1.0f;
    float target_dynamic_scale = std::clamp(buffer_scale * limit_scale,
                                            PARAM.rotor_omega_min_scale, 1.0f);
    float lpf_alpha = std::clamp(PARAM.rotor_scale_lpf_alpha, 0.0f, 1.0f);
    motion_.rotor_dynamic_scale +=
        (target_dynamic_scale - motion_.rotor_dynamic_scale) * lpf_alpha;
    motion_.rotor_dynamic_scale = std::clamp(motion_.rotor_dynamic_scale,
                                             PARAM.rotor_omega_min_scale, 1.0f);

    if (chassis_event_ != ChassisMode::ROTOR &&
        chassis_event_ != ChassisMode::NAVIGATION_ROTOR) {
      motion_.rotor_dynamic_scale = 1.0f;
    }
  }

  /** @brief 合成本地速度反馈或导航驱动力，再分配四轮驱动力。 */
  void DynamicInverseSolution() {
    const auto FF = ActiveFeedforward();
    const auto [GX_COMP, GY_COMP] = FeedForward();
    const float FX = FF.fx_n + GX_COMP +
                     pid_velocity_x_.Calculate(motion_.setpoint.vx_mps,
                                               motion_.measured.vx_mps, dt_);
    const float FY = FF.fy_n + GY_COMP +
                     pid_velocity_y_.Calculate(motion_.setpoint.vy_mps,
                                               motion_.measured.vy_mps, dt_);
    const float force_z = FF.mz_nm / PARAM.wheel_to_center +
                          pid_omega_.Calculate(motion_.setpoint.wz_rad_s,
                                               motion_.measured.wz_rad_s, dt_);

    /* 按全向轮受力方向分配前馈力 */
    output_.force_setpoint[0] = (-SQRT2 * FX - SQRT2 * FY + force_z) / 4;
    output_.force_setpoint[1] = (SQRT2 * FX - SQRT2 * FY + force_z) / 4;
    output_.force_setpoint[2] = (SQRT2 * FX + SQRT2 * FY + force_z) / 4;
    output_.force_setpoint[3] = (-SQRT2 * FX + SQRT2 * FY + force_z) / 4;
  }

  /**
   * @brief 当前生效的导航力前馈（已限幅）
   * @details 30 ms 内收到有效值时生效，否则为零；RELAX 时执行端失能。
   */
  CMD::ChassisCMD ActiveFeedforward() const {
    CMD::ChassisCMD ff{};
    const auto NOW = LibXR::Timebase::GetMicroseconds();
    const bool FRESH =
        cmd_data_.ff_valid && NOW - last_cmd_time_ <= COMMAND_FF_TIMEOUT_US;
    if (!FRESH) {
      return ff;
    }
    float fx = std::isfinite(cmd_data_.fx_n) ? cmd_data_.fx_n : 0.0f;
    float fy = std::isfinite(cmd_data_.fy_n) ? cmd_data_.fy_n : 0.0f;
    const float NORM = sqrtf(fx * fx + fy * fy);
    if (NORM > PARAM.ff_max_force_n) {
      const float SCALE = NORM > 0.0f ? PARAM.ff_max_force_n / NORM : 0.0f;
      fx *= SCALE;
      fy *= SCALE;
    }
    ff.fx_n = fx;
    ff.fy_n = fy;
    if (std::isfinite(cmd_data_.mz_nm)) {
      ff.mz_nm = std::clamp(cmd_data_.mz_nm, -PARAM.ff_max_torque_nm,
                            PARAM.ff_max_torque_nm);
    }
    ff.ff_valid = true;
    return ff;
  }

  /**
   * @brief 全向轮底盘动力学输出
   * @details 限幅并输出四个全向轮的电流控制指令
   */
  void OutputToDynamics() {
    for (int i = 0; i < 4; i++) {
      output_.torque_output[i] =
          std::clamp(power_.limited.new_output_current_3508[i] /
                         M3508_NM_TO_LSB_RATIO * PARAM.reduction_ratio,
                     -6.0f, 6.0f);
    }
    if (chassis_event_ == ChassisMode::RELAX) {
      LostCtrl();
      return;
    } else {
      for (int i = 0; i < 4; i++) {
        wheel_.command[i].torque =
            std::clamp(output_.torque_output[i], -6.0f, 6.0f);
      }
      for (int i = 0; i < 4; i++) {
        wheel_.motor[i]->Control(wheel_.command[i]);
      }
    }
  }
  /**
   * @brief 失去控制时的处理
   *
   */
  void LostCtrl() {
    for (int i = 0; i < 4; i++) {
      wheel_.motor[i]->Relax();
    }
  }

 private:
  /* === 状态分层（对齐 Gimbal 范式）===
   * 指令、模式与时序 → 运动目标和反馈 → 输出与功率遥测
   * → 配置、轮组、PID 和框架句柄。
   * 调试：watch `chassis.chassis_` 按声明顺序展开以上节点。 */

  /* 几何/运动学常量（来自 <numbers>，与旧字面量逐位一致）。
     注意：本工具链 libc++ 无 std::numbers::inv_sqrt2，用精确的 /2 派生。 */
  static constexpr float SQRT2 = static_cast<float>(std::numbers::sqrt2);
  static constexpr float INV_SQRT2 = SQRT2 / 2.0f;
  static constexpr uint32_t CONTROL_PERIOD_MS = 1U;

  CMD::ChassisCMD cmd_data_{};
  bool coherent_control_ = false;
  ChassisMode chassis_event_ = ChassisMode::RELAX;
  float dt_ = 0;
  LibXR::MicrosecondTimestamp last_online_time_ = 0;
  LibXR::MicrosecondTimestamp measured_time_us_ =
      0; /* 最近一次正解算的采样时刻 */
  LibXR::MicrosecondTimestamp last_cmd_time_ = 0;

  /* 车体系运动状态（m/s、rad/s）。setpoint 由 UpdateCMD() 解析，
   * measured 由 SelfResolution() 正解；euler 来自本板 chassis_euler
   * 主题，是底盘倾角前馈的直接来源。yawmotor_angle 仅用于
   * FOLLOW/ROTOR 的指令旋转变换，勿动其 wrap/zero 语义。 */
  struct MotionState {
    ChassisVelocity setpoint{};
    ChassisVelocity measured{};
    LibXR::EulerAngle<float> euler{};
    float yawmotor_angle = 0.0f;
    float rotor_dynamic_scale = 1.0f; /* 功率相关动态缩放 */
  };
  MotionState motion_;

  /* 输出链：每周期依序经 InverseKinematicsSolution() →
   * DynamicInverseSolution() → CalculateMotorCurrent() →
   * PowerControlUpdate() → OutputToDynamics() 各级生产/消费，
   * 跨函数因此保留为成员；同函数生灭的中间量一律局部化。 */
  struct OutputStage {
    float omega_setpoint[4]{};
    float force_setpoint[4]{};
    float torque_output[4]{};
  };
  OutputStage output_;

  /* 功率遥测：motor_data_ 为送入 PowerControl 的电机数据往返，
   * limited 为限幅后的输出快照。 */
  struct PowerStage {
    MotorData motor_data_{};
    PowerControlData limited{};
  };
  PowerStage power_;

  struct ControlTiming {
    uint64_t cycle_time_us = 0;
    uint64_t max_cycle_time_us = 0;
    uint32_t overrun_count = 0;
    uint32_t missed_periods = 0;
  };
  ControlTiming timing_;

  Referee::ChassisPack referee_chassis_pack_{};

  const ChassisParam PARAM;

  /* 订阅的 Topic 名称，由 Chassis::Param 在构造时传入 */
  ChassisTopicNames topic_names_{};

  /* 执行器层。电机布局：
   *  wheel0   ▲ y  wheel3
   *      ↙    │     ↖
   *           │
   *  ─────────┼────────▶x
   *           │
   *      ↘    │     ↗
   *  wheel1   │    wheel2 */
  struct Wheels {
    Motor* motor[4]{};
    Motor::Feedback feedback[4]{};
    Motor::MotorCmd command[4]{}; /* 恒 MODE_TORQUE，构造期置参 */
    bool online[4]{};
  };
  Wheels wheel_;

  LibXR::PID<float> pid_follow_;
  LibXR::PID<float> pid_velocity_x_;
  LibXR::PID<float> pid_velocity_y_;
  LibXR::PID<float> pid_omega_;

  LibXR::PID<float> pid_wheel_speed_[4] = {
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param())};

  static constexpr uint64_t COMMAND_FF_TIMEOUT_US =
      30000; /* 力前馈新鲜度：3 个 CAN 周期 */
  CMD* cmd_;
  PowerControl* power_control_;
  LibXR::Thread thread_;
  LibXR::Mutex mutex_;
};
