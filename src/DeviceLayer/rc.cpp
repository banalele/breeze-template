#include "rc.hpp"

#include <drivers/remote.h>
#include <zephyr/logging/log.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <new>
#include <utility>

LOG_MODULE_REGISTER(rc, LOG_LEVEL_INF);

namespace breeze::device
{
#pragma region Gimbal
using models::GimbalCmd;
using models::GimbalControlMode;
using models::ImuAngularReport;
#pragma endregion
using breeze::models::FiringIntent;
using breeze::models::FiringMode;
/* 调试用: 最近一次拉取的电机反馈, 可在调试器/Live Watch 中直接观察. */
MotorFeedback motor_feedback[MOTOR_COUNT]{};
#pragma region Gimbal
/* 调试用: 最近一次发布的云台命令, 可在调试器/Live Watch 中直接观察. */
GimbalCmd gimbal_cmd_debug{};
/* 调试用: 最近一次拉取的头部 IMU 姿态, 可在调试器/Live Watch 中直接观察. */
ImuAngularReport head_imu_report{};
#pragma endregion

namespace
{
template <typename T>
constexpr bool Near(T a, T b, T eps)
{
	return std::abs(a - b) < eps;
}

bool OnPressed(std::uint8_t button, bool& last) noexcept
{
	const bool pressed = (button != 0);
	const bool edge = pressed && !last;
	last = pressed;
	return edge;
}

float ScaleChannel(std::int16_t channel, float max) noexcept
{
	const float raw = std::clamp(static_cast<float>(channel), -CHANNEL_LIMIT, CHANNEL_LIMIT);
	return raw / CHANNEL_LIMIT * max;
}

#pragma region Gimbal
float WrapYaw(float angle) noexcept
{
	angle = std::fmod(angle + 180.0F, 360.0F);
	if (angle < 0.0F)
	{
		angle += 360.0F;
	}
	return angle - 180.0F;
}

std::pair<float, float> DynamicImuPitchLimits(
	const ImuAngularReport& head_imu,
	const MotorFeedback& head_pitch_feedback,
	const Rc::Param& config) noexcept
{
	const float head_pitch = head_pitch_feedback.Position;
	const float dynamic_min =
		head_imu.Pitch.Value + (config.HeadPitchDownLimit - head_pitch);
	const float dynamic_max =
		head_imu.Pitch.Value + (config.HeadPitchUpLimit - head_pitch);

	if (!std::isfinite(dynamic_min) || !std::isfinite(dynamic_max) ||
		dynamic_min > dynamic_max)
	{
		return {SAFE_IMU_PITCH_MIN, SAFE_IMU_PITCH_MAX};
	}
	return {dynamic_min, dynamic_max};
}
#pragma endregion

} // namespace

struct Rc::Impl
{
	const struct device* Remote{};
	Param Config{};
	rc_sensor_t Snapshot{};
#pragma region Gimbal
	ImuAngularReport headImuReport{};
	ImuAngularReport bodyImuReport{};
	float gyroYawTarget = 0.0F;
	float gyroPitchTarget = 0.0F;
	float mecYawTarget = 0.0F;
	float mecPitchTarget = 0.0F;
	bool hole2Gyro = false;
	std::atomic<float> patVirtualYaw{0};
#pragma endregion
	//功能开关
	bool spinEnabled = false;
	bool turnEnabled = false;
	std::atomic<bool> patEnabled{false};

	//按键检测
	bool stopEdge = false;
	bool shutterEdge = false;
	bool leftButtonEdge = false;
	bool rightButtonEdge = false;
	bool thumbwheelEdge[4] = {};
	bool _last_stop = false;
	bool _last_shutter = false;
	bool _last_left_button = false;
	bool _last_right_button = false;
	bool _last_thumbwheel[4] = {};
	FiringIntent _fir_Mode = FiringIntent::Sleep;
	std::atomic<bool> Online{false};

	float PatYaw(float yaw)
	{
		// rc_tick 周期为 7 ms，巡逻转速约 86 度/秒。
		return WrapYaw(yaw - 85.94F * 0.007F);
	}

	float PatPitch(float pitch)
	{
		static float speed = 0.0F;
		static bool down = false;
		constexpr float dt = 0.007F;

		const auto [lower, limit] = DynamicImuPitchLimits(
			headImuReport, motor_feedback[PITCH_SMALL], Config);
		const float upper = std::clamp(20.0F, lower, limit);
		pitch = std::clamp(pitch, lower, upper);

		// 到达端点后换向，并重新加速。
		if (pitch >= upper)
		{
			down = true;
			speed = 0.0F;
		}
		else if (pitch <= lower)
		{
			down = false;
			speed = 0.0F;
		}

		speed = std::min(speed + 500.0F * dt, 200.0F);
		pitch += (down ? -speed : speed) * dt;
		return std::clamp(pitch, lower, upper);
	}

	bool ReadSnapshot()
	{
		const int result = remote_read(Remote, &Snapshot);
		const bool online = (result == 0) && Snapshot.is_online && (Snapshot.err == NORMAL);
		Online.store(online, std::memory_order_relaxed);
		return online;
	}

	void InTick(Rc& rc)
	{
		for (int index = 0; index < MOTOR_COUNT; ++index)
		{
			motor_feedback[index] = *rc.InMotorFeedback[index];
		}

#pragma region Gimbal
		headImuReport = *rc.InHeadImu;
		bodyImuReport = *rc.InBodyImu;
		head_imu_report = headImuReport;

		static GimbalControlMode _last_mode = GimbalControlMode::Sleep;
		GimbalCmd _gimbal_cmd{
			.Mode = GimbalControlMode::Sleep,
			.Target = {
				.Pitch = {.Value = headImuReport.Pitch.Value},
				.Roll = {.Value = 0.0F},
				.Yaw = {.Value = headImuReport.Yaw.Value},
			},
		};
#pragma endregion

		// 关控保护
		if (!ReadSnapshot())
		{
			//功能开关清标志位置
			spinEnabled = false;
			turnEnabled = false;
			patEnabled.store(false, std::memory_order_relaxed);
			// 离线期间不保留输入边沿状态，避免重连后把旧状态识别为新按键事件。
			const auto& _info = Snapshot.info;
			_last_stop = false;
			_last_shutter = false;
			_last_left_button = false;
			_last_right_button = false;
			// 关控后驱动会保持拨轮最后数值，边沿缓存同步为该值，避免未拨动也触发边沿。
			_last_thumbwheel[0] = (_info.thumbwheel.step[RC_TB_UP] != 0);
			_last_thumbwheel[1] = (_info.thumbwheel.step[RC_TB_MU] != 0);
			_last_thumbwheel[2] = (_info.thumbwheel.step[RC_TB_MD] != 0);
			_last_thumbwheel[3] = (_info.thumbwheel.step[RC_TB_DN] != 0);
			for (bool& edge : thumbwheelEdge)
			{
				edge = false;
			}
			stopEdge = false;
			shutterEdge = false;
			leftButtonEdge = false;
			rightButtonEdge = false;


#pragma region Gimbal
			hole2Gyro = false;
			gimbal_cmd_debug = _gimbal_cmd;
			rc.OutGimbalTarget(_gimbal_cmd);
			_last_mode = _gimbal_cmd.Mode;
#pragma endregion

#pragma region Shoot
			_fir_Mode = FiringIntent::Sleep;
			rc.OutShootTarget(_fir_Mode);
#pragma endregion
			rc.OutChassisTarget(gimbal2chassis::ChassisMode::Sleep, models::ChassisCmd{});
			return;
		}

		//开控
		//按键边沿检测方便调用
		const auto& _info = Snapshot.info;
		const bool _thumbwheel_step[4] = {
			_info.thumbwheel.step[RC_TB_UP] != 0, // 向左拨底
			_info.thumbwheel.step[RC_TB_MU] != 0, // 向右拨底
			_info.thumbwheel.step[RC_TB_MD] != 0,
			_info.thumbwheel.step[RC_TB_DN] != 0,
		};
		for (int i = 0; i < 4; ++i)
		{
			thumbwheelEdge[i] = (_thumbwheel_step[i] != _last_thumbwheel[i]);
			_last_thumbwheel[i] = _thumbwheel_step[i];
		}
		stopEdge = OnPressed(_info.stop, _last_stop);
		shutterEdge = OnPressed(_info.shutter, _last_shutter);
		leftButtonEdge = OnPressed(_info.left_button, _last_left_button);
		rightButtonEdge = OnPressed(_info.right_button, _last_right_button);

		// 总控制主要为功能开关控制
		switch (_info.mode_switch)
		{
		case 0:
		{
			
			break;
		}
		case 1:
		{
			if (rightButtonEdge)
			{
				turnEnabled = true;
			}
			if (thumbwheelEdge[RC_TB_UP])
			{
				spinEnabled = !spinEnabled;
			}
			if(leftButtonEdge)
			{
				bool expected = patEnabled.load(std::memory_order_relaxed);
				while (!patEnabled.compare_exchange_weak(
				    expected, !expected, std::memory_order_relaxed))
				{
				}
			}
		}
		case 2:
		default:
			break;
		}
#pragma region Gimbal
		_gimbal_cmd.Mode = _last_mode;

		switch (_last_mode)
		{
			case GimbalControlMode::Sleep:
				_gimbal_cmd.Mode = GimbalControlMode::Mechanical;
				_gimbal_cmd.Target.Pitch.Value = Config.HeadPitchUpZero;
				_gimbal_cmd.Target.Yaw.Value = Config.HeadYawZero;
				//更新陀螺仪和机械模式的目标值，避免切换模式时出现大幅度跳变
				gyroYawTarget = headImuReport.Yaw.Value;
				gyroPitchTarget = headImuReport.Pitch.Value;
				mecYawTarget = Config.BodyYawZero;
				if (std::abs(WrapYaw(motor_feedback[YAW_BIG].Position - Config.BodyYawZero)) > 90.F)
				{
					//换头
					mecYawTarget = Config.BodyYawBackZero;
				}
				mecPitchTarget = Config.HeadPitchUpZero;
				break;
			case GimbalControlMode::Mechanical: {
				constexpr float maxGyroEntrySpeed = 5.0F; // 度/秒
				const auto& bigPitch = motor_feedback[PITCH_BIG];
				const auto& smallPitch = motor_feedback[PITCH_SMALL];
				const auto& bigYaw = motor_feedback[YAW_BIG];
				const auto& smallYaw = motor_feedback[YAW_SMALL];
				const bool readyForGyro =
					Near(bigPitch.Position, Config.UpPitch, 2.0F)
					&& Near(smallPitch.Position, Config.HeadPitchUpZero, 2.0F)
					&& Near(bigYaw.Position,mecYawTarget, 3.0F)
					&& Near(smallYaw.Position, Config.HeadYawZero, 2.0F)
					&& std::abs(smallPitch.Speed) < maxGyroEntrySpeed
					&& std::abs(smallYaw.Speed) < maxGyroEntrySpeed
					&& std::abs(bigYaw.Speed) < maxGyroEntrySpeed;


				_gimbal_cmd.Mode = GimbalControlMode::Mechanical;
				if (readyForGyro)
				{
					_gimbal_cmd.Mode = GimbalControlMode::Gyro;
					gyroPitchTarget = headImuReport.Pitch.Value;
				}
				break;
			}
			case GimbalControlMode::Hole:{

			}
			default:
				break;
		}

		// 0: C 档, 1: N 档, 2: S 档
		switch (_info.mode_switch)
		{
		case 0:
			{
				switch (_gimbal_cmd.Mode)
				{
				case GimbalControlMode::Gyro:
					if (shutterEdge)
					{
						_gimbal_cmd.Mode = GimbalControlMode::Hole;
					}
					else if (thumbwheelEdge[RC_TB_MU])
					{
						_gimbal_cmd.Mode = GimbalControlMode::Mechanical;
					}
					break;
				case GimbalControlMode::Hole:
					if (shutterEdge)
					{
						_gimbal_cmd.Mode = GimbalControlMode::Gyro;
					}
					break;
				case GimbalControlMode::Mechanical:
					if (thumbwheelEdge[RC_TB_MU])
					{
						_gimbal_cmd.Mode = GimbalControlMode::Gyro;
					}
					break;
				default:
					break;
				}
				break;
			}
		case 1:
		case 2:
		default:
			break;
		}

		hole2Gyro = _gimbal_cmd.Mode == GimbalControlMode::Gyro
		    && (hole2Gyro || _last_mode == GimbalControlMode::Hole);

		switch (_gimbal_cmd.Mode)
		{
		case GimbalControlMode::Mechanical:
			_gimbal_cmd.Target.Pitch.Value = mecPitchTarget;
			_gimbal_cmd.Target.Yaw.Value = mecYawTarget;

			gyroYawTarget = headImuReport.Yaw.Value;
			gyroPitchTarget = headImuReport.Pitch.Value;
			break;
		case GimbalControlMode::Gyro: {
			//更新机械模式的目标值，避免切换模式时出现大幅度跳变
				mecPitchTarget = motor_feedback[PITCH_SMALL].Position;

			//当从hole到gyro时要保持小pitch和机身水平,不更新yawtarget
				if (hole2Gyro && !Near(motor_feedback[PITCH_BIG].Position, Config.UpPitch, 2.0F))
			{
				_gimbal_cmd.Target.Yaw.Value = gyroYawTarget;
				_gimbal_cmd.Target.Pitch.Value = bodyImuReport.Roll.Value;
				break;
			}


			if (patEnabled)
			{
				gyroYawTarget = PatYaw(gyroYawTarget);
				gyroPitchTarget = PatPitch(gyroPitchTarget);
				patVirtualYaw = WrapYaw(patVirtualYaw - ScaleChannel(_info.ch0, YAW_STEP));
			}
			else
			{
				patVirtualYaw = gyroYawTarget;
			}

			// 一键转头
			if (turnEnabled)
			{
				turnEnabled = false;
				gyroYawTarget += 180;
			}
			
			// 这几行是hole到gyro用来在 bigPitch 到位的那一帧，把小俯仰从跟随机身 Roll 切回正常的 Gyro 目标
			//先更新当前的pitch读取值
			const auto [pitch_min, pitch_max] = DynamicImuPitchLimits(headImuReport, motor_feedback[PITCH_SMALL], Config);
			const float pitchTarget = hole2Gyro
			    ? headImuReport.Pitch.Value
			    : gyroPitchTarget + ScaleChannel(_info.ch1, PITCH_STEP);
			hole2Gyro = false;


			//限幅
			gyroYawTarget = WrapYaw(
				gyroYawTarget - ScaleChannel(_info.ch0, YAW_STEP));
			gyroPitchTarget = std::clamp(pitchTarget, pitch_min, pitch_max);

			_gimbal_cmd.Target.Yaw.Value = gyroYawTarget;
			_gimbal_cmd.Target.Pitch.Value = gyroPitchTarget;
			break;
		}
		case GimbalControlMode::Hole:
		{
			if (patEnabled)
			{
				patVirtualYaw = WrapYaw(patVirtualYaw - ScaleChannel(_info.ch0, YAW_STEP));
				gyroYawTarget = PatYaw(gyroYawTarget);
			}
			// 一键转头
			if (turnEnabled)
			{
				turnEnabled = false;
				gyroYawTarget += 180;
			}
			//电机角度映射保证平行
			_gimbal_cmd.Target.Pitch.Value =Config.HeadPitchDownZero + (motor_feedback[PITCH_BIG].Position-Config.DownPitch)/2.F;

			gyroYawTarget = WrapYaw(
				gyroYawTarget - ScaleChannel(_info.ch0, YAW_STEP));
			_gimbal_cmd.Target.Yaw.Value = gyroYawTarget;
			break;
		}
		default:
			break;
		}

		_last_mode = _gimbal_cmd.Mode;
		gimbal_cmd_debug = _gimbal_cmd;
		rc.OutGimbalTarget(_gimbal_cmd);
#pragma endregion

#pragma region Shoot
		if (_fir_Mode == FiringIntent::Once)
		{
			_fir_Mode = FiringIntent::Idle;
		}

		// 0: C 档, 1: N 档, 2: S 档
		switch (_info.mode_switch)
		{
		case 2:
			{
				// 右拨在连发与待命之间切换。
				if (thumbwheelEdge[1])
				{
					_fir_Mode = _fir_Mode == FiringIntent::Continuosly
					              ? FiringIntent::Idle
					              : FiringIntent::Continuosly;
				}
				// 扳机产生单发命令，下一周期回到待命。
				if (shutterEdge)
				{
					_fir_Mode = FiringIntent::Once;
				}
				break;
			}
		case 0:
		case 1:
		default:
			break;
		}

		if (motor_feedback[DIAL_MOTOR].Temperature > 70.F)
		{
			_fir_Mode = FiringIntent::Sleep;
			LOG_WRN("dial motor over temperature");
		}
		if (stopEdge)
		{
			_fir_Mode = FiringIntent::Sleep;
		}
		rc.FeedSpeedTarget(Config.FeedSpeed);
		for (auto& FricSpeedsTarget : rc.FricSpeedsTarget)
		{
			FricSpeedsTarget(Config.FirSpeed);
		}
		rc.OutShootTarget(_fir_Mode);
#pragma endregion
#pragma region Chassis
		using gimbal2chassis::ChassisMode;
		ChassisMode chassis_mode = ChassisMode::Sleep;
		float cycle_speed = 0.0F;
		using enum GimbalControlMode;
		switch (_gimbal_cmd.Mode)
		{
		case Sleep:
		default:
			spinEnabled = false;
			break;
		case Mechanical:
			spinEnabled = false;
			chassis_mode = ChassisMode::Mechanical;
			// Cycle 逆时针为正，与摇杆向右为正相反。
			cycle_speed = -ScaleChannel(_info.ch0, Config.ChassisMaxCycleSpeed);
			break;
		case Gyro:
		case Hole:
			chassis_mode = ChassisMode::Gyro;
			if (spinEnabled)
			{
				chassis_mode = ChassisMode::Spin;
				cycle_speed = 360.0F; // 度/秒，逆时针。
			}
			break;
		}

		rc.OutChassisTarget(
		    chassis_mode,
		    models::ChassisCmd{
		        // Speed.X 为左右, 右为正; Speed.Y 为前后, 前为正.
		        .Speed = {
		            .X = {.Value = ScaleChannel(_info.ch3, Config.ChassisMaxLinearSpeed)},
		            .Y = {.Value = ScaleChannel(_info.ch2, Config.ChassisMaxLinearSpeed)},
		        },
		        .Cycle = {.Value = cycle_speed},
		    }
		);
#pragma endregion
	}
};

Rc::Rc(const struct device* remote) : Rc(remote, Param{}) {}

Rc::Rc(const struct device* remote, const Param& param)
    : InTick([this]() { _impl.InTick(*this); }),
      OutOnline([this](bool& out) { out = _impl.Online.load(std::memory_order_relaxed); }),
      MotorTheta([this](models::Degree<float>& out) {
          const auto body_yaw = *InMotorFeedback[YAW_BIG];
		  const auto head_imu = *InHeadImu;

		  if (_impl.patEnabled)
		  {
			out.Value = body_yaw.Position - _impl.Config.BodyYawZero - (head_imu.Yaw.Value - _impl.patVirtualYaw.load(std::memory_order_relaxed));
		  }
		  else
		  {
			out.Value = body_yaw.Position - _impl.Config.BodyYawZero;
		  }
          
      }),
      _impl(*new (_storage) Impl{.Remote = remote, .Config = param})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(Rc));
}

Rc::~Rc() { _impl.~Impl(); }

} // namespace breeze::device
