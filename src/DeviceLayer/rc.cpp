#include "rc.hpp"

#include <drivers/remote.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <new>

namespace breeze::device
{
namespace
{
constexpr float CHANNEL_LIMIT = 660.0F;

float ScaleChannel(std::int16_t channel, float max) noexcept
{
	const float raw = std::clamp(static_cast<float>(channel), -CHANNEL_LIMIT, CHANNEL_LIMIT);
	return raw / CHANNEL_LIMIT * max;
}
} // namespace

struct Rc::Impl
{
	const struct device* Remote{};
	Param Config{};
	rc_sensor_t Snapshot{};
	std::atomic<bool> Online{false};

	bool ReadSnapshot()
	{
		const int result = remote_read(Remote, &Snapshot);
		const bool online = (result == 0) && Snapshot.is_online && (Snapshot.err == NORMAL);
		Online.store(online, std::memory_order_relaxed);
		return online;
	}

	void InTick(Rc& rc)
	{
		if (!ReadSnapshot())
		{
			rc.OutChassisTarget(models::ChassisCmd{}, models::Workstate::Offline);
			return;
		}

		const auto& info = Snapshot.info;
		rc.OutChassisTarget(
		    models::ChassisCmd{
		        // Speed.X 为左右, 右为正; Speed.Y 为前后, 前为正.
		        .Speed = {
		            .X = {.Value = ScaleChannel(info.ch3, Config.MaxLinearSpeed)},
		            .Y = {.Value = ScaleChannel(info.ch2, Config.MaxLinearSpeed)},
		        },
		        // ChassisCmd 约定逆时针为正, 与摇杆向右为正相反.
		        .Cycle = {.Value = -ScaleChannel(info.ch0, Config.MaxCycleSpeed)},
		    },
		    models::Workstate::Online
		);
	}
};

Rc::Rc(const struct device* remote) : Rc(remote, Param{}) {}

Rc::Rc(const struct device* remote, const Param& param)
    : InTick([this]() { _impl.InTick(*this); }),
      OutOnline([this](bool& out) { out = _impl.Online.load(std::memory_order_relaxed); }),
      _impl(*new (_storage) Impl{.Remote = remote, .Config = param})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(Rc));
}

Rc::~Rc() { _impl.~Impl(); }

} // namespace breeze::device
