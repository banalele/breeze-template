#include "rc_sensor.hpp"

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(rc_sensor, LOG_LEVEL_INF);

#define RC_NODE DT_ALIAS(remote0)
#if !DT_NODE_HAS_STATUS_OKAY(RC_NODE)
#error "remote0 别名必须指向一个启用的遥控器节点"
#endif

namespace breeze::device
{

rc_sensor_t *rc_sensor = nullptr;

namespace
{

constexpr uint32_t kGapMs = 5;  /* 字节间隙超过该值，下一批字节就是帧头 */
constexpr size_t kFrameMax = 21;

const rc_parser_ops_t *ops;
uint8_t frame[kFrameMax];
size_t frame_len;
uint32_t last_ms;

/* 深度 1：解析线程没跟上就丢帧，下一帧 14ms 后到 */
K_MSGQ_DEFINE(frame_q, kFrameMax, 1, 4);

void ParseThread(void *, void *, void *)
{
	uint8_t buf[kFrameMax];

	while (true)
	{
		k_msgq_get(&frame_q, buf, K_FOREVER);

		if (ops->frame_check != nullptr &&
		    ops->frame_check(buf, ops->frame_size) != RC_FRAME_OK)
		{
			continue;
		}

		ops->parse(buf, rc_sensor->info);
		rc_sensor_check(rc_sensor);
		rc_interrupt_update(rc_sensor);
		rc_sensor->is_online = true;
	}
}

/* 栈开 DBG 日志时要调大 */
K_THREAD_DEFINE(rc_parse_thread, 1024, ParseThread, nullptr, nullptr, nullptr, 7, 0, 0);

/* 中断上下文：只切帧，满一帧交给解析线程 */
void RxCallback(const struct device *, remote_rx_event_t event,
                const uint8_t *buf, size_t len, void *)
{
	if (event == REMOTE_RX_RESET)
	{
		frame_len = 0;
		return;
	}

	const uint32_t now = k_uptime_get_32();
	if (now - last_ms > kGapMs)
	{
		frame_len = 0;
	}
	last_ms = now;

	while (len-- > 0)
	{
		frame[frame_len++] = *buf++;
		if (frame_len == ops->frame_size)
		{
			k_msgq_put(&frame_q, frame, K_NO_WAIT);
			frame_len = 0;
		}
	}
}

} // namespace

int RcSensor_Init()
{
	const struct device *dev = DEVICE_DT_GET(RC_NODE);
	if (!device_is_ready(dev))
	{
		LOG_ERR("remote device not ready");
		return -ENODEV;
	}

	rc_sensor = remote_get_sensor(dev);
	ops = remote_get_parser_ops(dev);
	if (rc_sensor == nullptr || ops == nullptr || ops->parse == nullptr ||
	    ops->frame_size == 0 || ops->frame_size > kFrameMax)
	{
		LOG_ERR("remote driver has no usable sensor/parser");
		return -ENODEV;
	}

	const int ret = remote_set_rx_cb(dev, RxCallback, nullptr);
	if (ret < 0)
	{
		rc_sensor = nullptr;
		LOG_ERR("failed to hook remote rx callback: %d", ret);
		return ret;
	}

	LOG_INF("remote ready: frame_size=%u", ops->frame_size);
	return 0;
}

} // namespace breeze::device
