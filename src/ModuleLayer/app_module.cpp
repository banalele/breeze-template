#include "app_module.hpp"

#include <limits>

#include "feed.hpp"

namespace breeze::shooter
{

/**
 * @note 这里的数值只是为了让 Feed 的断言成立的最小骨架, 不是可用参数:
 *       - Direction 需按实际电机安装方向确认
 *       - 各环 Kp/Ki/Kd、力矩限幅需按实车标定
 *       - Step/Reset 需按拨盘减速比与弹位间距标定
 */
const FeedConfig FeedConf = {
    .Direction = MotorDirection::Forward,
    .PositionPid =
        {
            // infinity = 不限积分幅值; 写 0 会被 clamp 成 0, 积分永远为 0
            .Pid = robotpilots::algorithm::Pid<float>(
                {.Kp = 8.0f, .Ki = 2.0f, .Kd = 0.0f, .IntegralLimit = 5, .IntegralSeparation = 0.0f}
            ),
            .MaxOutput = 1000.0f,
        },
    .PositionSpeedPid =
        {
            // infinity = 不限积分幅值; 写 0 会被 clamp 成 0, 积分永远为 0
            .Pid = robotpilots::algorithm::Pid<float>(
                {.Kp = 1.5f, .Ki = 0.0f, .Kd = 0.0f, .IntegralLimit = 200, .IntegralSeparation = 0.0f}
            ),
            .MaxOutput = 2048.0f,
        },
    .SpeedPid =
        {
            // infinity = 不限积分幅值; 写 0 会被 clamp 成 0, 积分永远为 0
            .Pid = robotpilots::algorithm::Pid<float>(
                {.Kp = 1.5f, .Ki = 0.5f, .Kd = 0.0f, .IntegralLimit = 200, .IntegralSeparation = 0.0f}
            ),
            .MaxOutput = 2048.0f,
        },
    .Position =
        RelativeFeedPosition{
            .Step = 36.0f,
            .Reset = {.ResetSpeed = -200.0f, .ResetTimeOut = 1000},
        },
    .Shoot =
        {
            .ShootTimeOut = 400,
            .HandleStuckReverseTimeout = 400,
            .HandleStuckReloadTimeout = 400,
            .PositionTolerance = 5.0f,
        },
};

Feed feed{FeedConf};
} // namespace breeze::shooter

void AppModule_Init(void)
{
}

breeze::shooter::Feed& AppModule_Feed(void)
{
	return breeze::shooter::feed;
}
