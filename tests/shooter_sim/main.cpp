#include <array>
#include <breeze/shooter/module.hpp>
#include <cstddef>
#include <new>
#include <ramenx/time.hpp>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "appmodule.hpp"
#include "ConfigLayer/conf_task.hpp"

namespace
{
constexpr std::size_t FeedChannel = app::ShooterFricCount;
constexpr unsigned FramesToCheck = 5;

K_SEM_DEFINE(observationReady, 0, 1);

breeze::shooter::Module<app::ShooterFricCount> shooter{app::ShooterConfig};

ramen::Pullable<breeze::models::MotorReport> motorReport{
    [](breeze::models::MotorReport& report) { report = {}; },
};
ramen::Pullable<bool> motorStuck{[](bool& stuck) { stuck = false; }};

std::array<unsigned, FeedChannel + 1> outputSamples{};
unsigned frameCount{};
unsigned ticksInFrame{};
bool oneTickPerFrame = true;
bool zeroOutput = true;
bool oneSamplePerChannel = true;

void ObserveOutput(std::size_t channel, float value)
{
    if (frameCount <= FramesToCheck)
    {
        ++outputSamples[channel];
        zeroOutput &= value == 0.0F;
    }
}

ramen::Pushable<k_ticks_t> frameBoundary{[](k_ticks_t) {
    // out_delta precedes out, so each boundary can check the preceding frame.
    ++frameCount;
    if (frameCount > FramesToCheck + 1)
    {
        return;
    }

    oneTickPerFrame &= ticksInFrame == (frameCount == 1 ? 0 : 1);
    ticksInFrame = 0;

    // The first Tick initializes the module clock and does not publish.
    const unsigned expectedSamples = frameCount <= 2 ? 0 : 1;
    for (unsigned samples : outputSamples)
    {
        oneSamplePerChannel &= samples == expectedSamples;
    }
    outputSamples.fill(0);

    if (frameCount == FramesToCheck + 1)
    {
        k_sem_give(&observationReady);
    }
}};

ramen::Pushable<> moduleTick{[] {
    ++ticksInFrame;
    shooter.In.Tick();
}};

std::array<ramen::Pushable<float>, app::ShooterFricCount> fricOutput{
    [](float value) { ObserveOutput(0, value); },
    [](float value) { ObserveOutput(1, value); },
};
ramen::Pushable<float> feedOutput{[](float value) { ObserveOutput(FeedChannel, value); }};
} // namespace

ZTEST(shooter_sim, test_sleep_is_scheduled_once_per_frame)
{
    for (std::size_t index = 0; index < app::ShooterFricCount; ++index)
    {
        shooter.In.FricFeedback[index] >> motorReport;
        shooter.In.FricStuck[index] >> motorStuck;
        shooter.Out.FricOutput[index] >> fricOutput[index];
    }
    shooter.In.FeedFeedback >> motorReport;
    shooter.In.FeedStuck >> motorStuck;
    shooter.Out.FeedOutput >> feedOutput;

    // The simulator owns the workqueue through process exit. Its C++
    // destructors run after the Zephyr scheduler has shut down.
    using ModuleFrame = ramen::FrameProvider<4096>;
    alignas(ModuleFrame) static std::byte frameStorage[sizeof(ModuleFrame)];
    auto& moduleFrame = *new (frameStorage) ModuleFrame{
        {.period = K_MSEC(2), .priority = proc_ModuleTaskPriority, .name = "module"},
    };
    moduleFrame.out_delta >> frameBoundary;
    moduleFrame.out >> moduleTick;
    moduleFrame.start();

    zassert_ok(k_sem_take(&observationReady, K_MSEC(100)));
    zassert_true(oneTickPerFrame, "Expected one module tick per frame");
    zassert_true(oneSamplePerChannel, "Expected one output per channel on each frame after the first");
    zassert_true(zeroOutput, "Expected all outputs to be zero in Sleep");
}

ZTEST_SUITE(shooter_sim, nullptr, nullptr, nullptr, nullptr, nullptr);
