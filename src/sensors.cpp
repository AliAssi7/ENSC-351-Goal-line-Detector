#include "sensors.h"
#include "gpio.h"
#include "pins.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace sensors {

static const long long kConfirmMs = 1000;
static const long long kClearMs = 30;      // back on this long counts (filters sensor flicker)
static const long long kSlowMs = 3000;     // a beam clearing this soon after a 1 s block: slow ball
static const long long kStuckMs = 5000;
static const int kPollMs = 10;

static void log(int beam, const char* text)
{
    std::cout << "IR " << pins::kIrBeams[beam] << text << "\n";
}

BeamCheck::Outcome BeamCheck::updateBeam(int i, int level, long long nowMs)
{
    Beam& b = beams[i];

    if (b.ignored)
    {
        if (level == 1)
        {
            b.ignored = false;
            b.step = Step::Armed;
            log(i, " clear again, back in use");
        }
        return Nothing;
    }

    if (b.step == Step::Armed)
    {
        if (level == 0)
        {
            b.step = Step::Waiting;
            b.brokenMs = nowMs;
            b.clearSince = -1;
            b.cameBack = false;
            b.reported = false;
            log(i, " beam broken, checking again in 1 s");
        }
        return Nothing;
    }

    if (b.step == Step::Waiting)
    {
        if (level == 1)
        {
            if (b.clearSince < 0)
                b.clearSince = nowMs;
            // Each reading stands for one poll interval.
            if (nowMs - b.clearSince + kPollMs >= kClearMs)
                b.cameBack = true;
        }
        else
        {
            b.clearSince = -1;
        }

        if (nowMs - b.brokenMs < kConfirmMs)
            return Nothing;

        if (level == 1)
        {
            b.step = Step::Armed;
            log(i, ": possible GOAL");
            return Goal;
        }

        // The ball got past the beam, then bounced back onto it: still a goal.
        // Wait for the beam to clear so the resting ball is not a new event.
        if (b.cameBack)
        {
            b.step = Step::Blocked;
            b.reported = true;
            log(i, ": possible GOAL (beam came back on, then the ball bounced back onto it)");
            return Goal;
        }

        b.step = level == 0 ? Step::Blocked : Step::Armed;
        if (level == 0)
            log(i, " stayed blocked for 1 s: not a goal unless it clears within 3 s");
        return Nothing;
    }

    // Blocked: wait for the beam to clear before re-arming.
    if (level != 0)
    {
        b.step = Step::Armed;

        if (level == 1 && !b.reported && nowMs - b.brokenMs < kSlowMs)
        {
            log(i, ": possible slow GOAL (beam was broken for over 1 s), the referee decides");
            return SlowGoal;
        }

        log(i, " clear, re-armed");
    }
    else if (nowMs - b.brokenMs > kStuckMs)
    {
        b.ignored = true;
        b.step = Step::Armed;
        log(i, " blocked for over 5 s: ignored until it clears (check the alignment)");
    }

    return Nothing;
}

int BeamCheck::update(const int* levels, long long nowMs)
{
    int found = -1;

    for (int i = 0; i < kBeams; ++i)
    {
        Outcome outcome = updateBeam(i, levels[i], nowMs);
        long long broken = beams[i].brokenMs;

        // The same ball breaking several beams is one goal.
        if (outcome == Nothing || found >= 0 || std::llabs(broken - lastGoalBreakMs) <= kConfirmMs)
            continue;

        found = i;
        goalBrokenMs = broken;
        goalSlow = outcome == SlowGoal;
        lastGoalBreakMs = broken;
    }

    return found;
}

static std::thread worker;
static std::atomic<bool> running{false};

static long long nowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool start(const std::vector<std::string>& skip,
           std::function<void(long long, long long, bool)> onGoal,
           std::function<void(const std::string&)> onStatus)
{
    if (running)
        return true;

    int fds[kBeams];
    int used = 0;
    int open = 0;

    for (int i = 0; i < kBeams; ++i)
    {
        fds[i] = -1;

        if (std::find(skip.begin(), skip.end(), pins::kIrBeams[i]) != skip.end())
        {
            std::cout << "IR " << pins::kIrBeams[i] << " skipped\n";
            continue;
        }

        ++used;
        fds[i] = gpio::openInput(pins::kIrBeams[i]);

        if (fds[i] < 0)
            std::cerr << "IR " << pins::kIrBeams[i] << " unavailable, continuing without it\n";
        else
            ++open;
    }

    if (used == 0)
    {
        onStatus("disabled");
        return false;
    }

    std::cout << "IR: " << open << " of " << used << " beams in use\n";
    running = true;

    worker = std::thread([fds, used, onGoal, onStatus]() mutable {
        BeamCheck check;
        std::string lastStatus;

        while (running)
        {
            int levels[kBeams];
            int working = 0;

            for (int i = 0; i < kBeams; ++i)
            {
                levels[i] = fds[i] >= 0 ? gpio::get(fds[i]) : -1;

                if (fds[i] >= 0 && levels[i] < 0)
                {
                    std::cerr << "IR " << pins::kIrBeams[i] << ": read failed, continuing without it\n";
                    gpio::close(fds[i]);
                    fds[i] = -1;
                }
            }

            long long now = nowMs();
            int beam = check.update(levels, now);

            if (beam >= 0)
                onGoal(check.brokenAt(), now, check.slow());

            for (int i = 0; i < kBeams; ++i)
                working += fds[i] >= 0 && !check.stuck(i);

            std::string status = working == used ? "ok" : working > 0 ? "degraded" : "error";

            if (status != lastStatus)
            {
                if (!lastStatus.empty() || status != "ok")
                    std::cout << "IR status: " << status << " (" << working << " of " << used
                              << " beams)\n";
                onStatus(status);
                lastStatus = status;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
        }

        for (int fd : fds)
            gpio::close(fd);
    });

    return true;
}

void stop()
{
    if (!running.exchange(false))
        return;

    worker.join();
}

}
