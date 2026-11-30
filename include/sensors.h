#ifndef SENSORS_H
#define SENSORS_H

#include <functional>
#include <string>
#include <vector>

namespace sensors {

const int kBeams = 3;

// The three-beam check. Each beam is watched on its own, so one blocked beam
// (a keeper's leg, a misaligned sensor) cannot hide a ball crossing another.
//  - A broken beam that comes back on within 1 s is a possible goal, even if
//    the ball then bounces back onto it.
//  - A beam that stays broken for 1 s (a ball on the line, a player) is not,
//    unless it clears within 3 s: then it is reported as slow, and the
//    referee decides (a slow ball, or a player stepping away).
//  - A beam blocked for over 5 s is ignored until it clears.
// Breaks on different beams within 1 s of each other are one ball: one goal.
class BeamCheck {
public:
    // levels[i]: 1 = clear, 0 = blocked, -1 = unavailable.
    // Returns the beam that saw a goal, or -1.
    int update(const int* levels, long long nowMs);

    long long brokenAt() const { return goalBrokenMs; }
    bool slow() const { return goalSlow; }
    bool stuck(int beam) const { return beams[beam].ignored; }

private:
    enum class Step { Armed, Waiting, Blocked };
    enum Outcome { Nothing, Goal, SlowGoal };

    struct Beam {
        Step step = Step::Armed;
        long long brokenMs = 0;
        long long clearSince = -1;   // while waiting: when the beam last came back on
        bool cameBack = false;       // it was back on for at least kClearMs
        bool reported = false;       // already reported for this break
        bool ignored = false;
    };

    Outcome updateBeam(int i, int level, long long nowMs);

    Beam beams[kBeams];
    long long goalBrokenMs = 0;
    bool goalSlow = false;
    long long lastGoalBreakMs = -1000000;
};

// Status: "ok" (all used beams working), "degraded" (some), "error" (none).
// skip lists beams not to use, e.g. {"GPIO18"}. Callbacks run on the IR thread.
bool start(const std::vector<std::string>& skip,
           std::function<void(long long brokenMs, long long nowMs, bool slow)> onGoal,
           std::function<void(const std::string&)> onStatus);
void stop();

}

#endif
