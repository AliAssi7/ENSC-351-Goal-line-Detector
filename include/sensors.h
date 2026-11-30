#ifndef SENSORS_H
#define SENSORS_H

#include <functional>
#include <string>
#include <vector>

namespace sensors {

const int kBeams = 3;

// The three-beam check: a broken beam that comes back on within 1 s is a
// possible goal, even if the ball then bounces back onto it. A beam that stays
// broken for the whole second (a ball held on the line, a player) is reported
// once as held, for the referee, and the check then waits for it to clear, so
// it cannot open a second event. A beam blocked for over 5 s is ignored until
// it clears, so one blocked or misaligned sensor cannot stop the others.
class BeamCheck {
public:
    // levels[i]: 1 = clear, 0 = blocked, -1 = unavailable.
    // Returns the beam that saw a possible goal or was held, or -1.
    int update(const int* levels, long long nowMs);

    long long brokenAt() const { return brokenMs; }
    // For the beam update() just returned: true if it stayed blocked for 1 s.
    bool held() const { return heldBeam; }
    bool stuck(int beam) const { return ignored[beam]; }

private:
    enum class Step { Armed, Waiting, Blocked };
    Step step = Step::Armed;
    int beam = -1;
    long long brokenMs = 0;
    long long clearSince = -1;   // while waiting: when the beam last came back on
    bool cameBack = false;       // the beam was back on for at least kClearMs
    bool heldBeam = false;
    bool ignored[kBeams] = {};
};

// Status: "ok" (all used beams working), "degraded" (some), "error" (none).
// skip lists beams not to use, e.g. {"GPIO18"}. Callbacks run on the IR thread.
// onEvent: held = false for a possible goal, true for a beam blocked for 1 s.
bool start(const std::vector<std::string>& skip,
           std::function<void(long long brokenMs, long long nowMs, bool held)> onEvent,
           std::function<void(const std::string&)> onStatus);
void stop();

}

#endif
