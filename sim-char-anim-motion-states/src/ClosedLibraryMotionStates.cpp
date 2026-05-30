// Arkheon Simulation Technologies
// Proprietary and Confidential.
// Unauthorized copying of this file, via any medium, is strictly prohibited.
// © Arkheon Simulation Technologies. All rights reserved.

#include "ClosedLibraryMotionStates.h"

#include <algorithm>
#include <cmath>

namespace arkheon::sample::simcharanimmotionstates::closedlib {
namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] double wrapCycle(double t, double period) {
    if (!std::isfinite(t) || t <= 0.0 || period <= 0.0) {
        return 0.0;
    }
    return std::fmod(t, period);
}

[[nodiscard]] double smoothStep(double edge0, double edge1, double value) {
    if (value <= edge0) return 0.0;
    if (value >= edge1) return 1.0;
    const double x = (value - edge0) / (edge1 - edge0);
    return x * x * (3.0 - 2.0 * x);
}

[[nodiscard]] double clamp01(double v) {
    return std::max(0.0, std::min(1.0, v));
}

} // namespace

// Idle Neutral: zero offset on all 10 joints.
// Registering this evaluator on "Idle Neutral" causes the animation system to publish all 10
// joint IDs in the very first simulation frame, which allows the joint editor's calibrated-delta
// mode to capture a baseline for all 10 joints instead of only the 6 from the GLB clip.
JointAngleFrame evaluateIdleNeutral(double /*simulationTimeSeconds*/) {
    return {{
        {"leftHip",       0.0, 0.0, 0.0},
        {"rightHip",      0.0, 0.0, 0.0},
        {"leftKnee",      0.0, 0.0, 0.0},
        {"rightKnee",     0.0, 0.0, 0.0},
        {"leftAnkle",     0.0, 0.0, 0.0},
        {"rightAnkle",    0.0, 0.0, 0.0},
        {"leftShoulder",  0.0, 0.0, 0.0},
        {"rightShoulder", 0.0, 0.0, 0.0},
        {"leftElbow",     0.0, 0.0, 0.0},
        {"rightElbow",    0.0, 0.0, 0.0},
    }};
}

// Jump: 2-second repeating cycle, no neutral recovery gap.
// 0.00-0.30s  anticipation crouch (deep squat)
// 0.30-0.55s  explosive launch extension
// 0.55-0.75s  airborne tuck
// 0.75-1.35s  airborne float (held tuck)
// 1.35-1.65s  land absorption
// 1.65-2.00s  bounce back into next crouch (blends directly into next cycle)
JointAngleFrame evaluateJump(double simulationTimeSeconds) {
    constexpr double kCycle = 2.0;
    const double p = wrapCycle(simulationTimeSeconds, kCycle);

    const double crouch = clamp01(smoothStep(0.00, 0.20, p) - smoothStep(0.30, 0.55, p));
    const double launch = clamp01(smoothStep(0.30, 0.55, p) - smoothStep(0.55, 0.75, p));
    const double air    = clamp01(smoothStep(0.55, 0.75, p) - smoothStep(1.20, 1.40, p));
    const double land   = clamp01(smoothStep(1.35, 1.55, p) - smoothStep(1.65, 1.90, p));
    // recovery blends directly back into crouch of next cycle (no zero gap)
    const double recover = clamp01(smoothStep(1.65, 2.00, p));

    const double hipX = crouch * 38.0 + launch * (-10.0) + air * 22.0 + land * 42.0 + recover * 10.0;
    const double kneeX = crouch * 72.0 + launch * (-6.0) + air * 32.0 + land * 78.0 + recover * 14.0;
    const double ankleX = crouch * 14.0 + launch * (-38.0) + air * (-14.0) + land * 22.0 + recover * 5.0;
    const double shoulderX = crouch * (-18.0) + launch * 72.0 + air * 32.0 + land * 12.0 + recover * (-8.0);
    const double elbowX = crouch * 32.0 + launch * 6.0 + air * 24.0 + land * 40.0 + recover * 12.0;

    const double spread = 1.0 - launch;
    return {{
        {"leftHip",       hipX,     0.0,  0.0},
        {"rightHip",      hipX,     0.0,  0.0},
        {"leftKnee",      kneeX,    0.0,  0.0},
        {"rightKnee",     kneeX,    0.0,  0.0},
        {"leftAnkle",     ankleX,   0.0,  0.0},
        {"rightAnkle",    ankleX,   0.0,  0.0},
        {"leftShoulder",  shoulderX, 0.0, -5.0 * spread},
        {"rightShoulder", shoulderX, 0.0,  5.0 * spread},
        {"leftElbow",     elbowX,   0.0,  0.0},
        {"rightElbow",    elbowX,   0.0,  0.0},
    }};
}

// Crawl: 3-second repeating cycle (tactical low-stance bipedal locomotion)
// Body held low, hips and knees deeply flexed, arms forward, legs alternating.
JointAngleFrame evaluateCrawl(double simulationTimeSeconds) {
    constexpr double kCycle = 3.0;
    const double p = wrapCycle(simulationTimeSeconds, kCycle);
    const double angFreq = 2.0 * kPi / kCycle;
    const double gait        = std::sin(p * angFreq);
    const double leftStance  = std::max(0.0,  gait);
    const double rightStance = std::max(0.0, -gait);

    const double leftHipX  = 45.0 + gait * 18.0;
    const double rightHipX = 45.0 - gait * 18.0;
    const double leftKneeX  = 65.0 + rightStance * 22.0;
    const double rightKneeX = 65.0 + leftStance  * 22.0;
    const double leftAnkleX  = -gait * 10.0;
    const double rightAnkleX =  gait * 10.0;

    // Arms swing counter to the opposite leg (crossbody balance):
    // left leg forward → right arm forward, left arm back.
    const double leftShoulderX  = 35.0 - gait * 12.0;
    const double rightShoulderX = 35.0 + gait * 12.0;
    const double leftElbowX  = 55.0 + rightStance * 15.0;
    const double rightElbowX = 55.0 + leftStance  * 15.0;

    return {{
        {"leftHip",       leftHipX,       0.0,  gait * 5.0},
        {"rightHip",      rightHipX,      0.0, -gait * 5.0},
        {"leftKnee",      leftKneeX,      0.0,  0.0},
        {"rightKnee",     rightKneeX,     0.0,  0.0},
        {"leftAnkle",     leftAnkleX,     0.0,  0.0},
        {"rightAnkle",    rightAnkleX,    0.0,  0.0},
        {"leftShoulder",  leftShoulderX,  0.0, -8.0},
        {"rightShoulder", rightShoulderX, 0.0,  8.0},
        {"leftElbow",     leftElbowX,     0.0,  0.0},
        {"rightElbow",    rightElbowX,    0.0,  0.0},
    }};
}

// Sprint: 1-second repeating cycle (aggressive bipedal run)
// Higher amplitude and frequency than walk: larger hip swing, deeper knee drive, strong arm pump.
JointAngleFrame evaluateSprint(double simulationTimeSeconds) {
    constexpr double kCycle = 1.0;
    const double p           = wrapCycle(simulationTimeSeconds, kCycle);
    const double gait        = std::sin(p * 2.0 * kPi);
    const double oppositeGait = -gait;
    const double leftStance  = std::max(0.0,  gait);
    const double rightStance = std::max(0.0, -gait);

    const double leftHipX  = 38.0 * gait;
    const double rightHipX = 38.0 * oppositeGait;
    const double leftKneeX  = 15.0 + 55.0 * rightStance;
    const double rightKneeX = 15.0 + 55.0 * leftStance;
    const double leftAnkleX  = -18.0 * gait;
    const double rightAnkleX = -18.0 * oppositeGait;

    // Arms pump counter to opposite leg
    const double leftShoulderX  = 25.0 * oppositeGait;
    const double rightShoulderX = 25.0 * gait;
    const double leftElbowX  = 20.0 + 20.0 * leftStance;
    const double rightElbowX = 20.0 + 20.0 * rightStance;

    return {{
        {"leftHip",       leftHipX,       0.0,  gait * 4.0},
        {"rightHip",      rightHipX,      0.0, -gait * 4.0},
        {"leftKnee",      leftKneeX,      0.0,  0.0},
        {"rightKnee",     rightKneeX,     0.0,  0.0},
        {"leftAnkle",     leftAnkleX,     0.0,  0.0},
        {"rightAnkle",    rightAnkleX,    0.0,  0.0},
        {"leftShoulder",  leftShoulderX,  0.0, -5.0},
        {"rightShoulder", rightShoulderX, 0.0,  5.0},
        {"leftElbow",     leftElbowX,     0.0,  0.0},
        {"rightElbow",    rightElbowX,    0.0,  0.0},
    }};
}

// Crouch: 4-second breathing cycle (defensive half-squat)
// Static guard stance with a small breathing-like oscillation and weight sway.
JointAngleFrame evaluateCrouch(double simulationTimeSeconds) {
    constexpr double kCycle = 4.0;
    const double p       = wrapCycle(simulationTimeSeconds, kCycle);
    const double breathe = std::sin(p * 2.0 * kPi / kCycle);
    const double sway    = std::sin(p * kPi * 0.7  / kCycle);

    const double hipX   = -48.0 + breathe * 3.0;
    const double kneeX  =  82.0 - breathe * 4.0;
    const double ankleX = -24.0 + breathe * 2.0;

    const double leftShoulderX  = 42.0 + sway * 4.0;
    const double rightShoulderX = 42.0 - sway * 4.0;
    const double leftElbowX  = 88.0 + sway * 5.0;
    const double rightElbowX = 88.0 - sway * 5.0;

    return {{
        {"leftHip",       hipX,           0.0,  sway * 3.0},
        {"rightHip",      hipX,           0.0, -sway * 3.0},
        {"leftKnee",      kneeX,          0.0,  0.0},
        {"rightKnee",     kneeX,          0.0,  0.0},
        {"leftAnkle",     ankleX,         0.0,  0.0},
        {"rightAnkle",    ankleX,         0.0,  0.0},
        {"leftShoulder",  leftShoulderX,  0.0, -22.0},
        {"rightShoulder", rightShoulderX, 0.0,  22.0},
        {"leftElbow",     leftElbowX,     0.0,  -8.0},
        {"rightElbow",    rightElbowX,    0.0,   8.0},
    }};
}

// AutoCycle: ilk 1s kalibrason (zeros), sonra Crawl->Jump->Crouch->Sprint dongusu.
// ILKI kayitli evaluator olarak register edilirse N8RO otomatik calistirir.
JointAngleFrame evaluateAutoCycle(double simulationTimeSeconds) {
    if (simulationTimeSeconds < 1.0) {
        return evaluateIdleNeutral(simulationTimeSeconds);
    }
    constexpr double kCycle = 32.0;
    const double t = simulationTimeSeconds - 1.0;
    const double phase = std::fmod(t, kCycle);
    if (phase < 12.0) {
        return evaluateCrawl(phase);
    } else if (phase < 20.0) {
        return evaluateJump(phase - 12.0);
    } else if (phase < 28.0) {
        return evaluateCrouch(phase - 20.0);
    } else {
        return evaluateSprint(phase - 28.0);
    }
}

} // namespace arkheon::sample::simcharanimmotionstates::closedlib
