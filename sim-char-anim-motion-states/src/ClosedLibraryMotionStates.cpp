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

// Jump: 2-second repeating cycle
// 0.00-0.15s  neutral → anticipation crouch
// 0.15-0.45s  crouch → launch extension
// 0.45-0.65s  launch → airborne tuck
// 0.65-1.20s  airborne float
// 1.05-1.65s  airborne → land absorption
// 1.65-2.00s  land → recovery to neutral
JointAngleFrame evaluateJump(double simulationTimeSeconds) {
    constexpr double kCycle = 2.0;
    const double p = wrapCycle(simulationTimeSeconds, kCycle);

    const double crouch = clamp01(smoothStep(0.0,  0.15, p) - smoothStep(0.20, 0.45, p));
    const double launch = clamp01(smoothStep(0.20, 0.45, p) - smoothStep(0.45, 0.65, p));
    const double air    = clamp01(smoothStep(0.45, 0.65, p) - smoothStep(1.00, 1.20, p));
    const double land   = clamp01(smoothStep(1.05, 1.25, p) - smoothStep(1.40, 1.70, p));

    // Hip X: flex forward in crouch/air/land, extend at launch
    const double hipX = crouch * 28.0 + launch * (-8.0) + air * 18.0 + land * 32.0;

    // Knee X: bent in crouch, nearly straight at launch, tuck in air, absorb at land
    const double kneeX = crouch * 58.0 + launch * (-4.0) + air * 28.0 + land * 65.0;

    // Ankle X: dorsiflexion in crouch/land, strong plantar flexion at launch
    const double ankleX = crouch * 12.0 + launch * (-32.0) + air * (-12.0) + land * 18.0;

    // Shoulder X: pulled back in crouch, forward-up swing at launch and through air
    const double shoulderX = crouch * (-15.0) + launch * 65.0 + air * 30.0 + land * 10.0;

    // Elbow X: bent in anticipation/land, near-straight at launch
    const double elbowX = crouch * 28.0 + launch * 5.0 + air * 22.0 + land * 35.0;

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

    // Arms swing counter to the opposite leg (balance)
    const double leftShoulderX  = 35.0 + gait * 12.0;
    const double rightShoulderX = 35.0 - gait * 12.0;
    const double leftElbowX  = 55.0 + leftStance  * 15.0;
    const double rightElbowX = 55.0 + rightStance * 15.0;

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

} // namespace arkheon::sample::simcharanimmotionstates::closedlib
