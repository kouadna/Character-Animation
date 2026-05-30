// Arkheon Simulation Technologies
// Proprietary and Confidential.
// Unauthorized copying of this file, via any medium, is strictly prohibited.
// © Arkheon Simulation Technologies. All rights reserved.

#pragma once

#include <array>

namespace arkheon::sample::simcharanimmotionstates::closedlib {

constexpr int kJointCount = 10;

struct JointEulerDegrees {
    const char* jointId = "";
    double xDeg = 0.0;
    double yDeg = 0.0;
    double zDeg = 0.0;
};

using JointAngleFrame = std::array<JointEulerDegrees, kJointCount>;

// One-step closed-library interface for 5 NathanHuman animation evaluators.
// Each evaluator is deterministic and stateless -- call every frame with simulationTimeSeconds.
// Output contract: exactly 10 Nathan joint Euler angle triples in degrees.
//
// Animation codes to register in N8RO:
//   "Idle Neutral" -- all 10 joints at zero offset; ensures first-frame calibration captures all 10
//   "Jump"         -- 2-second cycle: anticipation -> launch -> airborne -> land -> recover
//   "Crawl"        -- 3-second cycle: low-stance alternating bipedal crawl
//   "Sprint"       -- 1-second cycle: aggressive bipedal run
//   "Crouch"       -- 4-second cycle: defensive half-squat with breathing sway

[[nodiscard]] JointAngleFrame evaluateIdleNeutral(double simulationTimeSeconds);
[[nodiscard]] JointAngleFrame evaluateJump(double simulationTimeSeconds);
[[nodiscard]] JointAngleFrame evaluateCrawl(double simulationTimeSeconds);
[[nodiscard]] JointAngleFrame evaluateSprint(double simulationTimeSeconds);
[[nodiscard]] JointAngleFrame evaluateCrouch(double simulationTimeSeconds);
// AutoCycle: cycles Crawl->Jump->Crouch->Sprint automatically based on sim time.
// Lua only needs to call setAnimation("AutoCycle") once. No onTick logic needed.
[[nodiscard]] JointAngleFrame evaluateAutoCycle(double simulationTimeSeconds);

} // namespace arkheon::sample::simcharanimmotionstates::closedlib
