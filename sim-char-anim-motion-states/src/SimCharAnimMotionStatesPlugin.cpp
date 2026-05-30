// Arkheon Simulation Technologies
// Proprietary and Confidential.
// Unauthorized copying of this file, via any medium, is strictly prohibited.
// © Arkheon Simulation Technologies. All rights reserved.

#include "SimCharAnimMotionStatesPlugin.h"

#include "ClosedLibraryMotionStates.h"

#include <model/AnimationModel.h>
#include <model/ModelFactoryRegistry.h>
#include <plugin/IModelPluginService.h>
#include <plugin/PluginContext.h>
#include <plugin/IPluginServices.h>

#include <array>
#include <cmath>
#include <string>

namespace arkheon::sample::simcharanimmotionstates {
namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] double degreesToRadians(double degrees) {
    return degrees * kPi / 180.0;
}

// Converts one closed-library frame (degrees) into AnimationModelOutput (radians).
// Returns true when the output contains exactly kJointCount overrides.
[[nodiscard]] bool applyFrame(
    const closedlib::JointAngleFrame& frame,
    arkheon::astsim::AnimationModelOutput& output) {
    output.clearExistingJointOverrides = true;
    output.jointOverrides.clear();
    output.jointOverrides.reserve(closedlib::kJointCount);
    for (const auto& joint : frame) {
        output.jointOverrides.push_back({
            joint.jointId,
            degreesToRadians(joint.xDeg),
            degreesToRadians(joint.yDeg),
            degreesToRadians(joint.zDeg)});
    }
    return static_cast<int>(output.jointOverrides.size()) == closedlib::kJointCount;
}

[[nodiscard]] bool evaluateIdleNeutral(
    const arkheon::astsim::AnimationModelInput& input,
    arkheon::astsim::AnimationModelOutput& output) {
    return applyFrame(closedlib::evaluateIdleNeutral(input.simulationTimeSeconds), output);
}

[[nodiscard]] bool evaluateJump(
    const arkheon::astsim::AnimationModelInput& input,
    arkheon::astsim::AnimationModelOutput& output) {
    return applyFrame(closedlib::evaluateJump(input.simulationTimeSeconds), output);
}

[[nodiscard]] bool evaluateCrawl(
    const arkheon::astsim::AnimationModelInput& input,
    arkheon::astsim::AnimationModelOutput& output) {
    return applyFrame(closedlib::evaluateCrawl(input.simulationTimeSeconds), output);
}

[[nodiscard]] bool evaluateSprint(
    const arkheon::astsim::AnimationModelInput& input,
    arkheon::astsim::AnimationModelOutput& output) {
    return applyFrame(closedlib::evaluateSprint(input.simulationTimeSeconds), output);
}

[[nodiscard]] bool evaluateCrouch(
    const arkheon::astsim::AnimationModelInput& input,
    arkheon::astsim::AnimationModelOutput& output) {
    return applyFrame(closedlib::evaluateCrouch(input.simulationTimeSeconds), output);
}

[[nodiscard]] bool evaluateAutoCycle(
    const arkheon::astsim::AnimationModelInput& input,
    arkheon::astsim::AnimationModelOutput& output) {
    return applyFrame(closedlib::evaluateAutoCycle(input.simulationTimeSeconds), output);
}

struct AnimEntry {
    const char* code;
    arkheon::astsim::IAnimationModel::AnimationEvaluationFunction fn;
};

} // namespace

int SimCharAnimMotionStatesPlugin::getInterfaceVersion() const {
    return 1;
}

arkheon::astlib::PluginMetadata SimCharAnimMotionStatesPlugin::getMetadata() const {
    arkheon::astlib::PluginMetadata metadata;
    metadata.setPluginId("sim-char-anim-motion-states");
    metadata.setVersion("1.0.0");
    metadata.setAuthor("Arkheon Sample");
    return metadata;
}

void SimCharAnimMotionStatesPlugin::initialize(arkheon::astlib::PluginContext& context) {
    initialized_ = true;
    shutdown_ = false;
    animations_.clear();
    modelType_ = "animationModelNathanHuman";

    modelFactoryRegistry_ = nullptr;
    if (context.services) {
        auto* rawService = context.services->getService(
            arkheon::astsim::IModelPluginService::kPluginServiceId);
        auto* service = static_cast<arkheon::astsim::IModelPluginService*>(rawService);
        modelFactoryRegistry_ = service ? &service->modelFactoryRegistry() : nullptr;
    }

    if (!modelFactoryRegistry_) {
        return;
    }

    auto* prototypeBase = modelFactoryRegistry_->getRegisteredPrototype(modelType_);
    auto* prototypeAnimationModel =
        dynamic_cast<arkheon::astsim::IAnimationModel*>(prototypeBase);
    if (!prototypeAnimationModel) {
        return;
    }

    // Register all five evaluators in one pass.
    // "Idle Neutral" is registered first so the animation system publishes all 10 joints
    // in the first simulation frame, allowing the joint editor to calibrate all 10 joints
    // instead of only the 6 that the built-in GLB "Idle Neutral" clip contains.
    // AutoCycle FIRST: N8RO uses the first registered evaluator as the default active animation.
    // This means AutoCycle runs automatically without any Lua setAnimation call needed.
    const std::array<AnimEntry, 6> kAnimations{{
        {"AutoCycle",    evaluateAutoCycle},
        {"Idle Neutral", evaluateIdleNeutral},
        {"Jump",         evaluateJump},
        {"Crawl",        evaluateCrawl},
        {"Sprint",       evaluateSprint},
        {"Crouch",       evaluateCrouch},
    }};

    animations_.reserve(6);
    for (const auto& entry : kAnimations) {
        const bool ok = prototypeAnimationModel->registerAnimation(entry.code, entry.fn);
        animations_.push_back({entry.code, ok});
    }
}

void SimCharAnimMotionStatesPlugin::tick(double dt) {
    static_cast<void>(dt);
    if (!initialized_ || shutdown_ || !modelFactoryRegistry_) {
        return;
    }
}

void SimCharAnimMotionStatesPlugin::shutdown() {
    if (modelFactoryRegistry_) {
        auto* prototypeBase = modelFactoryRegistry_->getRegisteredPrototype(modelType_);
        auto* prototypeAnimationModel =
            dynamic_cast<arkheon::astsim::IAnimationModel*>(prototypeBase);
        if (prototypeAnimationModel) {
            for (const auto& anim : animations_) {
                if (anim.registered) {
                    static_cast<void>(prototypeAnimationModel->registerAnimation(
                        anim.code,
                        arkheon::astsim::IAnimationModel::AnimationEvaluationFunction{}));
                }
            }
        }
    }
    animations_.clear();
    shutdown_ = true;
    modelFactoryRegistry_ = nullptr;
}

} // namespace arkheon::sample::simcharanimmotionstates

extern "C" {

ARKHEON_ASTLIB_API arkheon::astlib::IPlugin* create_plugin() {
    return new arkheon::sample::simcharanimmotionstates::SimCharAnimMotionStatesPlugin();
}

ARKHEON_ASTLIB_API void destroy_plugin(arkheon::astlib::IPlugin* plugin) {
    if (plugin) {
        delete plugin;
    }
}

ARKHEON_ASTLIB_API const char* get_plugin_signature() {
    return "ARKHEON_PLUGIN_V1";
}

} // extern "C"
