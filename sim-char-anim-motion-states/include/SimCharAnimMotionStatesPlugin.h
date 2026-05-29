// Arkheon Simulation Technologies
// Proprietary and Confidential.
// Unauthorized copying of this file, via any medium, is strictly prohibited.
// © Arkheon Simulation Technologies. All rights reserved.

#pragma once

#include <plugin/IPlugin.h>

#include <string>
#include <vector>

namespace arkheon::astsim {
class ModelFactoryRegistry;
}

namespace arkheon::sample::simcharanimmotionstates {

// Registers four motion-state animation evaluators on animationModelNathanHuman:
//   "Jump", "Crawl", "Sprint", "Crouch"
// Each evaluator delegates to the deterministic closed library (ClosedLibraryMotionStates).
class SimCharAnimMotionStatesPlugin final
    : public arkheon::astlib::IPlugin {
public:
    SimCharAnimMotionStatesPlugin() = default;
    ~SimCharAnimMotionStatesPlugin() override = default;

    [[nodiscard]] int getInterfaceVersion() const override;
    [[nodiscard]] arkheon::astlib::PluginMetadata getMetadata() const override;

    void initialize(arkheon::astlib::PluginContext& context) override;
    void tick(double dt) override;
    void shutdown() override;

private:
    struct RegisteredAnimation {
        std::string code;
        bool registered = false;
    };

    bool initialized_ = false;
    bool shutdown_ = false;
    std::string modelType_ = "animationModelNathanHuman";
    std::vector<RegisteredAnimation> animations_;
    arkheon::astsim::ModelFactoryRegistry* modelFactoryRegistry_ = nullptr;
};

} // namespace arkheon::sample::simcharanimmotionstates

extern "C" {
ARKHEON_ASTLIB_API arkheon::astlib::IPlugin* create_plugin();
ARKHEON_ASTLIB_API void destroy_plugin(arkheon::astlib::IPlugin* plugin);
ARKHEON_ASTLIB_API const char* get_plugin_signature();
}
