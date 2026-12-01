#pragma once
#include "config.hpp"
#include "markers.hpp"
#include "robot.hpp"
#include <memory>
#include <vector>

namespace pace {
class ChannelBase;
class Context;
}

class Scene {
  public:
    Scene(const SceneConfig& config, pace::Context& ctx);

    void update();
    void draw();
    void draw_axes();

  private:
    struct JointInput {
        int joint;
        double scale;
        double offset;
        double raw = 0.0;
    };

    struct SceneSystem {
        std::unique_ptr<RobotModel> model;
        std::vector<std::unique_ptr<JointInput>> inputs;
        std::unique_ptr<double> visible = std::make_unique<double>(0.0);
        const pace::ChannelBase* visible_channel = nullptr;

        bool is_visible() const;
    };

    std::vector<SceneSystem> systems_;
    std::vector<std::unique_ptr<MarkerDisplay>> markers_;
};
