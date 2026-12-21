#pragma once
#include "config.hpp"
#include "markers.hpp"
#include "robot.hpp"
#include <memory>
#include <string>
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

    struct JointArrayInput {
        std::string pv;
        std::vector<int> joints;
        std::vector<double> scales;
        double offset = 0.0;
        std::vector<double> raw;
        pace::ChannelBase* channel = nullptr;
    };

    struct SceneSystem {
        std::string name;
        std::unique_ptr<RobotModel> model;
        Matrix placement{};
        int parent_system = -1;
        int parent_link = -1;
        std::vector<std::unique_ptr<JointInput>> inputs;
        std::unique_ptr<JointArrayInput> array_input;
        std::unique_ptr<double> visible = std::make_unique<double>(0.0);
        const pace::ChannelBase* visible_channel = nullptr;
        bool show_when_disconnected = false;
        std::vector<const pace::ChannelBase*> joint_channels;

        bool is_visible() const;
    };

    bool is_system_visible(size_t index) const;
    static void update_array_input(SceneSystem& system);

    std::vector<SceneSystem> systems_;
    std::vector<std::unique_ptr<MarkerDisplay>> markers_;
};
