#include "scene.hpp"
#include "raymath.h"
#include <pace/pace.hpp>
#include <stdexcept>

namespace {

const Matrix WORLD_TF = MatrixRotateX(-PI / 2.0f);

double units_to_scale(const std::string& units, urdf::JointType type, const std::string& joint) {
    const bool rotational = type == urdf::JointType::Revolute || type == urdf::JointType::Continuous;
    if (rotational && units == "rad") {
        return 1.0;
    }
    if (rotational && units == "deg") {
        return PI / 180.0;
    }
    if (!rotational && units == "m") {
        return 1.0;
    }
    if (!rotational && units == "mm") {
        return 0.001;
    }
    throw std::runtime_error("Joint '" + joint + "': invalid units '" + units + "' for " +
                             (rotational ? "rotational (rad, deg)" : "prismatic (m, mm)") + " joint");
}

} // namespace

bool Scene::SceneSystem::is_visible() const {
    if (visible_channel == nullptr) {
        return true;
    }
    return visible_channel->connected() && *visible != 0.0;
}

Scene::Scene(const SceneConfig& config, pace::Context& ctx) {
    for (const SystemConfig& sc : config.systems) {
        SceneSystem system;
        system.model = std::make_unique<RobotModel>(sc.urdf);
        system.model->set_root_transform(
            MatrixMultiply(urdf::pose_to_matrix(sc.placement), WORLD_TF));
        system.model->set_opacity(static_cast<float>(sc.opacity));
        if (sc.visible_pv.empty()) {
            *system.visible = 1.0;
        } else {
            pace::ChannelBase& channel = ctx.connect(sc.visible_pv);
            channel.bind(*system.visible);
            system.visible_channel = &channel;
        }

        for (const JointBinding& b : sc.joints) {
            const int joint = system.model->joint_index(b.joint);
            double scale = b.scale;
            if (!b.units.empty()) {
                scale = units_to_scale(b.units, system.model->description().joints[joint].type, b.joint);
            }
            auto input = std::make_unique<JointInput>(JointInput{joint, scale, b.offset});
            ctx.connect(b.pv).bind(input->raw);
            system.inputs.push_back(std::move(input));
        }
        system.model->update();
        systems_.push_back(std::move(system));
    }

    for (const MarkerConfig& mc : config.markers) {
        markers_.push_back(std::make_unique<MarkerDisplay>(mc.pv, ctx, WORLD_TF));
    }
}

void Scene::update() {
    for (SceneSystem& system : systems_) {
        for (const auto& in : system.inputs) {
            system.model->set_joint_position(in->joint, static_cast<float>(in->raw * in->scale + in->offset));
        }
        system.model->update();
    }
    for (auto& m : markers_) {
        m->update();
    }
}

void Scene::draw() {
    for (SceneSystem& system : systems_) {
        if (system.is_visible()) {
            system.model->draw();
        }
    }
    for (const auto& m : markers_) {
        m->draw();
    }
}

void Scene::draw_axes() {
    for (SceneSystem& system : systems_) {
        if (system.is_visible()) {
            system.model->draw_axes();
        }
    }
}
