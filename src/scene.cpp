#include "scene.hpp"
#include "raymath.h"
#include <functional>
#include <pace/pace.hpp>
#include <stdexcept>
#include <unordered_map>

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
    if (!show_when_disconnected) {
        for (const pace::ChannelBase* channel : joint_channels) {
            if (!channel->connected()) {
                return false;
            }
        }
    }
    if (visible_channel == nullptr) {
        return true;
    }
    return visible_channel->connected() && *visible != 0.0;
}

bool Scene::is_system_visible(size_t index) const {
    for (int i = static_cast<int>(index); i >= 0; i = systems_[i].parent_system) {
        if (!systems_[i].is_visible()) {
            return false;
        }
    }
    return true;
}

Scene::Scene(const SceneConfig& config, pace::Context& ctx) {
    const size_t n = config.systems.size();
    std::unordered_map<std::string, int> name_to_index;
    for (size_t i = 0; i < n; i++) {
        name_to_index[config.systems[i].name] = static_cast<int>(i);
    }

    std::vector<int> parent_orig(n, -1);
    for (size_t i = 0; i < n; i++) {
        const SystemConfig& sc = config.systems[i];
        if (!sc.parent) {
            continue;
        }
        auto it = name_to_index.find(sc.parent->system);
        if (it == name_to_index.end()) {
            throw std::runtime_error("system." + sc.name + ": unknown parent system '" + sc.parent->system +
                                     "'");
        }
        parent_orig[i] = it->second;
    }

    std::vector<int> state(n, 0);
    std::vector<size_t> order;
    order.reserve(n);
    std::vector<int> orig_to_sorted(n, -1);
    std::function<void(size_t)> visit = [&](size_t i) {
        if (state[i] == 2) {
            return;
        }
        if (state[i] == 1) {
            throw std::runtime_error("Circular parent reference involving system '" + config.systems[i].name +
                                     "'");
        }
        state[i] = 1;
        if (parent_orig[i] >= 0) {
            visit(static_cast<size_t>(parent_orig[i]));
        }
        state[i] = 2;
        orig_to_sorted[i] = static_cast<int>(order.size());
        order.push_back(i);
    };
    for (size_t i = 0; i < n; i++) {
        visit(i);
    }

    systems_.reserve(n);
    for (size_t orig : order) {
        const SystemConfig& sc = config.systems[orig];
        SceneSystem system;
        system.name = sc.name;
        system.model = std::make_unique<RobotModel>(sc.urdf);
        system.placement = urdf::pose_to_matrix(sc.placement);
        if (sc.parent) {
            system.parent_system = orig_to_sorted[parent_orig[orig]];
            system.parent_link = systems_[system.parent_system].model->link_index(sc.parent->link);
            const Matrix parent_tf =
                systems_[system.parent_system].model->link_transform(system.parent_link);
            system.model->set_root_transform(MatrixMultiply(system.placement, parent_tf));
        } else {
            system.model->set_root_transform(MatrixMultiply(system.placement, WORLD_TF));
        }
        system.model->set_opacity(static_cast<float>(sc.opacity));
        system.show_when_disconnected = sc.show_when_disconnected;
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
            pace::ChannelBase& channel = ctx.connect(b.pv);
            channel.bind(input->raw);
            system.joint_channels.push_back(&channel);
            system.inputs.push_back(std::move(input));
        }
        if (sc.joint_array) {
            const JointArrayBinding& ab = *sc.joint_array;
            auto input = std::make_unique<JointArrayInput>();
            input->pv = ab.pv;
            input->offset = ab.offset;
            for (const std::string& name : ab.names) {
                const int joint = system.model->joint_index(name);
                input->joints.push_back(joint);
                input->scales.push_back(
                    ab.units.empty()
                        ? ab.scale
                        : units_to_scale(ab.units, system.model->description().joints[joint].type, name));
            }
            input->channel = &ctx.connect(ab.pv);
            input->channel->bind(input->raw);
            system.joint_channels.push_back(input->channel);
            system.array_input = std::move(input);
        }
        system.model->update();
        systems_.push_back(std::move(system));
    }

    for (const MarkerConfig& mc : config.markers) {
        markers_.push_back(std::make_unique<MarkerDisplay>(mc.pv, ctx, WORLD_TF));
    }
}

void Scene::update_array_input(SceneSystem& system) {
    JointArrayInput& in = *system.array_input;
    const std::string context = "system." + system.name + ": PV '" + in.pv + "'";
    if (!in.channel->connected()) {
        return;
    }
    if (in.channel->peek<double>()) {
        throw std::runtime_error(context + " is a scalar but 'joints.pv' requires an array PV");
    }
    if (in.raw.empty()) {
        return;
    }
    if (in.raw.size() != in.joints.size()) {
        throw std::runtime_error(context + " has " + std::to_string(in.raw.size()) + " elements but " +
                                 std::to_string(in.joints.size()) + " joint names are configured");
    }
    for (size_t i = 0; i < in.joints.size(); i++) {
        system.model->set_joint_position(in.joints[i],
                                         static_cast<float>(in.raw[i] * in.scales[i] + in.offset));
    }
}

void Scene::update() {
    for (SceneSystem& system : systems_) {
        if (system.array_input) {
            update_array_input(system);
        }
        for (const auto& in : system.inputs) {
            system.model->set_joint_position(in->joint, static_cast<float>(in->raw * in->scale + in->offset));
        }
        if (system.parent_system >= 0) {
            const Matrix parent_tf =
                systems_[system.parent_system].model->link_transform(system.parent_link);
            system.model->set_root_transform(MatrixMultiply(system.placement, parent_tf));
        }
        system.model->update();
    }
    for (auto& m : markers_) {
        m->update();
    }
}

void Scene::draw() {
    for (size_t i = 0; i < systems_.size(); i++) {
        if (is_system_visible(i)) {
            systems_[i].model->draw();
        }
    }
    for (const auto& m : markers_) {
        m->draw();
    }
}

void Scene::draw_axes() {
    for (size_t i = 0; i < systems_.size(); i++) {
        if (is_system_visible(i)) {
            systems_[i].model->draw_axes();
        }
    }
}
