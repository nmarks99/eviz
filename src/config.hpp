#pragma once
#include "urdf.hpp"
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

struct JointBinding {
    std::string joint;
    std::string pv;
    std::string units;
    double scale = 1.0;
    double offset = 0.0;
};

struct JointArrayBinding {
    std::string pv;
    std::vector<std::string> names;
    std::string units;
    double scale = 1.0;
    double offset = 0.0;
};

struct ParentFrame {
    std::string system;
    std::string link;
};

struct SystemConfig {
    std::string name;
    std::filesystem::path urdf;
    std::optional<ParentFrame> parent;
    urdf::Pose placement;
    double opacity = 1.0;
    std::string visible_pv;
    bool show_when_disconnected = false;
    std::vector<JointBinding> joints;
    std::optional<JointArrayBinding> joint_array;
};

struct MarkerConfig {
    std::string pv;
};

struct ViewerConfig {
    Color background_color{25, 25, 25, 255};
    bool grid = true;
};

struct SceneConfig {
    ViewerConfig viewer;
    std::vector<SystemConfig> systems;
    std::vector<MarkerConfig> markers;
};

SceneConfig load_scene_config(const std::filesystem::path& path);
