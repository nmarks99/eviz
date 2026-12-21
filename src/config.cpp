#include "config.hpp"
#include <algorithm>
#include <cctype>
#include <initializer_list>
#include <sstream>
#include <stdexcept>
#include <toml++/toml.hpp>

namespace {

[[noreturn]] void fail(const std::string& context, const std::string& msg) {
    throw std::runtime_error(context + ": " + msg);
}

void check_keys(const toml::table& tbl, std::initializer_list<std::string_view> allowed,
                const std::string& context) {
    for (auto&& [key, node] : tbl) {
        bool ok = false;
        for (std::string_view a : allowed) {
            if (key.str() == a) {
                ok = true;
                break;
            }
        }
        if (!ok) {
            fail(context, "unknown key '" + std::string(key.str()) + "'");
        }
    }
}

Vector3 parse_vec3(const toml::table& tbl, std::string_view key, const std::string& context) {
    Vector3 v{0.0f, 0.0f, 0.0f};
    const toml::node* node = tbl.get(key);
    if (node == nullptr) {
        return v;
    }
    const toml::array* arr = node->as_array();
    if (arr == nullptr || arr->size() != 3) {
        fail(context, "'" + std::string(key) + "' must be an array of 3 numbers");
    }
    float* out[3] = {&v.x, &v.y, &v.z};
    for (size_t i = 0; i < 3; i++) {
        auto val = (*arr)[i].value<double>();
        if (!val) {
            fail(context, "'" + std::string(key) + "' must be an array of 3 numbers");
        }
        *out[i] = static_cast<float>(*val);
    }
    return v;
}

void parse_scaling(const toml::table& tbl, const std::string& context, std::string& units, double& scale,
                   double& offset) {
    if (tbl.contains("units") && tbl.contains("scale")) {
        fail(context, "'units' and 'scale' are mutually exclusive");
    }
    if (tbl.contains("units")) {
        auto u = tbl["units"].value<std::string>();
        if (!u) {
            fail(context, "'units' must be a string");
        }
        units = *u;
    }
    if (tbl.contains("scale")) {
        auto s = tbl["scale"].value<double>();
        if (!s) {
            fail(context, "'scale' must be a number");
        }
        scale = *s;
    }
    if (tbl.contains("offset")) {
        auto o = tbl["offset"].value<double>();
        if (!o) {
            fail(context, "'offset' must be a number");
        }
        offset = *o;
    }
}

JointBinding parse_joint_binding(const std::string& joint, const toml::node& node,
                                 const std::string& context) {
    const toml::table* tbl = node.as_table();
    if (tbl == nullptr) {
        fail(context, "binding must be a table");
    }
    check_keys(*tbl, {"pv", "units", "scale", "offset"}, context);

    JointBinding b;
    b.joint = joint;

    auto pv = (*tbl)["pv"].value<std::string>();
    if (!pv || pv->empty()) {
        fail(context, "missing 'pv'");
    }
    b.pv = *pv;

    parse_scaling(*tbl, context, b.units, b.scale, b.offset);
    return b;
}

JointArrayBinding parse_joint_array(const toml::table& tbl, const std::string& context) {
    check_keys(tbl, {"pv", "names", "units", "scale", "offset"}, context);

    JointArrayBinding b;
    auto pv = tbl["pv"].value<std::string>();
    if (!pv || pv->empty()) {
        fail(context, "missing 'pv'");
    }
    b.pv = *pv;

    const toml::array* names = tbl["names"].as_array();
    if (names == nullptr || names->empty()) {
        fail(context, "'names' must be a non-empty array of joint names");
    }
    for (auto&& n : *names) {
        auto name = n.value<std::string>();
        if (!name || name->empty()) {
            fail(context, "'names' must be an array of non-empty strings");
        }
        if (std::find(b.names.begin(), b.names.end(), *name) != b.names.end()) {
            fail(context, "duplicate joint name '" + *name + "' in 'names'");
        }
        b.names.push_back(*name);
    }

    parse_scaling(tbl, context, b.units, b.scale, b.offset);
    return b;
}

SystemConfig parse_system(const std::string& name, const toml::table& tbl,
                          const std::filesystem::path& base_dir, const std::string& context) {
    check_keys(tbl, {"urdf", "parent", "xyz", "rpy", "opacity", "visible_pv", "show_when_disconnected", "joints"},
               context);

    SystemConfig system;
    system.name = name;
    auto urdf = tbl["urdf"].value<std::string>();
    if (!urdf || urdf->empty()) {
        fail(context, "missing 'urdf'");
    }
    std::filesystem::path urdf_path(*urdf);
    system.urdf = urdf_path.is_absolute() ? urdf_path : base_dir / urdf_path;
    if (tbl.contains("parent")) {
        auto parent = tbl["parent"].value<std::string>();
        if (!parent || parent->empty()) {
            fail(context, "'parent' must be a '<system>.<link>' string");
        }
        const size_t dot = parent->find('.');
        if (dot == std::string::npos || dot == 0 || dot + 1 >= parent->size()) {
            fail(context, "'parent' must be formatted as '<system>.<link>'");
        }
        system.parent = ParentFrame{parent->substr(0, dot), parent->substr(dot + 1)};
    }
    system.placement.xyz = parse_vec3(tbl, "xyz", context);
    system.placement.rpy = parse_vec3(tbl, "rpy", context);
    if (tbl.contains("opacity")) {
        auto opacity = tbl["opacity"].value<double>();
        if (!opacity || *opacity < 0.0 || *opacity > 1.0) {
            fail(context, "'opacity' must be a number between 0 and 1");
        }
        system.opacity = *opacity;
    }
    if (tbl.contains("visible_pv")) {
        auto visible = tbl["visible_pv"].value<std::string>();
        if (!visible || visible->empty()) {
            fail(context, "'visible_pv' must be a PV name string");
        }
        system.visible_pv = *visible;
    }
    if (tbl.contains("show_when_disconnected")) {
        auto show = tbl["show_when_disconnected"].value<bool>();
        if (!show) {
            fail(context, "'show_when_disconnected' must be true or false");
        }
        system.show_when_disconnected = *show;
    }

    if (const toml::node* joints_node = tbl.get("joints")) {
        const toml::table* joints = joints_node->as_table();
        if (joints == nullptr) {
            fail(context, "'joints' must be a table");
        }
        const toml::node* pv_node = joints->get("pv");
        if (pv_node != nullptr && pv_node->is_string()) {
            system.joint_array = parse_joint_array(*joints, context + ".joints");
        } else {
            for (auto&& [key, node] : *joints) {
                if (!node.is_table()) {
                    fail(context + ".joints",
                         "expected either 'pv' + 'names' (array PV) or '<joint> = { pv = ... }' entries");
                }
                const std::string name(key.str());
                system.joints.push_back(parse_joint_binding(name, node, context + ".joints." + name));
            }
        }
    }
    return system;
}

MarkerConfig parse_markers(const toml::table& tbl, const std::string& context) {
    check_keys(tbl, {"pv"}, context);
    auto pv = tbl["pv"].value<std::string>();
    if (!pv || pv->empty()) {
        fail(context, "missing 'pv'");
    }
    return MarkerConfig{*pv};
}

ViewerConfig parse_viewer(const toml::table& tbl, const std::string& context) {
    check_keys(tbl, {"background_color", "grid"}, context);

    ViewerConfig viewer;
    if (tbl.contains("background_color")) {
        auto hex = tbl["background_color"].value<std::string>();
        if (!hex || hex->size() != 7 || (*hex)[0] != '#' ||
            !std::all_of(hex->begin() + 1, hex->end(), [](unsigned char c) { return std::isxdigit(c); })) {
            fail(context, "'background_color' must be a hex string '#RRGGBB'");
        }
        auto byte = [&](size_t pos) {
            return static_cast<unsigned char>(std::stoul(hex->substr(pos, 2), nullptr, 16));
        };
        viewer.background_color = Color{byte(1), byte(3), byte(5), 255};
    }
    if (tbl.contains("grid")) {
        auto grid = tbl["grid"].value<bool>();
        if (!grid) {
            fail(context, "'grid' must be true or false");
        }
        viewer.grid = *grid;
    }
    return viewer;
}

const toml::array* get_table_array(const toml::table& root, std::string_view key, const std::string& context) {
    const toml::node* node = root.get(key);
    if (node == nullptr) {
        return nullptr;
    }
    const toml::array* arr = node->as_array();
    if (arr == nullptr || !arr->is_array_of_tables()) {
        fail(context, "'" + std::string(key) + "' must be an array of tables ([[" + std::string(key) + "]])");
    }
    return arr;
}

} // namespace

SceneConfig load_scene_config(const std::filesystem::path& path) {
    toml::table root;
    try {
        root = toml::parse_file(path.string());
    } catch (const toml::parse_error& e) {
        std::ostringstream ss;
        ss << path.string() << ": " << e.description() << " (" << e.source().begin << ")";
        throw std::runtime_error(ss.str());
    }

    check_keys(root, {"viewer", "system", "markers"}, path.string());

    SceneConfig scene;
    if (const toml::node* viewer_node = root.get("viewer")) {
        const toml::table* viewer = viewer_node->as_table();
        if (viewer == nullptr) {
            fail(path.string(), "'viewer' must be a table ([viewer])");
        }
        scene.viewer = parse_viewer(*viewer, path.string() + ": viewer");
    }
    const std::filesystem::path base_dir = path.parent_path();
    if (const toml::node* systems_node = root.get("system")) {
        const toml::table* systems = systems_node->as_table();
        if (systems == nullptr) {
            fail(path.string(), "'system' must be a table of named systems ([system.<name>])");
        }
        for (auto&& [key, node] : *systems) {
            const std::string name(key.str());
            const std::string context = path.string() + ": system." + name;
            const toml::table* tbl = node.as_table();
            if (tbl == nullptr) {
                fail(context, "system must be a table");
            }
            scene.systems.push_back(parse_system(name, *tbl, base_dir, context));
        }
    }
    if (const toml::array* markers = get_table_array(root, "markers", path.string())) {
        for (size_t i = 0; i < markers->size(); i++) {
            const std::string context = path.string() + ": markers[" + std::to_string(i) + "]";
            scene.markers.push_back(parse_markers(*(*markers)[i].as_table(), context));
        }
    }
    return scene;
}
