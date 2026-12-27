#pragma once

#include <nlohmann/json.hpp>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace sim_server {

class AssetManager {
public:
    AssetManager(const std::string& model_lib_dir,
                 const std::string& maps_dir,
                 const std::string& replays_dir);

    const std::string& model_lib_dir() const { return model_lib_dir_; }
    const std::string& maps_dir() const { return maps_dir_; }
    const std::string& replays_dir() const { return replays_dir_; }

    nlohmann::json list_glb_models() const;
    nlohmann::json list_maps() const;
    std::optional<std::string> resolve_safe_model_path(const std::string& filename) const;
    std::optional<std::string> resolve_safe_map_path(const std::string& filename) const;
    std::optional<nlohmann::json> load_map_metadata(const std::string& map_id) const;

    // Validates filename against traversal, glTF v2 magic/version/length, and prevents accidental overwrite
    bool save_glb_model(const std::string& raw_filename, const std::string& bytes, std::string& err,
                        std::string& out_name, bool allow_overwrite = false) const;
    static bool is_safe_filename(const std::string& name);

private:
    std::string model_lib_dir_;
    std::string maps_dir_;
    std::string replays_dir_;
};

}  // namespace sim_server
