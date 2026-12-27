#include "sim_server/asset_manager.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <optional>

namespace sim_server {

namespace fs = std::filesystem;

AssetManager::AssetManager(const std::string& model_lib_dir,
                           const std::string& maps_dir,
                           const std::string& replays_dir)
    : model_lib_dir_(model_lib_dir), maps_dir_(maps_dir), replays_dir_(replays_dir) {
    fs::create_directories(model_lib_dir_);
    fs::create_directories(maps_dir_);
    fs::create_directories(replays_dir_);
}

bool AssetManager::is_safe_filename(const std::string& name) {
    if (name.empty() || name.size() > 128) return false;
    if (name.find("..") != std::string::npos) return false;
    if (name.find('/') != std::string::npos || name.find('\\') != std::string::npos) return false;
    if (name.find('\0') != std::string::npos) return false;
    for (unsigned char ch : name) {
        if (!(std::isalnum(ch) || ch == '_' || ch == '-' || ch == '.')) return false;
    }
    return name[0] != '.';
}

std::optional<std::string> AssetManager::resolve_safe_model_path(const std::string& filename) const {
    if (!is_safe_filename(filename)) return std::nullopt;
    const fs::path p = fs::path(model_lib_dir_) / filename;
    if (!fs::exists(p) || !fs::is_regular_file(p)) return std::nullopt;
    return p.string();
}

std::optional<std::string> AssetManager::resolve_safe_map_path(const std::string& filename) const {
    if (!is_safe_filename(filename)) return std::nullopt;
    const fs::path p = fs::path(maps_dir_) / filename;
    if (!fs::exists(p) || !fs::is_regular_file(p)) return std::nullopt;
    return p.string();
}

nlohmann::json AssetManager::list_glb_models() const {
    nlohmann::json arr = nlohmann::json::array();
    if (!fs::exists(model_lib_dir_)) return arr;
    std::vector<fs::path> paths;
    for (const auto& entry : fs::directory_iterator(model_lib_dir_)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".glb") paths.push_back(entry.path());
    }
    std::sort(paths.begin(), paths.end());
    for (const auto& p : paths) {
        const std::string fname = p.filename().string();
        arr.push_back({
            {"filename", fname},
            {"url", "/assets/models/" + fname},
            {"size_bytes", fs::file_size(p)}
        });
    }
    return arr;
}

nlohmann::json AssetManager::list_maps() const {
    nlohmann::json arr = nlohmann::json::array();
    if (!fs::exists(maps_dir_)) return arr;
    for (const auto& entry : fs::directory_iterator(maps_dir_)) {
        if (!entry.is_regular_file() || entry.path().extension() != ".json") continue;
        std::string stem = entry.path().stem().string();
        if (stem.size() > 10 && stem.substr(stem.size() - 10) == "_buildings") continue;
        std::ifstream in(entry.path());
        if (!in) continue;
        try {
            nlohmann::json j;
            in >> j;
            if (j.contains("origin_lla") && j.contains("dem")) {
                j.erase("dem");  // Keep summary compact
                arr.push_back(std::move(j));
            }
        } catch (...) {}
    }
    return arr;
}

std::optional<nlohmann::json> AssetManager::load_map_metadata(const std::string& map_id) const {
    if (!is_safe_filename(map_id + ".json")) return std::nullopt;
    const fs::path p = fs::path(maps_dir_) / (map_id + ".json");
    if (!fs::exists(p)) return std::nullopt;
    std::ifstream in(p);
    if (!in) return std::nullopt;
    nlohmann::json j;
    in >> j;
    return j;
}

bool AssetManager::save_glb_model(const std::string& raw_filename, const std::string& bytes,
                                  std::string& err, std::string& out_name, bool allow_overwrite) const {
    if (!is_safe_filename(raw_filename)) {
        err = "Invalid filename (only letters, digits, _, -, . allowed; no path traversal)";
        return false;
    }
    std::string lower = raw_filename;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lower.size() < 5 || lower.substr(lower.size() - 4) != ".glb") {
        err = "File extension must be .glb";
        return false;
    }
    if (bytes.size() < 12) {
        err = "File too small to be a valid glTF 2.0 binary (.glb)";
        return false;
    }
    uint32_t magic = 0;
    uint32_t version = 0;
    uint32_t declared_len = 0;
    std::memcpy(&magic, bytes.data(), 4);
    std::memcpy(&version, bytes.data() + 4, 4);
    std::memcpy(&declared_len, bytes.data() + 8, 4);
    if (magic != 0x46546C67u) {
        err = "Invalid .glb magic header (expected glTF)";
        return false;
    }
    if (version != 2u) {
        err = "Unsupported .glb version (expected glTF binary v2)";
        return false;
    }
    if (declared_len != bytes.size()) {
        err = "Corrupt .glb header: declared length does not match uploaded byte size";
        return false;
    }
    const fs::path target = fs::path(model_lib_dir_) / raw_filename;
    if (!allow_overwrite && fs::exists(target)) {
        err = "Model file already exists (pass overwrite=true to replace)";
        return false;
    }
    std::ofstream out(target, std::ios::binary | std::ios::trunc);
    if (!out) {
        err = "Failed to write file to model library directory";
        return false;
    }
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    out_name = raw_filename;
    return true;
}

}  // namespace sim_server
