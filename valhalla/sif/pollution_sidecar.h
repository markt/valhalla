#ifndef VALHALLA_SIF_POLLUTION_SIDECAR_H_
#define VALHALLA_SIF_POLLUTION_SIDECAR_H_

#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace valhalla {
namespace sif {

/**
 * Reads a Saddle Sense Pollution Costs (SSPC) sidecar file into memory.
 * Provides O(1) lookup from Valhalla GraphId (packed uint64) to normalized PM2.5 score.
 */
class PollutionSidecar {
public:
  PollutionSidecar() : default_score_(0.0f), loaded_(false) {}

  /**
   * Load the sidecar file from disk.
   * @param path Path to pollution_costs.bin
   * @throws std::runtime_error if file is missing or corrupt
   */
  void Load(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) {
      throw std::runtime_error("PollutionSidecar: cannot open " + path);
    }

    // Read header (14 bytes)
    char magic[4];
    file.read(magic, 4);
    if (magic[0] != 'S' || magic[1] != 'S' || magic[2] != 'P' || magic[3] != 'C') {
      throw std::runtime_error("PollutionSidecar: invalid magic bytes in " + path);
    }

    uint16_t version;
    file.read(reinterpret_cast<char*>(&version), sizeof(version));
    if (version != 1) {
      throw std::runtime_error("PollutionSidecar: unsupported version " + std::to_string(version));
    }

    uint32_t entry_count;
    file.read(reinterpret_cast<char*>(&entry_count), sizeof(entry_count));
    file.read(reinterpret_cast<char*>(&default_score_), sizeof(default_score_));
    if (!file.good()) {
      throw std::runtime_error("PollutionSidecar: truncated header in " + path);
    }

    // Read entries (binary format assumes little-endian host, matching GCP x86_64 deployment)
    scores_.clear();
    scores_.reserve(entry_count);
    for (uint32_t i = 0; i < entry_count; ++i) {
      uint64_t graph_id;
      float score;
      file.read(reinterpret_cast<char*>(&graph_id), sizeof(graph_id));
      file.read(reinterpret_cast<char*>(&score), sizeof(score));
      if (!file.good()) {
        throw std::runtime_error("PollutionSidecar: truncated at entry " + std::to_string(i) +
                                 "/" + std::to_string(entry_count) + " in " + path);
      }
      scores_[graph_id] = score;
    }

    loaded_ = true;
  }

  /**
   * Look up the normalized PM2.5 score for a GraphId.
   * Returns default_score if the edge is not in the sidecar.
   */
  float Lookup(uint64_t graph_id) const {
    if (!loaded_) return 0.0f;
    auto it = scores_.find(graph_id);
    return (it != scores_.end()) ? it->second : default_score_;
  }

  float default_score() const { return default_score_; }
  bool loaded() const { return loaded_; }
  size_t size() const { return scores_.size(); }

private:
  std::unordered_map<uint64_t, float> scores_;
  float default_score_;
  bool loaded_;
};

} // namespace sif
} // namespace valhalla

#endif // VALHALLA_SIF_POLLUTION_SIDECAR_H_
