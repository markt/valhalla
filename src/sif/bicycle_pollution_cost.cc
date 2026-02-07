#include "sif/bicyclecost.h"
#include "sif/costconstants.h"
#include "sif/dynamiccost.h"
#include "sif/pollution_sidecar.h"

#include "baldr/graphconstants.h"
#include "midgard/logging.h"

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>

using namespace valhalla::baldr;

namespace valhalla {
namespace sif {

// ---------------------------------------------------------------------------
// Anonymous namespace — singleton sidecar + costing class
// ---------------------------------------------------------------------------
namespace {

// Global singleton sidecar instance — loaded exactly once via std::call_once.
// After loading, the unordered_map is immutable so concurrent reads are safe.
std::once_flag g_sidecar_flag;
PollutionSidecar g_sidecar;

/**
 * Ensure the pollution sidecar file has been loaded (thread-safe).
 * Checks POLLUTION_SIDECAR_PATH env var, falling back to a default path.
 * If loading fails, logs a warning and continues (Lookup will return 0).
 */
void EnsureSidecarLoaded() {
  std::call_once(g_sidecar_flag, []() {
    const char* env_path = std::getenv("POLLUTION_SIDECAR_PATH");
    std::string path = env_path ? std::string(env_path) : "/workspace/pollution_costs.bin";

    try {
      g_sidecar.Load(path);
      LOG_INFO("PollutionSidecar loaded: " + std::to_string(g_sidecar.size()) +
               " edges from " + path);
    } catch (const std::exception& e) {
      LOG_WARN(std::string("PollutionSidecar failed to load: ") + e.what() +
               " -- pollution penalties will be zero");
    }
  });
}

/**
 * BicyclePollutionCost — a DynamicCost subclass that composes BicycleCost
 * internally and adds a pollution penalty to the cost component of EdgeCost.
 *
 * The penalty is added to cost only (not to seconds) so that ETAs remain
 * accurate while the router prefers lower-pollution routes.
 */
class BicyclePollutionCost : public DynamicCost {
public:
  BicyclePollutionCost(const Costing& costing)
      : DynamicCost(costing, TravelMode::kBicycle, kBicycleAccess) {
    // Create the inner BicycleCost that handles all bicycle-specific logic
    bicycle_cost_ = CreateBicycleCost(costing);

    // Read pollution_factor: per-request protobuf > env var > default 1.0
    const auto& opts = costing.options();
    if (opts.has_pollution_factor_case() != Costing::Options::HAS_POLLUTION_FACTOR_NOT_SET) {
      pollution_factor_ = opts.pollution_factor();
    } else {
      const char* env_factor = std::getenv("POLLUTION_FACTOR");
      if (env_factor) {
        try {
          pollution_factor_ = std::stof(std::string(env_factor));
        } catch (...) {
          LOG_WARN("Invalid POLLUTION_FACTOR value, using default 1.0");
          pollution_factor_ = 1.0f;
        }
      } else {
        pollution_factor_ = 1.0f;
      }
    }
    pollution_factor_ = std::max(0.0f, std::min(10.0f, pollution_factor_));

    LOG_INFO("BicyclePollutionCost: pollution_factor=" + std::to_string(pollution_factor_));

    // Ensure the sidecar data is loaded
    EnsureSidecarLoaded();
  }

  virtual ~BicyclePollutionCost() = default;

  // -------------------------------------------------------------------------
  // Pure virtual overrides — delegate to inner BicycleCost
  // -------------------------------------------------------------------------

  bool Allowed(const baldr::DirectedEdge* edge,
               const bool is_dest,
               const EdgeLabel& pred,
               const graph_tile_ptr& tile,
               const baldr::GraphId& edgeid,
               const uint64_t current_time,
               const uint32_t tz_index,
               uint8_t& restriction_idx,
               uint8_t& destonly_access_restr_mask) const override {
    return bicycle_cost_->Allowed(edge, is_dest, pred, tile, edgeid,
                                  current_time, tz_index,
                                  restriction_idx, destonly_access_restr_mask);
  }

  bool AllowedReverse(const baldr::DirectedEdge* edge,
                      const EdgeLabel& pred,
                      const baldr::DirectedEdge* opp_edge,
                      const graph_tile_ptr& tile,
                      const baldr::GraphId& opp_edgeid,
                      const uint64_t current_time,
                      const uint32_t tz_index,
                      uint8_t& restriction_idx,
                      uint8_t& destonly_access_restr_mask) const override {
    return bicycle_cost_->AllowedReverse(edge, pred, opp_edge, tile, opp_edgeid,
                                         current_time, tz_index,
                                         restriction_idx, destonly_access_restr_mask);
  }

  Cost EdgeCost(const baldr::DirectedEdge* edge,
                const baldr::TransitDeparture* departure,
                const uint32_t curr_time) const override {
    return bicycle_cost_->EdgeCost(edge, departure, curr_time);
  }

  /**
   * Main EdgeCost — this is where we add the pollution penalty.
   * The penalty is added to cost only (not seconds) to keep ETAs accurate.
   */
  Cost EdgeCost(const baldr::DirectedEdge* edge,
                const baldr::GraphId& id,
                const graph_tile_ptr& tile,
                const baldr::TimeInfo& time_info,
                uint8_t& flow_sources) const override {
    Cost base = bicycle_cost_->EdgeCost(edge, id, tile, time_info, flow_sources);

    if (pollution_factor_ <= 0.0f) {
      return base;
    }

    float pm25_score = g_sidecar.Lookup(id.value);
    float penalty = pollution_factor_ * pm25_score * base.secs;

    return Cost(base.cost + penalty, base.secs);
  }

  // The base bicycle AStarCostFactor provides a valid lower bound for A*.
  // The pollution penalty is additive and non-negative, so actual edge costs
  // are always >= base costs. The heuristic remains admissible.
  float AStarCostFactor() const override {
    return bicycle_cost_->AStarCostFactor();
  }

  // -------------------------------------------------------------------------
  // Additional virtual overrides — delegate to inner BicycleCost
  // -------------------------------------------------------------------------

  Cost TransitionCost(const baldr::DirectedEdge* edge,
                      const baldr::NodeInfo* node,
                      const EdgeLabel& pred,
                      const graph_tile_ptr& tile,
                      const std::function<baldr::LimitedGraphReader()>& reader_getter) const override {
    return bicycle_cost_->TransitionCost(edge, node, pred, tile, reader_getter);
  }

  Cost TransitionCostReverse(const uint32_t idx,
                             const baldr::NodeInfo* node,
                             const baldr::DirectedEdge* opp_edge,
                             const baldr::DirectedEdge* opp_pred_edge,
                             const graph_tile_ptr& tile,
                             const baldr::GraphId& pred_id,
                             const std::function<baldr::LimitedGraphReader()>& reader_getter,
                             const bool has_measured_speed,
                             const InternalTurn internal_turn) const override {
    return bicycle_cost_->TransitionCostReverse(idx, node, opp_edge, opp_pred_edge,
                                                tile, pred_id, reader_getter,
                                                has_measured_speed, internal_turn);
  }

  uint8_t travel_type() const override {
    return bicycle_cost_->travel_type();
  }

  bool IsClosed(const baldr::DirectedEdge* edge,
                const graph_tile_ptr& tile) const override {
    return bicycle_cost_->IsClosed(edge, tile);
  }

  Cost BSSCost() const override {
    return bicycle_cost_->BSSCost();
  }

  bool Allowed(const baldr::DirectedEdge* edge,
               const graph_tile_ptr& tile,
               uint16_t disallow_mask = kDisallowNone) const override {
    return bicycle_cost_->Allowed(edge, tile, disallow_mask);
  }

private:
  cost_ptr_t bicycle_cost_;   // Inner BicycleCost that handles all bicycle logic
  float pollution_factor_;    // Multiplier for pollution penalty (0-10, default 1.0)
};

} // anonymous namespace

// ---------------------------------------------------------------------------
// Factory function — in valhalla::sif namespace
// ---------------------------------------------------------------------------

cost_ptr_t CreateBicyclePollutionCost(const Costing& costing) {
  return std::make_shared<BicyclePollutionCost>(costing);
}

} // namespace sif
} // namespace valhalla
