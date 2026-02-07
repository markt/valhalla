#ifndef VALHALLA_SIF_BICYCLE_POLLUTION_COST_H_
#define VALHALLA_SIF_BICYCLE_POLLUTION_COST_H_

#include <valhalla/proto/options.pb.h>
#include <valhalla/sif/dynamiccost.h>

namespace valhalla {
namespace sif {

/**
 * Create a pollution-aware bicycle costing module.
 * Composes standard BicycleCost and adds a PM2.5-based penalty.
 * @param  costing pbf with request options.
 */
cost_ptr_t CreateBicyclePollutionCost(const Costing& costing);

} // namespace sif
} // namespace valhalla

#endif // VALHALLA_SIF_BICYCLE_POLLUTION_COST_H_
