#pragma once

#include <array>
#include <functional>

struct mjModel_;
struct mjData_;
using mjModel = mjModel_;
using mjData = mjData_;

namespace evader::sim {

/// Spatially varying contact mechanics at world (x, y) [m].
struct TerrainPatch {
    double mu_slide{0.85};                // Coulomb sliding friction
    double mu_torsion{0.005};             // torsional friction
    double mu_roll{0.001};                // rolling friction
    std::array<double, 2> solref{0.01, 1.0};      // [timeconst, dampratio]
    std::array<double, 5> solimp{0.9, 0.95, 0.001, 0.5, 2.0};
    double rolling_drag{0.0};             // optional passive sinkage/rolling resistance
};

using TerrainFieldFn = std::function<TerrainPatch(double x, double y)>;

/// Installs spatial contact-parameter overrides for geoms touching `terrain_geom_id`.
class TerrainHooks {
public:
    TerrainHooks(int terrain_geom_id, TerrainFieldFn field);

    /// Call after `mj_collision` (or via a custom step wrapper) to update active contacts.
    void apply_contact_properties(const mjModel* m, mjData* d) const;

    /// Example non-uniform terrain field (high-grip asphalt vs. loose sand patches).
    static TerrainFieldFn make_patchwork_field();

private:
    int terrain_geom_id_{-1};
    TerrainFieldFn field_;
};

}  // namespace evader::sim
