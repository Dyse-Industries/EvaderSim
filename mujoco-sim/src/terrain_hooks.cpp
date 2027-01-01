#include "terrain_hooks.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <utility>

namespace evader::sim {

TerrainHooks::TerrainHooks(int terrain_geom_id, TerrainFieldFn field)
    : terrain_geom_id_(terrain_geom_id), field_(std::move(field)) {}

void TerrainHooks::apply_contact_properties(const mjModel* m, mjData* d) const {
    if (!m || !d || terrain_geom_id_ < 0 || !field_) {
        return;
    }

    for (int i = 0; i < d->ncon; ++i) {
        mjContact& con = d->contact[i];
        if (con.geom1 != terrain_geom_id_ && con.geom2 != terrain_geom_id_) {
            continue;
        }
        const TerrainPatch p = field_(con.pos[0], con.pos[1]);
        con.friction[0] = p.mu_slide;
        con.friction[1] = p.mu_slide;
        con.friction[2] = p.mu_torsion;
        con.friction[3] = p.mu_roll;
        con.friction[4] = p.mu_roll;
        con.solref[0] = p.solref[0];
        con.solref[1] = p.solref[1];
        for (int k = 0; k < 5; ++k) {
            con.solimp[k] = p.solimp[k];
        }
    }
}

TerrainFieldFn TerrainHooks::make_patchwork_field() {
    return [](double x, double y) -> TerrainPatch {
        TerrainPatch p;
        // Example checkerboard of firm ground vs. softer, lower-grip terrain
        const bool soft_patch = (std::sin(0.5 * x) * std::cos(0.5 * y)) < 0.0;
        if (soft_patch) {
            p.mu_slide = 0.45;
            p.solref = {0.035, 0.85};  // softer, more compliant contact
            p.rolling_drag = 0.15;
        } else {
            p.mu_slide = 0.90;
            p.solref = {0.010, 1.00};
            p.rolling_drag = 0.02;
        }
        return p;
    };
}

}  // namespace evader::sim
