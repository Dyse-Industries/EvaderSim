#include "ap_json_bridge.hpp"
#include "terrain_hooks.hpp"
#include "vehicle_models.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <string>

namespace {
volatile std::sig_atomic_t g_running = 1;
void handle_sigint(int) { g_running = 0; }

int require_id(const mjModel* m, int obj_type, const char* name) {
    const int id = mj_name2id(m, obj_type, name);
    if (id < 0) {
        std::cerr << "[warn] MJCF object not found: " << name << "\n";
    }
    return id;
}

bool state_is_finite(const mjModel* m, const mjData* d) {
    for (int i = 0; i < m->nq; ++i) {
        if (!std::isfinite(d->qpos[i])) return false;
    }
    for (int i = 0; i < m->nv; ++i) {
        if (!std::isfinite(d->qvel[i])) return false;
    }
    return true;
}

evader::sim::VehicleStateEnu read_vehicle_state(
    const mjModel* m,
    const mjData* d,
    int body_id,
    int gyro_sensor_id,
    int accel_sensor_id) {
    evader::sim::VehicleStateEnu s;
    s.timestamp_s = d->time;
    if (body_id >= 0) {
        for (int i = 0; i < 3; ++i) {
            s.pos_enu[i] = d->xpos[3 * body_id + i];
            s.vel_enu[i] = d->cvel[6 * body_id + 3 + i];
        }
        for (int i = 0; i < 4; ++i) {
            s.quat_enu_flu[i] = d->xquat[4 * body_id + i];
        }
    }
    if (gyro_sensor_id >= 0) {
        const int adr = m->sensor_adr[gyro_sensor_id];
        for (int i = 0; i < 3; ++i) s.gyro_flu[i] = d->sensordata[adr + i];
    }
    if (accel_sensor_id >= 0) {
        const int adr = m->sensor_adr[accel_sensor_id];
        for (int i = 0; i < 3; ++i) s.accel_flu[i] = d->sensordata[adr + i];
    }
    return s;
}
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_sigint);

    std::string model_path = "models/world.xml";
    uint16_t quad_port = 9002;
    uint16_t rover_port = 9003;
    bool lockstep = true;
    int max_steps = -1;  // -1 = run until SIGINT

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--model" && i + 1 < argc) model_path = argv[++i];
        else if (arg == "--quad-port" && i + 1 < argc) quad_port = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (arg == "--rover-port" && i + 1 < argc) rover_port = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (arg == "--max-steps" && i + 1 < argc) max_steps = std::stoi(argv[++i]);
        else if (arg == "--no-lockstep") lockstep = false;
    }

    char err[1024]{};
    mjModel* m = mj_loadXML(model_path.c_str(), nullptr, err, sizeof(err));
    if (!m) {
        std::cerr << "Failed to load MJCF '" << model_path << "': " << err << "\n";
        return 1;
    }
    mjData* d = mj_makeData(m);

    const int terrain_geom = require_id(m, mjOBJ_GEOM, "terrain");
    evader::sim::TerrainHooks terrain(terrain_geom, evader::sim::TerrainHooks::make_patchwork_field());

    evader::sim::QuadModel quad({
        .actuator_ids = {
            require_id(m, mjOBJ_ACTUATOR, "quad_m1"),
            require_id(m, mjOBJ_ACTUATOR, "quad_m2"),
            require_id(m, mjOBJ_ACTUATOR, "quad_m3"),
            require_id(m, mjOBJ_ACTUATOR, "quad_m4"),
        },
    });
    evader::sim::RoverModel rover({
        .steer_fl_id = require_id(m, mjOBJ_ACTUATOR, "rover_steer_fl"),
        .steer_fr_id = require_id(m, mjOBJ_ACTUATOR, "rover_steer_fr"),
        .drive_ids = {
            require_id(m, mjOBJ_ACTUATOR, "rover_drive_fl"),
            require_id(m, mjOBJ_ACTUATOR, "rover_drive_fr"),
            require_id(m, mjOBJ_ACTUATOR, "rover_drive_rr"),
            require_id(m, mjOBJ_ACTUATOR, "rover_drive_rl"),
        },
    });

    const int quad_body = require_id(m, mjOBJ_BODY, "quad");
    const int quad_gyro = require_id(m, mjOBJ_SENSOR, "quad_gyro");
    const int quad_accel = require_id(m, mjOBJ_SENSOR, "quad_accel");

    const int rover_body = require_id(m, mjOBJ_BODY, "rover");
    const int rover_gyro = require_id(m, mjOBJ_SENSOR, "rover_gyro");
    const int rover_accel = require_id(m, mjOBJ_SENSOR, "rover_accel");

    evader::sim::ApJsonBridge quad_bridge(quad_port, lockstep);
    evader::sim::ApJsonBridge rover_bridge(rover_port, lockstep);

    std::cout << "mujoco_sim listening on UDP quad=" << quad_port
              << " rover=" << rover_port << " (lockstep=" << lockstep
              << ", max_steps=" << max_steps << ")\n" << std::flush;

    evader::sim::ApServoPacket pkt{};
    uint64_t quad_rx = 0;
    uint64_t rover_rx = 0;
    int step = 0;

    while (g_running && (max_steps < 0 || step < max_steps)) {
        if (quad_bridge.recv_pwm(pkt)) {
            if (quad_rx == 0) std::cout << "[sim] ArduCopter connected on port " << quad_port << "\n" << std::flush;
            ++quad_rx;
            quad.apply_pwm(pkt.pwm, d);
        }
        if (rover_bridge.recv_pwm(pkt)) {
            if (rover_rx == 0) std::cout << "[sim] ArduRover connected on port " << rover_port << "\n" << std::flush;
            ++rover_rx;
            rover.apply_pwm(pkt.pwm, d);
        }

        // Split step so spatial terrain properties are applied right after collision detection.
        mj_step1(m, d);
        terrain.apply_contact_properties(m, d);
        mj_step2(m, d);

        if (!state_is_finite(m, d)) {
            std::cerr << "[error] Non-finite physics state at step " << step << "\n";
            mj_deleteData(d);
            mj_deleteModel(m);
            return 2;
        }

        quad_bridge.send_state(read_vehicle_state(m, d, quad_body, quad_gyro, quad_accel));
        rover_bridge.send_state(read_vehicle_state(m, d, rover_body, rover_gyro, rover_accel));
        ++step;
    }

    std::cout << "[sim] completed " << step << " steps (t=" << d->time
              << " s, quad_rx=" << quad_rx << ", rover_rx=" << rover_rx
              << ", ncon=" << d->ncon << ")\n";

    mj_deleteData(d);
    mj_deleteModel(m);
    return 0;
}
