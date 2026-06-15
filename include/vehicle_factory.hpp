#pragma once
#include "vehicle.hpp"

// ============================================================
//  VEHICLE FACTORY
//
//  Returns a VehicleConfig tuned for a Rocket League-style
//  movement shooter. All values are commented with their
//  meaning and suggested tuning ranges so you can dial
//  the feel without guessing.
//
//  Assumes:
//    - World units are metres, seconds, Newtons
//    - Vehicle is roughly car-sized: ~4m long, ~2m wide, ~1m tall
//    - Chassis mass ~800 kg (set this to match your RigidBody)
//    - Gravity is 9.81 m/s² downward
//    - Fixed timestep ~0.016s (60Hz)
// ============================================================

inline VehicleConfig make_default_vehicle_config() {
    VehicleConfig cfg{};

    cfg.mass        = 1100.0f;
    cfg.wheel_count = 4;

    // ============================================================
    // Track-car suspension
    // ============================================================

    const float k = 50000.0f;                 // N/m

    const float mass_per_wheel =
        cfg.mass / static_cast<float>(cfg.wheel_count);

    const float c_crit =
        2.0f * glm::sqrt(k * mass_per_wheel);

    const float zeta = -0.9f;

    const float c = zeta * c_crit;

    // ============================================================
    // Front Left
    // ============================================================

    cfg.wheels[0].axle_offset       = glm::vec3(-1.05f, 0.0f,  1.7f);
    cfg.wheels[0].suspension_dir    = glm::vec3(0, -1, 0);
    cfg.wheels[0].wheel_forward     = glm::vec3(0,  0, 1);

    cfg.wheels[0].radius            = 0.34f;
    cfg.wheels[0].tyre_width        = 0.32f;

    cfg.wheels[0].rest_length       = 0.20f;
    cfg.wheels[0].min_length        = 0.08f;
    cfg.wheels[0].max_length        = 0.25f;

    cfg.wheels[0].stiffness         = k;
    cfg.wheels[0].damping           = c;

    cfg.wheels[0].steerable         = true;
    cfg.wheels[0].driven            = false;

    // ============================================================
    // Front Right
    // ============================================================

    cfg.wheels[1] = cfg.wheels[0];
    cfg.wheels[1].axle_offset.x = +1.05f;

    // ============================================================
    // Rear Left
    // ============================================================

    cfg.wheels[2] = cfg.wheels[0];

    cfg.wheels[2].axle_offset.z = -1.7f;
    cfg.wheels[2].steerable     = false;
    cfg.wheels[2].driven        = true;

    // ============================================================
    // Rear Right
    // ============================================================

    cfg.wheels[3] = cfg.wheels[2];
    cfg.wheels[3].axle_offset.x = +1.05f;

    // ============================================================
    // Drive
    // ============================================================

    cfg.drive.drive_force    = 18000.0f;
    cfg.drive.brake_force    = 30000.0f;

    cfg.drive.boost_force    = 45000.0f;
    cfg.drive.boost_duration = 4.0f;
    cfg.drive.boost_recharge = 0.0f;

    cfg.drive.top_speed      = 45.0f;  // 162 km/h
    cfg.drive.reverse_speed  = 12.0f;
 
    // ---- Steering ----
    cfg.steering.max_steer_angle      = 0.45f;   // radians ≈ 26°
    cfg.steering.steer_speed          = 4.0f;    // rad/s
    cfg.steering.steer_speed_falloff  = 0.35f;
    cfg.steering.lat_slop = 0.1f;
    cfg.steering.baumgarte_lateral = 0.05f;
 
    // Coulomb friction coefficients.
    // mu_static > mu_kinetic — the gap is the hysteresis that sustains drift.
    // Wider gap = more dramatic breakaway. Narrower = snappier re-grip.
    cfg.steering.mu_static        = 1.8f;
    cfg.steering.mu_kinetic       = 0.9f;
    cfg.steering.mu_kinetic_slide = 0.25f;
    cfg.steering.slide_stop_speed = 0.5f;
 
    // 0 = use Coulomb model (recommended). Set non-zero to override with fixed force budget.
    cfg.steering.grip_force       = 0.0f;
    cfg.steering.slide_grip_force = 0.0f;
 
    // ---- Air control ----
    // RL air control is very responsive — cars can do full flips in ~0.5s.
    cfg.air.pitch_accel     = 12.0f;   // rad/s²
    cfg.air.roll_accel      = 10.0f;
    cfg.air.yaw_accel       = 8.0f;
    cfg.air.pitch_damp      = 2.5f;    // Friction-like damping on each axis
    cfg.air.roll_damp       = 2.5f;
    cfg.air.yaw_damp        = 2.5f;
    cfg.air.max_pitch_rate  = 5.5f;    // rad/s cap (~315°/s, flip in ~0.57s)
    cfg.air.max_roll_rate   = 5.5f;
    cfg.air.max_yaw_rate    = 4.0f;
 
    // ---- Jump ----
    cfg.jump.impulse        = 6000.0f; // Ns. At 800kg gives Δv ≈ 7.5 m/s upward.
    cfg.jump.coyote_time    = 0.12f;   // 120ms coyote window — generous, feels fair.
    cfg.jump.jump_cooldown  = 0.25f;   // 250ms between jumps.
 
    // ---- Anti-roll ----
    cfg.anti_roll.stiffness       = 5000.0f;  // Tune up if car flops over, down if too rigid.
    cfg.anti_roll.upright_torque  = 8000.0f;  // Tune up for stronger self-righting.
    cfg.anti_roll.apply_in_air    = false;     // False = tumble freely in air (more dynamic).
                                               // True = always stay upright (easier to control).
 
    // ---- Grapple ----
    cfg.grapple.max_rope_length = 30.0f;  // metres
    cfg.grapple.launch_speed    = 80.0f;  // m/s hook travel (visual)
    cfg.grapple.retract_speed   = 5.0f;   // m/s rope shortening
    cfg.grapple.hook_offset     = 2.0f;   // 2m in front of chassis origin (nose attachment)
 
    return cfg;
}

inline VehicleConfig make_track_car_config() {
    VehicleConfig cfg{};

    cfg.mass        = 1100.0f;
    cfg.wheel_count = 4;

    // ============================================================
    // Track-car suspension
    // ============================================================

    const float k = 50000.0f;                 // N/m

    const float mass_per_wheel =
        cfg.mass / static_cast<float>(cfg.wheel_count);

    const float c_crit =
        2.0f * glm::sqrt(k * mass_per_wheel);

    const float zeta = -0.9f;

    const float c = zeta * c_crit;

    // ============================================================
    // Front Left
    // ============================================================

    cfg.wheels[0].axle_offset       = glm::vec3(-1.05f, 0.0f,  1.7f);
    cfg.wheels[0].suspension_dir    = glm::vec3(0, -1, 0);
    cfg.wheels[0].wheel_forward     = glm::vec3(0,  0, 1);

    cfg.wheels[0].radius            = 0.34f;
    cfg.wheels[0].tyre_width        = 0.32f;

    cfg.wheels[0].rest_length       = 0.20f;
    cfg.wheels[0].min_length        = 0.08f;
    cfg.wheels[0].max_length        = 0.25f;

    cfg.wheels[0].stiffness         = k;
    cfg.wheels[0].damping           = c;

    cfg.wheels[0].steerable         = true;
    cfg.wheels[0].driven            = false;

    // ============================================================
    // Front Right
    // ============================================================

    cfg.wheels[1] = cfg.wheels[0];
    cfg.wheels[1].axle_offset.x = +1.05f;

    // ============================================================
    // Rear Left
    // ============================================================

    cfg.wheels[2] = cfg.wheels[0];

    cfg.wheels[2].axle_offset.z = -1.7f;
    cfg.wheels[2].steerable     = false;
    cfg.wheels[2].driven        = true;

    // ============================================================
    // Rear Right
    // ============================================================

    cfg.wheels[3] = cfg.wheels[2];
    cfg.wheels[3].axle_offset.x = +1.05f;

    // ============================================================
    // Drive
    // ============================================================

    cfg.drive.drive_force    = 18000.0f;
    cfg.drive.brake_force    = 30000.0f;

    cfg.drive.boost_force    = 45000.0f;
    cfg.drive.boost_duration = 4.0f;
    cfg.drive.boost_recharge = 0.0f;

    cfg.drive.top_speed      = 45.0f;  // 162 km/h
    cfg.drive.reverse_speed  = 12.0f;

    // ============================================================
    // Steering
    // ============================================================

    cfg.steering.max_steer_angle     = 0.30f;   // ~17°
    cfg.steering.steer_speed         = 6.0f;

    cfg.steering.grip_force          = 120000.0f;
    cfg.steering.slide_grip_force    = 12000.0f;

    cfg.steering.steer_speed_falloff = 0.55f;

    // ============================================================
    // Air control
    // ============================================================

    cfg.air.pitch_accel     = 8.0f;
    cfg.air.roll_accel      = 7.0f;
    cfg.air.yaw_accel       = 6.0f;

    cfg.air.pitch_damp      = 3.5f;
    cfg.air.roll_damp       = 3.5f;
    cfg.air.yaw_damp        = 3.5f;

    cfg.air.max_pitch_rate  = 4.0f;
    cfg.air.max_roll_rate   = 4.0f;
    cfg.air.max_yaw_rate    = 3.0f;

    // ============================================================
    // Jump
    // ============================================================

    cfg.jump.impulse        = 7000.0f;
    cfg.jump.coyote_time    = 0.10f;
    cfg.jump.jump_cooldown  = 0.25f;

    // ============================================================
    // Anti-roll
    // ============================================================

    cfg.anti_roll.stiffness      = 25000.0f;
    cfg.anti_roll.upright_torque = 15000.0f;
    cfg.anti_roll.apply_in_air   = false;

    // ============================================================
    // Grapple
    // ============================================================

    cfg.grapple.max_rope_length = 30.0f;
    cfg.grapple.launch_speed    = 80.0f;
    cfg.grapple.retract_speed   = 5.0f;
    cfg.grapple.hook_offset     = 2.2f;

    return cfg;
}

// ============================================================
//  TUNING CHEAT SHEET
//
//  Problem                          → What to change
//  ─────────────────────────────────────────────────────────
//  Car bounces / SHM, won't settle  → Increase zeta toward 1.0 (try 0.9).
//                                     c_crit = 2*sqrt(k * mass_per_wheel).
//                                     c = zeta * c_crit.
//  Car feels dead, no bounce        → Decrease zeta toward 0.6
//  Car feels floaty / soft          → Increase k (stiffness)
//  Car slides too much in corners   → Increase grip_force
//  Car can't drift at all           → Decrease grip_force OR increase slide_grip_force
//  Steering feels delayed           → Increase steer_speed
//  Steering overshoots              → Decrease steer_speed
//  Air flips too slow               → Increase pitch/roll/yaw accel
//  Air rotation runs away           → Increase pitch/roll/yaw damp
//  Car rolls over on hard turns     → Increase anti_roll.stiffness or upright_torque
//  Jump not high enough             → Increase jump.impulse
//  Jump feels delayed past ledges   → Increase jump.coyote_time
//  Boost too weak / strong          → Adjust boost_force
//  Grapple yanks car too hard       → This is correct! It's a velocity constraint.
//                                     Reduce rope_length for shorter swings.
// ============================================================