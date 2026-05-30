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
    cfg.mass        = 800.0f;
    cfg.wheel_count = 4;

    // ---- Suspension tuning reference ----
    //
    // At rest, spring compression = (mass * g) / (k * wheel_count)
    //   = (800 * 9.81) / (k * 4)
    // For 0.15m compression at rest → k = (800 * 9.81) / (4 * 0.15) ≈ 13080 N/m
    //
    // Critical damping: c_crit = 2 * sqrt(k * mass_per_wheel)
    //                           = 2 * sqrt(13080 * 200) ≈ 3232 Ns/m
    //
    // Damping ratio ζ = c / c_crit:
    //   ζ < 1.0 → underdamped  (bouncy, oscillates before settling)
    //   ζ = 1.0 → critically damped (settles fastest with no overshoot)
    //   ζ > 1.0 → overdamped  (sluggish, creeps to rest)
    //
    // For an arcade vehicle: target ζ ≈ 0.8–1.0.
    // Too low (old default 0.4) → perpetual bouncing / SHM.
    // The separate spring/damper clamping in the suspension pass
    // means damping now actually acts on the upward pass, so this
    // value is effective rather than silenced mid-bounce.
    const float k      = 13080.0f;  // N/m
    const float c_crit = 2.0f * glm::sqrt(k * 200.0f); // ≈ 3232 Ns/m
    const float zeta   = -1.9f;     // damping ratio — tune between 0.7 (bouncy) and 1.0 (dead stop)
    const float c      = zeta * c_crit; // ≈ 2747 Ns/m

    // ---- Wheel layout (local space) ----
    //  Z+ = forward, X+ = right, Y+ = up
    //  Axle offsets place wheels at corners of a ~4m x 1.8m footprint.

    // Front-left
    cfg.wheels[0].axle_offset       = glm::vec3(-0.9f, 0.0f,  1.4f);
    cfg.wheels[0].suspension_dir    = glm::vec3(0, -1, 0);
    cfg.wheels[0].wheel_forward     = glm::vec3(0,  0, 1);
    cfg.wheels[0].radius            = 0.35f;
    cfg.wheels[0].tyre_width        = 0.22f;
    cfg.wheels[0].rest_length       = 0.5f;
    cfg.wheels[0].min_length        = 0.1f;    // Bump stop at 10cm — prevents wheel clipping chassis
    cfg.wheels[0].max_length        = 0.55f;   // 5cm droop beyond rest
    cfg.wheels[0].stiffness         = k;
    cfg.wheels[0].damping           = c;
    cfg.wheels[0].steerable         = true;
    cfg.wheels[0].driven            = false;   // AWD: set true for all; FWD: front only; RWD: rear only

    // Front-right
    cfg.wheels[1]                   = cfg.wheels[0]; // Copy, then adjust position
    cfg.wheels[1].axle_offset.x     = +0.9f;

    // Rear-left
    cfg.wheels[2].axle_offset       = glm::vec3(-0.9f, 0.0f, -1.4f);
    cfg.wheels[2].suspension_dir    = glm::vec3(0, -1, 0);
    cfg.wheels[2].wheel_forward     = glm::vec3(0,  0, 1);
    cfg.wheels[2].radius            = 0.35f;
    cfg.wheels[2].tyre_width        = 0.22f;
    cfg.wheels[2].rest_length       = 0.5f;
    cfg.wheels[2].min_length        = 0.1f;
    cfg.wheels[2].max_length        = 0.55f;
    cfg.wheels[2].stiffness         = k;
    cfg.wheels[2].damping           = c;
    cfg.wheels[2].steerable         = false;
    cfg.wheels[2].driven            = true;    // Rear-wheel drive by default

    // Rear-right
    cfg.wheels[3]                   = cfg.wheels[2];
    cfg.wheels[3].axle_offset.x     = +0.9f;

    // ---- Drive ----
    cfg.drive.drive_force    = 12000.0f;  // N. At 800kg, gives ~15 m/s² peak acceleration.
                                          // Tune: higher = snappier acceleration.
    cfg.drive.brake_force    = 20000.0f;  // N. Braking should be ~1.5–2x drive force.
    cfg.drive.boost_force    = 30000.0f;  // N. Powerful — about 2.5x drive force.
    cfg.drive.boost_duration = 5.0f;      // seconds of continuous boost per tank.
    cfg.drive.boost_recharge = 0.0f;      // No auto-recharge — pickup based like RL.
    cfg.drive.top_speed      = 23.0f;     // m/s ≈ 83 km/h. RL is about 23 m/s base.
    cfg.drive.reverse_speed  = 9.0f;      // m/s reverse cap.

    // ---- Steering ----
    cfg.steering.max_steer_angle    = 0.45f;  // radians ≈ 26°. Higher = tighter turns.
    cfg.steering.steer_speed        = 4.0f;   // rad/s. High = snappy, Low = sluggish.
    cfg.steering.grip_force         = 60000.0f; // N. Very high = locked to direction (RL feel).
                                                 // Lower for more slidey feel.
    cfg.steering.slide_grip_force   = 4000.0f;  // N during powerslide. ~7% of grip.
    cfg.steering.steer_speed_falloff = 0.35f;   // 35% steer angle reduction at top speed.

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