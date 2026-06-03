#pragma once
#include "collision.hpp"
#include "physics.hpp"
#include "VkCalcium.hpp"

// ============================================================
//  CONSTANTS & HELPERS
// ============================================================

static constexpr uint32_t MAX_WHEELS = 8; // enough for any vehicle shape

// Small epsilon used throughout to avoid division by zero
static constexpr float VEHICLE_EPS = 1e-6f;


// ============================================================
//  WHEEL GEOMETRY  (cold — set once at construction)
//
//  All positions/directions are in chassis LOCAL space.
//  The physics passes transform them to world space each frame
//  using the chassis RigidBody's transform.
// ============================================================

struct WheelConfig {
    // ---- Geometry ----
    glm::vec3 axle_offset;          // Position of the axle attachment point in local space.
                                    // e.g. front-left wheel might be (-0.9, 0.0, 1.4)

    glm::vec3 suspension_dir;       // Direction the suspension ray is cast, local space.
                                    // Almost always (0, -1, 0) (straight down).
                                    // Non-standard for raked suspensions or offroad vehicles.

    glm::vec3 wheel_forward;        // Which way the wheel rolls when driving straight, local space.
                                    // Almost always (0, 0, 1). Steering rotates this at runtime.

    float     radius;               // Wheel radius in metres
    float     tyre_width;           // Visual only — width of the tyre mesh. Not used in physics.

    // ---- Suspension ----
    float     rest_length;          // Natural length of the spring (unloaded), metres.
                                    // Raycast length = rest_length + radius. If the cast hits
                                    // within this range, the spring is compressed.
    float     min_length;           // Hard minimum compression (bump stop), metres. >= 0.
    float     max_length;           // Hard maximum extension (droop stop), metres. <= rest_length.
    float     stiffness;            // Spring constant k, Newtons/metre.
                                    // Rule of thumb: k ≈ (chassis_mass * |gravity| / wheel_count)
                                    // gives 1-unit compression at rest. Tune upward for stiffer ride.
    float     damping;              // Damper coefficient c, Newton-seconds/metre.
                                    // Critical damping = 2 * sqrt(k * mass_per_wheel).
                                    // Use ~0.3–0.5 of critical for a lively but stable feel.

    // ---- Flags ----
    bool      steerable;            // Does steering input rotate this wheel's forward direction?
    bool      driven;               // Does drive/boost force apply through this wheel?
                                    // (Unused in current force model since boost is direct chassis
                                    //  force, but useful if you later add torque-based drive.)
};


// ============================================================
//  DRIVE CONFIG  (cold)
//
//  Controls ground locomotion and boost.
// ============================================================

struct DriveConfig {
    float drive_force;      // Forward/backward force magnitude, Newtons.
                            // Applied along chassis forward axis while grounded.
    float brake_force;      // Braking force magnitude. Applied opposing current velocity.
    float boost_force;      // Extra force along chassis forward when boosting.
                            // Works in air AND on ground (like RL).
    float boost_duration;   // Max seconds of continuous boost before depleted.
    float boost_recharge;   // Seconds per second of recharge (0 = no recharge, manual pickups only).

    float top_speed;        // Soft speed cap, metres/second. Drive force fades to zero
                            // as speed approaches this. Boost ignores this cap.
    float reverse_speed;    // Soft speed cap for reverse, metres/second.
};


// ============================================================
//  STEERING CONFIG  (cold)
//
//  Controls how the car turns on the ground.
// ============================================================

struct SteeringConfig {
    float max_steer_angle;  // Maximum wheel steer angle, radians. ~0.45 rad (≈25°).
    float steer_speed;      // How fast steer angle moves toward target, radians/second.
    float steer_speed_falloff; // Fraction [0,1] by which steer angle is reduced at top speed.
 
    // ---- Coulomb friction coefficients ----
    //
    // Lateral grip is modelled as Coulomb (dry) friction:
    //   max static friction  = mu_static  * normal_force
    //   kinetic friction     = mu_kinetic * normal_force
    //
    // mu_static  > mu_kinetic always — this difference is the hysteresis that
    // makes breakaway self-sustaining: more force needed to break loose than
    // to maintain a slide. Without it, the tyre would oscillate between
    // grip and slip every frame instead of holding a stable drift.
    //
    // Typical values for a performance tyre on tarmac:
    //   mu_static  ≈ 1.0 – 1.4
    //   mu_kinetic ≈ 0.7 – 1.0
    //
    // For an arcade vehicle: push mu_static higher (1.5–2.0) to allow harder
    // cornering before breakaway. Lower mu_kinetic (0.4–0.6) gives a more
    // dramatic, slidy drift once loose.
    float mu_static;        // Static friction coefficient. Breakaway threshold.
    float mu_kinetic;       // Kinetic friction coefficient. Force while sliding.
                            // Must be < mu_static.
 
    // ---- Powerslide ----
    // Powerslide artificially lowers the effective mu_static to zero,
    // forcing all wheels into kinetic regime immediately.
    // mu_kinetic_slide: the kinetic coefficient while powerslide is held.
    // Lower than normal mu_kinetic for a more dramatic slide.
    float mu_kinetic_slide; // Kinetic friction while powerslide active. ~0.2–0.4.
 
    // ---- Re-grip threshold ----
    float slide_stop_speed; // Lateral speed (m/s) below which a sliding wheel
                            // re-engages static friction. ~0.5–1.0 m/s.
                            // Prevents tyre chattering at near-zero slip.
 
    // ---- Legacy force overrides (optional, default 0 = disabled) ----
    //
    // When non-zero, these bypass the Coulomb model entirely and apply a
    // fixed force budget per wheel regardless of normal load. Useful for
    // rapid prototyping or surfaces where load-independence is desired.
    // Set both to 0 to use the Coulomb model (recommended).
    float grip_force;       // N, lateral force budget while gripping. 0 = use Coulomb.
    float slide_grip_force; // N, lateral force budget while powersliding. 0 = use Coulomb.

    float lat_slop;         // e.g. 0.01f m/s  — dead zone below which no correction is applied
    float baumgarte_lateral; // e.g. 0.8f       — fraction of error corrected per frame
};

// ============================================================
//  AIR CONFIG  (cold)
//
//  Controls the spacecraft-style air rotation.
//  In air, we directly manipulate angular velocity,
//  bypassing inertia tensor entirely for snappy feel.
// ============================================================

struct AirConfig {
    float pitch_accel;  // Angular acceleration around local X (nose up/down), rad/s².
    float roll_accel;   // Angular acceleration around local Z (roll), rad/s².
    float yaw_accel;    // Angular acceleration around local Y (spin), rad/s².

    float pitch_damp;   // Angular damping applied in air on each axis: fraction of
    float roll_damp;    // angular velocity removed per second (0 = no damping,
    float yaw_damp;     // 1 = instant stop). Prevents uncontrolled spinning.

    float max_pitch_rate; // Hard cap on angular velocity per axis, rad/s.
    float max_roll_rate;
    float max_yaw_rate;
};


// ============================================================
//  JUMP CONFIG  (cold)
// ============================================================

struct JumpConfig {
    float impulse;          // Vertical impulse magnitude (along surface normal), Newton-seconds.
    float coyote_time;      // Seconds after leaving the ground during which jump is still allowed.
                            // Prevents the "I pressed jump a frame late" frustration.
    float jump_cooldown;    // Minimum seconds between jumps. Prevents double-tap spam.
};


// ============================================================
//  ANTI-ROLL CONFIG  (cold)
//
//  Anti-roll torque keeps the chassis from flopping sideways.
//  It works by measuring the difference in suspension compression
//  between left/right wheel pairs and applying a corrective torque.
//
//  NOTE: This is NOT the same as a physical anti-roll bar.
//  It's an artificial stabilisation torque — common in arcade vehicles.
// ============================================================

struct AntiRollConfig {
    float stiffness;    // How strongly to correct roll. Too high = twitchy. Too low = floppy.
                        // Start around 0.3–0.6 * suspension stiffness * wheelbase.
    float upright_torque; // Additional torque always pushing the car toward "up = world up".
                          // Applied in air too (or not, if you want full air tumbling).
    bool  apply_in_air;   // Whether upright torque applies while airborne.
};


// ============================================================
//  GRAPPLE CONFIG  (cold)
// ============================================================

struct GrappleConfig {
    float max_rope_length;  // Maximum distance the grapple point can be from the vehicle, metres.
    float launch_speed;     // Speed the hook travels toward the target, metres/second.
                            // (For visual projectile — constraint activates on hit.)
    float retract_speed;    // Speed at which the rope shortens when retracting (optional mechanic).
    float hook_offset;      // Distance from chassis origin where rope attaches, local space forward.
                            // e.g. attach at the nose of the car.
};


// ============================================================
//  VEHICLE CONFIG  (cold — the full vehicle definition)
// ============================================================

struct VehicleConfig {
    uint32_t      wheel_count;
    WheelConfig   wheels[MAX_WHEELS];

    DriveConfig   drive;
    SteeringConfig steering;
    AirConfig     air;
    JumpConfig    jump;
    AntiRollConfig anti_roll;
    GrappleConfig grapple;

    float mass;             // Chassis mass, kg. Should match the RigidBody mass.
};


// ============================================================
//  VEHICLE INPUT  (written by input system, consumed by physics)
//
//  All axes are normalised to [-1,1] or [0,1].
//  This struct is set each frame by the input/AI system and
//  read during the physics step. It must NEVER be written
//  during the physics step to avoid races.
//
//  For AI-controlled vehicles, an AI "driver" writes this
//  same struct — the physics doesn't care who filled it.
// ============================================================

struct VehicleInput {
    float throttle;     // [0, 1]  Forward drive
    float brake;        // [0, 1]  Brake / reverse
    float steer;        // [-1, 1] Left = -1, Right = +1

    bool  boost;        // Boost thruster active
    bool  powerslide;   // Reduce lateral friction (handbrake / drift)
    bool  jump;         // Jump — edge-triggered, consumed once per press

    // Air control axes — only meaningful when airborne
    float air_pitch;    // [-1, 1] Nose down = -1, Nose up = +1
    float air_roll;     // [-1, 1] Roll left = -1, Roll right = +1
    float air_yaw;      // [-1, 1] Yaw left = -1, Yaw right = +1

    // Grapple
    bool        grapple_fire;       // Fire/extend grapple hook this frame
    bool        grapple_release;    // Release grapple this frame
    glm::vec3   grapple_target;     // World-space point to grapple toward
                                    // (set by crosshair raycast / AI targeting)
};

// ============================================================
//  WHEEL CONTACT STATE  (hot — rebuilt every physics step)
// ============================================================

struct WheelContactState {
    bool      has_contact;          // Did the suspension raycast hit something?
 
    // ---- Contact geometry ----
    glm::vec3 contact_point;        // World-space point where the tyre touches the ground.
    glm::vec3 contact_normal;       // World-space surface normal at contact_point.
    float     contact_distance;     // Distance from raycast origin to contact_point.
 
    // ---- Suspension state ----
    float     compression;          // How much the spring is compressed from rest_length.
                                    // Positive = compressed. Zero = at rest. Negative = extended.
    float     compression_velocity; // Time derivative of compression (used for damper term).
                                    // Positive = compressing. Negative = extending.
    float     normal_force;         // Suspension spring force magnitude this frame, Newtons.
                                    // Written by suspension pass, read by steering pass.
                                    // This is the wheel's share of the vehicle's weight —
                                    // the load that determines how much friction is available.
 
    // ---- Computed each frame for the drive/steer passes ----
    glm::vec3 world_axle_pos;       // World-space position of the axle attachment.
    glm::vec3 world_wheel_forward;  // World-space wheel forward (accounting for steer angle).
    glm::vec3 world_contact_vel;    // Velocity of chassis at contact_point (v + ω × r).
                                    // Used by grip and drive passes.
 
    float     ground_friction;      // Friction coefficient of the hit surface material.
                                    // Read from collision material or defaulted to 1.0.
 
    // ---- Tyre friction state (warm — persists across frames) ----
    bool      wheel_sliding;        // Is this wheel currently in kinetic friction regime?
                                    // Set true when static friction limit is exceeded.
                                    // Set false when lateral speed drops near zero.
                                    // Persists across frames to create the static/kinetic
                                    // hysteresis that makes drift self-sustaining.
 
    // ---- Sequential impulse state (persists across SI iterations) ----
    float     lambda_accumulated;   // Total lateral grip impulse applied this frame, Ns.
                                    // Reset to 0 at the start of each steering pass.
                                    // Clamped to friction budget each iteration.
};

// ============================================================
//  GRAPPLE STATE  (warm — persists across frames)
// ============================================================

enum class GrapplePhase : uint8_t {
    INACTIVE,       // Hook not deployed
    LAUNCHING,      // Hook projectile in flight (visual only, constraint not active)
    ATTACHED,       // Hook has hit a surface, constraint is active
    RETRACTING,     // Rope shortening (optional mechanic)
};

struct GrappleState {
    GrapplePhase  phase;
    glm::vec3     anchor_point;     // World-space point the hook is attached to.
    float         rope_length;      // Current max distance of the constraint, metres.
                                    // Initialised to distance at attachment.
                                    // Decreases during RETRACTING phase.
    glm::vec3     hook_position;    // Current world-space position of the hook tip.
                                    // During LAUNCHING: animated along trajectory.
                                    // During ATTACHED: equals anchor_point.
    float         launch_timer;     // Seconds since launch (to detect max range miss).
};

// ============================================================
//  LOCOMOTION STATE  (warm — updated by StateUpdatePass)
// ============================================================

enum class LocoState : uint8_t {
    GROUNDED,   // At least one wheel has contact. Ground force passes active.
    AIRBORNE,   // No wheel contact. Air control pass active.
};


// ============================================================
//  VEHICLE STATE  (hot + warm — updated every physics step)
// ============================================================

struct VehicleState {
    // ---- Locomotion ----
    LocoState loco_state;
    bool      is_sliding;               // Powerslide active and grounded

    uint8_t   grounded_wheel_count;     // How many wheels currently have contact (0..wheel_count)
    float     time_since_grounded;      // Seconds since last grounded frame (for coyote time)
    float     jump_cooldown_remaining;  // Seconds until jump is allowed again

    // ---- Per-wheel contact ----
    WheelContactState wheels[MAX_WHEELS];

    // ---- Steering ----
    float     current_steer_angle;      // Current actual steer angle, radians.
                                        // Interpolated toward target each frame by SteeringPass.

    // ---- Boost ----
    float     boost_remaining;          // Seconds of boost fuel remaining.

    // ---- Grapple ----
    GrappleState grapple;

    // ---- Previous frame compression (for compression_velocity) ----
    float     prev_compression[MAX_WHEELS]; // Needed to finite-difference compression velocity.
};


// ============================================================
//  VEHICLE  (the top-level struct)
// ============================================================

struct Vehicle {
    PhysicsWorldSoA* world;
    RbHandle         chassis;   // The single rigid body this vehicle controls.
                                // All forces are applied here.

    VehicleConfig    config;    // Cold. Set at creation.
    VehicleInput     input;     // Written by input/AI system.
    VehicleState     state;     // Written by physics passes.
};

// ============================================================
//  PHYSICS UPDATE PASSES
//  Call these in order during your fixed-timestep physics update.
//  Each pass reads from Vehicle and writes forces/torques to the
//  chassis rigid body's accumulator via world->hot[chassis.idx].
// ============================================================

// ============================================================
//  INTERNAL HELPERS
// ============================================================

// Retrieve chassis position and orientation from the world.
// 'warm' stores rotation (quaternion) and position.
static inline glm::vec3 chassis_position(const Vehicle& v) {
    return v.world->warm[v.chassis.idx].position;
}
static inline glm::quat chassis_rotation(const Vehicle& v) {
    return v.world->warm[v.chassis.idx].rotation;
}

// Retrieve chassis linear and angular velocity from the world.
// 'hot' stores velocity, angular velocity, force and torque accumulators.
static inline glm::vec3 chassis_velocity(const Vehicle& v) {
    return v.world->hot[v.chassis.idx].velocity;
}
static inline glm::vec3 chassis_angular_velocity(const Vehicle& v) {
    return v.world->hot[v.chassis.idx].angular_velocity;
}

// Apply a force at a world-space point on the chassis.
// This adds to the force accumulator AND computes the torque arm (r × F).
// The physics integrator will consume these accumulators each step.
static inline void apply_force_at_point(Vehicle& v,
                                        const glm::vec3& force,
                                        const glm::vec3& world_point) {
    auto& hot = v.world->hot[v.chassis.idx];
    hot.force += force;
    // Torque = r × F, where r = point - centre of mass
    glm::vec3 r = world_point - chassis_position(v);
    hot.torque += glm::cross(r, force);
}

// Apply a force at the chassis centre of mass (no torque contribution).
static inline void apply_central_force(Vehicle& v, const glm::vec3& force) {
    v.world->hot[v.chassis.idx].force += force;
}

// Apply a torque directly to the chassis (no force contribution).
static inline void apply_torque(Vehicle& v, const glm::vec3& torque) {
    v.world->hot[v.chassis.idx].torque += torque;
}

// Apply a linear impulse directly to the chassis velocity.
// impulse = force * dt, but applied instantaneously (for constraints and jumps).
static inline void apply_linear_impulse(Vehicle& v, const glm::vec3& impulse) {
    // J = m * Δv  =>  Δv = J / m  =>  Δv = J * inv_mass
    float inv_mass = 1.0f / v.world->cold[v.chassis.idx].mass;
    v.world->hot[v.chassis.idx].velocity += impulse * inv_mass;
}

// Apply an angular impulse directly to chassis angular velocity.
// Δω = I⁻¹ * L, where L is angular impulse.
// We use the local inverse inertia tensor and transform to world space.
static inline void apply_angular_impulse(Vehicle& v, const glm::vec3& impulse) {
    // Local inverse inertia tensor (diagonal assumed for simplicity, or full 3x3).
    // Transform to world space: I⁻¹_world = R * I⁻¹_local * Rᵀ
    glm::mat3 R = glm::mat3_cast(chassis_rotation(v));
    glm::mat3 I_inv_local = v.world->warm[v.chassis.idx].local_inv_inertia;
    glm::mat3 I_inv_world = R * I_inv_local * glm::transpose(R);
    v.world->hot[v.chassis.idx].angular_velocity += I_inv_world * impulse;
}

// Transform a local-space direction to world space using the chassis rotation.
static inline glm::vec3 local_to_world_dir(const Vehicle& v, const glm::vec3& local) {
    return chassis_rotation(v) * local;
}

// Transform a local-space position to world space.
static inline glm::vec3 local_to_world_pos(const Vehicle& v, const glm::vec3& local) {
    return chassis_position(v) + chassis_rotation(v) * local;
}

// Velocity of the chassis at a given world-space point (rigid body kinematics).
// v_point = v_cm + ω × r
static inline glm::vec3 velocity_at_point(const Vehicle& v, const glm::vec3& world_point) {
    glm::vec3 r = world_point - chassis_position(v);
    return chassis_velocity(v) + glm::cross(chassis_angular_velocity(v), r);
}


// ============================================================
//  PASS 1: RAYCAST
//
//  For each wheel, cast a ray from the axle position downward
//  (along suspension_dir) a distance of (rest_length + radius).
//  If it hits, the contact point is where the tyre surface touches
//  the ground (hit_distance - radius from the axle).
//
//  Fills WheelContactState for every wheel.
//  Updates grounded_wheel_count.
// ============================================================

void vehicle_raycast_pass(Vehicle& v) {
    v.state.grounded_wheel_count = 0;

    for (uint32_t i = 0; i < v.config.wheel_count; ++i) {
        const WheelConfig&    wc = v.config.wheels[i];
        WheelContactState&    ws = v.state.wheels[i];

        // --- Transform axle offset and suspension direction to world space ---
        ws.world_axle_pos = local_to_world_pos(v, wc.axle_offset);
        glm::vec3 world_susp_dir = local_to_world_dir(v, wc.suspension_dir); // normalised

        // --- Build steered wheel forward direction ---
        // Rotate wheel_forward around the suspension axis by current_steer_angle
        // (only for steerable wheels).
        glm::vec3 world_wheel_fwd = local_to_world_dir(v, wc.wheel_forward);
        if (wc.steerable) {
            glm::quat steer_rot = glm::angleAxis(v.state.current_steer_angle, 
                                                  local_to_world_dir(v, glm::vec3(0,1,0)));
            world_wheel_fwd = steer_rot * world_wheel_fwd;
        }
        ws.world_wheel_forward = world_wheel_fwd;

        // --- Raycast ---
        // Ray origin: axle position.
        // Ray direction: suspension direction (world space).
        // Ray length: rest_length + radius (we subtract radius to get tyre contact, not axle contact).
        float ray_length = wc.rest_length + wc.radius;

        PhysicsRayHit hit;
        bool did_hit = v.world->raycast(ws.world_axle_pos,
                                        world_susp_dir,
                                        ray_length,
                                        hit,
                                        {v.chassis.idx}); // exclude own chassis from hit

        if (did_hit && hit.t <= ray_length) {
            ws.has_contact        = true;
            ws.contact_distance   = hit.t;
            ws.contact_point      = hit.point;
            ws.contact_normal     = hit.normal;
            ws.ground_friction    = 1.0f;

            // Spring compression: how much shorter than rest_length the spring currently is.
            // actual_spring_length = hit_distance - radius (the spring ends at tyre surface)
            float actual_spring_length = hit.t - wc.radius;
            float new_compression = wc.rest_length - actual_spring_length;
            // Clamp to travel limits
            new_compression = glm::clamp(new_compression, 
                                         -(wc.max_length - wc.rest_length),  // max extension
                                          wc.rest_length - wc.min_length);   // max compression

            // Compression velocity = finite difference from previous frame.
            // Positive = spring compressing (contact approaching), negative = extending.
            ws.compression_velocity = (new_compression - v.state.prev_compression[i])
                                       / glm::max(0.0001f, 1.0f); // will be divided by dt in suspension pass
            // NOTE: We store raw delta here; suspension pass divides by dt.
            ws.compression          = new_compression;

            // Contact velocity of chassis at this point (needed by steering/drive passes).
            ws.world_contact_vel = velocity_at_point(v, ws.contact_point);

            ++v.state.grounded_wheel_count;
        } else {
            ws.has_contact = false;
            ws.compression = 0.0f;
            // Don't zero compression_velocity here — suspension pass skips no-contact wheels.
        }
    }
}

// ============================================================
//  PASS 2: SUSPENSION
//
//  For each wheel with contact, apply the spring-damper force
//  along the contact normal (not necessarily world-up — this
//  handles ramps, walls, and arbitrary surfaces correctly).
//
//  F_suspension = (k * compression) - (c * compression_velocity)
//
//  Applied at contact_point (creates torque as well as force,
//  which naturally produces body roll and pitch under load).
// ============================================================

void vehicle_suspension_pass(Vehicle& v, float dt) {
    for (uint32_t i = 0; i < v.config.wheel_count; ++i) {
        const WheelConfig&    wc = v.config.wheels[i];
        WheelContactState&    ws = v.state.wheels[i];
 
        if (!ws.has_contact) {
            // Do NOT reset prev_compression to zero here.
            // If we reset it, the first frame of re-contact computes:
            //   comp_vel = -(current_compression - 0) / dt
            // which is a huge negative spike (compressing fast from zero baseline),
            // injecting energy into the spring on every bounce landing.
            // Instead, decay it gently toward zero so stale state doesn't accumulate
            // across long airborne phases, but re-contact doesn't spike.
            v.state.prev_compression[i] *= 0.9f;
            continue;
        }
 
        // ---- World-space spring axis ----
        //
        // The suspension spring is a physical component of the chassis. It
        // pushes along wc.suspension_dir in local space — typically (0,-1,0),
        // straight down relative to the car body. When the car tilts, this
        // axis tilts with it.
        //
        // The contact normal is the surface's geometry. On a slope, the normal
        // points away from the slope face. The spring doesn't know or care about
        // the slope — it only knows how compressed it is and pushes back along
        // its own axis.
        //
        // We negate suspension_dir because the spring PUSHES the chassis AWAY
        // from the wheel — opposite to the direction the ray was cast.
        // suspension_dir is (0,-1,0) local (pointing toward ground),
        // so -suspension_dir in world space points toward chassis (upward on flat ground).
        glm::vec3 spring_axis = -local_to_world_dir(v, wc.suspension_dir); // toward chassis
 
        // ---- Compression velocity ----
        //
        // The spring connects two endpoints: the axle attachment (moves with chassis)
        // and the contact patch (stationary — it's the ground).
        // Rate of spring length change = velocity of axle along spring axis.
        // We use ws.world_axle_pos to get velocity at the axle, not the contact point.
        //
        // spring_axis points toward chassis (upward on flat ground).
        // dot(v_axle, spring_axis) > 0  → axle moving away from ground → extending → comp_vel < 0
        // dot(v_axle, spring_axis) < 0  → axle moving toward ground    → compressing → comp_vel > 0
        glm::vec3 axle_vel         = velocity_at_point(v, ws.world_axle_pos);
        float     chassis_vel_proj = glm::dot(axle_vel, spring_axis);
        float     comp_vel         = -chassis_vel_proj;
 
        ws.compression_velocity     = comp_vel;
        v.state.prev_compression[i] = ws.compression;
 
        // ---- Spring-damper force ----
        float f_spring = glm::max(0.0f, wc.stiffness * ws.compression);
        float f_damper = wc.damping * comp_vel;
        float f_total  = glm::max(0.0f, f_spring - f_damper);
 
        // Force direction is the spring axis — the chassis orientation's suspension
        // direction, not the surface normal.
        glm::vec3 suspension_force = spring_axis * f_total;
        ws.normal_force = f_total;  // store for friction model in steering pass
        apply_force_at_point(v, suspension_force, ws.contact_point);
    }
}

// ============================================================
//  PASS 3: DRIVE
//
//  Apply forward/reverse drive force and boost.
//
//  Drive force is applied at each driven wheel's contact point
//  (produces realistic pitch-under-acceleration).
//
//  Boost is applied as a central force along chassis forward
//  (no torque arm — boost is a thruster on the centre of mass).
//  This works identically in air and on ground.
//
//  Soft speed cap: drive force fades as speed approaches top_speed.
//  This prevents infinite acceleration without needing drag forces.
// ============================================================
void vehicle_drive_pass(Vehicle& v, float dt)
{
    const DriveConfig& dc = v.config.drive;

    if (v.state.loco_state != LocoState::GROUNDED ||
        v.state.grounded_wheel_count == 0)
    {
        // Air boost still works.
        if (v.input.boost && v.state.boost_remaining > 0.0f)
        {
            glm::vec3 fwd = local_to_world_dir(v, glm::vec3(0,0,1));
            apply_central_force(v, fwd * dc.boost_force);
        }
        return;
    }

    float drive_input = v.input.throttle - v.input.brake;

    // Count driven wheels.
    uint32_t driven_wheels = 0;

    for (uint32_t i = 0; i < v.config.wheel_count; ++i)
    {
        WheelContactState& ws = v.state.wheels[i];

        if (!ws.has_contact)
            continue;

        // Replace with your drivetrain selection logic.
        bool wheel_is_driven = true;

        if (wheel_is_driven)
            ++driven_wheels;
    }

    if (driven_wheels == 0)
        return;

    for (uint32_t i = 0; i < v.config.wheel_count; ++i)
    {
        WheelContactState& ws = v.state.wheels[i];

        if (!ws.has_contact)
            continue;

        // Replace with your drivetrain selection logic.
        bool wheel_is_driven = true;

        if (!wheel_is_driven)
            continue;

        // ------------------------------------------------------------
        // Contact frame
        // ------------------------------------------------------------

        glm::vec3 normal = ws.contact_normal;

        glm::vec3 wheel_fwd = ws.world_wheel_forward;
        wheel_fwd -= normal * glm::dot(wheel_fwd, normal);

        float fwd_len = glm::length(wheel_fwd);

        if (fwd_len < VEHICLE_EPS)
            continue;

        wheel_fwd /= fwd_len;

        // ------------------------------------------------------------
        // Effective mass
        // ------------------------------------------------------------

        glm::vec3 r =
            ws.contact_point -
            chassis_position(v);

        glm::vec3 r_cross_f =
            glm::cross(r, wheel_fwd);

        glm::mat3 R =
            glm::mat3_cast(chassis_rotation(v));

        glm::mat3 I_inv =
            R *
            v.world->warm[v.chassis.idx].local_inv_inertia *
            glm::transpose(R);

        float inv_m_eff =
            v.world->hot[v.chassis.idx].inv_mass +
            glm::dot(r_cross_f,
                     I_inv * r_cross_f);

        if (inv_m_eff < VEHICLE_EPS)
            continue;

        float m_eff = 1.0f / inv_m_eff;

        // ------------------------------------------------------------
        // Current wheel velocity
        // ------------------------------------------------------------

        glm::vec3 v_contact =
            velocity_at_point(v, ws.contact_point);

        float long_speed =
            glm::dot(v_contact, wheel_fwd);

        // ------------------------------------------------------------
        // Target speed
        // ------------------------------------------------------------

        float target_speed = 0.0f;

        if (drive_input > 0.0f)
        {
            target_speed =
                drive_input *
                dc.top_speed;
        }
        else if (drive_input < 0.0f)
        {
            target_speed =
                drive_input *
                dc.reverse_speed;
        }

        float speed_error =
            target_speed -
            long_speed;

        // Impulse required to reach target velocity.
        float lambda =
            speed_error *
            m_eff;

        // ------------------------------------------------------------
        // Engine force limit
        // ------------------------------------------------------------

        float engine_impulse_limit =
            glm::abs(drive_input) *
            dc.drive_force *
            dt;

        engine_impulse_limit /=
            static_cast<float>(driven_wheels);

        lambda =
            glm::clamp(lambda,
                       -engine_impulse_limit,
                        engine_impulse_limit);

        // ------------------------------------------------------------
        // Tire traction limit
        // ------------------------------------------------------------

        float traction_limit =
            ws.normal_force *
            v.config.steering.mu_static *
            ws.ground_friction *
            dt;

        lambda =
            glm::clamp(lambda,
                       -traction_limit,
                        traction_limit);

        // ------------------------------------------------------------
        // Apply impulse
        // ------------------------------------------------------------

        if (glm::abs(lambda) < VEHICLE_EPS)
            continue;

        glm::vec3 impulse =
            wheel_fwd *
            lambda;

        apply_linear_impulse(v, impulse);
        apply_angular_impulse(v,
                              glm::cross(r, impulse));
    }

    // ------------------------------------------------------------
    // Boost
    // ------------------------------------------------------------

    if (v.input.boost &&
        v.state.boost_remaining > 0.0f)
    {
        glm::vec3 chassis_fwd =
            local_to_world_dir(v,
                               glm::vec3(0,0,1));

        apply_central_force(
            v,
            chassis_fwd * dc.boost_force
        );
    }
}

// ============================================================
//  PASS 4: STEERING GRIP
//
//  Two jobs:
//    1) Interpolate current_steer_angle toward target steer angle.
//    2) Apply lateral friction force opposing sideways velocity.
//
//  The lateral friction is the primary cornering mechanism.
//  Rather than a proper tyre slip model, we directly cancel
//  lateral velocity — this produces the Rocket League "snap to
//  direction" feel.
//
//  Powerslide reduces lateral grip to slide_grip_force,
//  letting the car drift while preserving longitudinal speed.
// ============================================================

void vehicle_steering_pass(Vehicle& v, float dt) {
    const SteeringConfig& sc = v.config.steering;
 
    // ---- Steer angle interpolation ----
    float target_steer_angle = v.input.steer * sc.max_steer_angle;
 
    // High-speed steer falloff: reduce max angle at speed.
    float speed = glm::length(chassis_velocity(v));
    float top   = v.config.drive.top_speed;
    float falloff = 1.0f - sc.steer_speed_falloff * glm::clamp(speed / top, 0.0f, 1.0f);
    target_steer_angle *= falloff;
 
    // Move current angle toward target at steer_speed (rad/s).
    float delta = target_steer_angle - v.state.current_steer_angle;
    float max_delta = sc.steer_speed * dt;
    v.state.current_steer_angle += glm::clamp(delta, -max_delta, max_delta);
 
    if (v.state.loco_state != LocoState::GROUNDED || v.state.grounded_wheel_count == 0) return;
 
    //
    // Coulomb (dry) friction has two regimes per wheel:
    //
    //  STATIC  (wheel_sliding == false):
    //    The tyre grips. We attempt to cancel lateral velocity above a slop
    //    threshold via SI, scaled by a Baumgarte factor to prevent oscillation.
    //    The impulse needed is lambda_cancel = -correctable_lat_speed * m_eff * baumgarte.
    //    If |lambda_cancel| <= mu_static * normal_force * dt → apply it fully.
    //    The tyre holds. No sliding.
    //    If |lambda_cancel| >  mu_static * normal_force * dt → tyre breaks loose.
    //    wheel_sliding = true. Apply kinetic impulse NEXT frame (this frame we
    //    already set the flag; the else-branch handles the kinetic path from
    //    the next iteration onward).
    //
    //  KINETIC (wheel_sliding == true):
    //    The tyre slides. We apply a fixed impulse = mu_kinetic * normal_force * dt
    //    opposing the lateral velocity direction. We do NOT try to cancel velocity —
    //    the tyre is sliding and can only provide a constant friction force.
    //    If |lat_speed| < slide_stop_speed → re-engage static. wheel_sliding = false.
    //
    // The hysteresis (mu_static > mu_kinetic) means once sliding starts, the
    // kinetic force alone is insufficient to cancel lateral velocity in one frame,
    // so the wheel stays in kinetic regime naturally — drift is self-sustaining.
    //
    // Powerslide: forces wheel_sliding = true regardless of normal force,
    // and uses mu_kinetic_slide (lower) as the kinetic coefficient.
    //
    // Jitter prevention — two mechanisms work together:
    //
    //  1. SLOP BAND: lateral speeds inside [-lat_slop, +lat_slop] are treated
    //     as zero for the purpose of computing the cancellation impulse. This
    //     gives the solver a dead zone so it stops fighting sub-threshold noise.
    //
    //  2. BAUMGARTE FACTOR: even above the slop band we only correct a fraction
    //     (baumgarte_lateral, 0..1) of the remaining error per frame. Correction
    //     converges geometrically (residual × (1-b) each frame) rather than
    //     slamming to zero, which would invert sign and oscillate under angular
    //     coupling noise from other wheels.
    //
 
    bool  powerslide  = v.input.powerslide && v.state.loco_state == LocoState::GROUNDED;
    v.state.is_sliding = powerslide;
 
    // Reset accumulated impulse for this frame's SI solve.
    for (uint32_t i = 0; i < v.config.wheel_count; ++i)
        v.state.wheels[i].lambda_accumulated = 0.0f;
 
    for (uint32_t i = 0; i < v.config.wheel_count; ++i) {
        WheelContactState& ws = v.state.wheels[i];
        if (!ws.has_contact) {
            ws.wheel_sliding = false; // reset on lift-off
            continue;
        }
 
        // ---- Contact frame ----
        glm::vec3 wheel_fwd = ws.world_wheel_forward;
        glm::vec3 normal    = ws.contact_normal;
        glm::vec3 lateral   = glm::normalize(glm::cross(wheel_fwd, normal));
 
        // ---- Effective mass ----
        glm::vec3 r         = ws.contact_point - chassis_position(v);
        glm::vec3 r_cross_n = glm::cross(r, lateral);
        glm::mat3 R         = glm::mat3_cast(chassis_rotation(v));
        glm::mat3 I_inv     = R * v.world->warm[v.chassis.idx].local_inv_inertia * glm::transpose(R);
        float inv_m_eff     = v.world->hot[v.chassis.idx].inv_mass
                            + glm::dot(r_cross_n, I_inv * r_cross_n);
        float m_eff         = 1.0f / inv_m_eff;
 
        // ---- Current lateral velocity at contact point ----
        // Read live so Gauss-Seidel corrections from earlier wheels are included.
        glm::vec3 v_contact = velocity_at_point(v, ws.contact_point);
        float     lat_speed = glm::dot(v_contact, lateral);
 
        // ---- Friction limits ----
        // Scale by ground_friction so ice/dirt surfaces reduce grip automatically.
        float mu_k   = (powerslide ? sc.mu_kinetic_slide : sc.mu_kinetic)
                     * ws.ground_friction;
        float mu_s   = powerslide ? 0.0f  // powerslide forces kinetic immediately
                                  : sc.mu_static * ws.ground_friction;
 
        float kinetic_impulse_mag = mu_k * ws.normal_force * dt; // Ns, always positive
        float static_impulse_max  = mu_s * ws.normal_force * dt; // Ns, breakaway threshold
 
        // ---- Static / kinetic state machine ----
        //
        // FIX 1: if/else-if instead of if/if.
        //
        // The original code used two separate `if (ws.wheel_sliding)` blocks,
        // meaning a wheel that breaks loose this frame (static → kinetic
        // transition) would execute BOTH branches: the static branch sets
        // wheel_sliding=true and assigns lambda_delta, then the kinetic branch
        // immediately runs again in the same frame and overwrites or
        // double-processes it. Now the kinetic branch only runs for wheels that
        // were ALREADY sliding at the start of this frame, which is the correct
        // semantics. Newly broken wheels get kinetic treatment next frame.
        //
        float lambda_delta = 0.0f;
 
        if (!ws.wheel_sliding) {
            // --- Static regime: attempt partial velocity correction ---
            //
            // FIX 2a (slop band): ignore lateral speeds below lat_slop.
            // Any residual inside the band is left alone — it is too small to
            // matter visually and fighting it causes micro-oscillation.
            float correctable = lat_speed
                              - glm::clamp(lat_speed, -sc.lat_slop, sc.lat_slop);
 
            // FIX 2b (Baumgarte): only correct a fraction of the remaining
            // error. Converges in ~log(epsilon)/log(1-b) frames without
            // overshoot, even when angular coupling from other wheels adds
            // noise between iterations.
            float lambda_cancel = -correctable * m_eff * sc.baumgarte_lateral;
 
            if (glm::abs(lambda_cancel) <= static_impulse_max) {
                // Within static limit — tyre grips.
                lambda_delta = lambda_cancel;
            } else {
                // Exceeds static limit — tyre breaks loose into kinetic.
                // Apply kinetic impulse this frame; full kinetic path takes
                // over next frame via the else-branch.
                ws.wheel_sliding = true;
                lambda_delta = -glm::sign(lat_speed) * kinetic_impulse_mag;
            }
        } else {
            // --- Kinetic regime: fixed force opposing lateral velocity ---
            if (glm::abs(lat_speed) < sc.slide_stop_speed) {
                // Nearly stopped laterally — re-engage static friction.
                // The residual is small (< slide_stop_speed * m_eff) so it is
                // guaranteed to be within the static budget provided
                // slide_stop_speed * m_eff_max < static_impulse_max (assert this
                // in your config validation).
                ws.wheel_sliding = false;
                lambda_delta = -lat_speed * m_eff;
            } else {
                // Still sliding — constant kinetic friction opposing slide direction.
                lambda_delta = -glm::sign(lat_speed) * kinetic_impulse_mag;
            }
        }
 
        // ---- Accumulated impulse clamping ----
        //
        // FIX 3: single clamp keyed on the current sliding state.
        //
        // The original code applied the kinetic ceiling unconditionally first,
        // then overwrote it with the static ceiling for non-sliding wheels.
        // Because mu_static >= mu_kinetic the first clamp was always the tighter
        // (wrong) one for static wheels; the overwrite then loosened it back.
        // The first clamp was therefore dead code for static wheels and
        // misleadingly suggested a tighter constraint was enforced.
        // One clamp with the correct ceiling avoids the confusion entirely.
        //
        float ceiling  = ws.wheel_sliding ? kinetic_impulse_mag : static_impulse_max;
        float lambda_new   = glm::clamp(ws.lambda_accumulated + lambda_delta,
                                        -ceiling, ceiling);
        float lambda_apply = lambda_new - ws.lambda_accumulated;
        ws.lambda_accumulated = lambda_new;
 
        if (glm::abs(lambda_apply) < VEHICLE_EPS) continue;
 
        // ---- Apply impulse ----
        glm::vec3 impulse = lateral * lambda_apply;
        apply_linear_impulse(v, impulse);
        apply_angular_impulse(v, glm::cross(r, impulse));
    }
}

// ============================================================
//  PASS 5: AIR CONTROL
//
//  When airborne, the player has direct angular velocity control.
//  We do NOT apply torques through the inertia tensor here —
//  instead we directly add to angular_velocity. This is the
//  "spacecraft controller" approach that gives Rocket League its
//  snappy air feel.
//
//  We still apply per-axis damping to prevent runaway spinning.
// ============================================================

void vehicle_air_control_pass(Vehicle& v, float dt) {
    if (v.state.loco_state != LocoState::AIRBORNE) return;

    const AirConfig& ac = v.config.air;
    auto& hot = v.world->hot[v.chassis.idx];

    // ---- Desired angular acceleration in LOCAL space ----
    // Input axes map to local chassis axes:
    //   pitch: rotate around local X (right axis)
    //   roll:  rotate around local Z (forward axis)
    //   yaw:   rotate around local Y (up axis)
    glm::vec3 local_pitch = glm::vec3(1, 0, 0);
    glm::vec3 local_yaw   = glm::vec3(0, 1, 0);
    glm::vec3 local_roll  = glm::vec3(0, 0, 1);

    // Transform axes to world space
    glm::quat rot = chassis_rotation(v);
    glm::vec3 world_pitch = rot * local_pitch;
    glm::vec3 world_yaw   = rot * local_yaw;
    glm::vec3 world_roll  = rot * local_roll;

    // Angular velocity delta from input
    glm::vec3 ang_vel_delta =
          world_pitch * (v.input.air_pitch * ac.pitch_accel * dt)
        + world_yaw   * (v.input.air_yaw   * ac.yaw_accel   * dt)
        + world_roll  * (v.input.air_roll  * ac.roll_accel  * dt);

    hot.angular_velocity += ang_vel_delta;

    // ---- Per-axis damping ----
    // Decompose current angular velocity into local axes and damp each independently.
    // This lets pitch damp differently from yaw, giving more artistic control.
    glm::vec3 ω = hot.angular_velocity;

    float pitch_rate = glm::dot(ω, world_pitch);
    float yaw_rate   = glm::dot(ω, world_yaw);
    float roll_rate  = glm::dot(ω, world_roll);

    // Damp each axis: new_rate = rate * (1 - damp * dt)
    float new_pitch = pitch_rate * (1.0f - glm::clamp(ac.pitch_damp * dt, 0.0f, 1.0f));
    float new_yaw   = yaw_rate   * (1.0f - glm::clamp(ac.yaw_damp   * dt, 0.0f, 1.0f));
    float new_roll  = roll_rate  * (1.0f - glm::clamp(ac.roll_damp  * dt, 0.0f, 1.0f));

    // Clamp to max rates
    new_pitch = glm::clamp(new_pitch, -ac.max_pitch_rate, ac.max_pitch_rate);
    new_yaw   = glm::clamp(new_yaw,   -ac.max_yaw_rate,   ac.max_yaw_rate);
    new_roll  = glm::clamp(new_roll,  -ac.max_roll_rate,  ac.max_roll_rate);

    // Reconstruct angular velocity from clamped per-axis rates
    hot.angular_velocity = world_pitch * new_pitch
                         + world_yaw   * new_yaw
                         + world_roll  * new_roll;
}

// ============================================================
//  PASS 6: JUMP
//
//  Apply an instantaneous impulse along the average contact normal.
//  Using contact normal (not world up) means jumping off a ramp
//  launches the car perpendicular to the ramp surface — feels correct.
//
//  Coyote time: allow jump for a brief window after leaving ground.
//  This is edge-triggered: input.jump is treated as a one-shot.
// ============================================================

void vehicle_jump_pass(Vehicle& v) {
    if (!v.input.jump) return;
    if (v.state.jump_cooldown_remaining > 0.0f) return;

    const JumpConfig& jc = v.config.jump;

    // Allow jump if grounded OR within coyote time window
    bool can_jump = (v.state.loco_state == LocoState::GROUNDED)
                 || (v.state.time_since_grounded <= jc.coyote_time);
    if (!can_jump) return;

    // Average contact normal across all grounded wheels.
    // For flat ground this is world-up. For a ramp it tilts with the ramp.
    glm::vec3 avg_normal = glm::vec3(0.0f);
    uint32_t contact_count = 0;
    for (uint32_t i = 0; i < v.config.wheel_count; ++i) {
        if (v.state.wheels[i].has_contact) {
            avg_normal += v.state.wheels[i].contact_normal;
            ++contact_count;
        }
    }

    if (contact_count == 0 && v.state.time_since_grounded > jc.coyote_time) return;

    if (contact_count > 0) {
        avg_normal = glm::normalize(avg_normal);
    } else {
        // Coyote jump with no current contact — use chassis up
        avg_normal = local_to_world_dir(v, glm::vec3(0, 1, 0));
    }

    // Apply impulse = magnitude * normal direction
    apply_linear_impulse(v, avg_normal * jc.impulse);

    // Reset cooldown. Consume the input.
    v.state.jump_cooldown_remaining = jc.jump_cooldown;
    v.input.jump = false; // edge-consume: prevents re-triggering on hold
}


// ============================================================
//  PASS 7: ANTI-ROLL
//
//  Two components:
//
//  A) Anti-roll bar torque:
//     Compares compression between left/right wheel pairs.
//     If the left wheels are more compressed, the car is rolling right,
//     so we apply a torque pushing it back left.
//     This requires knowing which wheels are "left" and which are "right".
//     We determine this by projecting axle_offset onto the chassis right axis.
//
//  B) Upright torque:
//     A torque that always tries to align chassis local-up with world-up.
//     Proportional to the cross product of the two (which gives the axis
//     and magnitude of the misalignment). This prevents the car from
//     rolling over on steep surfaces or after landing at an angle.
// ============================================================

void vehicle_anti_roll_pass(Vehicle& v, float dt) {
    const AntiRollConfig& arc = v.config.anti_roll;

    // ---- A) Anti-roll bar torque ----
    // For each pair of wheels (assume even indices = left, odd = right for now —
    // or determine by sign of axle_offset.x in local space).
    // More robust: bucket wheels by their local X sign each frame.

    float left_compression  = 0.0f;
    float right_compression = 0.0f;
    uint32_t left_count = 0, right_count = 0;

    for (uint32_t i = 0; i < v.config.wheel_count; ++i) {
        // Determine left/right by the X component of axle_offset in local space.
        // Negative local X = left side, positive = right side.
        float local_x = v.config.wheels[i].axle_offset.x;
        if (local_x < 0.0f) {
            left_compression  += v.state.wheels[i].compression;
            ++left_count;
        } else {
            right_compression += v.state.wheels[i].compression;
            ++right_count;
        }
    }

    if (left_count > 0)  left_compression  /= (float)left_count;
    if (right_count > 0) right_compression /= (float)right_count;

    // Compression difference: positive = left more compressed = rolling right.
    float compression_diff = left_compression - right_compression;

    // Anti-roll torque along chassis forward axis (Z) to counter the roll.
    glm::vec3 world_forward = local_to_world_dir(v, glm::vec3(0, 0, 1));
    glm::vec3 anti_roll_torque = world_forward * (compression_diff * arc.stiffness);
    apply_torque(v, anti_roll_torque);

    // ---- B) Upright torque ----
    if (!arc.apply_in_air && v.state.loco_state == LocoState::AIRBORNE) return;

    glm::vec3 world_up     = glm::vec3(0, 1, 0);
    glm::vec3 chassis_up   = local_to_world_dir(v, glm::vec3(0, 1, 0));

    // Cross product of chassis_up and world_up gives the rotation axis and sin(angle).
    // When chassis is upright, this is zero. When tilted, it points in the direction
    // we need to rotate to become upright, with magnitude proportional to the tilt.
    glm::vec3 correction_axis = glm::cross(chassis_up, world_up);

    // Torque = axis * stiffness (proportional controller).
    // Adding angular velocity damping prevents oscillation.
    glm::vec3 upright_torque = correction_axis * arc.upright_torque
                             - chassis_angular_velocity(v) * (arc.stiffness * 0.1f);
    apply_torque(v, upright_torque);
}


// ============================================================
//  PASS 8: GRAPPLE
//
//  Distance constraint: rope_length is the maximum allowed distance
//  from the chassis to anchor_point. Constraint is one-sided (rope):
//  only activates when current_distance > rope_length.
//
//  Resolution: Baumgarte velocity correction.
//    1. Compute constraint violation (penetration depth along constraint axis).
//    2. Compute relative velocity along constraint axis.
//    3. Compute impulse to resolve velocity violation.
//    4. Apply small position correction (Baumgarte) to prevent drift.
//
//  This preserves tangential velocity (the swing arc), only removing
//  the component that would extend the rope further.
// ============================================================

void vehicle_grapple_pass(Vehicle& v, float dt) {
    const GrappleConfig& gc = v.config.grapple;
    GrappleState& gs = v.state.grapple;

    // ---- Handle fire/release ----
    if (v.input.grapple_fire && gs.phase == GrapplePhase::INACTIVE) {
        gs.phase         = GrapplePhase::LAUNCHING;
        gs.hook_position = local_to_world_pos(v, glm::vec3(0, 0, gc.hook_offset));
        gs.anchor_point  = v.input.grapple_target;
        gs.launch_timer  = 0.0f;
        // For now: instant attachment (no projectile travel simulation).
        // Replace with a swept hook position update if you want visual travel.
        float dist = glm::distance(gs.hook_position, gs.anchor_point);
        if (dist <= gc.max_rope_length) {
            gs.phase       = GrapplePhase::ATTACHED;
            gs.rope_length = dist; // Rope starts at exact distance (taut from fire).
        } else {
            gs.phase = GrapplePhase::INACTIVE; // Target out of range.
        }
    }

    if (v.input.grapple_release) {
        gs.phase = GrapplePhase::INACTIVE;
    }

    if (gs.phase != GrapplePhase::ATTACHED) return;

    // ---- Attachment point on chassis ----
    glm::vec3 attach_point = local_to_world_pos(v, glm::vec3(0, 0, gc.hook_offset));

    // ---- Constraint evaluation ----
    glm::vec3 delta = attach_point - gs.anchor_point;
    float current_dist = glm::length(delta);

    // Rope is only taut when stretched beyond rope_length.
    if (current_dist <= gs.rope_length + VEHICLE_EPS) return;

    glm::vec3 constraint_dir = delta / current_dist; // Unit vector from anchor to chassis.

    // ---- Velocity along constraint axis ----
    // Velocity at attachment point (accounting for rotation of chassis).
    glm::vec3 vel_at_attach = velocity_at_point(v, attach_point);
    float vel_along_constraint = glm::dot(vel_at_attach, constraint_dir);

    // Only resolve if moving away from anchor (rope pulling taut).
    if (vel_along_constraint > 0.0f) {
        // ---- Impulse computation ----
        // For a point mass: J = -vel_along / (1/m + (r × n)ᵀ I⁻¹ (r × n))
        // This is the standard rigid body impulse formula for a constraint.
        glm::vec3 r = attach_point - chassis_position(v);
        glm::vec3 r_cross_n = glm::cross(r, constraint_dir);

        glm::mat3 R = glm::mat3_cast(chassis_rotation(v));
        glm::mat3 I_inv = R * v.world->warm[v.chassis.idx].local_inv_inertia * glm::transpose(R);

        float inv_mass     = 1.0f / v.world->cold[v.chassis.idx].mass;
        float denominator  = inv_mass + glm::dot(r_cross_n, I_inv * r_cross_n);

        float impulse_mag  = -vel_along_constraint / denominator;
        // Clamp: rope can only pull (negative = toward anchor), never push.
        impulse_mag = glm::min(impulse_mag, 0.0f);

        glm::vec3 impulse = constraint_dir * impulse_mag;
        apply_linear_impulse(v, impulse);
        apply_angular_impulse(v, glm::cross(r, impulse));
    }

    // ---- Baumgarte position correction ----
    // Small positional "nudge" to prevent constraint drift accumulating over frames.
    // Without this, floating point errors let the rope gradually lengthen.
    const float BAUMGARTE_FACTOR = 0.1f; // fraction of violation corrected per frame (tune: 0.05–0.2)
    float violation = current_dist - gs.rope_length;
    glm::vec3 correction_impulse = -constraint_dir * (violation * BAUMGARTE_FACTOR / dt);
    // Apply as a velocity correction (treat as impulse / dt effectively)
    apply_linear_impulse(v, correction_impulse * (1.0f / v.world->cold[v.chassis.idx].mass)
                                                * v.config.mass); // scale back to force units
    // Simpler alternative: directly correct position (less physically correct but stable):
    // v.world->warm[v.chassis.idx].position -= constraint_dir * violation * BAUMGARTE_FACTOR;
}


// ============================================================
//  PASS 9: STATE UPDATE
//
//  Update all the derived/timer state that other passes read
//  on the NEXT frame. Must run last.
// ============================================================

void vehicle_state_update_pass(Vehicle& v, float dt) {
    // ---- Locomotion state ----
    LocoState new_state = (v.state.grounded_wheel_count > 0)
                          ? LocoState::GROUNDED
                          : LocoState::AIRBORNE;

    if (new_state == LocoState::AIRBORNE) {
        v.state.time_since_grounded += dt;
    } else {
        v.state.time_since_grounded = 0.0f;
    }
    v.state.loco_state = new_state;

    // ---- Jump cooldown ----
    if (v.state.jump_cooldown_remaining > 0.0f) {
        v.state.jump_cooldown_remaining -= dt;
        if (v.state.jump_cooldown_remaining < 0.0f)
            v.state.jump_cooldown_remaining = 0.0f;
    }

    // ---- Boost fuel ----
    if (v.input.boost && v.state.boost_remaining > 0.0f) {
        v.state.boost_remaining -= dt;
        if (v.state.boost_remaining < 0.0f)
            v.state.boost_remaining = 0.0f;
    }

    // Recharge (if DriveConfig has a recharge rate)
    const DriveConfig& dc = v.config.drive;
    if (!v.input.boost && dc.boost_recharge > 0.0f) {
        v.state.boost_remaining = glm::min(v.state.boost_remaining + dc.boost_recharge * dt,
                                            dc.boost_duration);
    }
}


// ============================================================
//  FULL UPDATE  (call once per fixed physics timestep)
// ============================================================

void vehicle_update(Vehicle& v, float dt) {
    vehicle_raycast_pass(v);
    vehicle_suspension_pass(v, dt);
    vehicle_drive_pass(v, dt);
    vehicle_steering_pass(v, dt);
    vehicle_air_control_pass(v, dt);
    vehicle_jump_pass(v);
    vehicle_anti_roll_pass(v, dt);
    vehicle_grapple_pass(v, dt);
    vehicle_state_update_pass(v, dt);
}

inline void poll_vehicle_input(Engine& engine,
                               VehicleInput& input)  // from crosshair raycast
{
    // ---- Throttle / Brake ----
    // Held keys → continuous [0,1] values.
    input.throttle = (engine.isKeyPressedDown(GLFW_KEY_W) ||
                      engine.isKeyPressedDown(GLFW_KEY_UP))    ? 1.0f : 0.0f;
 
    input.brake    = (engine.isKeyPressedDown(GLFW_KEY_S) ||
                      engine.isKeyPressedDown(GLFW_KEY_DOWN))  ? 1.0f : 0.0f;
 
    // ---- Steer ----
    // Left = -1, Right = +1. Both held = 0 (cancel out).
    float steer_left  = (engine.isKeyPressedDown(GLFW_KEY_A) ||
                         engine.isKeyPressedDown(GLFW_KEY_LEFT))  ? 1.0f : 0.0f;
    float steer_right = (engine.isKeyPressedDown(GLFW_KEY_D) ||
                         engine.isKeyPressedDown(GLFW_KEY_RIGHT)) ? 1.0f : 0.0f;
    input.steer = steer_right - steer_left; // [-1, 1]
 
    // ---- Boost ----
    input.boost = engine.isKeyPressedDown(GLFW_KEY_LEFT_SHIFT);
 
    // ---- Powerslide ----
    input.powerslide = engine.isKeyPressedDown(GLFW_KEY_LEFT_CONTROL);
 
    // ---- Jump (edge-triggered) ----
    // We only want a single true on the frame the key transitions low→high.
    bool jump_key_now  = engine.isKeyPressed(GLFW_KEY_SPACE);
    input.jump         = jump_key_now;
    // Note: vehicle_jump_pass consumes input.jump (sets it false after firing),
    // so if the player holds space, we only get one jump per press. Correct.
 
    // ---- Air control ----
    // W/S → pitch. A/D → yaw. Q/E → roll.
    // These are [-1,1] axes built the same way as steer.
    float pitch_up   = engine.isKeyPressedDown(GLFW_KEY_W) ||
                       engine.isKeyPressedDown(GLFW_KEY_UP)    ? 1.0f : 0.0f;
    float pitch_down = engine.isKeyPressedDown(GLFW_KEY_S) ||
                       engine.isKeyPressedDown(GLFW_KEY_DOWN)  ? 1.0f : 0.0f;
    input.air_pitch  = pitch_up - pitch_down; // +1 = nose up, -1 = nose down
 
    float yaw_left   = engine.isKeyPressedDown(GLFW_KEY_A) ||
                       engine.isKeyPressedDown(GLFW_KEY_LEFT)  ? 1.0f : 0.0f;
    float yaw_right  = engine.isKeyPressedDown(GLFW_KEY_D) ||
                       engine.isKeyPressedDown(GLFW_KEY_RIGHT) ? 1.0f : 0.0f;
    input.air_yaw    = yaw_right - yaw_left; // +1 = yaw right, -1 = yaw left
 
    float roll_left  = engine.isKeyPressedDown(GLFW_KEY_Q) ? 1.0f : 0.0f;
    float roll_right = engine.isKeyPressedDown(GLFW_KEY_E) ? 1.0f : 0.0f;
    input.air_roll   = roll_right - roll_left; // +1 = roll right, -1 = roll left
 
    // ---- Grapple (edge-triggered fire, held release) ----
    //bool grapple_key_now    = engine.isKeyPressed(GLFW_KEY_G);
    //input.grapple_fire      = grapple_key_now;
 //
    //input.grapple_release   = engine.isKeyPressedDown(GLFW_KEY_H);
    //input.grapple_target    = grapple_target;
}