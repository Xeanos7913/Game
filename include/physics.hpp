#pragma once

#include "component.hpp"
#include "collision.hpp"
#include "VkCalcium.hpp"
#include "Thread.hpp"
#include <glm/glm.hpp>
#include <vector>
#include <variant>
#include <unordered_map>

struct InertiaTensorBuilder {

    struct CovarianceIntegrals {
        float xx = 0, yy = 0, zz = 0;
        float xy = 0, yz = 0, xz = 0;
    };

    static void accumulateTet(
        const glm::vec3& a,
        const glm::vec3& b,
        const glm::vec3& c,
        CovarianceIntegrals& cov,
        float& totalVolume)
    {
        float signedVol = glm::dot(a, glm::cross(b, c)) / 6.0f;
        totalVolume += signedVol;

        auto diagContrib = [&](float ai, float bi, float ci) -> float {
            return signedVol / 10.0f *
                (ai*ai + bi*bi + ci*ci + ai*bi + ai*ci + bi*ci);
        };

        auto offContrib = [&](float ai, float aj,
                               float bi, float bj,
                               float ci, float cj) -> float {
            return signedVol / 20.0f *
                (2*ai*aj + 2*bi*bj + 2*ci*cj
                 + ai*bj + aj*bi
                 + ai*cj + aj*ci
                 + bi*cj + bj*ci);
        };

        cov.xx += diagContrib(a.x, b.x, c.x);
        cov.yy += diagContrib(a.y, b.y, c.y);
        cov.zz += diagContrib(a.z, b.z, c.z);
        cov.xy += offContrib(a.x, a.y, b.x, b.y, c.x, c.y);
        cov.yz += offContrib(a.y, a.z, b.y, b.z, c.y, c.z);
        cov.xz += offContrib(a.x, a.z, b.x, b.z, c.x, c.z);
    }

    static glm::vec3 computeCentreOfMass(const Polytope* collider) {
        int vertCount       = collider->num_points;
        const float* pts    = collider->points;
        glm::vec3 weightedSum(0.0f);
        float totalVol = 0.0f;

        for (int i = 0; i < vertCount; i += 3) {
            glm::vec3 a(pts[i*3+0],     pts[i*3+1],     pts[i*3+2]);
            glm::vec3 b(pts[(i+1)*3+0], pts[(i+1)*3+1], pts[(i+1)*3+2]);
            glm::vec3 c(pts[(i+2)*3+0], pts[(i+2)*3+1], pts[(i+2)*3+2]);

            float sv = glm::dot(a, glm::cross(b, c)) / 6.0f;
            weightedSum += sv * (a + b + c) / 4.0f;
            totalVol    += sv;
        }
        return (totalVol != 0.0f) ? weightedSum / totalVol : glm::vec3(0.0f);
    }

    static glm::mat3 parallelAxisCorrection(
        const glm::mat3& I, float mass, const glm::vec3& d)
    {
        float dSq = glm::dot(d, d);
        glm::mat3 outerD = glm::outerProduct(d, d);
        return I - mass * (dSq * glm::mat3(1.0f) - outerD);
    }

    static glm::mat3 compute(const Polytope* collider, float totalMass) {
        int vertCount       = collider->num_points;
        const float* pts    = collider->points;

        CovarianceIntegrals cov;
        float totalVolume = 0.0f;

        for (int i = 0; i < vertCount; i += 3) {
            glm::vec3 a(pts[i*3+0],     pts[i*3+1],     pts[i*3+2]);
            glm::vec3 b(pts[(i+1)*3+0], pts[(i+1)*3+1], pts[(i+1)*3+2]);
            glm::vec3 c(pts[(i+2)*3+0], pts[(i+2)*3+1], pts[(i+2)*3+2]);
            accumulateTet(a, b, c, cov, totalVolume);
        }

        float density = (totalVolume != 0.0f) ? totalMass / totalVolume : 1.0f;

        glm::mat3 I(0.0f);
        I[0][0] = density * (cov.yy + cov.zz);
        I[1][1] = density * (cov.xx + cov.zz);
        I[2][2] = density * (cov.xx + cov.yy);
        I[0][1] = I[1][0] = -density * cov.xy;
        I[1][2] = I[2][1] = -density * cov.yz;
        I[0][2] = I[2][0] = -density * cov.xz;

        glm::vec3 com = computeCentreOfMass(collider);
        if (glm::length(com) > 1e-6f)
            I = parallelAxisCorrection(I, totalMass, com);

        return I;
    }
};

const glm::vec3 GRAVITY = glm::vec3(0.0f, 9.8f, 0.0f);
//  Handle type 
// Physics only knows about RbHandle. The game layer maps Entity→RbHandle.
// This is just an index. No pointer, no virtual dispatch.
struct RbHandle { uint32_t idx; };
static constexpr RbHandle INVALID_RB = { UINT32_MAX };

//  Hot data: touched every iteration of the solver 
// These are the fields that resolveCollision and ode() read/write in hot loops.
// Keeping them in separate arrays means a N-iteration solver only streams
// through the fields it actually uses — not padding or cold data.
struct RbHot {
    // Linear
    glm::vec3 velocity;
    float     inv_mass;           // precomputed; 0 for static

    // Angular
    glm::vec3 angular_velocity;
    float     _pad0;              // keep 16-byte alignment

    // Accumulated this frame (zeroed after ode())
    glm::vec3 force;
    float     _pad1;

    glm::vec3 torque;
    float     _pad2;

    // Split-impulse pseudo-velocities
    glm::vec3 pseudo_velocity;
    float     _pad3;

    glm::vec3 pseudo_angular_velocity;
    float     _pad4;
};
// Each RbHot is 80 bytes. A cache line (64B) holds ~0.8 of one, so two
// cache lines per body in the hot loop — unavoidable given the field count.
// But critically, we never load mass/tag/collider geometry just to update velocity.

//  Warm data: read during constraint setup, not per-iteration 
struct RbWarm {
    glm::quat rotation;           // needed to rotate inertia tensor to world space
    glm::vec3 position;
    float     _pad;

    glm::mat3 local_inv_inertia;  // precomputed inverse, body space
    // World-space inverse inertia is computed on demand:
    //   R * local_inv_inertia * R^T
};

//  Cold data: set once, almost never read during simulation 
struct RbCold {
    float       mass;
    bool        is_static;
    std::string tag;
    // Geometry handle (index into a separate geometry store, not a pointer)
    uint32_t    collider_idx;
};

// Material data: read 
struct RbMaterial {
    float friction = 0.5f;
    float restitution = 0.0f;
};

// 
// Jacobian row: 6 components per body (3 linear + 3 angular).
// One row = one scalar constraint equation.
// The full Jacobian of a constraint with N rows is N of these.
// 
struct JacobianRow {
    glm::vec3 lin_a, ang_a;   // J applied to body A
    glm::vec3 lin_b, ang_b;   // J applied to body B (negated by convention for most constraints)
};

// Velocity seen by one Jacobian row: J · v
// This is the core inner product of the constraint solver.
inline float jacobianVelocity(
    const JacobianRow& J,
    const glm::vec3& vA, const glm::vec3& wA,
    const glm::vec3& vB, const glm::vec3& wB)
{
    return glm::dot(J.lin_a, vA) + glm::dot(J.ang_a, wA)
         + glm::dot(J.lin_b, vB) + glm::dot(J.ang_b, wB);
}

// Effective inverse mass for one row: K = J M⁻¹ Jᵀ (scalar, since one row)
inline float effectiveInvMass(
    const JacobianRow& J,
    float invMassA, const glm::mat3& invIA,
    float invMassB, const glm::mat3& invIB)
{
    // K = lin_a² * invMassA + ang_a · I_A⁻¹ ang_a
    //   + lin_b² * invMassB + ang_b · I_B⁻¹ ang_b
    return invMassA * glm::dot(J.lin_a, J.lin_a)
         + glm::dot(J.ang_a, invIA * J.ang_a)
         + invMassB * glm::dot(J.lin_b, J.lin_b)
         + glm::dot(J.ang_b, invIB * J.ang_b);
}

// Apply impulse for one row's λ to both bodies.
// This is M⁻¹ Jᵀ dλ — the velocity update.
inline void applyImpulseRow(
    const JacobianRow& J,
    float dLambda,
    float invMassA, const glm::mat3& invIA,
    float invMassB, const glm::mat3& invIB,
    glm::vec3& vA, glm::vec3& wA,
    glm::vec3& vB, glm::vec3& wB)
{
    vA += J.lin_a * (dLambda * invMassA);
    wA += invIA   * (J.ang_a *  dLambda);
    vB += J.lin_b * (dLambda * invMassB);
    wB += invIB   * (J.ang_b *  dLambda);
}

// 
// Scalar constraint: one Jacobian row, one λ.
// Used as a building block by all multi-row constraint types.
// 
struct ConstraintRow {
    JacobianRow J;
    float       bias    = 0.f;    // position error correction term
    float       lambda  = 0.f;   // accumulated impulse (warm start across iterations)
    float       lo      = -1e18f; // clamping range
    float       hi      =  1e18f;
};

// Solve one row in-place. Call this inside 50-iteration loop.
inline void solveRow(
    ConstraintRow& row,
    float invMassA, const glm::mat3& invIA,
    float invMassB, const glm::mat3& invIB,
    glm::vec3& vA, glm::vec3& wA,
    glm::vec3& vB, glm::vec3& wB)
{
    float K = effectiveInvMass(row.J, invMassA, invIA, invMassB, invIB);
    if (K < 1e-10f) return;

    float Jv     = jacobianVelocity(row.J, vA, wA, vB, wB);
    float dL     = (row.bias - Jv) / K;
    float lNew   = glm::clamp(row.lambda + dL, row.lo, row.hi);
    dL           = lNew - row.lambda;
    row.lambda   = lNew;

    applyImpulseRow(row.J, dL,
                    invMassA, invIA, invMassB, invIB,
                    vA, wA, vB, wB);
}

struct BallSocketConstraint;
struct HingeConstraint;
struct DistanceConstraint;

using AnyConstraint = std::variant<
    BallSocketConstraint,
    HingeConstraint,
    DistanceConstraint
>;

// One contact point's accumulated impulses (warm-started across frames).
struct ContactLambdas {
    float n  = 0.f;   // normal
    float t1 = 0.f;   // friction tangent 1
    float t2 = 0.f;   // friction tangent 2
    float pn = 0.f;   // pseudo-normal (position correction)
    glm::vec3 cachedNormal = {};
};

// Everything the solver needs for one pair.
// No pointers — just indices into PhysicsWorldSoA and geometry store.
struct CollisionPairData {
    uint32_t rb_a;           // index into PhysicsWorldSoA
    uint32_t rb_b;

    // Collision result (filled by broad+narrow phase)
    glm::vec3 normal         = {};
    float     depth          = 0.f;
    bool      colliding      = false;

    // Manifold and warm-start lambdas, parallel arrays
    std::vector<glm::vec3>      manifold;
    std::vector<ContactLambdas> lambdas;
};

struct PairCacheKey {
    uint32_t rb_lo, rb_hi;          // ordered so (A,B) == (B,A)
    int32_t  lx, ly, lz;            // contact point quantised in body-A local space

    bool operator==(const PairCacheKey& o) const noexcept {
        return rb_lo==o.rb_lo && rb_hi==o.rb_hi
            && lx==o.lx && ly==o.ly && lz==o.lz;
    }
};

struct PairCacheKeyHash {
    size_t operator()(const PairCacheKey& k) const noexcept {
        // FNV-1a over the five ints
        size_t h = 2166136261u;
        auto mix = [&](uint32_t v){ h ^= v; h *= 16777619u; };
        mix(k.rb_lo); mix(k.rb_hi);
        mix((uint32_t)k.lx); mix((uint32_t)k.ly); mix((uint32_t)k.lz);
        return h;
    }
};

using LambdaCache = std::unordered_map<PairCacheKey, ContactLambdas, PairCacheKeyHash>;

//  The world: three parallel arrays, same index = same body 
struct PhysicsWorldSoA {
    std::vector<RbHot>  hot;   // solver touches this N times per frame
    std::vector<RbWarm> warm;  // constraint setup touches this once per frame
    std::vector<RbCold> cold;  // almost never touched during simulation
    std::vector<RbMaterial> materials; // solver touches this N times per frame

    ThreadPool threadPool{std::thread::hardware_concurrency()}; // for embarassingly parallel collision detection
    
    uint32_t count = 0;
    std::vector<AnyConstraint> constraints;
    LambdaCache lambdaCache;

    std::vector<Polytope*> colliders;

    RbHandle addBody(float mass, bool is_static,
                     const glm::vec3& pos, const glm::quat& rot,
                     const glm::mat3& local_inertia,
                     Polytope* collider,
                     const std::string& tag = "")
    {
        RbHot h{};
        h.inv_mass = (is_static || mass <= 0.f) ? 0.f : 1.f / mass;

        RbWarm w{};
        w.position = pos;
        w.rotation = rot;
        w.local_inv_inertia = is_static ? glm::mat3(0.f)
                                        : glm::inverse(local_inertia);

        RbCold c{};
        c.mass         = mass;
        c.is_static    = is_static;
        c.collider_idx = colliders.size();
        c.tag          = tag;

        hot.push_back(h);
        warm.push_back(w);
        cold.push_back(c);
        colliders.push_back(collider);

        return RbHandle{ count++ };
    }

    // World-space inverse inertia — computed from warm data only.
    // Inline so the compiler can fuse this into the constraint loop.
    glm::mat3 worldInvInertia(uint32_t i) const {
        const RbWarm& w = warm[i];
        glm::mat3 R = glm::mat3_cast(w.rotation);
        return R * w.local_inv_inertia * glm::transpose(R);
    }

    bool raycast(const glm::vec3& origin, const glm::vec3& direction, const float length, PhysicsRayHit& hit, const std::vector<uint32_t>& rbs_to_exclude){
        PhysicsRay ray;
        ray.origin = origin;
        ray.direction = direction;
        ray.length = length;
        for(size_t i = 0; i < cold.size(); i++){
            if(std::find(rbs_to_exclude.begin(), rbs_to_exclude.end(), i) != rbs_to_exclude.end()) continue;
            if(RayIntersectPolytope(ray, *colliders[i], hit)){
                return true;
            }
        }
        return false;
    }
};

//  BALL AND SOCKET
//  3 constraint rows (x, y, z separation must be zero).
//  Locks all 3 translational DOFs. Leaves all 3 rotational DOFs free.
struct BallSocketConstraint {
    uint32_t rb_a, rb_b;

    glm::vec3 anchor_a_local;   // anchor point in A's local space
    glm::vec3 anchor_b_local;   // anchor point in B's local space

    float beta       = 0.1f;    // Baumgarte position correction strength
    float slop       = 0.001f;  // positional slop before correction kicks in

    ConstraintRow rows[3];      // x, y, z

    // Call once per frame (before solver iterations) to re-compute Jacobians
    // from current positions and orientations.
    void prepare(const PhysicsWorldSoA& world, float dt) {
        const RbWarm& wa = world.warm[rb_a];
        const RbWarm& wb = world.warm[rb_b];

        // Rotate local anchors to world space
        glm::mat3 Ra = glm::mat3_cast(wa.rotation);
        glm::mat3 Rb = glm::mat3_cast(wb.rotation);
        glm::vec3 rA = Ra * anchor_a_local;
        glm::vec3 rB = Rb * anchor_b_local;

        // Positional error: how far apart are the anchor points?
        glm::vec3 err = (wa.position + rA) - (wb.position + rB);

        for (int i = 0; i < 3; ++i) {
            glm::vec3 axis(0.f);
            axis[i] = 1.f;  // world-space x, y, z axes

            // Velocity constraint: axis · (vA + wA×rA - vB - wB×rB) = 0
            rows[i].J.lin_a =  axis;
            rows[i].J.ang_a =  glm::cross(rA, axis);
            rows[i].J.lin_b = -axis;
            rows[i].J.ang_b = -glm::cross(rB, axis);

            // Baumgarte bias: pushes position error to zero over time
            float C = err[i];
            float absC = std::abs(C);
            rows[i].bias = (absC > slop)
                ? -(beta / dt) * (C - glm::sign(C) * slop)
                : 0.f;

            // Bilateral: no clamping
            rows[i].lo = -1e18f;
            rows[i].hi =  1e18f;
        }
    }

    // One iteration of the solver. Call this inside 50-iteration loop.
    void solve(PhysicsWorldSoA& world) {
        RbHot& ha = world.hot[rb_a];
        RbHot& hb = world.hot[rb_b];
        glm::mat3 invIA = world.worldInvInertia(rb_a);
        glm::mat3 invIB = world.worldInvInertia(rb_b);

        for (int i = 0; i < 3; ++i) {
            solveRow(rows[i],
                     ha.inv_mass, invIA,
                     hb.inv_mass, invIB,
                     ha.velocity, ha.angular_velocity,
                     hb.velocity, hb.angular_velocity);
        }
    }
};

//  HINGE
//  5 constraint rows: 3 from ball-socket (translation) + 2 angular rows
//  that lock rotation to a single axis.
//  Optionally: 1 more row for angular limits.
struct HingeConstraint {
    uint32_t rb_a, rb_b;

    glm::vec3 anchor_a_local;
    glm::vec3 anchor_b_local;

    glm::vec3 axis_a_local;    // hinge axis in A's local space
    glm::vec3 axis_b_local;    // hinge axis in B's local space (should match at t=0)

    float beta       = 0.1f;
    float slop       = 0.001f;

    // Limits (radians). Set lo > hi to disable limits.
    float limit_lo   =  1.f;
    float limit_hi   = -1.f;

    ConstraintRow rows[5];      // [0..2] = ball-socket, [3..4] = angular, [5] = limit (optional)
    ConstraintRow limit_row;

    void prepare(const PhysicsWorldSoA& world, float dt) {
        const RbWarm& wa = world.warm[rb_a];
        const RbWarm& wb = world.warm[rb_b];

        glm::mat3 Ra = glm::mat3_cast(wa.rotation);
        glm::mat3 Rb = glm::mat3_cast(wb.rotation);
        glm::vec3 rA = Ra * anchor_a_local;
        glm::vec3 rB = Rb * anchor_b_local;

        //  Translational rows (identical to ball-socket) 
        glm::vec3 err = (wa.position + rA) - (wb.position + rB);
        for (int i = 0; i < 3; ++i) {
            glm::vec3 axis(0.f); axis[i] = 1.f;
            rows[i].J.lin_a =  axis;
            rows[i].J.ang_a =  glm::cross(rA, axis);
            rows[i].J.lin_b = -axis;
            rows[i].J.ang_b = -glm::cross(rB, axis);
            float C = err[i];
            rows[i].bias = (std::abs(C) > slop)
                ? -(beta / dt) * (C - glm::sign(C) * slop) : 0.f;
            rows[i].lo = -1e18f;
            rows[i].hi =  1e18f;
        }

        //  Angular rows: lock 2 DOFs, leave hinge axis free 
        glm::vec3 hinge_a = Ra * axis_a_local;      // A's hinge axis, world space
        glm::vec3 hinge_b = Rb * axis_b_local;      // B's hinge axis, world space

        // Build two vectors perpendicular to hinge_a.
        // These are the axes we're constraining B's hinge to be parallel to.
        glm::vec3 perp1, perp2;
        {
            glm::vec3 helper = (std::abs(hinge_a.x) > 0.9f)
                ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
            perp1 = glm::normalize(glm::cross(hinge_a, helper));
            perp2 = glm::cross(hinge_a, perp1);
        }

        auto makeAngularRow = [&](const glm::vec3& perp, ConstraintRow& row) {
            glm::vec3 angJ = glm::cross(perp, hinge_b);
            row.J.lin_a = glm::vec3(0.f);
            row.J.ang_a =  angJ;
            row.J.lin_b = glm::vec3(0.f);
            row.J.ang_b = -angJ;

            // Position correction: dot(perp, hinge_b) should be 0
            float C = glm::dot(perp, hinge_b);
            row.bias = (std::abs(C) > 0.001f) ? -(beta / dt) * C : 0.f;
            row.lo = -1e18f;
            row.hi =  1e18f;
        };

        makeAngularRow(perp1, rows[3]);
        makeAngularRow(perp2, rows[4]);

        //  Optional angular limits 
        if (limit_lo <= limit_hi) {
            // Measure current hinge angle
            // Project hinge_b onto plane perpendicular to hinge_a,
            // then measure angle against a reference vector.
            glm::vec3 ref_a_world = Ra * axis_a_local; // reuse hinge_a
            // Use perp1 as the 0-angle reference
            float angle = std::atan2(
                glm::dot(glm::cross(perp1, hinge_b), hinge_a),
                glm::dot(perp1, hinge_b));

            // Lower limit: angle >= limit_lo → C = angle - limit_lo >= 0
            // Upper limit: angle <= limit_hi → C = limit_hi - angle >= 0
            // We encode both as unilateral rows.
            float C_lo = angle - limit_lo;  // must be >= 0
            float C_hi = limit_hi - angle;  // must be >= 0

            // Use a single limit_row, picking the violated side:
            if (C_lo < 0.f) {
                // Lower limit violated — push angle up
                limit_row.J.lin_a = glm::vec3(0.f);
                limit_row.J.ang_a =  hinge_a;
                limit_row.J.lin_b = glm::vec3(0.f);
                limit_row.J.ang_b = -hinge_a;
                limit_row.bias    = -(beta / dt) * C_lo;
                limit_row.lo      = 0.f;
                limit_row.hi      = 1e18f;
            } else if (C_hi < 0.f) {
                // Upper limit violated — push angle down
                limit_row.J.lin_a = glm::vec3(0.f);
                limit_row.J.ang_a = -hinge_a;
                limit_row.J.lin_b = glm::vec3(0.f);
                limit_row.J.ang_b =  hinge_a;
                limit_row.bias    = -(beta / dt) * C_hi;
                limit_row.lo      = 0.f;
                limit_row.hi      = 1e18f;
            } else {
                // No violation: zero out so it does nothing
                limit_row.bias   = 0.f;
                limit_row.lambda = 0.f;
                limit_row.lo     = 0.f;
                limit_row.hi     = 0.f;
            }
        }
    }

    void solve(PhysicsWorldSoA& world) {
        RbHot& ha = world.hot[rb_a];
        RbHot& hb = world.hot[rb_b];
        glm::mat3 invIA = world.worldInvInertia(rb_a);
        glm::mat3 invIB = world.worldInvInertia(rb_b);

        for (int i = 0; i < 5; ++i) {
            solveRow(rows[i],
                     ha.inv_mass, invIA,
                     hb.inv_mass, invIB,
                     ha.velocity, ha.angular_velocity,
                     hb.velocity, hb.angular_velocity);
        }

        if (limit_lo <= limit_hi) {
            solveRow(limit_row,
                     ha.inv_mass, invIA,
                     hb.inv_mass, invIB,
                     ha.velocity, ha.angular_velocity,
                     hb.velocity, hb.angular_velocity);
        }
    }
};

// 
//  DISTANCE
//  1 constraint row. Maintains a fixed distance between two anchor points.
//  Bilateral (pulls and pushes). Set lo=0 to make it a "rod that only pulls"
//  (i.e., a rope/cable that only prevents extension).
// 
struct DistanceConstraint {
    uint32_t rb_a, rb_b;

    glm::vec3 anchor_a_local;
    glm::vec3 anchor_b_local;
    float     target_distance = 1.f;

    float beta  = 0.1f;
    float slop  = 0.001f;

    ConstraintRow row;

    // Set true to make this a cable (only pulls, never pushes)
    bool cable_only = false;

    void prepare(const PhysicsWorldSoA& world, float dt) {
        const RbWarm& wa = world.warm[rb_a];
        const RbWarm& wb = world.warm[rb_b];

        glm::mat3 Ra = glm::mat3_cast(wa.rotation);
        glm::mat3 Rb = glm::mat3_cast(wb.rotation);
        glm::vec3 rA = Ra * anchor_a_local;
        glm::vec3 rB = Rb * anchor_b_local;

        glm::vec3 pA = wa.position + rA;
        glm::vec3 pB = wb.position + rB;

        glm::vec3 delta = pA - pB;
        float dist = glm::length(delta);
        if (dist < 1e-6f) return;  // degenerate

        // Normalised direction from B to A
        glm::vec3 n = delta / dist;

        // Velocity constraint: n · (vA + wA×rA - vB - wB×rB) = ḋist = 0
        row.J.lin_a =  n;
        row.J.ang_a =  glm::cross(rA, n);
        row.J.lin_b = -n;
        row.J.ang_b = -glm::cross(rB, n);

        float C = dist - target_distance;  // positive = too far, negative = too close
        row.bias = (std::abs(C) > slop) ? -(beta / dt) * C : 0.f;

        // Bilateral: pushes and pulls. Make cable_only=true for a rope.
        row.lo = cable_only ? 0.f  : -1e18f;
        row.hi = cable_only ? 1e18f :  1e18f;
    }

    void solve(PhysicsWorldSoA& world) {
        RbHot& ha = world.hot[rb_a];
        RbHot& hb = world.hot[rb_b];
        glm::mat3 invIA = world.worldInvInertia(rb_a);
        glm::mat3 invIB = world.worldInvInertia(rb_b);

        solveRow(row,
                 ha.inv_mass, invIA,
                 hb.inv_mass, invIB,
                 ha.velocity, ha.angular_velocity,
                 hb.velocity, hb.angular_velocity);
    }
};

struct Rigidbody : public Component {

    float       mass;
    glm::mat3   inertia_tensor;
    std::string tag;
    bool        is_static           = false;
    std::vector<AnyConstraint*> constraints; // constraints with this body
    Rigidbody(Polytope* collider = nullptr,
              float mass = 1.0f,
              const std::string& tag = "rigidbody",
              bool is_static = false)
        : Component(ComponentType::RIGIDBODY)
        , mass(mass)
        , tag(tag)
    {
        inertia_tensor = InertiaTensorBuilder::compute(
            dynamic_cast<Polytope*>(collider), mass);
    }

    void serialize(std::string& stream) override {

    }

    void deserialize(std::string& stream) override {

    }
};

static constexpr float PENETRATION_SLOP_OPT   = 0.001f;
static constexpr float RESTITUTION_OPT        = 0.0f;
static constexpr float RESTITUTION_THRESH_OPT = 1.0f;
static constexpr float FRICTION_MU_OPT        = 0.5f;
static constexpr float PSEUDO_BETA_OPT        = 0.1f;

//  Gravity pass 
// Before: for each obj → chase Entity* → chase Rigidbody* → applyForce()
// After:  one tight loop over hot[], no pointers
inline void applyGravity(PhysicsWorldSoA& world, const glm::vec3& g)
{
    // Only touches hot[i].force and hot[i].inv_mass.
    // The CPU prefetcher sees a stride-1 access over a single array — ideal.
    for (uint32_t i = 0; i < world.count; ++i) {
        RbHot& h = world.hot[i];
        if (h.inv_mass == 0.f) continue;  // static body
        h.force += g / h.inv_mass;        // F = mg
    }
}

//  Integration (ODE) pass 
// Reads hot[] and warm[], writes both.
inline void integrateAll(PhysicsWorldSoA& world, float dt)
{
    if (dt <= 0.f || dt > 0.1f) return;

    constexpr float EPS_POS_SQ    = 1e-6f;   // (0.001 m)^2
    constexpr float EPS_ANGLE_SQ  = 1e-6f;   // (0.001 rad)^2

    for (uint32_t i = 0; i < world.count; ++i) {
        RbHot&  h = world.hot[i];
        RbWarm& w = world.warm[i];
        if (h.inv_mass == 0.f) continue;

        glm::mat3 invI = world.worldInvInertia(i);

        // Integrate velocities (always — dynamics must advance)
        h.velocity         += h.force  * h.inv_mass * dt;
        h.angular_velocity += invI * h.torque       * dt;

        // Compute net displacements (real + pseudo combined)
        glm::vec3 linDisp = (h.velocity + h.pseudo_velocity)         * dt;
        glm::vec3 angDisp = (h.angular_velocity + h.pseudo_angular_velocity) * dt;

        bool movingLin = glm::dot(linDisp, linDisp) > EPS_POS_SQ;
        bool movingAng = glm::dot(angDisp, angDisp) > EPS_ANGLE_SQ;

        if (movingLin) {
            w.position += h.velocity         * dt;
            w.position += h.pseudo_velocity  * dt;
        }

        if (movingAng) {
            auto integrateRot = [&](const glm::vec3& omega) {
                glm::quat omegaQ(0.f, omega.x, omega.y, omega.z);
                w.rotation = glm::normalize(
                    w.rotation + 0.5f * omegaQ * w.rotation * dt);
            };
            integrateRot(h.angular_velocity);
            integrateRot(h.pseudo_angular_velocity);
        }

        // Always zero per-frame accumulators regardless of motion culling
        h.force                   = glm::vec3(0.f);
        h.torque                  = glm::vec3(0.f);
        h.pseudo_velocity         = glm::vec3(0.f);
        h.pseudo_angular_velocity = glm::vec3(0.f);
    }
}

inline void updateEntities(PhysicsWorldSoA& world, std::vector<std::unique_ptr<Entity>>& entities) {
    for (auto& e : entities) {
        if(e->getComponent<Rigidbody>() == nullptr) continue;
        auto body = world.warm[e->rbID];
        e->transform.setPosition(body.position);
        e->transform.setRotation(body.rotation);
    }
}


PairCacheKey makeCacheKey(uint32_t rb_a, uint32_t rb_b,
                           const glm::vec3& worldPt,
                           const PhysicsWorldSoA& world)
{
    // Always order the pair so key is symmetric
    uint32_t lo = std::min(rb_a, rb_b);
    uint32_t hi = std::max(rb_a, rb_b);

    // Transform contact point into lo-body local space
    // world.warm[lo].position is the body's world-space origin
    // world.worldRotation(lo) returns the body's orientation as mat3
    glm::mat3 Rt = glm::transpose(glm::mat3(world.warm[lo].rotation));   // inverse of orthonormal rotation
    glm::vec3 local = Rt * (worldPt - world.warm[lo].position);

    // Quantise: 2 cm grid  →  stable across small jitter
    constexpr float INV_CELL = 1.f / 0.02f;
    return PairCacheKey{
        lo, hi,
        (int32_t)std::floor(local.x * INV_CELL),
        (int32_t)std::floor(local.y * INV_CELL),
        (int32_t)std::floor(local.z * INV_CELL)
    };
}

struct CellKey {
    int x, y, z;

    bool operator==(const CellKey& o) const {
        return x == o.x &&
                y == o.y &&
                z == o.z;
    }
};

struct CellKeyHasher {
    std::size_t operator()(const CellKey& k) const {
        return std::hash<int>()(k.x)
                ^ (std::hash<int>()(k.y) << 1)
                ^ (std::hash<int>()(k.z) << 2);
    }
};

std::unordered_map<
    CellKey,
    std::vector<Entity*>,
    CellKeyHasher
> spatialHashMap;

float cellSize = 1.0f;

CellKey computeCellKey(const glm::vec3& p) {
    return {
        (int)std::floor(p.x / cellSize),
        (int)std::floor(p.y / cellSize),
        (int)std::floor(p.z / cellSize)
    };
}

void insertObjectIntoCells(Entity* obj) {

    auto poly = obj->getComponent<Polytope>();
    if (!poly) return;

    auto he  = poly->getTransformedBoundingBoxHalfExtents();
    auto cen = poly->pos;

    auto minK = computeCellKey(cen - he);
    auto maxK = computeCellKey(cen + he);

    for (int x = minK.x; x <= maxK.x; ++x)
    for (int y = minK.y; y <= maxK.y; ++y)
    for (int z = minK.z; z <= maxK.z; ++z)
        spatialHashMap[{x,y,z}].push_back(obj);
}

void updateSpatialHashMap(std::vector<std::unique_ptr<Entity>>& entities) {

    spatialHashMap.clear();

    for (auto& obj : entities)
        insertObjectIntoCells(obj.get());
}

std::vector<Entity*> getPotentialCollisions(Entity* obj) {

    std::unordered_set<Entity*> unique;

    auto poly = obj->getComponent<Polytope>();
    if (!poly) return {};

    auto he  = poly->getTransformedBoundingBoxHalfExtents();
    auto cen = poly->pos;

    auto minK = computeCellKey(cen - he);
    auto maxK = computeCellKey(cen + he);

    for (int x = minK.x - 1; x <= maxK.x + 1; ++x)
    for (int y = minK.y - 1; y <= maxK.y + 1; ++y)
    for (int z = minK.z - 1; z <= maxK.z + 1; ++z) {

        auto it = spatialHashMap.find({x,y,z});

        if (it != spatialHashMap.end()) {
            unique.insert(
                it->second.begin(),
                it->second.end()
            );
        }
    }

    return {
        unique.begin(),
        unique.end()
    };
}

struct PairKey {

    Entity* a;
    Entity* b;

    PairKey(Entity* A = nullptr,
            Entity* B = nullptr)
    {
        if (A < B) {
            a = A;
            b = B;
        } else {
            a = B;
            b = A;
        }
    }

    bool operator==(const PairKey& o) const {
        return a == o.a &&
                b == o.b;
    }
};

struct PairKeyHasher {

    size_t operator()(const PairKey& k) const {

        return std::hash<Entity*>()(k.a)
                ^ (std::hash<Entity*>()(k.b) << 1);
    }
};

// called once every frame to gather all colliding bodies
std::vector<CollisionPairData> buildCollisionPairs(PhysicsWorldSoA& world, std::vector<std::unique_ptr<Entity>>& entities) {
    // update spatial hash
    updateSpatialHashMap(entities);
    
    // broadphase collisions gather
    std::vector<CollisionPairData> activePairs;
    std::vector<std::pair<Entity*, Entity*>> EntityPairs;
    std::vector<PairKey> keys;
    for (auto& obj : entities){
        if(obj->getComponent<Rigidbody>() == nullptr) continue;
        auto candidates = getPotentialCollisions(obj.get());
        for (auto other : candidates) {
            if(other->getComponent<Rigidbody>() == nullptr) continue;
            if (obj.get() == other) continue;
            PairKey key(obj.get(), other);
            if (std::find(keys.begin(), keys.end(), key) != keys.end())
                continue;
            keys.push_back(key);
            CollisionPairData cp;
            cp.rb_a = obj->rbID;
            cp.rb_b = other->rbID;
            activePairs.push_back(cp);
            EntityPairs.emplace_back(obj.get(), other);
        }
    }

    // narrowphase collision detection
    const size_t n      = activePairs.size();
    const size_t nT     = std::thread::hardware_concurrency();
    const size_t chunk  = (n + nT - 1) / nT;

    std::vector<std::future<void>> futures;
    futures.reserve(nT);

    for (size_t t = 0; t < nT && t * chunk < n; ++t) {
        size_t s = t * chunk;
        size_t e = std::min(s + chunk, n);

        // Capture by pointer — vectors won't reallocate from here on.
        // s, e, t captured by value (they're loop locals).
        futures.push_back(world.threadPool.enqueue(
            [s, e,
             pairsPtr   = activePairs.data(),    // raw ptr: no shared ownership
             entPairsPtr = EntityPairs.data()]()  // read-only in all threads
            {
                for (size_t i = s; i < e; ++i) {
                    gCollisionResult result{};

                    Polytope* polyA = entPairsPtr[i].first ->getComponent<Polytope>();
                    Polytope* polyB = entPairsPtr[i].second->getComponent<Polytope>();

                    if (gjk(polyA, polyB, &result)) {
                        CollisionPairData& cp = pairsPtr[i];
                        cp.colliding = true;
                        cp.depth     = result.penetrationDepth;
                        cp.normal    = result.collisionNormal;

                        size_t oldSize = cp.manifold.size();
                        size_t newSize = result.manifold.size();
                        cp.manifold   = std::move(result.manifold);

                        if (newSize != oldSize)
                            cp.lambdas.resize(newSize);
                        // equal: warm-start lambdas untouched

                    } else {
                        CollisionPairData& cp = pairsPtr[i];
                        cp.colliding = false;
                        cp.manifold.clear();
                        cp.lambdas.clear();
                    }
                }
            }
        ));
    }

    for (auto& f : futures)
        f.get();  // barrier — all GJK tests done before we return

    // update warm start lambda cache
    for (size_t i = 0; i < activePairs.size(); ++i) {
        CollisionPairData& cp = activePairs[i];
        if (!cp.colliding) continue;

        cp.lambdas.resize(cp.manifold.size());   // already done above, but be safe

        for (size_t ci = 0; ci < cp.manifold.size(); ++ci) {
            PairCacheKey key = makeCacheKey(cp.rb_a, cp.rb_b,
                                            cp.manifold[ci], world);
            auto it = world.lambdaCache.find(key);
            // warm start if cache is found
            if (it != world.lambdaCache.end()) {
                cp.lambdas[ci] = it->second;
                if (glm::dot(it->second.cachedNormal, cp.normal) < 0.f) {
                    cp.lambdas[ci].n  = -cp.lambdas[ci].n;
                    cp.lambdas[ci].t1 = -cp.lambdas[ci].t1;
                    cp.lambdas[ci].t2 = -cp.lambdas[ci].t2;
                }
            }
            // else: new contact, lambdas stay zero — cold start is correct here
        }
    }
    
    return activePairs;
}

static void buildTangentBasisOPT(const glm::vec3& n,
                               glm::vec3& t1,
                               glm::vec3& t2)
{
    glm::vec3 helper = (std::abs(n.x) > 0.9f)
                       ? glm::vec3(0.0f, 1.0f, 0.0f)
                       : glm::vec3(1.0f, 0.0f, 0.0f);
    t1 = glm::normalize(glm::cross(n, helper));
    t2 = glm::cross(n, t1);
}

//  Constraint solver 
// This is called 50 times per frame. It must touch nothing but arrays.
inline void solveVelocityConstraints(
    PhysicsWorldSoA&                     world,
    std::vector<CollisionPairData>&      pairs,
    float                                dt)
{
    constexpr float EPS_POS_SQ = 1e-6f;   // shared with integrateAll

    for (auto& pair : pairs) {
        if (!pair.colliding) continue;

        uint32_t ia = pair.rb_a;
        uint32_t ib = pair.rb_b;

        RbHot&  ha = world.hot[ia];
        RbHot&  hb = world.hot[ib];
        glm::mat3 invIA = world.worldInvInertia(ia);
        glm::mat3 invIB = world.worldInvInertia(ib);

        const glm::vec3& n = pair.normal;
        glm::vec3 t1, t2;
        buildTangentBasisOPT(n, t1, t2);

        for (size_t ci = 0; ci < pair.manifold.size(); ++ci) {

            const glm::vec3& cp = pair.manifold[ci];
            ContactLambdas&  lm = pair.lambdas[ci];
            lm.cachedNormal = pair.normal;

            glm::vec3 rA = cp - world.warm[ia].position;
            glm::vec3 rB = cp - world.warm[ib].position;

            auto effInvMass = [&](float invM, const glm::mat3& invI,
                                  const glm::vec3& r, const glm::vec3& axis) {
                glm::vec3 rxa = glm::cross(r, axis);
                return invM + glm::dot(invI * rxa, rxa);
            };

            float k_n = effInvMass(ha.inv_mass, invIA, rA, n)
                      + effInvMass(hb.inv_mass, invIB, rB, n);
            if (k_n < 1e-7f) continue;

            //  Pass 1: velocity 
            {
                glm::vec3 vA    = ha.velocity + glm::cross(ha.angular_velocity, rA);
                glm::vec3 vB    = hb.velocity + glm::cross(hb.angular_velocity, rB);
                glm::vec3 vRel  = vA - vB;

                if (glm::dot(vRel, vRel) >= EPS_POS_SQ) {
                    float vRel_n = glm::dot(vRel, n);

                    if (vRel_n < 0.f) {
                        float e    = (std::abs(vRel_n) > RESTITUTION_THRESH_OPT)
                                     ? RESTITUTION_OPT : 0.f;
                        float rhs  = -(1.f + e) * vRel_n;
                        float lNew = std::max(lm.n + rhs / k_n, 0.f);
                        float dL   = lNew - lm.n;
                        lm.n       = lNew;

                        glm::vec3 J = dL * n;
                        ha.velocity         += J  * ha.inv_mass;
                        ha.angular_velocity += invIA * glm::cross(rA,  J);
                        hb.velocity         -= J  * hb.inv_mass;
                        hb.angular_velocity -= invIB * glm::cross(rB,  J);

                        auto solveFriction = [&](const glm::vec3& t, float& lt) {
                            glm::vec3 vA2 = ha.velocity + glm::cross(ha.angular_velocity, rA);
                            glm::vec3 vB2 = hb.velocity + glm::cross(hb.angular_velocity, rB);
                            float vt  = glm::dot(vA2 - vB2, t);
                            float k_t = effInvMass(ha.inv_mass, invIA, rA, t)
                                      + effInvMass(hb.inv_mass, invIB, rB, t);
                            if (k_t < 1e-7f) return;
                            float maxF = FRICTION_MU_OPT * lm.n;
                            float lNew = glm::clamp(lt - vt / k_t, -maxF, maxF);
                            float dL   = lNew - lt;
                            lt         = lNew;
                            glm::vec3 Jt = dL * t;
                            ha.velocity         += Jt  * ha.inv_mass;
                            ha.angular_velocity += invIA * glm::cross(rA,  Jt);
                            hb.velocity         -= Jt  * hb.inv_mass;
                            hb.angular_velocity -= invIB * glm::cross(rB,  Jt);
                        };

                        solveFriction(t1, lm.t1);
                        solveFriction(t2, lm.t2);
                    }
                }
            }

            // Pass 2: position (pseudo-impulse)
            {
                float C = pair.depth - PENETRATION_SLOP_OPT;
                if (C > 0.f) {

                    // --- dynamic beta ---------------------------------------------------
                    // 1. depth term: ramp from beta_min to beta_max over [0, C_ref]
                    constexpr float BETA_MIN       = 0.05f;
                    constexpr float BETA_MAX       = 0.80f;
                    constexpr float C_REF          = 0.05f;   // 5 cm — "large" penetration
                    constexpr float BETA_VEL_SCALE = 0.25f;   // tune: how much closing speed matters

                    float tDepth    = glm::clamp(C / C_REF, 0.f, 1.f);
                    float betaDepth = BETA_MIN + (BETA_MAX - BETA_MIN) * tDepth;

                    // 2. velocity term: closing speed (in metres) adds urgency
                    //    vRel_n is already computed above (and is negative when closing)
                    //    Re-read here since velocity impulse may have changed ha/hb.velocity
                    {
                        glm::vec3 vA_cur = ha.velocity + glm::cross(ha.angular_velocity, rA);
                        glm::vec3 vB_cur = hb.velocity + glm::cross(hb.angular_velocity, rB);
                        float vRel_n_cur = glm::dot(vA_cur - vB_cur, n);
                        float vClose     = glm::max(-vRel_n_cur, 0.f);   // only closing
                        float betaVel    = BETA_VEL_SCALE * vClose * dt; // dimensionless contribution

                        float beta = glm::clamp(betaDepth + betaVel, BETA_MIN, BETA_MAX);

                        // ------------------------------------------------------------
                        glm::vec3 pvA   = ha.pseudo_velocity
                                        + glm::cross(ha.pseudo_angular_velocity, rA);
                        glm::vec3 pvB   = hb.pseudo_velocity
                                        + glm::cross(hb.pseudo_angular_velocity, rB);
                        float pvRel     = glm::dot(pvA - pvB, n);
                        float bias      = beta / dt * C;
                        float pLNew     = std::max(lm.pn + (bias - pvRel) / k_n, 0.f);
                        float dpL       = pLNew - lm.pn;
                        lm.pn           = dpL;  // ← see note below

                        glm::vec3 pJ    = dpL * n;
                        ha.pseudo_velocity         += pJ  * ha.inv_mass;
                        ha.pseudo_angular_velocity += invIA * glm::cross(rA,  pJ);
                        hb.pseudo_velocity         -= pJ  * hb.inv_mass;
                        hb.pseudo_angular_velocity -= invIB * glm::cross(rB,  pJ);
                    }
                }
            }
        }
    }
}

void update(PhysicsWorldSoA& world,
            std::vector<std::unique_ptr<Entity>>& entities,
            float dt)
{
    for (auto& e : entities)
        if (auto* p = e->getComponent<Polytope>())
            updatePolytope(*p);

    applyGravity(world, GRAVITY);

    //  Prepare all constraints (Jacobians + biases from current state) 
    for (auto& c : world.constraints)
        std::visit([&](auto& con){ con.prepare(world, dt); }, c);

    //  Build collision pairs (broadphase + narrowphase) 
    auto pairs = buildCollisionPairs(world, entities);

    //  Unified solver loop 
    for (int i = 0; i < 25; ++i) {
        // Collision constraints
        solveVelocityConstraints(world, pairs, dt);

        // Structural constraints (ball-socket, hinge, distance, ...)
        for (auto& c : world.constraints)
            std::visit([&](auto& con){ con.solve(world); }, c);
    }

    // revise warm start
    world.lambdaCache.clear();
    for (auto& cp : pairs) {
        if (!cp.colliding) continue;
        for (size_t ci = 0; ci < cp.manifold.size(); ++ci) {
            PairCacheKey key = makeCacheKey(cp.rb_a, cp.rb_b,
                                            cp.manifold[ci], world);
            world.lambdaCache[key] = cp.lambdas[ci];
        }
    }

    integrateAll(world, dt);
    updateEntities(world, entities);
}