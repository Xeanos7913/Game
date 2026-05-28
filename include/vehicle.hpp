#pragma once

#include "collision.hpp"
#include "physics.hpp"
#include "VkCalcium.hpp"

struct Wheel {
    glm::vec3 axel_point; // axel point in car body's local space
    glm::vec3 wheel_facing; // which way wheel's rims are facing, relative to axel point
    float axel_length; // how far away in the direction of wheel_facing is the actual wheel object
    float radius;
    float tyre_width;
    float friction;
    float suspension; // or stiffness of wheel
};

struct Vehicle {
    PhysicsWorldSoA* world;
    RbHandle owner; // world.warm[owner.idx] gives us warm rigidbody properties, namely, rotation, position, local inverse inertia tensor
                    // world.hot[owner.idx] gives us hot rigidbody properties, namely, force and torque accumulators, velocity and angular velocity
    uint32_t wheel_count;
    std::vector<Wheel> wheels;

    // uses raycasts to check for ground underneath each wheel. If raycast hit is detected, apply suspension force.
    void wheel(){

    }

    void throttle(){

    }

    void turn_left(){

    }

    void turn_right(){

    }

    void breaks(){

    }

    void reverse(){

    }

    void boost(){

    }
};  