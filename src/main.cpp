#define VOLK_IMPLEMENTATION
#include <iostream>
#include <fstream>
//#define DEBUG
#include "../include/VkCalcium.hpp"
#include "../include/collision.hpp"
#include "../include/physics.hpp"
#include "../include/ObjectManipulator.hpp"
#include "../include/vehicle_factory.hpp"
#include <memory>
#include <initializer_list>

using vec = std::vector<uint32_t>;
// Read shader bytecode from a file
#ifndef readShaderCode
#define readShaderCode
std::vector<char> readShaderBytecode(const std::string& filename) {
    std::ifstream file(filename, std::ios::ate | std::ios::binary);  // Open file at the end in binary mode

    if (!file.is_open()) {
        throw std::runtime_error("Failed to open shader file: " + filename);
    }

    size_t fileSize = file.tellg();  // Get file size
    std::vector<char> buffer(fileSize);

    file.seekg(0);  // Go back to the beginning
    file.read(buffer.data(), fileSize);  // Read file into buffer
    file.close();
    return buffer;
}    
#endif // !readShaderCode

bool LoadOBJMesh(
    const std::string& filepath,
    std::vector<glm::vec3>& points,
    std::vector<int>& indices)
{
    points.clear();
    indices.clear();

    tinyobj::ObjReaderConfig config;
    config.triangulate = true;

    tinyobj::ObjReader reader;
    if (!reader.ParseFromFile(filepath, config))
    {
        if (!reader.Error().empty())
            std::cerr << "TinyObj Error: " << reader.Error() << std::endl;
        return false;
    }
    if (!reader.Warning().empty())
        std::cout << "TinyObj Warning: " << reader.Warning() << std::endl;

    const auto& attrib  = reader.GetAttrib();
    const auto& shapes  = reader.GetShapes();

    // Map from vertex_index (into attrib.vertices) → our compacted index.
    // We key on vertex_index alone — normals and UVs are completely ignored.
    std::unordered_map<int, int> vertexIndexRemap;

    for (const auto& shape : shapes)
    {
        size_t index_offset = 0;
        for (size_t f = 0; f < shape.mesh.num_face_vertices.size(); f++)
        {
            int fv = shape.mesh.num_face_vertices[f]; // always 3

            for (int v = 0; v < fv; v++)
            {
                tinyobj::index_t idx = shape.mesh.indices[index_offset + v];
                int vi = idx.vertex_index; // the only thing we care about

                auto [it, inserted] = vertexIndexRemap.emplace(vi, (int)points.size());
                if (inserted)
                {
                    points.push_back({
                        attrib.vertices[3 * vi + 0],
                        attrib.vertices[3 * vi + 1],
                        attrib.vertices[3 * vi + 2]
                    });
                }

                indices.push_back(it->second);
            }
            index_offset += fv;
        }
    }

    return true;
}

// ============================================================
//  VEHICLE SPAWN
//
//  Creates a vehicle entity in the scene and registers it
//  with the PhysicsWorldSoA. Returns an initialised Vehicle
//  ready to be updated each physics step.
//
//  Call AFTER engine.scene is set up but BEFORE or AFTER your
//  existing pwSOA population loop — see usage note below.
// ============================================================
 
// Chassis vertices for a box-shaped vehicle hull.
// ~4m long (Z), ~1.8m wide (X), ~0.8m tall (Y), centred at origin.
// The centre of mass sits slightly above the bottom face so the
// suspension rays reach the ground without the chassis intersecting it.
static std::vector<glm::vec3> make_chassis_vertices() {
    const float hw = 1.0f;   // wider
    const float hh = 0.25f;  // much lower
    const float hl = 2.2f;   // longer

    return {
        { -hw, -hh, -hl }, {  hw, -hh, -hl },
        {  hw, -hh,  hl }, { -hw, -hh,  hl },
        { -hw,  hh, -hl }, {  hw,  hh, -hl },
        {  hw,  hh,  hl }, { -hw,  hh,  hl },
    };
}
 
// ============================================================
//  WHEEL ENTITIES
//
//  Purely visual — no Rigidbody, no collision shape.
//  One Entity per wheel, stored alongside the Vehicle so we
//  can update their transforms each frame.
//
//  We keep raw Entity* pointers because the scene owns the
//  unique_ptrs. These pointers stay valid for the lifetime
//  of the scene.
// ============================================================
 
struct VehicleWheelEntities {
    Entity* wheels[MAX_WHEELS] = {};  // non-owning, valid as long as scene is alive
    uint32_t count = 0;
};
 
// Compute the world-space position of wheel i's centre this frame.
// This is the axle attachment point pushed down along the suspension
// direction by the current spring extension (rest_length - compression).
//
//   If compression > 0 → spring is squished → wheel is closer to axle
//   If compression = 0 → wheel hangs at rest_length below axle
//   If compression < 0 → spring is stretched → wheel droops further
//
// We clamp by [min_length, max_length] which was already done in
// the raycast pass, so compression here is always in valid range.
static glm::vec3 compute_wheel_world_pos(const Vehicle& v, uint32_t i) {
    const WheelConfig&      wc = v.config.wheels[i];
    const WheelContactState& ws = v.state.wheels[i];
 
    // Suspension extension from axle to wheel centre
    float spring_length = wc.rest_length - ws.compression;
 
    // ws.world_axle_pos and the suspension direction are already in world
    // space, computed during the raycast pass. Use them directly.
    glm::vec3 world_susp_dir = glm::normalize(
        glm::mat3_cast(v.world->warm[v.chassis.idx].rotation) * wc.suspension_dir
    );
 
    return ws.world_axle_pos + world_susp_dir * spring_length;
}
 
// Compute the world-space rotation of wheel i this frame.
// = chassis rotation, then rotate around the suspension axis by steer angle.
// (Wheel spin around its rolling axis is not modelled yet — no angular vel.)
static glm::quat compute_wheel_world_rot(const Vehicle& v, uint32_t i) {
    const WheelConfig& wc = v.config.wheels[i];
 
    glm::quat chassis_rot = v.world->warm[v.chassis.idx].rotation;
 
    if (!wc.steerable) return chassis_rot;
 
    // Steer rotation: rotate around the chassis local Y axis (suspension axis)
    // by the current steer angle. We build this in world space.
    glm::vec3 world_up = chassis_rot * glm::vec3(0.0f, 1.0f, 0.0f);
    glm::quat steer    = glm::angleAxis(v.state.current_steer_angle, world_up);
 
    return steer * chassis_rot;
}
 
// ============================================================
//  spawn_vehicle()
// ============================================================
 
inline Vehicle spawn_vehicle(Engine& engine,
                             PhysicsWorldSoA& pwSOA,
                             VehicleWheelEntities& out_wheel_entities,
                             glm::vec3 spawn_pos = glm::vec3(0.0f, 2.0f, 0.0f),
                             glm::quat spawn_rot = glm::quat(glm::vec3(0.0f))) {
 
    // ---- 1. Build chassis convex hull ----
    //std::vector<glm::vec3> chassis_vertices;
    //std::vector<int> indices;
    //LoadOBJMesh("cube.obj", chassis_vertices, indices);
    auto chassis_vertices = make_chassis_vertices();
    auto polytope         = buildConvexHull(chassis_vertices);
 
    // ---- 2. Create chassis entity ----
    auto chassis_entity = std::make_unique<Entity>(
        spawn_pos,
        spawn_rot,
        glm::vec3(1.0f),
        true,
        "vehicle_chassis"
    );
 
    // ---- 3. Attach chassis mesh ----
    auto mesh = std::make_unique<Mesh>();
    mesh->setModelPath("cube.obj");
    mesh->material.loadTexture("bricks.jpg");
    chassis_entity->addComponent(mesh);
 
    // ---- 4. Attach physics components ----
    auto rigidbody  = std::make_unique<Rigidbody>(polytope.get(), 800.0f);
 
    chassis_entity->addComponent(polytope);
    chassis_entity->addComponent(rigidbody);
 
    // ---- 5. Register with physics world ----
    {
        auto* rb = chassis_entity->getComponent<Rigidbody>();
        chassis_entity->rbID = static_cast<uint32_t>(pwSOA.warm.size());
        pwSOA.addBody(
            rb->mass,
            false,
            chassis_entity->transform.getPosition(),
            chassis_entity->transform.getRotation(),
            rb->inertia_tensor,
            chassis_entity->getComponent<Polytope>(),
            rb->tag
        );
    }
 
    uint32_t chassis_rb_id = chassis_entity->rbID;
    engine.scene->addEntity(chassis_entity);
 
    // ---- 6. Initialise Vehicle struct ----
    Vehicle v{};
    v.world   = &pwSOA;
    v.chassis = { chassis_rb_id };
    v.config  = make_default_vehicle_config();
    v.input   = VehicleInput{};
    v.state   = VehicleState{};
 
    v.state.loco_state              = LocoState::AIRBORNE;
    v.state.boost_remaining         = v.config.drive.boost_duration;
    v.state.jump_cooldown_remaining = 0.0f;
    v.state.time_since_grounded     = 999.0f;
    v.state.grapple.phase           = GrapplePhase::INACTIVE;
 
    for (uint32_t i = 0; i < v.config.wheel_count; ++i)
        v.state.prev_compression[i] = 0.0f;
 
    // ---- 7. Spawn wheel visual entities ----
    //
    // Each wheel is a small cube entity scaled to approximate
    // a disc: (tyre_width, radius*2, radius*2).
    // No Rigidbody, no collision — purely visual.
    //
    // We need spawn_pos/rot to place them at their initial world
    // positions before the first physics step runs. We compute
    // this from config directly (state isn't filled yet, so we
    // can't use compute_wheel_world_pos — do it inline here).
 
    out_wheel_entities.count = v.config.wheel_count;
 
    for (uint32_t i = 0; i < v.config.wheel_count; ++i) {
        const WheelConfig& wc = v.config.wheels[i];
 
        // Initial wheel position: axle_offset pushed down by rest_length
        // (compression = 0 at spawn, spring at natural length).
        glm::vec3 local_wheel_pos = wc.axle_offset
                                  + wc.suspension_dir * wc.rest_length;
        glm::vec3 world_wheel_pos = spawn_pos + spawn_rot * local_wheel_pos;
 
        // Scale: X = tyre_width (the disc's thickness),
        //        Y = Z = diameter (radius * 2).
        // This makes the cube visually approximate a cylinder viewed from the side.
        glm::vec3 wheel_scale = glm::vec3(
            wc.tyre_width,
            wc.radius * 2.0f,
            wc.radius * 2.0f
        );
 
        std::string wheel_name = "vehicle_wheel_" + std::to_string(i);
 
        auto wheel_entity = std::make_unique<Entity>(
            world_wheel_pos,
            spawn_rot,       // matches chassis rotation at spawn
            wheel_scale,
            true,
            wheel_name
        );
 
        // Attach a plain cube mesh — no texture needed for debug vis,
        // but you can swap in a wheel mesh later.
        auto wheel_mesh = std::make_unique<Mesh>();
        wheel_mesh->setModelPath("cube.obj");
        wheel_mesh->material.loadTexture("white.jpg");
        wheel_entity->addComponent(wheel_mesh);
 
        // Store raw pointer before moving into scene.
        // Safe as long as the scene outlives the Vehicle.
        out_wheel_entities.wheels[i] = wheel_entity.get();
 
        engine.scene->addEntity(wheel_entity);
    }
 
    return v;
}
 
// ============================================================
//  vehicle_update_wheel_transforms()
//
//  Call this AFTER vehicle_update() and AFTER pwSOA.step()
//  each frame. Reads the current chassis transform and
//  suspension state, then repositions each wheel entity.
//
//  Must be called on the render thread (or before render),
//  not during the physics step.
// ============================================================
 
inline void vehicle_update_wheel_transforms(const Vehicle& v,
                                            VehicleWheelEntities& we) {
    for (uint32_t i = 0; i < we.count; ++i) {
        if (!we.wheels[i]) continue;
 
        glm::vec3 world_pos = compute_wheel_world_pos(v, i);
        glm::quat world_rot = compute_wheel_world_rot(v, i);
 
        we.wheels[i]->transform.setPosition(world_pos);
        we.wheels[i]->transform.setRotation(world_rot);
    }
}

int main(void) {

	auto engine = Engine(1920, 1080, "compiled_shaders/triangle.vert.spv", "compiled_shaders/triangle.frag.spv");
    HUDQuad q;
    q.color = glm::vec4(1.0f);
    q.rect = glm::vec4(-0.025f / 2, -0.025f, 0.025f, 0.05f);
    q.textureIndex = 0; // solid color

    HudEntity e;
    e.quad = q;

    engine.scene->addHudQuad(e);

    std::vector<int> indices;
    std::vector<glm::vec3> vertices;
    LoadOBJMesh("cube.obj", vertices, indices);
    std::cout << vertices.size() << "\n";

    int count = 0;

    // simple rigidbody
    //auto cube = std::make_unique<Entity>(glm::vec3(1.0f, 1.0f, 1.0f), glm::quat(glm::vec3(45.0f)), glm::vec3(1.0f), true, "cube");
    //auto polytope = buildConvexHull(vertices);
    //auto mesh = std::make_unique<Mesh>();
    //mesh->setModelPath("cube.obj");
    //mesh->material.loadTexture("bricks.jpg");
    //cube->addComponent(mesh);
    //auto rigidbody = std::make_unique<Rigidbody>(polytope.get());
    //cube->addComponent(polytope);
    //cube->addComponent(rigidbody);
    //auto sc1 = std::make_unique<SphereCollider>(1.0f);
    //cube->addComponent(sc1);
    //engine.scene->addEntity(cube);

    // cube1 is the ground
    auto cube1 = std::make_unique<Entity>(glm::vec3(1.0f, 15.0f, 1.0f), glm::quat(glm::vec3(0.0f)), glm::vec3(50.0f, 1.0f, 50.0f), true, "cube1");
    auto polytope1 = buildConvexHull(vertices);
    auto mesh1 = std::make_unique<Mesh>();
    mesh1->setModelPath("cube.obj");
    mesh1->material.loadTexture("bricks.jpg");
    auto rb1 = std::make_unique<Rigidbody>(polytope1.get(), 1.0f);
    rb1->is_static = true;
    auto sc2 = std::make_unique<SphereCollider>(1.0f);
    cube1->addComponent(sc2);
    cube1->addComponent(polytope1);
    cube1->addComponent(rb1);
    cube1->addComponent(mesh1);
    engine.scene->addEntity(cube1);
    auto ground = engine.scene->entities.back().get();

    PointLight light;
    light.color = glm::vec3(1.0f);
    light.intensity = 1000.0f;
    light.position = glm::vec3(0.0f, 11.0f, 0.0f);
    engine.scene->addLight(light);

    //struct WallDesc { glm::vec3 position; glm::vec3 scale; const char* name; };
    //std::vector<WallDesc> wallDescriptions = {
    //    {{6.5f, 13.0f, 1.0f}, {1.0f, 5.0f, 10.0f}, "wall_right"},
    //    {{-4.5f, 13.0f, 1.0f}, {1.0f, 5.0f, 10.0f}, "wall_left"},
    //    {{1.0f, 13.0f, 6.5f}, {10.0f, 5.0f, 1.0f}, "wall_front"},
    //    {{1.0f, 13.0f, -4.5f}, {10.0f, 5.0f, 1.0f}, "wall_back"}
    //};

    //for (auto& desc : wallDescriptions) {
    //    auto wall = std::make_unique<Entity>(desc.position, glm::quat(glm::vec3(0.0f)), desc.scale, true, desc.name);
    //    auto wallMesh = std::make_unique<Mesh>();
    //    wallMesh->setModelPath("cube.obj");
    //    wallMesh->material.loadTexture("bricks.jpg");
    //    auto wallPolytope = buildConvexHull(vertices);
    //    auto wallRb = std::make_unique<Rigidbody>(wallPolytope.get());
    //    wallRb->is_static = true;
    //    auto wallSc = std::make_unique<SphereCollider>(1.0f);
    //    wall->addComponent(wallSc);
    //    wall->addComponent(wallPolytope);
    //    wall->addComponent(wallRb);
    //    wall->addComponent(wallMesh);
    //    engine.scene->addEntity(wall);
    //}

    auto cube2 = std::make_unique<Entity>(glm::vec3(0.0f, 0.0f, 0.0f), glm::quat(glm::vec3(0.0f)), glm::vec3(0.1f), true, "cube2");
    auto mesh2 = std::make_unique<Mesh>();
    mesh2->setModelPath("cube.obj");
    mesh2->material.loadTexture("white.jpg");
    cube2->addComponent(mesh2);
    engine.scene->addEntity(cube2);

    ObjectManipulator m(engine.scene->camera, *engine.scene, engine.window);

    PhysicsWorldSoA pwSOA{};
    for(auto& e : engine.scene->entities) {
        if(e->getComponent<Rigidbody>() != nullptr) {
            auto rb = e->getComponent<Rigidbody>();
            e->rbID = pwSOA.warm.size();
            pwSOA.addBody(rb->mass, rb->is_static, e->transform.getPosition(), e->transform.getRotation(), rb->inertia_tensor, e->getComponent<Polytope>(), rb->tag);
        }
    }

    // ── Rope parameters ──────────────────────────────────────────────────────────
    const int   SEGMENT_COUNT   = 6;
    const float SEGMENT_LENGTH  = 2.0f;
    const float SEGMENT_MASS    = 1000.0f;
    const glm::vec3 ROPE_START  = glm::vec3(0.f, 14.f, 0.f);

    // ── Build segment meshes and rigidbodies ─────────────────────────────────────
   //std::vector<RbHandle> ropeHandles;
////
   //for (int i = 0; i < SEGMENT_COUNT; ++i) {
/////
   //    glm::vec3 pos = ROPE_START + glm::vec3(0.f, -i * SEGMENT_LENGTH, 0.f);
   //    bool isStatic = (i == 0);  // pin the top segment
/////
   //    auto seg = std::make_unique<Entity>(
   //        pos,
   //        glm::quat(glm::vec3(0.f)),
   //        glm::vec3(1.f),
   //        true,
   //        "rope_seg_" + std::to_string(i)
   //    );
/////
   //    // Geometry: a thin capsule-like box for each segment
   //    std::vector<glm::vec3> segVerts;
   //    LoadOBJMesh("cube.obj", segVerts, indices);
   //    auto polytope = buildConvexHull(segVerts);
/////
   //    auto mesh = std::make_unique<Mesh>();
   //    mesh->setModelPath("cube.obj");  // visually just a stretched cube
   //    mesh->material.loadTexture("bricks.jpg");
   //    seg->addComponent(mesh);
/////
   //    auto rb = std::make_unique<Rigidbody>(polytope.get(), SEGMENT_MASS,
   //                                        "rope_seg_" + std::to_string(i),
   //                                        isStatic);
   //    seg->addComponent(polytope);
   //    seg->addComponent(rb);
/////
   //    // Register in PhysicsWorldSoA
   //    auto rbComp = seg->getComponent<Rigidbody>();
   //    seg->rbID = pwSOA.warm.size();
   //    RbHandle handle = pwSOA.addBody(
   //        rbComp->mass,
   //        rbComp->is_static,
   //        pos,
   //        seg->transform.getRotation(),
   //        rbComp->inertia_tensor,
   //        seg->getComponent<Polytope>(),
   //        rbComp->tag
   //    );
   //    ropeHandles.push_back(handle);
/////
   //    engine.scene->addEntity(seg);
   //}

    // ── Connect segments with ball-and-socket joints ──────────────────────────────
    // Anchor point is at the bottom of segment i and the top of segment i+1.
    // In each segment's local space:
    //   bottom = (0, -SEGMENT_LENGTH/2, 0)   <- where it connects to the next
    //   top    = (0, +SEGMENT_LENGTH/2, 0)   <- where it connects to the previous
    //for (int i = 0; i < SEGMENT_COUNT - 1; ++i) {
//
    //    BallSocketConstraint joint;
    //    joint.rb_a = ropeHandles[i].idx;
    //    joint.rb_b = ropeHandles[i + 1].idx;
//
    //    // Bottom of segment i, top of segment i+1
    //    joint.anchor_a_local = glm::vec3(0.f, -SEGMENT_LENGTH * 0.5f, 0.f);
    //    joint.anchor_b_local = glm::vec3(0.f,  SEGMENT_LENGTH * 0.5f, 0.f);
//
    //    joint.beta = 0.15f;   // slightly stiffer for a rope
    //    joint.slop = 0.001f;
//
    //    pwSOA.constraints.emplace_back(joint);
    //}

    // Spawn the player vehicle
    VehicleWheelEntities player_wheel_entities{};
    Vehicle            player_vehicle;
    
    // --- In init ---
    glm::quat spawn_rot = glm::quat(glm::radians(glm::vec3(0.0f, 0.0f, 180.0f)));
    player_vehicle = spawn_vehicle(engine, pwSOA,
                                player_wheel_entities,         // <-- new param
                                glm::vec3(5.0f, 0.0f, 0.0f),
                                spawn_rot);

    
    bool is_playing = false;

    std::function<void()> controller = [&](){

        auto& ent = engine.scene->entities[0];
        glm::vec3 dir{};
        if(engine.isKeyPressedDown(GLFW_KEY_UP)){
            dir = glm::vec3(1.0f, 0.0f, 0.0f);
        }
        
        if(engine.isKeyPressedDown(GLFW_KEY_DOWN)){
            dir = glm::vec3(-1.0f, 0.0f, 0.0f);
        }

        if(engine.isKeyPressedDown(GLFW_KEY_LEFT)){
            dir = glm::vec3(0.0f, 1.0f, 0.0f);
        }

        if(engine.isKeyPressedDown(GLFW_KEY_RIGHT)){
            dir = glm::vec3(0.0f, -1.0f, 0.0f);
        }
        
        if(engine.isKeyPressedDown(GLFW_KEY_8)){
            dir = glm::vec3(0.0f, 0.0f, 1.0f);
        }

        if(engine.isKeyPressedDown(GLFW_KEY_5)){
            dir = glm::vec3(0.0f, 0.0f, -1.0f);
        }

        poll_vehicle_input(engine, player_vehicle.input);
        vehicle_update(player_vehicle, engine.deltaTime);
        update(pwSOA, engine.scene->entities, engine.deltaTime);
        vehicle_update_wheel_transforms(player_vehicle, player_wheel_entities);

        auto gp = ground->transform.getPosition();
        ground->transform.setPosition({pwSOA.warm[player_vehicle.chassis.idx].position.x, gp.y, pwSOA.warm[player_vehicle.chassis.idx].position.z});

        if(engine.isKeyPressed(GLFW_KEY_M)){
            count++;
            auto cloneCube = std::make_unique<Entity>(glm::vec3(1.0f, 1.0f, 1.0f), glm::quat(glm::vec3(45.0f)), glm::vec3(1.0f), true, "cube_clone_" + std::to_string(count));
            //cloneCube->is_gizmo = true;
            //cloneCube->gizmoColor = glm::vec4(1.0f, 1.0f, 1.0f, 0.0f);
            auto cloneMesh = std::make_unique<Mesh>();
            std::string modelPath;
            switch ((count - 1) % 4) {
                case 0: modelPath = "Capsule.obj"; LoadOBJMesh("Capsule.obj", vertices, indices); break;
                //case 1: modelPath = "Cone.obj"; LoadOBJMesh("Cone.obj", vertices, indices); break;
                case 2: modelPath = "icosphere.obj"; LoadOBJMesh("icosphere.obj", vertices, indices); break;
                default: modelPath = "cube.obj"; LoadOBJMesh("cube.obj", vertices, indices); break;
            }
            auto clonePolytope = buildConvexHull(vertices);
            cloneMesh->setModelPath(modelPath);
            cloneMesh->material.loadTexture("bricks.jpg");
            cloneCube->addComponent(cloneMesh);
            auto cloneRigidbody = std::make_unique<Rigidbody>(clonePolytope.get());
            auto cloneSc = std::make_unique<SphereCollider>(1.0f);
            cloneCube->addComponent(cloneSc);
            cloneCube->rbID = pwSOA.warm.size();
            pwSOA.addBody(cloneRigidbody->mass, cloneRigidbody->is_static, cloneCube->transform.getPosition(), cloneCube->transform.getRotation(), cloneRigidbody->inertia_tensor, cloneCube->getComponent<Polytope>(), cloneRigidbody->tag);
            cloneCube->addComponent(clonePolytope);
            cloneCube->addComponent(cloneRigidbody);
            engine.scene->addEntity(cloneCube);
        }

        if (engine.isMouseButtonPressed(GLFW_MOUSE_BUTTON_1)) {
			m.activateMoveMode();
			m.processObjectSelection(engine.getCursorPosition());
		}

		// Process object selection and movement
		m.processObjectMovement(engine.getCursorPosition());
    };  

	engine.run(controller);
	return 0;
}