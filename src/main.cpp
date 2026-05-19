#define VOLK_IMPLEMENTATION
#include <iostream>
#include <fstream>
//#define DEBUG
#include "../include/VkCalcium.hpp"
#include "../include/collision.hpp"
#include "../include/physics.hpp"
#include "../include/ObjectManipulator.hpp"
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

    auto cube = std::make_unique<Entity>(glm::vec3(1.0f, 1.0f, 1.0f), glm::quat(glm::vec3(45.0f)), glm::vec3(1.0f), true, "cube");
    auto polytope = buildConvexHull(vertices);
    auto mesh = std::make_unique<Mesh>();
    mesh->setModelPath("cube.obj");
    mesh->material.loadTexture("bricks.jpg");
    cube->addComponent(mesh);
    auto rigidbody = std::make_unique<Rigidbody>(polytope.get());
    cube->addComponent(polytope);
    cube->addComponent(rigidbody);
    auto sc1 = std::make_unique<SphereCollider>(1.0f);
    cube->addComponent(sc1);
    engine.scene->addEntity(cube);

    auto cube1 = std::make_unique<Entity>(glm::vec3(1.0f, 15.0f, 1.0f), glm::quat(glm::vec3(0.0f)), glm::vec3(50.0f, 1.0f, 50.0f), true, "cube1");
    auto polytope1 = buildConvexHull(vertices);
    auto mesh1 = std::make_unique<Mesh>();
    mesh1->setModelPath("cube.obj");
    mesh1->material.loadTexture("bricks.jpg");
    auto rb1 = std::make_unique<Rigidbody>(polytope1.get());
    rb1->is_static = true;
    auto sc2 = std::make_unique<SphereCollider>(1.0f);
    cube1->addComponent(sc2);
    cube1->addComponent(polytope1);
    cube1->addComponent(rb1);
    cube1->addComponent(mesh1);
    engine.scene->addEntity(cube1);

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
            pwSOA.addBody(rb->mass, rb->is_static, e->transform.getPosition(), e->transform.getRotation(), rb->inertia_tensor, 0, rb->tag);
        }
    }
    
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

        update(pwSOA, engine.scene->entities, engine.deltaTime);

        if(engine.isKeyPressed(GLFW_KEY_M)){
            count++;
            auto cloneCube = std::make_unique<Entity>(glm::vec3(1.0f, 1.0f, 1.0f), glm::quat(glm::vec3(45.0f)), glm::vec3(1.0f), true, "cube_clone_" + std::to_string(count));
            cloneCube->is_gizmo = true;
            cloneCube->gizmoColor = glm::vec4(1.0f, 1.0f, 1.0f, 0.0f);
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
            pwSOA.addBody(cloneRigidbody->mass, cloneRigidbody->is_static, cloneCube->transform.getPosition(), cloneCube->transform.getRotation(), cloneRigidbody->inertia_tensor, 0, cloneRigidbody->tag);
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