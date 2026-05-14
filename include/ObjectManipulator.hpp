#pragma once

#include <GLFW/glfw3.h>
#include "VkCalcium.hpp"
#include <glm/glm.hpp>
#include <chrono>
#include <functional>

class ObjectManipulator {
private:
    Camera& camera;
    Scene& myScene;
    GLFWwindow* window;
    bool selecting = false;
    bool moveMode = false;
    std::function<void()> callbackFunc;

    Entity* selectingObject = nullptr;

    glm::vec3 selectedPlaneNormal;
    glm::vec3 offsetFromHitToCenter;
    float hitDistance = 0.0f;
    std::chrono::time_point<std::chrono::steady_clock> selectionStartTime;
    glm::vec3 initialObjectPosition;
    float moveModeActivationTime = 0.05f;

    glm::vec3 calculatePlaneIntersection(glm::vec2 mousePos, glm::vec3 planeNormal, glm::vec3 planeOrigin){
        glm::vec3 rayDir = getRayDirection(camera, mousePos.x, mousePos.y, 1920.0f, 1080.0f);
        glm::vec3 rayOrigin = camera.Position;

        float denom = glm::dot(planeNormal, rayDir);
        if (abs(denom) > 1e-6) {
            float t = glm::dot((planeOrigin - rayOrigin), planeNormal) / denom;
            return rayOrigin + t * rayDir;
        }
        return selectingObject->getComponent<Transform>()->getPosition();
    }
    bool checkMoveModeActivation(){
        auto now = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - selectionStartTime).count();
        return duration >= moveModeActivationTime * 1000;
    }

public:
    ObjectManipulator(Camera& cam, Scene& scene, GLFWwindow* window): camera(cam), myScene(scene), window(window) {}

    void processObjectSelection(glm::vec2 cursorPosition){
        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_1) == GLFW_PRESS) {
            auto ray = myScene.RayCast(camera.Position, getRayDirection(camera, cursorPosition.x, cursorPosition.y, 1920.0f, 1080.0f), 100.0);
            if (ray.hit) {
                selecting = true;
                selectingObject = ray.hitObject;
                //callbackFunc();
                hitDistance = ray.hitDistance;
                selectionStartTime = std::chrono::steady_clock::now();
                glm::vec3 hitPosition = camera.Position + getRayDirection(camera, cursorPosition.x, cursorPosition.y, 1090, 1080) * hitDistance;
                offsetFromHitToCenter = selectingObject->transform.getPosition() - hitPosition;

                std::cout << selectingObject->ID << std::endl;
            }
            else {
                selecting = false;
                selectingObject = nullptr;
            }
        }
    }

    void processObjectMovement(glm::vec2 mousePos) {
        if (moveMode && selecting) {
            glm::vec3 newPosition = calculatePlaneIntersection(mousePos, selectedPlaneNormal, selectingObject->transform.getPosition());

            myScene.getEntityByID(selectingObject->ID)->transform.setPosition(newPosition);
        }

        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_1) == GLFW_RELEASE) {
            moveMode = false;
        }
    }
    void activateMoveMode(){
        if (selectingObject != nullptr && myScene.getEntityByID(selectingObject->ID) != nullptr) {
            // Check if the object has a parent
            std::shared_ptr<Transform> parentTransform = nullptr;

            glm::vec3 xyPlaneNormal = glm::vec3(0.0f, 0.0f, 1.0f);
            glm::vec3 xzPlaneNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 zyPlaneNormal = glm::vec3(1.0f, 0.0f, 0.0f);

            // If the selected object has a parent, transform the planes into the parent's local space
            if (parentTransform) {
                glm::mat4 parentRotationMatrix = glm::mat4(1.0f);
                parentRotationMatrix = glm::rotate(parentRotationMatrix, glm::radians(parentTransform->getRotation().x), glm::vec3(1.0f, 0.0f, 0.0f));
                parentRotationMatrix = glm::rotate(parentRotationMatrix, glm::radians(parentTransform->getRotation().y), glm::vec3(0.0f, 1.0f, 0.0f));
                parentRotationMatrix = glm::rotate(parentRotationMatrix, glm::radians(parentTransform->getRotation().z), glm::vec3(0.0f, 0.0f, 1.0f));

                // Transform the plane normals into the parent's local space
                xyPlaneNormal = glm::vec3(parentRotationMatrix * glm::vec4(xyPlaneNormal, 0.0f));
                xzPlaneNormal = glm::vec3(parentRotationMatrix * glm::vec4(xzPlaneNormal, 0.0f));
                zyPlaneNormal = glm::vec3(parentRotationMatrix * glm::vec4(zyPlaneNormal, 0.0f));
            }

            // Update plane selection based on camera orientation
            float dotXY = glm::abs(glm::dot(camera.Front, xyPlaneNormal));
            float dotXZ = glm::abs(glm::dot(camera.Front, xzPlaneNormal));
            float dotZY = glm::abs(glm::dot(camera.Front, zyPlaneNormal));

            if (dotXY > dotXZ && dotXY > dotZY) {
                selectedPlaneNormal = xyPlaneNormal;
                std::cout << "XY plane selected!" << std::endl;
            }
            else if (dotXZ > dotXY && dotXZ > dotZY) {
                selectedPlaneNormal = xzPlaneNormal;
                std::cout << "XZ plane selected!" << std::endl;
            }
            else {
                selectedPlaneNormal = zyPlaneNormal;
                std::cout << "ZY plane selected!" << std::endl;
            }

            moveMode = true;
            initialObjectPosition = selectingObject->transform.getPosition();
        }
    }

    glm::vec3 getRayDirection(Camera& camera, float mouseX, float mouseY, float width, float height) {
        float x = (2.0f * mouseX) / width - 1.0f;
        float y = (2.0f * mouseY) / height - 1.0f;  // Vulkan: no flip, Y increases downward in both screen and NDC
        float z = 1.0f;

        glm::vec4 rayClip(x, y, -1.0f, 1.0f);

        glm::mat4 projection = glm::perspective(glm::radians(camera.Zoom), width / height, 0.1f, 100.0f);
        glm::vec4 rayEye = glm::inverse(projection) * rayClip;
        rayEye = glm::vec4(rayEye.x, rayEye.y, -1.0f, 0.0f);

        glm::vec3 rayWorld = glm::vec3(glm::inverse(camera.GetViewMatrix()) * rayEye);
        return glm::normalize(rayWorld);
    }

    template<typename func, typename ...Args>
    void callback(func&& funcToCall, Args&&... args) {
        callbackFunc = [&funcToCall, &...capturedArgs = args]() mutable {
            std::invoke(funcToCall, capturedArgs...);
            };
    }

    Entity* hitObject() {
        return selectingObject;
    }
};