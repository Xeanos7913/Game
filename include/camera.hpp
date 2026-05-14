#pragma once

#include "VkCalcium.hpp"
#include "component.hpp"

struct CameraComponent : public Component {
    glm::mat3 view;
    glm::mat3 projection;

    glm::vec3 Up;
    glm::vec3 Right;
    glm::vec3 WorldUp;
    float Yaw;
    float Pitch;

    float MovementSpeed;
    float MouseSensitivity;

    glm::vec3 Front;
    glm::vec3 Position; // position in entity's local space
    float Zoom;

    CameraComponent(glm::vec3 position, glm::vec3 up, float yaw, float pitch) : Component(ComponentType::CAMERA), Front(glm::vec3(0.0f, 0.0f, -1.0f)), MovementSpeed(25.5f), MouseSensitivity(0.1f), Zoom(50.0f) {
        Position = position;
        WorldUp = up;
        Yaw = yaw;
        Pitch = pitch;
        updateCameraVectors();
    }

    CameraComponent() : Component(ComponentType::CAMERA) {};

    glm::mat4 GetViewMatrix() const {
        return glm::lookAt(Position, Position + Front, Up);
    }

    glm::mat4 GetProjectionMatrix(float windowHeight, float windowWidth, float FOV) {
        return glm::perspective(glm::radians(FOV), windowWidth / windowHeight, 1000.0f, 1.0f);
    }

    glm::mat4 GetProjectionMatrixReverse(float windowHeight, float windowWidth, float FOV) {
        glm::mat4 projectionMatrix = glm::perspective(glm::radians(FOV), windowWidth / windowHeight, 1000.0f, 1.0f);
        return projectionMatrix;
    }

    glm::mat4 GetOrthogonalMatrix(float windowHeight, float windowWidth, float FOV) {
        float aspectRatio = windowWidth / windowHeight;
        float orthoHeight = FOV;
        float orthoWidth = FOV * aspectRatio;
        return glm::ortho<float>(-120, 120, -120, 120, -500, 500);
    }

    void updateCameraVectors() {
        glm::vec3 front;
        front.x = cos(glm::radians(Yaw)) * cos(glm::radians(Pitch));
        front.y = sin(glm::radians(Pitch));
        front.z = sin(glm::radians(Yaw)) * cos(glm::radians(Pitch));
        Front = glm::normalize(front);

        Right = glm::normalize(glm::cross(Front, WorldUp));
        Up = glm::normalize(glm::cross(Right, Front));
    }
    
};