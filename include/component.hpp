#pragma once

struct Entity;

enum class ComponentType {
    MESH_RENDERER,
    RIGIDBODY,
    COLLIDER,
    CAMERA,
    SELECTOR
};

struct Component {
    Entity* owner;
    ComponentType type;

    Component(ComponentType type) : type(type){}

    Entity* getOwner(){
        return owner;
    }

    virtual void serialize(std::string& stream) = 0;
    virtual void deserialize(std::string& stream) = 0;

    virtual ~Component(){}
};

struct System {
    ComponentType type;

    virtual void process(Component* component) {
        // overridable
    }
};