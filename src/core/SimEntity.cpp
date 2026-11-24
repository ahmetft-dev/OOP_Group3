#include "core/SimEntity.h"

// Constructor
SimEntity::SimEntity(int id, const Vec2& position)
    : id(id), position(position) {
}

// Getter
int SimEntity::getId() const {
    return id;
}

// Getter
Vec2 SimEntity::getPosition() const {
    return position;
}

// Protected setter
void SimEntity::setPosition(const Vec2& newPosition) {
    position = newPosition;
}