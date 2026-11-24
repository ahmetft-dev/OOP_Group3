#include <iostream>
#include "core/SimEntity.h"

using namespace std;

// Temporary derived class for testing
class TestEntity : public SimEntity {
public:
    TestEntity(int id, const Vec2& position)
        : SimEntity(id, position) {
    }

    void update(double dt) override {
        Vec2 velocity = {3.0, 4.0};

        setPosition(getPosition() + velocity * dt);
    }
};

int main() {
    TestEntity entity(1, {10.0, 20.0});

    cout << "Entity ID: " << entity.getId() << endl;

    Vec2 position = entity.getPosition();

    cout << "Initial position: "
         << position.x << ", "
         << position.y << endl;

    SimEntity& base = entity;

    base.update(2.0);

    position = entity.getPosition();

    cout << "Updated position: "
         << position.x << ", "
         << position.y << endl;

    if (position.x != 16.0 || position.y != 28.0) {
        cerr << "Test failed!" << endl;
        return 1;
    }

    cout << "Core test passed!" << endl;

    return 0;
}