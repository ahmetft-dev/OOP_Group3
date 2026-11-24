#ifndef SIMENTITY_H
#define SIMENTITY_H

#include "Types.h"

class SimEntity {
private:
    int id;
    Vec2 position;

protected:
    void setPosition(const Vec2& newPosition);

public:
    // Constructor
    SimEntity(int id, const Vec2& position);

    // Virtual destructor
    virtual ~SimEntity() = default;

    // Getters
    int getId() const;
    Vec2 getPosition() const;

    // Pure virtual method
    virtual void update(double dt) = 0;
};

#endif