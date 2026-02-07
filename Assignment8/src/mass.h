#ifndef MASS_H
#define MASS_H

#include "CGL/CGL.h"
#include "CGL/vector2D.h"

using namespace CGL;

struct Mass {
  Mass(Vector2D position, float mass, bool pinned)
      : start_position(position), position(position), last_position(position),
        mass(mass), pinned(pinned) {}

  float mass;
  bool pinned; //是否固定,对于节点应当设定为真

  Vector2D start_position;
  Vector2D position;

  // explicit Verlet integration

  Vector2D last_position; //对应其中的x(t - 1)

  // explicit Euler integration

  Vector2D velocity;
  Vector2D forces;
};

#endif /* MASS_H */
