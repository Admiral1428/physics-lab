#include "physics/RigidCircle.hpp"
#include "core/Logger.hpp"
#include "core/types.hpp"
#include <stdexcept>


RigidCircle::RigidCircle(
    Eigen::Vector2f _pos,
    Eigen::Vector2f _vel,
    float _angle,
    float _omega,
    float _mass, 
    float _inertia,
    float _mu,
    float _restitution,
    CoreTypes::Color _color,
    float _radius
)
    : RigidBody(
        _pos,
        _vel,
        _angle,
        _omega,
        _mass,
        _inertia,
        _mu,
        _restitution,
        _color
    )
    , radius(_radius)
{}

float RigidCircle::getRadius() const
{
    return radius;
}