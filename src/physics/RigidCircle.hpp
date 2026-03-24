#ifndef RIGIDCIRCLE_HPP
#define RIGIDCIRCLE_HPP

#include <Eigen/Dense>
#include "physics/RigidBody.hpp"
#include "core/constants.hpp"

class RigidCircle : public RigidBody
{
public:
    RigidCircle(
        Eigen::Vector2f pos = Eigen::Vector2f::Zero(),
        Eigen::Vector2f vel = Eigen::Vector2f::Zero(),
        float angle = 0.0f,
        float omega = 0.0f,
        float mass = Constants::BODY_MASS, 
        float inertia = Constants::BODY_INERTIA,
        float mu = Constants::BODY_MU,
        float restitution = Constants::BODY_RESTITUTION,
        CoreTypes::Color color = Constants::BLUE,
        float radius = 1.0f
    );

    // Const getters
    float getRadius() const;

private:
    // Physical properties
    float radius;
};

#endif