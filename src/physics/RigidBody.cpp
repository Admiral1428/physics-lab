#include "physics/RigidBody.hpp"
#include "core/Logger.hpp"
#include "core/types.hpp"
#include <stdexcept>


RigidBody::RigidBody(
    Eigen::Vector2f _pos,
    Eigen::Vector2f _vel,
    float _angle,
    float _omega,
    float _mass, 
    float _inertia,
    float _mu,
    float _restitution,
    CoreTypes::Color _color
)
    : pos_previous(_pos)
    , pos(_pos)
    , vel(_vel)
    , angle(_angle)
    , omega(_omega)
    , mass(_mass)
    , inertia(_inertia)
    , mu(_mu)
    , restitution(_restitution)
    , color(_color)
{
    forces = Eigen::Vector2f::Zero();
    moments = 0.0f;
    if (_mass > 0)
    {
        inv_mass = 1/_mass;
    }
    else
    {
        Logger::error("Invalid RigidBody mass: " + std::to_string(mass));
        throw std::runtime_error("Mass must be greater than zero for a RigidBody.");
    }
    if (_inertia > 0)
    {
        inv_inertia = 1/_inertia;
    }
    else
    {
        Logger::error("Invalid RigidBody inertia: " + std::to_string(inertia));
        throw std::runtime_error("Inertia must be greater than zero for a RigidBody.");
    }
}

Eigen::Vector2f& RigidBody::getPositionPrevious()
{
    return pos_previous; 
}

Eigen::Vector2f& RigidBody::getPosition()
{
    return pos; 
}
    
Eigen::Vector2f& RigidBody::getVelocity()
{
    return vel;
}

Eigen::Vector2f& RigidBody::getForces()
{
    return forces;
}

float& RigidBody::getMoments()
{
    return moments;
}

float & RigidBody::getAnglePrevious()
{
    return angle_previous;
}

float & RigidBody::getAngle()
{
    return angle;
}

float & RigidBody::getOmega()
{
    return omega;
}

const Eigen::Vector2f& RigidBody::getPositionPrevious() const
{
    return pos_previous; 
}

const Eigen::Vector2f& RigidBody::getPosition() const
{
    return pos; 
}

float RigidBody::getMass() const
{ 
    return mass;
} 

float RigidBody::getInvMass() const
{ 
    return inv_mass; 
} 
    
float RigidBody::getInertia() const 
{ 
    return inertia;
} 

float RigidBody::getInvInertia() const 
{ 
    return inv_inertia;
} 

float RigidBody::getMu() const
{
    return mu;
} 

float RigidBody::getRestituion() const
{
    return restitution;
} 

const CoreTypes::Color& RigidBody::getColor() const
{
    return color;
} 

void RigidBody::applyForce(const Eigen::Vector2f& f)
{
    forces += f;
}

void RigidBody::applyMoment(const float& m)
{
    moments += m;
}