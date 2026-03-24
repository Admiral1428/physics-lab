#ifndef RIGIDBODY_HPP
#define RIGIDBODY_HPP

#include <Eigen/Dense>
#include "core/constants.hpp"

class RigidBody
{
public:
    RigidBody(
        Eigen::Vector2f pos = Eigen::Vector2f::Zero(),
        Eigen::Vector2f vel = Eigen::Vector2f::Zero(),
        float angle = 0.0f,
        float omega = 0.0f,
        float mass = Constants::BODY_MASS, 
        float inertia = Constants::BODY_INERTIA,
        float mu = Constants::BODY_MU,
        float restitution = Constants::BODY_RESTITUTION,
        CoreTypes::Color color = Constants::BLUE
    );
    virtual ~RigidBody() = default;   // <-- REQUIRED for dynamic_cast

    // Non-const getters (intended modification)
    Eigen::Vector2f& getPositionPrevious();
    Eigen::Vector2f& getPosition();
    Eigen::Vector2f& getVelocity();
    Eigen::Vector2f& getForces();
    float& getMoments();
    float& getAnglePrevious();
    float& getAngle();
    float& getOmega();

    // Const getters
    const Eigen::Vector2f& getPositionPrevious() const;
    const Eigen::Vector2f& getPosition() const;
    float getMass() const; 
    float getInvMass() const; 
    float getInertia() const; 
    float getInvInertia() const; 
    float getMu() const; 
    float getRestituion() const; 
    const CoreTypes::Color& getColor() const;

    void applyForce(const Eigen::Vector2f& f);
    void applyMoment(const float& m);

private:
    // Physical state
    Eigen::Vector2f pos_previous;
    Eigen::Vector2f pos;
    Eigen::Vector2f vel;
    Eigen::Vector2f forces;
    float angle_previous;
    float angle;
    float omega;
    float moments;

    // Physical properties
    float mass;
    float inv_mass;
    float inertia;
    float inv_inertia;
    float mu;
    float restitution;
    CoreTypes::Color color;
};

#endif