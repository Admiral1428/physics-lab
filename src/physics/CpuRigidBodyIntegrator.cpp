#include <vector>
#include "physics/RigidBody.hpp"
#include "physics/CpuRigidBodyIntegrator.hpp"

void CpuRigidBodyIntegrator::step(std::vector<std::unique_ptr<RigidBody>>& bodies, float dt)
{ 
    for (auto &ptr: bodies) 
    {
        RigidBody* b = ptr.get();
        
        auto& pos_previous = b->getPositionPrevious();
        auto& pos = b->getPosition();
        auto& vel = b->getVelocity();
        auto& forces = b->getForces();
        auto& angle_previous = b->getAnglePrevious();
        auto& angle = b->getAngle();
        auto& omega = b->getOmega();
        auto& moments = b->getMoments();
        auto inv_mass = b->getInvMass();
        auto inv_inertia = b->getInvInertia();

        // Set previous position and angle before updating
        pos_previous = pos;
        angle_previous = angle;

        Eigen::Vector2f accel = forces * inv_mass;
        float alpha = moments * inv_inertia;

        // Semi Implicit Euler:
        vel += accel * dt;
        pos += vel * dt;
        omega += alpha * dt;
        angle += omega * dt;

        // Reset sum of forces and moments
        forces.setZero();
        moments = 0.0f;
    }
}

