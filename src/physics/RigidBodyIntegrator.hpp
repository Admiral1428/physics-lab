#ifndef RIGIDBODYINTEGRATOR_HPP
#define RIGIDBODYINTEGRATOR_HPP

#include <vector>
#include "physics/RigidBody.hpp"

class RigidBodyIntegrator 
{
public:
    // using virtual type to allow for integrator swap flexiblity
    virtual ~RigidBodyIntegrator() = default;
    virtual void step(std::vector<std::unique_ptr<RigidBody>>& bodies, float dt) = 0;
};

#endif