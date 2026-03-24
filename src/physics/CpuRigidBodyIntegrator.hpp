#ifndef CPURIGIDBODYINTEGRATOR_HPP
#define CPURIGIDBODYINTEGRATOR_HPP

#include <vector>
#include <memory>
#include "physics/RigidBodyIntegrator.hpp"

class CpuRigidBodyIntegrator : public RigidBodyIntegrator 
{
public:
    void step(std::vector<std::unique_ptr<RigidBody>>& bodies, float dt) override;
};


#endif