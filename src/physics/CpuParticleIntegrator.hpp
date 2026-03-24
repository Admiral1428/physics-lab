#ifndef CPUPARTICLEINTEGRATOR_HPP
#define CPUPARTICLEINTEGRATOR_HPP

#include <vector>
#include "physics/ParticleIntegrator.hpp"

class CpuParticleIntegrator : public ParticleIntegrator
{
public:
    void step(std::vector<Particle>& particles, float dt) override;
};


#endif