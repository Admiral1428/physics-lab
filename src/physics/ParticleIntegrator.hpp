#ifndef PARTICLEINTEGRATOR_HPP
#define PARTICLEINTEGRATOR_HPP

#include <vector>
#include "physics/Particle.hpp"

class ParticleIntegrator 
{
public:
    // using virtual type to allow for integrator swap flexiblity
    virtual ~ParticleIntegrator() = default;
    virtual void step(std::vector<Particle>& particles, float dt) = 0;
};

#endif