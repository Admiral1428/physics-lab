#ifndef SCENELOADER_HPP
#define SCENELOADER_HPP

#include <string>
#include <vector>
#include "physics/Particle.hpp"
#include "physics/RigidCircle.hpp"

std::vector<Particle> loadParticles(const std::string& filename);
std::vector<RigidCircle> loadRigidCircles(const std::string& filename);

#endif