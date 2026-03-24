#ifndef PHYSICSSYSTEM_HPP
#define PHYSICSSYSTEM_HPP

#include <vector>
#include <memory>
#include "physics/Particle.hpp"
#include "physics/RigidBody.hpp"
#include "physics/RigidCircle.hpp"
#include "physics/ParticleIntegrator.hpp"
#include "physics/RigidBodyIntegrator.hpp"

class PhysicsSystem 
{
public:
    PhysicsSystem(std::unique_ptr<ParticleIntegrator> particle_integrator, std::unique_ptr<RigidBodyIntegrator> rigid_body_integrator);

    void addParticle(const Particle& p);
    void addRigidCircle(const RigidCircle& c);
    std::vector<Particle>& getParticles();
    std::vector<std::unique_ptr<RigidBody>>& getRigidBodies();
    void update(float dt);

private:
    void applyGravity();
    void checkScreenCollisions();
    size_t hashCell(int x, int y);
    void addParticlesToGrid();
    void checkParticleCollisions(const bool & do_normal_impulse);

    // Particle-Particle
    bool checkCollision(const Particle& A, const Particle& B);
    void resolveCollision(Particle& A, Particle& B, const bool & do_normal_impulse);

    // Particle-RigidCircle
    bool checkCollision(const Particle& p, const RigidCircle& c);
    void resolveCollision(Particle& p, RigidCircle& c, bool do_normal_impulse);

    // RigidCircle-RigidCircle
    bool checkCollision(const RigidCircle& A, const RigidCircle& B);
    void resolveCollision(RigidCircle& A, RigidCircle& B, bool do_normal_impulse);

    void stabilizeFloorContact();

    std::vector<Particle> particles;
    std::vector<std::unique_ptr<RigidBody>> rigid_bodies;
    std::unique_ptr<ParticleIntegrator> particle_integrator;
    std::unique_ptr<RigidBodyIntegrator> rigid_body_integrator;
    std::unordered_map<size_t, std::vector<Particle*>> grid;
};

#endif
