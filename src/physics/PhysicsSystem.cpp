#include <vector>
#include "physics/PhysicsSystem.hpp"
#include "core/constants.hpp"

PhysicsSystem::PhysicsSystem(
    std::unique_ptr<ParticleIntegrator> particle_integrator,
    std::unique_ptr<RigidBodyIntegrator> rigid_body_integrator)
    : particle_integrator(std::move(particle_integrator)),
      rigid_body_integrator(std::move(rigid_body_integrator))
{}


void PhysicsSystem::addParticle(const Particle& p) 
{
    particles.push_back(p);
}

void PhysicsSystem::addRigidCircle(const RigidCircle& c) 
{
    rigid_bodies.push_back(std::make_unique<RigidCircle>(c));
}

std::vector<Particle>& PhysicsSystem::getParticles()
{
    return particles;
}

std::vector<std::unique_ptr<RigidBody>>& PhysicsSystem::getRigidBodies()
{
    return rigid_bodies;
}

void PhysicsSystem::update(float dt) 
{
    applyGravity();
    particle_integrator->step(particles, dt);
    rigid_body_integrator->step(rigid_bodies, dt);

    // Multiple solver passes to help with collision detection stability
    for (int i = 0; i < Constants::SOLVER_ITERS; ++i)
    {
        addParticlesToGrid();
        checkParticleCollisions(true);
        checkScreenCollisions();
    }

    stabilizeFloorContact();

    // Particle-Particle
    for (auto& p : particles)
    {
        p.getPositionPrevious() = p.getPosition();
    }

    // Particle-RigidCircle
    for (auto& p : particles)
    {
        for (auto& rb : rigid_bodies)
        {
            auto* c = dynamic_cast<RigidCircle*>(rb.get());
            if (!c) continue;

            if (checkCollision(p, *c))
                resolveCollision(p, *c, true);
        }
    }

    // RigidCircle-RigidCircle
    for (size_t i = 0; i < rigid_bodies.size(); ++i)
    {
        auto* A = dynamic_cast<RigidCircle*>(rigid_bodies[i].get());
        if (!A) continue;

        for (size_t j = i+1; j < rigid_bodies.size(); ++j)
        {
            auto* B = dynamic_cast<RigidCircle*>(rigid_bodies[j].get());
            if (!B) continue;

            if (checkCollision(*A, *B))
                resolveCollision(*A, *B, true);
        }
    }


    for (auto& rb : rigid_bodies)
    {
        rb->getPositionPrevious() = rb->getPosition();
        rb->getAnglePrevious() = rb->getAngle();
    }

}

void PhysicsSystem::applyGravity() 
{
    for (auto& p : particles) 
    {
        p.getForces() += Eigen::Vector2f(0.0f, Constants::GRAV * p.getMass());
    }

    for (auto& rb : rigid_bodies) 
    {
        rb->getForces() += Eigen::Vector2f(0.0f, Constants::GRAV * rb->getMass());
    }
}

void PhysicsSystem::checkScreenCollisions()
{
    float half_w = (Constants::RENDER_RES.width  * 0.5f) / Constants::PIXELS_PER_METER;
    float half_h = (Constants::RENDER_RES.height * 0.5f) / Constants::PIXELS_PER_METER;

    // Particles
    for (auto& p : particles)
    {
        auto &pos = p.getPosition();
        auto &vel = p.getVelocity();
        float radius = p.getRadius();
        float restitution = p.getRestituion();
        float mu = p.getMu();

        // left wall
        if (pos[0] - radius < -half_w) 
        {
            pos[0] = -half_w + radius;       // positional correction
            vel[0] = -vel[0] * restitution;  // bounce 
            vel[1] *= (1.0f - mu);          // friction
        }

        // right wall
        if (pos[0] + radius > half_w)
        {
            pos[0] = half_w - radius;
            vel[0] = -vel[0] * restitution;
            vel[1] *= (1.0f - mu);
        }

        // bottom wall (floor)
        if (pos[1] + radius > half_h)
        {
            pos[1] = half_h - radius;
            vel[1] = -vel[1] * restitution;
            vel[0] *= (1.0f - mu);
        }

        // top wall (ceiling)
        if (pos[1] - radius < -half_h)
        {
            pos[1] = -half_h + radius;
            vel[1] = -vel[1] * restitution;
            vel[0] *= (1.0f - mu);
        }

    }

    // RigidCircle rigid bodies
    for (auto& rb : rigid_bodies)
    {
        auto* rc = dynamic_cast<RigidCircle*>(rb.get());
        if (!rc) continue;

        auto& pos     = rc->getPosition();
        auto& vel     = rc->getVelocity();
        auto& omega   = rc->getOmega();
        auto& forces  = rc->getForces();
        auto& moments = rc->getMoments();

        float radius      = rc->getRadius();
        float restitution = rc->getRestituion();
        float mu          = rc->getMu();
        float mass        = rc->getMass();
        float inertia     = rc->getInertia();

        auto applyContact = [&](const Eigen::Vector2f& normal,
                                const Eigen::Vector2f& tangent,
                                const Eigen::Vector2f& r_contact)
        {
            // contact point velocity: v + ω × r
            Eigen::Vector2f v_contact = vel + Eigen::Vector2f(-omega * r_contact.y(),
                                                            omega * r_contact.x());

            float v_n = v_contact.dot(normal);
            float v_t = v_contact.dot(tangent);

            // if separating, skip
            if (v_n > 0.0f)
                return;

            // determine normal impulse
            float r_cross_n = r_contact.x() * normal.y() - r_contact.y() * normal.x();
            float denom_n   = (1.0f / mass) + (r_cross_n * r_cross_n) / inertia;

            float J_n = -(1.0f + restitution) * v_n / denom_n;

            Eigen::Vector2f impulse_n = J_n * normal;

            // apply normal impulse
            vel += impulse_n / mass;
            omega += (r_contact.x() * impulse_n.y() - r_contact.y() * impulse_n.x()) / inertia;

            // recompute contact velocity after normal impulse
            v_contact = vel + Eigen::Vector2f(-omega * r_contact.y(),
                                            omega * r_contact.x());
            v_t = v_contact.dot(tangent);

            // tangential impulse (Coulomb friction)
            float r_cross_t = r_contact.x() * tangent.y() - r_contact.y() * tangent.x();
            float denom_t   = (1.0f / mass) + (r_cross_t * r_cross_t) / inertia;

            float J_t = -v_t / denom_t;

            // Coulomb clamp
            float maxFriction = mu * std::abs(J_n);
            J_t = std::clamp(J_t, -maxFriction, maxFriction);

            Eigen::Vector2f impulse_t = J_t * tangent;

            // apply tangential impulse
            vel += impulse_t / mass;
            omega += (r_contact.x() * impulse_t.y() - r_contact.y() * impulse_t.x()) / inertia;
        };

        // left wall
        if (pos.x() - radius < -half_w)
        {
            pos.x() = -half_w + radius;

            Eigen::Vector2f normal(1.0f, 0.0f);   // wall pushes right
            Eigen::Vector2f tangent(0.0f, 1.0f);  // up
            Eigen::Vector2f r_contact(-radius, 0.0f);

            applyContact(normal, tangent, r_contact);
        }

        // right wall
        if (pos.x() + radius > half_w)
        {
            pos.x() = half_w - radius;

            Eigen::Vector2f normal(-1.0f, 0.0f);  // wall pushes left
            Eigen::Vector2f tangent(0.0f, 1.0f);
            Eigen::Vector2f r_contact(radius, 0.0f);

            applyContact(normal, tangent, r_contact);
        }

        // bottom wall
        if (pos.y() + radius > half_h)
        {
            pos.y() = half_h - radius;

            Eigen::Vector2f normal(0.0f, -1.0f);  // wall pushes up
            Eigen::Vector2f tangent(1.0f, 0.0f);
            Eigen::Vector2f r_contact(0.0f, radius);

            applyContact(normal, tangent, r_contact);
        }

        // top wall
        if (pos.y() - radius < -half_h)
        {
            pos.y() = -half_h + radius;

            Eigen::Vector2f normal(0.0f, 1.0f);   // wall pushes down
            Eigen::Vector2f tangent(1.0f, 0.0f);
            Eigen::Vector2f r_contact(0.0f, -radius);

            applyContact(normal, tangent, r_contact);
        }
    }
}

size_t PhysicsSystem::hashCell(int x, int y) 
{
    // Large primes to spread inputs far apart in hash space
    const size_t p1 = 73856093;
    const size_t p2 = 19349663;
    return (size_t(x) * p1) ^ (size_t(y) * p2);
}

void PhysicsSystem::addParticlesToGrid()
{
    grid.clear();
    auto cellSize = Constants::CELL_SIZE;

    for (auto & p: particles)
    {
        auto &pos = p.getPosition();
        int cell_x = int(floor(pos[0] / cellSize));
        int cell_y = int(floor(pos[1] / cellSize));

        size_t cellKey = hashCell(cell_x, cell_y);

        grid[cellKey].push_back(&p); 
    }
}

void PhysicsSystem::checkParticleCollisions(const bool & do_normal_impulse)
{
    auto cellSize = Constants::CELL_SIZE;

    for (auto& A : particles)
    {
        const auto& posA = A.getPosition();
        int cellX = int(floor(posA[0] / cellSize));
        int cellY = int(floor(posA[1] / cellSize));

        // Check current cell + neighbors
        for (auto& off : Constants::OFFSETS)
        {
            int nx = cellX + off[0];
            int ny = cellY + off[1];

            size_t key = hashCell(nx, ny);

            auto it = grid.find(key);
            if (it == grid.end())
                continue;

            // Check against all particles in this bucket
            for (Particle* B : it->second)
            {
                /* avoid repetitive checks and self (only resolve 
                when the memory address of A is before B.) */
                if (&A >= B)
                    continue; 

                if (checkCollision(A, *B))
                {
                    resolveCollision(A, *B, do_normal_impulse);
                }
            }
        }
    }
}

// Particle-Particle
bool PhysicsSystem::checkCollision(const Particle& A, const Particle& B)
{
    auto& posA = A.getPosition();
    auto& posB = B.getPosition();

    auto radA = A.getRadius();
    auto radB = B.getRadius();

    /* Get Euclidean distance between Particles 
    (squared norm less expensive than sqrt) */
    auto delta = posB-posA;
    auto dist_squared = delta.squaredNorm();

    auto radSum = radA + radB;

    // If distance less than sum of radii, collision occured
    if (dist_squared < radSum * radSum)
    {
        return true;
    }
    return false;
}

// Particle-Particle
void PhysicsSystem::resolveCollision(Particle& A, Particle& B, const bool & do_normal_impulse)
{
    auto& posA = A.getPosition();
    auto& posB = B.getPosition();

    auto& velA = A.getVelocity();
    auto& velB = B.getVelocity();

    float radA = A.getRadius();
    float radB = B.getRadius();

    float inv_massA = A.getInvMass();
    float inv_massB = B.getInvMass();

    float restA = A.getRestituion();
    float restB = B.getRestituion();

    // Relative position
    Eigen::Vector2f delta = posB - posA;
    float dist = delta.norm();

    // Collision normal with stable fallback
    Eigen::Vector2f coll_normal;
    if (dist > 1e-8f)
        coll_normal = delta / dist;
    else
        coll_normal = Eigen::Vector2f(1.0f, 0.0f); // deterministic fallback

    float radSum = radA + radB;
    float penetration = radSum - dist;

    // If no penetration, no action
    if (penetration <= 0.0f)
        return;

    // Relative velocity
    Eigen::Vector2f vel_rel = velB - velA;

    // Ensure normal points from A to B against relative motion
    if (vel_rel.dot(coll_normal) > 0.0f)
        coll_normal = -coll_normal;

    float vel_rel_normal = vel_rel.dot(coll_normal);

    // Impulse: only if approaching (not separating) and only if specified
    if (do_normal_impulse && vel_rel_normal < 0.0f)
    {
        float e = std::min(restA, restB);

        float j = -(1.0f + e) * vel_rel_normal / (inv_massA + inv_massB);
        Eigen::Vector2f j_vec = j * coll_normal;

        velA -= j_vec * inv_massA;
        velB += j_vec * inv_massB;
    }

    // Positional correction: always if penetration > 0
    penetration = std::min(penetration, Constants::PARTICLE_CLAMP_PEN * radSum);

    float correction = std::max(penetration - Constants::PARTICLE_SLOP, 0.0f) * Constants::PARTICLE_PCT;
    correction = std::min(correction, Constants::PARTICLE_CLAMP_CORR * radSum);

    Eigen::Vector2f corr_vec = correction * coll_normal;

    float invMassSum = inv_massA + inv_massB;
    if (invMassSum > 0.0f)
    {
        posA -= corr_vec * (inv_massA / invMassSum);
        posB += corr_vec * (inv_massB / invMassSum);
    }
}

// Particle-RigidCircle
bool PhysicsSystem::checkCollision(const Particle& p, const RigidCircle& c)
{
    const auto& posP = p.getPosition();
    const auto& posC = c.getPosition();

    float rP = p.getRadius();
    float rC = c.getRadius();

    Eigen::Vector2f delta = posC - posP;
    float dist2 = delta.squaredNorm();
    float radSum = rP + rC;

    return dist2 < radSum * radSum;
}

// Particle-RigidCircle
void PhysicsSystem::resolveCollision(Particle& p, RigidCircle& c, bool do_normal_impulse)
{
    auto& posP = p.getPosition();
    auto& posC = c.getPosition();

    auto& velP = p.getVelocity();
    auto& velC = c.getVelocity();
    auto& omegaC = c.getOmega();

    float rP = p.getRadius();
    float rC = c.getRadius();

    float invMassP = p.getInvMass();
    float massC = c.getMass();
    float invMassC = 1.0f / massC;
    float inertiaC = c.getInertia();

    Eigen::Vector2f delta = posC - posP;
    float dist = delta.norm();

    Eigen::Vector2f n = (dist > 1e-8f) ? delta / dist : Eigen::Vector2f(1,0);
    float penetration = (rP + rC) - dist;
    if (penetration <= 0) return;

    // relative velocity at contact
    Eigen::Vector2f r_contact = -n * rC; // from center of C to contact
    Eigen::Vector2f v_contactC = velC + Eigen::Vector2f(-omegaC * r_contact.y(),
                                                        omegaC * r_contact.x());
    Eigen::Vector2f v_rel = v_contactC - velP;

    float v_n = v_rel.dot(n);
    if (do_normal_impulse && v_n < 0.0f)
    {
        float e = std::min(p.getRestituion(), c.getRestituion());

        float r_cross_n = r_contact.x()*n.y() - r_contact.y()*n.x();
        float denom = invMassP + invMassC + (r_cross_n*r_cross_n)/inertiaC;

        float J = -(1.0f + e) * v_n / denom;
        Eigen::Vector2f impulse = J * n;

        velP -= impulse * invMassP;
        velC += impulse * invMassC;
        omegaC += (r_contact.x()*impulse.y() - r_contact.y()*impulse.x()) / inertiaC;
    }

    // positional correction (rigid-body tuned)
    float invMassSum = invMassP + invMassC;
    if (invMassSum > 0.0f)
    {
        // clamp penetration to avoid huge corrections
        float radSum = rP + rC;
        float clampedPen = std::min(penetration, Constants::BODY_CLAMP_PEN * radSum);

        float correctionMag =
            std::max(clampedPen - Constants::BODY_SLOP, 0.0f) * Constants::BODY_PCT;

        float maxCorr = Constants::BODY_CLAMP_CORR_FAC * radSum;
        correctionMag = std::min(correctionMag, maxCorr);

        Eigen::Vector2f corr = correctionMag * n;

        posP -= corr * (invMassP / invMassSum);
        posC += corr * (invMassC / invMassSum);
    }

}

// RigidCircle-RigidCircle
bool PhysicsSystem::checkCollision(const RigidCircle& A, const RigidCircle& B)
{
    const auto& posA = A.getPosition();
    const auto& posB = B.getPosition();

    float rA = A.getRadius();
    float rB = B.getRadius();

    Eigen::Vector2f delta = posB - posA;
    float dist2 = delta.squaredNorm();
    float radSum = rA + rB;

    return dist2 < radSum * radSum;
}

// RigidCircle-RigidCircle
void PhysicsSystem::resolveCollision(RigidCircle& A, RigidCircle& B, bool do_normal_impulse)
{
    auto& posA = A.getPosition();
    auto& posB = B.getPosition();

    auto& velA = A.getVelocity();
    auto& velB = B.getVelocity();

    auto& omegaA = A.getOmega();
    auto& omegaB = B.getOmega();

    float rA = A.getRadius();
    float rB = B.getRadius();

    float mA = A.getMass();
    float mB = B.getMass();
    float invA = 1.0f / mA;
    float invB = 1.0f / mB;

    float I_A = A.getInertia();
    float I_B = B.getInertia();

    Eigen::Vector2f delta = posB - posA;
    float dist = delta.norm();

    Eigen::Vector2f n = (dist > 1e-8f) ? delta / dist : Eigen::Vector2f(1,0);
    float penetration = (rA + rB) - dist;
    if (penetration <= 0) return;

    // contact offsets
    Eigen::Vector2f rA_contact = n * rA;
    Eigen::Vector2f rB_contact = -n * rB;

    // contact velocities
    Eigen::Vector2f vA_contact = velA + Eigen::Vector2f(-omegaA * rA_contact.y(),
                                                        omegaA * rA_contact.x());
    Eigen::Vector2f vB_contact = velB + Eigen::Vector2f(-omegaB * rB_contact.y(),
                                                        omegaB * rB_contact.x());

    Eigen::Vector2f v_rel = vB_contact - vA_contact;
    float v_n = v_rel.dot(n);

    if (do_normal_impulse && v_n < 0.0f)
    {
        float e = std::min(A.getRestituion(), B.getRestituion());

        float rA_cross = rA_contact.x()*n.y() - rA_contact.y()*n.x();
        float rB_cross = rB_contact.x()*n.y() - rB_contact.y()*n.x();

        float denom = invA + invB + (rA_cross*rA_cross)/I_A + (rB_cross*rB_cross)/I_B;

        float J = -(1.0f + e) * v_n / denom;
        Eigen::Vector2f impulse = J * n;

        velA -= impulse * invA;
        velB += impulse * invB;

        omegaA -= (rA_contact.x()*impulse.y() - rA_contact.y()*impulse.x()) / I_A;
        omegaB += (rB_contact.x()*impulse.y() - rB_contact.y()*impulse.x()) / I_B;
    }

    // positional correction (rigid-body tuned)
    float invSum = invA + invB;
    if (invSum > 0.0f)
    {
        float radSum = rA + rB;
        float clampedPen = std::min(penetration, Constants::BODY_CLAMP_PEN * radSum);

        float correctionMag =
            std::max(clampedPen - Constants::BODY_SLOP, 0.0f) * Constants::BODY_PCT;

        float maxCorr = Constants::BODY_CLAMP_CORR_FAC * radSum;
        correctionMag = std::min(correctionMag, maxCorr);

        Eigen::Vector2f corr = correctionMag * n;

        posA -= corr * (invA / invSum);
        posB += corr * (invB / invSum);
    }
}


void PhysicsSystem::stabilizeFloorContact()
{
    float half_h = (Constants::RENDER_RES.height * 0.5f) / Constants::PIXELS_PER_METER;

    for (auto& p : particles)
    {
        auto& pos_prev = p.getPositionPrevious();
        auto& pos = p.getPosition();
        auto& vel = p.getVelocity();
        float radius = p.getRadius();

        bool onFloor = (pos[1] + radius >= half_h);

        // If particle on floor and vertical velocity is tiny, snap to resting state
        if (onFloor && std::abs(vel[1]) < Constants::VEL_THRESHOLD)
        {
            pos[1] = half_h - radius;   // snap to floor
            vel[1] = 0.0f;              // eliminate vertical jitter
            pos_prev = pos;
        } 
    }

    
}
