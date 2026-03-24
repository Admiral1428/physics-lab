#ifndef RENDERER_HPP
#define RENDERER_HPP

#include <SDL3/SDL.h>
#include <memory>
#include "core/constants.hpp"
#include "core/types.hpp"
#include "physics/Particle.hpp"
#include "physics/RigidCircle.hpp"

using CoreTypes::Color;

class Renderer 
{
public:
    Renderer(SDL_Renderer* _renderer);
    void clear(const Color& color);
    void draw(double &alpha, std::vector<Particle>& particles, std::vector<std::unique_ptr<RigidBody>>& rigid_bodies);
    void drawFilledCircle(int cx, int cy, int radius, const Color& color);
    void drawRotatingFilledCircle(int cx, int cy, int radius, float angle, const Color& base);
    void present();
    void render(const Color& color, double &alpha, std::vector<Particle>& particles, std::vector<std::unique_ptr<RigidBody>>& rigid_bodies);

private:
    SDL_Renderer* renderer;
};

#endif
