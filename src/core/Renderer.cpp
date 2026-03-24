#include "core/Renderer.hpp"
#include "core/constants.hpp"
#include "physics/Particle.hpp"
#include "physics/RigidCircle.hpp"
#include <SDL3/SDL.h>
#include <cmath>

Renderer::Renderer(SDL_Renderer* _renderer) : renderer(_renderer) {}

// Clear renderer with a solid color
void Renderer::clear(const Color& color)
{
    SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
    SDL_RenderClear(renderer);
}

// Draw physics objects
void Renderer::draw(double &alpha, std::vector<Particle>& particles, std::vector<std::unique_ptr<RigidBody>>& rigid_bodies)
{
    int cx = Constants::RENDER_RES.width / 2;
    int cy = Constants::RENDER_RES.height / 2;

    // draw physics objects based on interpolation value between states
    for (const auto & p: particles)
    {
        const auto& pos_previous = p.getPositionPrevious();
        const auto& pos = p.getPosition();
        const auto radius = p.getRadius();
        const auto& color = p.getColor();
        auto interp_pos = pos_previous * (1.0 - alpha) + pos * alpha;

        // convert world position to screen position
        float sx_f = cx + interp_pos[0] * Constants::PIXELS_PER_METER;
        float sy_f = cy + interp_pos[1] * Constants::PIXELS_PER_METER;

        int sx = (int)std::round(sx_f);
        int sy = (int)std::round(sy_f);

        int pixel_radius = static_cast<int>(radius * Constants::PIXELS_PER_METER); 
        drawFilledCircle(sx, sy, pixel_radius, color);
    }
    
    for (auto& rb : rigid_bodies)
    {
        // Check if this rigid body is actually a RigidCircle
        if (auto* rc = dynamic_cast<RigidCircle*>(rb.get()))
        {
            const auto& pos_prev = rc->getPositionPrevious();
            const auto& pos      = rc->getPosition();
            float angle          = rc->getAngle();
            float radius         = rc->getRadius();
            const auto& color    = rc->getColor();

            // interpolate position
            Eigen::Vector2f interp = pos_prev * (1.0 - alpha) + pos * alpha;

            // convert world → screen
            float sx_f = cx + interp.x() * Constants::PIXELS_PER_METER;
            float sy_f = cy + interp.y() * Constants::PIXELS_PER_METER;

            int sx = (int)std::round(sx_f);
            int sy = (int)std::round(sy_f);

            int pixel_radius = static_cast<int>(radius * Constants::PIXELS_PER_METER);

            drawRotatingFilledCircle(sx, sy, pixel_radius, angle, color);
        }
    }

}

// Drawing filled circle for particle
void Renderer::drawFilledCircle(int sx, int sy, int radius, const Color& color)
{
    SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
    for (int dy = -radius; dy <= radius; dy++)
    {
        // logic to get symmetric circle (ensuring boundaries don't round inward)
        float fx = sqrtf(radius*radius - dy*dy);
        int left  = (int)ceil(sx - fx);
        int right = (int)floor(sx + fx);
        SDL_RenderLine(renderer, left, sy + dy, right, sy + dy);
    }
}

void Renderer::drawRotatingFilledCircle(int cx, int cy, int radius, float angle, const Color& base)
{
    float c = std::cos(angle);
    float s = std::sin(angle);

    const float min_bright = 0.1f;     // min brightness for base gradient
    const float max_bright = 0.9f;     // max brightness for base gradient

    const float stripeWidth = 0.25f;   // thickness as fraction of radius
    const float stripeBlend = 0.65f;   // strength of color

    // stripe color (high contrast)
    Color stripeColor = { 
        (Uint8)std::min(255, base.r + 120),
        (Uint8)std::min(255, base.g + 120),
        (Uint8)std::min(255, base.b + 120),
        base.a
    };

    for (int dy = -radius; dy <= radius; dy++)
    {
        float fx = std::sqrt(radius * radius - dy * dy);
        int left  = (int)std::ceil(cx - fx);
        int right = (int)std::floor(cx + fx);

        for (int x = left; x <= right; x++)
        {
            float dx = x - cx;
            float dy_local = dy;

            // rotate into body-local frame
            float lx = dx * c + dy_local * s;
            float ly = -dx * s + dy_local * c;

            // normalized directional value in [-1, 1]
            float t = lx / radius;

            // map to [0,1] for brightness
            float u = (t + 1.0f) * 0.5f;

            // strong contrast
            float brightness = min_bright + max_bright * u;

            // base shaded color
            float r = base.r * brightness;
            float g = base.g * brightness;
            float b = base.b * brightness;

            // -----------------------------------------
            // ROTATING STRIPE (centered on local +y axis)
            // -----------------------------------------
            float stripeDist = std::abs(ly) / radius;  // 0 at center, 1 at edge

            if (stripeDist < stripeWidth)
            {
                float blend = 1.0f - (stripeDist / stripeWidth); // fade edges
                r = r * (1.0f - stripeBlend * blend) + stripeColor.r * (stripeBlend * blend);
                g = g * (1.0f - stripeBlend * blend) + stripeColor.g * (stripeBlend * blend);
                b = b * (1.0f - stripeBlend * blend) + stripeColor.b * (stripeBlend * blend);
            }

            // clamp
            Uint8 R = (Uint8)std::clamp(r, 0.0f, 255.0f);
            Uint8 G = (Uint8)std::clamp(g, 0.0f, 255.0f);
            Uint8 B = (Uint8)std::clamp(b, 0.0f, 255.0f);

            SDL_SetRenderDrawColor(renderer, R, G, B, base.a);
            SDL_RenderPoint(renderer, x, cy + dy);
        }
    }
}



// Present the updated renderer to the screen
void Renderer::present()
{
    SDL_RenderPresent(renderer);
}

void Renderer::render(const Color& color, double &alpha, std::vector<Particle>& particles, std::vector<std::unique_ptr<RigidBody>>& rigid_bodies)
{
    clear(color);
    draw(alpha, particles, rigid_bodies); 
    present();
}