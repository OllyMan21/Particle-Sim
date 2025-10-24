#pragma once

#include <cstdint>
#include <vector>
#include <SFML/Graphics.hpp>

enum WallCollision {
    NONE,
    LEFT,
    RIGHT,
    TOP,
    BOTTOM
};

namespace Config {
    // Window configuration
    constexpr float WINDOW_WIDTH = 800.0f;
    constexpr float WINDOW_HEIGHT = 600.0f;

    // Particle configuration
    constexpr float DEFAULT_PARTICLE_RADIUS = 5.0f;
    constexpr float MIN_PARTICLE_RADIUS = 1.0f;
    constexpr float MAX_PARTICLE_RADIUS = 10.0f;
    
    // Physics configuration
    constexpr float MIN_VELOCITY = -5.0f;
    constexpr float MAX_VELOCITY = 5.0f;
    constexpr float MIN_MASS = 1.0f;
    constexpr float MAX_MASS = 100.0f;
    constexpr float COLLISION_OFFSET = 0.01f;  // Used to prevent particle overlap
    constexpr float MIN_TIMESTEP = 1.0e-6f;    // Minimum physics timestep
}

class ParticleSystem {
private:
    uint32_t particleCount;
    std::vector<float> posX, posY;
    std::vector<float> velX, velY;
    std::vector<float> mass;
    std::vector<float> radius;

public:
    // Construct a system with n particles.
    ParticleSystem(uint32_t n);

    uint32_t getParticleCount() const;

    // Provide mutable access to positions so a simulation step can update them.
    std::vector<float>& getPosX();
    std::vector<float>& getPosY();
    std::vector<float>& getVelX();
    std::vector<float>& getVelY();

    void update(float dt);

private:
    // Helper functions for physics calculations
    float calculateNextCollisionTime(float dt, int& outCollidingA, int& outCollidingB, WallCollision& outWall);
    void checkParticleCollision(uint32_t i, uint32_t j, float dt, float& minTime, int& collidingA, int& collidingB);
    void checkWallCollisions(uint32_t i, float dt, float& minTime, int& collidingA, WallCollision& wall);
    void resolveCollision(float dt, int collidingA, int collidingB, WallCollision wall);
    void updatePositions(float timeStep);
};

class ParticleRender {
private:
    std::vector<sf::CircleShape> shapes;

public:
    // Build renderer from a ParticleSystem (initializes shapes positions/colors)
    ParticleRender(ParticleSystem& system);

    // Draw all particle shapes to the provided SFML window
    void draw(sf::RenderWindow& window);

    // Update shapes' positions from the ParticleSystem
    void update(ParticleSystem& system);
};
