#include "particle.hpp"
#include <cmath>

// Implementations for ParticleSystem
ParticleSystem::ParticleSystem(uint32_t n)
 : particleCount(n), posX(n), posY(n),
   velX(n), velY(n),
   mass(n), radius(n)
{
    // Initialize particles with random values within configured ranges
    for (uint32_t i = 0; i < n; ++i) {
        posX[i] = static_cast<float>(rand() % static_cast<int>(Config::WINDOW_WIDTH));
        posY[i] = static_cast<float>(rand() % static_cast<int>(Config::WINDOW_HEIGHT));
        velX[i] = Config::MIN_VELOCITY + static_cast<float>(rand()) / RAND_MAX * (Config::MAX_VELOCITY - Config::MIN_VELOCITY);
        velY[i] = Config::MIN_VELOCITY + static_cast<float>(rand()) / RAND_MAX * (Config::MAX_VELOCITY - Config::MIN_VELOCITY);
        mass[i] = Config::MIN_MASS + static_cast<float>(rand()) / RAND_MAX * (Config::MAX_MASS - Config::MIN_MASS);
        radius[i] = Config::MIN_PARTICLE_RADIUS + static_cast<float>(rand()) / RAND_MAX * (Config::MAX_PARTICLE_RADIUS - Config::MIN_PARTICLE_RADIUS);
    }
}

uint32_t ParticleSystem::getParticleCount() const {
    return particleCount;
}

std::vector<float>& ParticleSystem::getPosX() { return posX; }
std::vector<float>& ParticleSystem::getPosY() { return posY; }
std::vector<float>& ParticleSystem::getVelX() { return velX; }
std::vector<float>& ParticleSystem::getVelY() { return velY; }

void ParticleSystem::checkParticleCollision(uint32_t i, uint32_t j, float dt, float& minTime, int& collidingA, int& collidingB) {
    float dx = posX[j] - posX[i];
    float dy = posY[j] - posY[i];
    float dvx = velX[j] - velX[i];
    float dvy = velY[j] - velY[i];
    float radiiSum = radius[i] + radius[j];
    float a = dvx * dvx + dvy * dvy;
    float b = 2 * (dx * dvx + dy * dvy);
    float c = dx * dx + dy * dy - radiiSum * radiiSum;
    float discriminant = b * b - 4 * a * c;

    if (discriminant >= 0 && a != 0) {
        float sqrtDisc = sqrt(discriminant);
        float t1 = (-b - sqrtDisc) / (2 * a);
        float t2 = (-b + sqrtDisc) / (2 * a);
        if (t1 >= 0 && t1 < minTime) {
            minTime = t1;
            collidingA = i;
            collidingB = j;
        } else if (t2 >= 0 && t2 < minTime) {
            minTime = t2;
            collidingA = i;
            collidingB = j;
        }
    }
}

void ParticleSystem::checkWallCollisions(uint32_t i, float dt, float& minTime, int& collidingA, WallCollision& wall) {
    if (velX[i] < 0) {
        float timeToLeftWall = (0.0f + radius[i] - posX[i]) / velX[i];
        if (timeToLeftWall >= 0 && timeToLeftWall < minTime) {
            minTime = timeToLeftWall;
            collidingA = i;
            wall = LEFT;
        }
    } else if (velX[i] > 0) {
        float timeToRightWall = (Config::WINDOW_WIDTH - radius[i] - posX[i]) / velX[i];
        if (timeToRightWall >= 0 && timeToRightWall < minTime) {
            minTime = timeToRightWall;
            collidingA = i;
            wall = RIGHT;
        }
    }
    
    if (velY[i] < 0) {
        float timeToTopWall = (0.0f + radius[i] - posY[i]) / velY[i];
        if (timeToTopWall >= 0 && timeToTopWall < minTime) {
            minTime = timeToTopWall;
            collidingA = i;
            wall = TOP;
        }
    } else if (velY[i] > 0) {
        float timeToBottomWall = (Config::WINDOW_HEIGHT - radius[i] - posY[i]) / velY[i];
        if (timeToBottomWall >= 0 && timeToBottomWall < minTime) {
            minTime = timeToBottomWall;
            collidingA = i;
            wall = BOTTOM;
        }
    }
}

void ParticleSystem::updatePositions(float timeStep) {
    for (uint32_t i = 0; i < particleCount; ++i) {
        posX[i] += velX[i] * timeStep;
        posY[i] += velY[i] * timeStep;
    }
}

void ParticleSystem::resolveCollision(float dt, int collidingA, int collidingB, WallCollision wall) {
    if (wall != NONE && collidingA != -1) {
        // Resolve wall collision
        if (wall == LEFT || wall == RIGHT) {
            velX[collidingA] = -velX[collidingA];
        } else {
            velY[collidingA] = -velY[collidingA];
        }
    } else if (collidingA != -1 && collidingB != -1) {
        // Reflect velocities for elastic collision
        float dx = posX[collidingB] - posX[collidingA];
        float dy = posY[collidingB] - posY[collidingA];
        float distance = sqrt(dx * dx + dy * dy);
        float nx = dx / distance;
        float ny = dy / distance;
        float kx = velX[collidingA] - velX[collidingB];
        float ky = velY[collidingA] - velY[collidingB];
        float p = 2.0f * (nx * kx + ny * ky) / (mass[collidingA] + mass[collidingB]);
        
        // Update velocities
        velX[collidingA] -= p * mass[collidingB] * nx;
        velY[collidingA] -= p * mass[collidingB] * ny;
        velX[collidingB] += p * mass[collidingA] * nx;
        velY[collidingB] += p * mass[collidingA] * ny;
        
        // Adjust positions to avoid overlap
        posX[collidingA] -= nx * Config::COLLISION_OFFSET;
        posY[collidingA] -= ny * Config::COLLISION_OFFSET;
        posX[collidingB] += nx * Config::COLLISION_OFFSET;
        posY[collidingB] += ny * Config::COLLISION_OFFSET;
    }
}

float ParticleSystem::calculateNextCollisionTime(float dt, int& outCollidingA, int& outCollidingB, WallCollision& outWall) {
    float minTime = dt;
    outWall = NONE;
    outCollidingA = -1;
    outCollidingB = -1;

    for (uint32_t i = 0; i < particleCount; ++i) {
        // Check particle-particle collisions
        for (uint32_t j = i + 1; j < particleCount; ++j) {
            checkParticleCollision(i, j, dt, minTime, outCollidingA, outCollidingB);
        }
        // Check wall collisions
        checkWallCollisions(i, dt, minTime, outCollidingA, outWall);
    }

    return std::max(minTime, Config::MIN_TIMESTEP);
}

void ParticleSystem::update(float dt) {
    while (dt > 0.0f) {
        int collidingA = -1, collidingB = -1;
        WallCollision wall = NONE;
        
        float timeStep = calculateNextCollisionTime(dt, collidingA, collidingB, wall);
        updatePositions(timeStep);
        resolveCollision(timeStep, collidingA, collidingB, wall);

        dt -= timeStep;
        if (dt <= Config::MIN_TIMESTEP) {
            break;
        }
    }
}

// Implementations for ParticleRender
ParticleRender::ParticleRender(ParticleSystem& system): shapes(system.getParticleCount()) {
    std::vector<float>& posX = system.getPosX();
    std::vector<float>& posY = system.getPosY();

    for (uint32_t i = 0; i < system.getParticleCount(); ++i) {
        sf::CircleShape shape;
        shape.setRadius(Config::DEFAULT_PARTICLE_RADIUS);
        shape.setFillColor(sf::Color::White); // Default color
        shape.setPosition({posX[i], posY[i]}); // Initial position
        shapes[i] = shape;
    }
}

void ParticleRender::draw(sf::RenderWindow& window) {
    for (const auto& shape : shapes) {
        window.draw(shape);
    }
}

void ParticleRender::update(ParticleSystem& system) {
    std::vector<float>& posX = system.getPosX();
    std::vector<float>& posY = system.getPosY();

    for (uint32_t i = 0; i < system.getParticleCount(); ++i) {
        shapes[i].setPosition({posX[i], posY[i]});
    }
}