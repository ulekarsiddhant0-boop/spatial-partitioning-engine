#pragma once

#include "Quadtree.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

struct SimConfig {
    int width = 1280;
    int height = 800;
    int entityCount = 2500;
    float minRadius = 2.5f;
    float maxRadius = 5.0f;
    float maxSpeed = 120.0f;
    float restitution = 0.85f;
    uint32_t seed = 1337;
};

struct StepStats {
    int narrowphaseChecks = 0;
    int collisions = 0;
};

inline void clampToBounds(Entity& e, int width, int height, bool bounce) {
    if (e.pos.x - e.radius < 0.0f) {
        e.pos.x = e.radius;
        if (bounce && e.vel.x < 0.0f) e.vel.x *= -1.0f;
    }
    if (e.pos.x + e.radius > static_cast<float>(width)) {
        e.pos.x = static_cast<float>(width) - e.radius;
        if (bounce && e.vel.x > 0.0f) e.vel.x *= -1.0f;
    }
    if (e.pos.y - e.radius < 0.0f) {
        e.pos.y = e.radius;
        if (bounce && e.vel.y < 0.0f) e.vel.y *= -1.0f;
    }
    if (e.pos.y + e.radius > static_cast<float>(height)) {
        e.pos.y = static_cast<float>(height) - e.radius;
        if (bounce && e.vel.y > 0.0f) e.vel.y *= -1.0f;
    }
}

inline std::vector<Entity> createEntities(const SimConfig& cfg) {
    std::mt19937 rng(cfg.seed);
    std::uniform_real_distribution<float> posX(30.0f, static_cast<float>(cfg.width) - 30.0f);
    std::uniform_real_distribution<float> posY(30.0f, static_cast<float>(cfg.height) - 30.0f);
    std::uniform_real_distribution<float> speed(-cfg.maxSpeed, cfg.maxSpeed);
    std::uniform_real_distribution<float> radiusDist(cfg.minRadius, cfg.maxRadius);

    std::vector<Entity> entities;
    entities.reserve(static_cast<std::size_t>(cfg.entityCount));
    for (int i = 0; i < cfg.entityCount; ++i) {
        const float r = radiusDist(rng);
        entities.push_back(Entity{
            i,
            {posX(rng), posY(rng)},
            {speed(rng), speed(rng)},
            r,
            r * 0.5f,
            false,
        });
    }
    return entities;
}

inline bool resolveCollision(Entity& a, Entity& b, float restitution, int width, int height) {
    Vec2 delta = b.pos - a.pos;
    float distSq = delta.lengthSq();
    const float radSum = a.radius + b.radius;

    if (distSq > radSum * radSum) {
        return false;
    }

    a.isColliding = true;
    b.isColliding = true;

    Vec2 normal{1.0f, 0.0f};
    float dist = 0.0f;
    if (distSq > 1e-12f) {
        dist = std::sqrt(distSq);
        normal = delta * (1.0f / dist);
    }

    const float invMassA = 1.0f / a.mass;
    const float invMassB = 1.0f / b.mass;
    const float invMassSum = invMassA + invMassB;

    // Mass-weighted positional separation prevents sinking without pushing heavy bodies
    // as far as light bodies.
    const float overlap = radSum - dist;
    a.pos = a.pos - normal * (overlap * (invMassA / invMassSum));
    b.pos = b.pos + normal * (overlap * (invMassB / invMassSum));

    const Vec2 relVel = b.vel - a.vel;
    const float velAlongNormal = relVel.dot(normal);
    if (velAlongNormal < 0.0f) {
        const float impulseScalar = -(1.0f + restitution) * velAlongNormal / invMassSum;
        const Vec2 impulse = normal * impulseScalar;
        a.vel = a.vel - impulse * invMassA;
        b.vel = b.vel + impulse * invMassB;
    }

    clampToBounds(a, width, height, false);
    clampToBounds(b, width, height, false);
    return true;
}

inline void integrateEntities(std::vector<Entity>& entities, float dt, int width, int height) {
    for (auto& e : entities) {
        e.isColliding = false;
        e.pos = e.pos + e.vel * dt;
        clampToBounds(e, width, height, true);
    }
}

inline StepStats stepBruteForce(std::vector<Entity>& entities, const SimConfig& cfg) {
    StepStats stats{};
    for (std::size_t i = 0; i < entities.size(); ++i) {
        for (std::size_t j = i + 1; j < entities.size(); ++j) {
            stats.narrowphaseChecks++;
            if (resolveCollision(entities[i], entities[j], cfg.restitution, cfg.width, cfg.height)) {
                stats.collisions++;
            }
        }
    }
    return stats;
}

inline StepStats stepQuadtree(
    std::vector<Entity>& entities,
    QuadtreePool& tree,
    std::vector<int>& candidates,
    const SimConfig& cfg
) {
    StepStats stats{};
    if (entities.empty()) {
        return stats;
    }

    float maxRadius = 0.0f;
    for (const auto& e : entities) {
        maxRadius = std::max(maxRadius, e.radius);
    }

    const AABB bounds{
        static_cast<float>(cfg.width) * 0.5f,
        static_cast<float>(cfg.height) * 0.5f,
        static_cast<float>(cfg.width) * 0.5f,
        static_cast<float>(cfg.height) * 0.5f,
    };
    tree.reset(bounds, entities);
    for (std::size_t i = 0; i < entities.size(); ++i) {
        tree.insert(static_cast<int>(i));
    }

    // Query radius must cover entity[i].radius + maxRadius so a small entity always finds
    // any larger entity it can overlap regardless of entity ID ordering.
    for (std::size_t i = 0; i < entities.size(); ++i) {
        candidates.clear();
        const float queryExtent = entities[i].radius + maxRadius;
        const AABB searchArea{entities[i].pos.x, entities[i].pos.y, queryExtent, queryExtent};
        tree.query(searchArea, candidates);

        for (int otherIdx : candidates) {
            if (entities[i].id >= entities[otherIdx].id) {
                continue;
            }
            stats.narrowphaseChecks++;
            if (resolveCollision(entities[i], entities[otherIdx], cfg.restitution, cfg.width, cfg.height)) {
                stats.collisions++;
            }
        }
    }
    return stats;
}
