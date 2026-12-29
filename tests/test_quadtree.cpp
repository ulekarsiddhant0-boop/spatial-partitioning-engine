#include "Simulation.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <set>
#include <utility>
#include <vector>

namespace {

std::set<std::pair<int, int>> detectPairsBruteForce(const std::vector<Entity>& entities) {
    std::set<std::pair<int, int>> pairs;
    for (std::size_t i = 0; i < entities.size(); ++i) {
        for (std::size_t j = i + 1; j < entities.size(); ++j) {
            const float dx = entities[j].pos.x - entities[i].pos.x;
            const float dy = entities[j].pos.y - entities[i].pos.y;
            const float r = entities[i].radius + entities[j].radius;
            if (dx * dx + dy * dy <= r * r) {
                pairs.emplace(std::min(entities[i].id, entities[j].id), std::max(entities[i].id, entities[j].id));
            }
        }
    }
    return pairs;
}

void testOverflowAtMaxDepthNoUB() {
    // Place 64 entities at the exact same coordinate to force MAX_DEPTH leaf overflow.
    std::vector<Entity> entities;
    for (int i = 0; i < 64; ++i) {
        entities.push_back(Entity{i, {100.0f, 100.0f}, {1.0f, 0.0f}, 3.0f, 1.5f, false});
    }

    QuadtreePool tree;
    tree.reset(AABB{640.0f, 400.0f, 640.0f, 400.0f}, entities);
    for (int i = 0; i < 64; ++i) {
        assert(tree.insert(i));
    }

    std::vector<int> found;
    tree.query(AABB{100.0f, 100.0f, 5.0f, 5.0f}, found);
    assert(found.size() == 64);
    assert(tree.overflowSize() == 64 - QuadtreePool::CAPACITY);

    SimConfig cfg{};
    cfg.entityCount = 64;
    std::vector<int> candidates;
    const StepStats stats = stepQuadtree(entities, tree, candidates, cfg);
    assert(stats.collisions > 0);
}

void testOutOfBoundsRejected() {
    std::vector<Entity> entities = {
        Entity{0, {-5.0f, 10.0f}, {0.0f, 0.0f}, 2.0f, 1.0f, false},
        Entity{1, {10.0f, 10.0f}, {0.0f, 0.0f}, 2.0f, 1.0f, false},
    };
    QuadtreePool tree;
    tree.reset(AABB{50.0f, 50.0f, 50.0f, 50.0f}, entities);
    assert(!tree.insert(0));
    assert(tree.insert(1));
}

void testUnequalRadiusParityWithBruteForce() {
    // Regression test: previously small.radius * 2 missed a large overlapping entity when large.id > small.id.
    std::vector<Entity> entities = {
        Entity{0, {100.0f, 100.0f}, {0.0f, 0.0f}, 2.0f, 1.0f, false},
        Entity{1, {118.0f, 100.0f}, {0.0f, 0.0f}, 20.0f, 10.0f, false},
    };
    const auto expected = detectPairsBruteForce(entities);
    assert(expected.size() == 1);

    SimConfig cfg{};
    cfg.entityCount = 2;
    QuadtreePool tree;
    std::vector<int> candidates;
    const StepStats qtStats = stepQuadtree(entities, tree, candidates, cfg);
    assert(qtStats.collisions == 1);
}

void testRandomCollisionParity() {
    SimConfig cfg{};
    cfg.entityCount = 400;
    cfg.minRadius = 1.5f;
    cfg.maxRadius = 12.0f;
    cfg.seed = 4242;

    std::vector<Entity> qtEntities = createEntities(cfg);
    std::vector<Entity> bfEntities = qtEntities;
    QuadtreePool tree;
    std::vector<int> candidates;

    const auto expected = detectPairsBruteForce(bfEntities);
    const StepStats bfStats = stepBruteForce(bfEntities, cfg);
    const StepStats qtStats = stepQuadtree(qtEntities, tree, candidates, cfg);

    assert(bfStats.collisions == static_cast<int>(expected.size()));
    assert(qtStats.collisions == bfStats.collisions);

    for (std::size_t i = 0; i < qtEntities.size(); ++i) {
        assert(std::fabs(qtEntities[i].pos.x - bfEntities[i].pos.x) < 1e-3f);
        assert(std::fabs(qtEntities[i].pos.y - bfEntities[i].pos.y) < 1e-3f);
        assert(qtEntities[i].isColliding == bfEntities[i].isColliding);
    }
}

void testDuplicateCoordinatesSeparate() {
    std::vector<Entity> entities = {
        Entity{0, {200.0f, 200.0f}, {0.0f, 0.0f}, 4.0f, 2.0f, false},
        Entity{1, {200.0f, 200.0f}, {0.0f, 0.0f}, 4.0f, 2.0f, false},
    };
    SimConfig cfg{};
    cfg.entityCount = 2;
    const StepStats stats = stepBruteForce(entities, cfg);
    assert(stats.collisions == 1);
    const float dx = entities[1].pos.x - entities[0].pos.x;
    const float dy = entities[1].pos.y - entities[0].pos.y;
    assert(std::sqrt(dx * dx + dy * dy) >= 7.99f);
}

void testQueryBeforeResetIsSafe() {
    QuadtreePool tree;
    std::vector<int> out;
    tree.query(AABB{0.0f, 0.0f, 10.0f, 10.0f}, out);
    assert(out.empty());
    assert(!tree.insert(0));
}

} // namespace

int main() {
    testOverflowAtMaxDepthNoUB();
    testOutOfBoundsRejected();
    testUnequalRadiusParityWithBruteForce();
    testRandomCollisionParity();
    testDuplicateCoordinatesSeparate();
    testQueryBeforeResetIsSafe();
    std::cout << "All 6 spatial partitioning tests passed.\n";
    return 0;
}
