#include "Simulation.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

#ifndef SPATIAL_HEADLESS_ONLY
#include "raylib.h"
#endif

namespace {

double percentile(std::vector<double> values, double p) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const double idx = p * static_cast<double>(values.size() - 1);
    const auto lo = static_cast<std::size_t>(std::floor(idx));
    const auto hi = static_cast<std::size_t>(std::ceil(idx));
    if (lo == hi) return values[lo];
    const double frac = idx - static_cast<double>(lo);
    return values[lo] + frac * (values[hi] - values[lo]);
}

int runHeadlessBenchmark(int entityCount, int warmupFrames, int measuredFrames) {
    SimConfig cfg{};
    cfg.entityCount = entityCount;

    std::vector<Entity> qtEntities = createEntities(cfg);
    std::vector<Entity> bfEntities = qtEntities;
    QuadtreePool tree;
    std::vector<int> candidates;
    candidates.reserve(64);

    constexpr float dt = 1.0f / 60.0f;

    std::vector<double> qtMicros;
    std::vector<double> bfMicros;
    qtMicros.reserve(static_cast<std::size_t>(measuredFrames));
    bfMicros.reserve(static_cast<std::size_t>(measuredFrames));

    int64_t qtChecksSum = 0;
    int64_t bfChecksSum = 0;
    int64_t qtCollisionsSum = 0;
    int64_t bfCollisionsSum = 0;

    for (int f = 0; f < warmupFrames + measuredFrames; ++f) {
        integrateEntities(qtEntities, dt, cfg.width, cfg.height);
        integrateEntities(bfEntities, dt, cfg.width, cfg.height);

        const auto qtStart = std::chrono::steady_clock::now();
        const StepStats qtStats = stepQuadtree(qtEntities, tree, candidates, cfg);
        const auto qtEnd = std::chrono::steady_clock::now();

        const auto bfStart = std::chrono::steady_clock::now();
        const StepStats bfStats = stepBruteForce(bfEntities, cfg);
        const auto bfEnd = std::chrono::steady_clock::now();

        if (f >= warmupFrames) {
            qtMicros.push_back(std::chrono::duration<double, std::micro>(qtEnd - qtStart).count());
            bfMicros.push_back(std::chrono::duration<double, std::micro>(bfEnd - bfStart).count());
            qtChecksSum += qtStats.narrowphaseChecks;
            bfChecksSum += bfStats.narrowphaseChecks;
            qtCollisionsSum += qtStats.collisions;
            bfCollisionsSum += bfStats.collisions;
        }
    }

    const double qtMean = std::accumulate(qtMicros.begin(), qtMicros.end(), 0.0) / static_cast<double>(qtMicros.size());
    const double bfMean = std::accumulate(bfMicros.begin(), bfMicros.end(), 0.0) / static_cast<double>(bfMicros.size());
    const double checkReductionPct = bfChecksSum > 0
        ? (1.0 - static_cast<double>(qtChecksSum) / static_cast<double>(bfChecksSum)) * 100.0
        : 0.0;

    std::cout << std::fixed << std::setprecision(2)
              << "entities=" << entityCount
              << " canvas=" << cfg.width << "x" << cfg.height
              << " warmup=" << warmupFrames
              << " frames=" << measuredFrames << "\n"
              << "brute_force: mean_us=" << bfMean
              << " p50_us=" << percentile(bfMicros, 0.50)
              << " p95_us=" << percentile(bfMicros, 0.95)
              << " p99_us=" << percentile(bfMicros, 0.99)
              << " avg_checks=" << (static_cast<double>(bfChecksSum) / measuredFrames)
              << " collisions=" << bfCollisionsSum << "\n"
              << "quadtree:    mean_us=" << qtMean
              << " p50_us=" << percentile(qtMicros, 0.50)
              << " p95_us=" << percentile(qtMicros, 0.95)
              << " p99_us=" << percentile(qtMicros, 0.99)
              << " avg_checks=" << (static_cast<double>(qtChecksSum) / measuredFrames)
              << " collisions=" << qtCollisionsSum << "\n"
              << "check_reduction_pct=" << checkReductionPct
              << " speedup_x=" << (qtMean > 0.0 ? bfMean / qtMean : 0.0)
              << " overflow_entries=" << tree.overflowSize() << "\n";
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    bool headless = false;
    int entityCount = 2500;
    int warmup = 10;
    int frames = 60;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--headless") {
            headless = true;
        } else if (arg == "--entities" && i + 1 < argc) {
            entityCount = std::stoi(argv[++i]);
        } else if (arg == "--warmup" && i + 1 < argc) {
            warmup = std::stoi(argv[++i]);
        } else if (arg == "--frames" && i + 1 < argc) {
            frames = std::stoi(argv[++i]);
        }
    }

#ifdef SPATIAL_HEADLESS_ONLY
    (void)headless;
    return runHeadlessBenchmark(entityCount, warmup, frames);
#else
    if (headless) {
        return runHeadlessBenchmark(entityCount, warmup, frames);
    }

    SimConfig cfg{};
    cfg.entityCount = entityCount;

    SetConfigFlags(FLAG_VSYNC_HINT);
    InitWindow(cfg.width, cfg.height, "Spatial Partitioning Engine - Quadtree vs Brute Force");
    SetTargetFPS(144);

    std::vector<Entity> entities = createEntities(cfg);
    QuadtreePool tree;
    std::vector<int> candidates;
    candidates.reserve(64);
    std::vector<int> inspected;
    inspected.reserve(64);

    bool useQuadtree = true;
    bool drawGrid = true;
    double execTimeUs = 0.0;
    StepStats lastStats{};
    AABB mouseInspectionArea{-100.0f, -100.0f, 60.0f, 60.0f};

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 0.033f) dt = 0.033f;

        if (IsKeyPressed(KEY_SPACE)) useQuadtree = !useQuadtree;
        if (IsKeyPressed(KEY_T)) drawGrid = !drawGrid;

        const Vector2 mousePos = GetMousePosition();
        mouseInspectionArea.x = mousePos.x;
        mouseInspectionArea.y = mousePos.y;

        integrateEntities(entities, dt, cfg.width, cfg.height);

        const auto start = std::chrono::steady_clock::now();
        lastStats = useQuadtree
            ? stepQuadtree(entities, tree, candidates, cfg)
            : stepBruteForce(entities, cfg);
        const auto end = std::chrono::steady_clock::now();
        execTimeUs = std::chrono::duration<double, std::micro>(end - start).count();

        BeginDrawing();
        ClearBackground({14, 14, 18, 255});

        if (useQuadtree && drawGrid) {
            for (const auto& node : tree.getAllNodes()) {
                DrawRectangleLines(
                    static_cast<int>(node.boundary.x - node.boundary.halfW),
                    static_cast<int>(node.boundary.y - node.boundary.halfH),
                    static_cast<int>(node.boundary.halfW * 2),
                    static_cast<int>(node.boundary.halfH * 2),
                    Fade(SKYBLUE, 0.15f));
            }
        }

        for (const auto& e : entities) {
            DrawCircle(
                static_cast<int>(e.pos.x),
                static_cast<int>(e.pos.y),
                e.radius,
                e.isColliding ? Color{235, 75, 75, 255} : Color{70, 205, 120, 255});
        }

        DrawRectangleLines(
            static_cast<int>(mouseInspectionArea.x - mouseInspectionArea.halfW),
            static_cast<int>(mouseInspectionArea.y - mouseInspectionArea.halfH),
            static_cast<int>(mouseInspectionArea.halfW * 2),
            static_cast<int>(mouseInspectionArea.halfH * 2),
            YELLOW);

        inspected.clear();
        if (useQuadtree) {
            tree.query(mouseInspectionArea, inspected);
            for (int idx : inspected) {
                DrawCircleLines(
                    static_cast<int>(entities[idx].pos.x),
                    static_cast<int>(entities[idx].pos.y),
                    entities[idx].radius + 3.0f,
                    YELLOW);
            }
        }

        DrawRectangle(15, 15, 450, 165, Fade(BLACK, 0.85f));
        DrawRectangleLines(15, 15, 450, 165, DARKGRAY);
        DrawText("SPATIAL PARTITIONING BENCHMARK", 25, 25, 14, RAYWHITE);
        DrawText(TextFormat("Mode: %s [SPACE to Toggle]", useQuadtree ? "Flat Pool Quadtree" : "Brute Force O(N^2)"), 25, 45, 16, useQuadtree ? GREEN : RED);
        DrawText(TextFormat("FPS: %i", GetFPS()), 25, 70, 20, RAYWHITE);
        DrawText(TextFormat("Active Entities: %i", static_cast<int>(entities.size())), 25, 95, 16, RAYWHITE);
        DrawText(TextFormat("Narrowphase Checks: %i", lastStats.narrowphaseChecks), 25, 118, 16, ORANGE);
        DrawText(TextFormat("Collision Step Time: %.2f ms (%.0f us)", execTimeUs / 1000.0, execTimeUs), 25, 140, 16, SKYBLUE);
        DrawText(TextFormat("Hover Query Inspected: %i entities", static_cast<int>(inspected.size())), 25, 160, 12, YELLOW);

        EndDrawing();
    }

    CloseWindow();
    return 0;
#endif
}
