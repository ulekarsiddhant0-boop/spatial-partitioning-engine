# Spatial Partitioning Engine (C++17)

A 2D spatial indexing and circle-collision simulation engine in **C++17** comparing a **flat contiguous-pool Quadtree** (`QuadtreePool`) against an $O(N^2)$ brute-force baseline. Supports both a headless benchmark/test suite (zero external dependencies) and an optional **Raylib** interactive visualizer.

## Architecture

- **`Quadtree.hpp`**: Flat `std::vector<Node>` pool (`CAPACITY = 8`, `MAX_DEPTH = 6`, pre-reserved `MAX_NODES = 5461`) with an arena-backed overflow linked list (`overflow`) for coincident entities at `MAX_DEPTH`. Eliminates `std::unique_ptr` heap chasing and avoids buffer overflow when more than `CAPACITY` entities share a maximum-depth leaf.
- **`Simulation.hpp`**: Pure headless simulation kernel with:
  - Radius-aware query extent (`entity.radius + maxRadius`) so unequal radii never miss colliding pairs regardless of entity ID order.
  - Mass-weighted positional separation and elastic impulse resolution (`restitution = 0.85`).
  - Deterministic separation normal when two entities share exact coordinates (`distSq <= 1e-12`).
  - Bounds clamping both during integration and after collision separation.
- **`main.cpp`**: Runs either `--headless` averaged timing benchmarks (mean, p50, p95, p99 over warmup + measured frames) or the interactive Raylib visualizer (`1280x800`, default `2500` entities).
- **`tests/test_quadtree.cpp`**: Unit tests covering MAX_DEPTH overflow (64 coincident entities), out-of-bounds insert rejection, unequal-radius parity, 400-entity randomized collision parity vs brute force, duplicate-coordinate separation, and query-before-reset safety.

## Build & Run

### Headless tests and benchmark (no Raylib required)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./build/spatial_bench --entities 2500 --warmup 10 --frames 60
```

### With AddressSanitizer + UndefinedBehaviorSanitizer (Linux/macOS)

```bash
cmake -S . -B build-san -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer"
cmake --build build-san --target spatial_tests
ctest --test-dir build-san --output-on-failure
```

### Optional Raylib Visualizer

If Raylib is installed and discoverable by CMake (`find_package(raylib)`), `spatial_engine` is built automatically:

```bash
./build/spatial_engine --entities 2500
```

- **SPACE**: Toggle between Quadtree and Brute Force $O(N^2)$ mode.
- **T**: Toggle Quadtree boundary grid visualization.

## Benchmarks (Verified Linux Release CI)

From [GitHub Actions run `52563454313`](https://github.com/ulekarsiddhant0-boop/spatial-partitioning-engine/actions/runs/52563454313) (`ubuntu-latest`, GCC Release `-O3`, `2,500` entities, `1280×800`, 10 warmup + 60 measured frames, seed `1337`):

| Metric | Brute Force $O(N^2)$ | Quadtree Pool | Comparison |
|---|---:|---:|---:|
| Mean step time | 2,945.89 µs | **1,015.47 µs** | **2.90× faster** |
| p50 / p95 / p99 | 2,935.95 / 2,988.27 / 3,047.64 µs | **1,013.22 / 1,040.49 / 1,047.39 µs** | — |
| Avg narrowphase checks | 3,123,750.00 | **529.32** | **99.98% reduction** |
| `MAX_DEPTH` overflow entries | — | 0 | No UB (ASan+UBSan pass) |

*Note: Over 70 simulated frames, small floating-point ordering differences yield 5,636 vs 5,704 cumulative collisions; exact single-step collision parity (including unequal radii) is asserted by `tests/test_quadtree.cpp` under ASan+UBSan (0.09s).*

## Known Limitations

- Single-threaded simulation step; no broadphase Sweep-and-Prune or Uniform Grid comparison yet.
- Point-center quadtree insertion with expanded query extent (`r_i + maxRadius`); worst-case query degrades if a single outlier entity has a huge radius relative to all others.
