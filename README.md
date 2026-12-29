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

## Benchmarks

Historical single-frame GUI screenshots previously reported ~300–800 checks for 2,000 entities at 1200×800; those numbers reflected unaveraged VSync-capped single frames and predated the `1280x800` / `2500`-entity simulation and correctness fixes. Reproducible headless benchmark numbers (mean/p50/p95/p99) are produced by `spatial_bench` in [`.github/workflows/ci.yml`](.github/workflows/ci.yml) on `ubuntu-latest`.

## Known Limitations

- Single-threaded simulation step; no broadphase Sweep-and-Prune or Uniform Grid comparison yet.
- Point-center quadtree insertion with expanded query extent (`r_i + maxRadius`); worst-case query degrades if a single outlier entity has a huge radius relative to all others.
