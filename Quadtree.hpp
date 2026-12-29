#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    float dot(const Vec2& o) const { return x * o.x + y * o.y; }
    float lengthSq() const { return x * x + y * y; }
    float length() const { return std::sqrt(lengthSq()); }
    Vec2 normalized() const {
        float l = length();
        return l > 0.0001f ? Vec2{x / l, y / l} : Vec2{0.0f, 0.0f};
    }
};

struct AABB {
    float x = 0.0f;     // Center X
    float y = 0.0f;     // Center Y
    float halfW = 0.0f;
    float halfH = 0.0f;

    bool contains(const Vec2& pt) const {
        return (pt.x >= x - halfW && pt.x <= x + halfW &&
                pt.y >= y - halfH && pt.y <= y + halfH);
    }

    bool intersects(const AABB& o) const {
        return !(o.x - o.halfW > x + halfW ||
                 o.x + o.halfW < x - halfW ||
                 o.y - o.halfH > y + halfH ||
                 o.y + o.halfH < y - halfH);
    }
};

struct Entity {
    int id = 0;
    Vec2 pos{};
    Vec2 vel{};
    float radius = 1.0f;
    float mass = 1.0f;
    bool isColliding = false;
};

// Flat contiguous Node Pool Quadtree with an arena-backed overflow list at MAX_DEPTH.
// Avoids per-node heap allocations and prevents buffer overflow when more than CAPACITY
// entities share a leaf at MAX_DEPTH (e.g. coincident or tightly clustered particles).
class QuadtreePool {
public:
    static constexpr int CAPACITY = 8;
    static constexpr int MAX_DEPTH = 6;
    // Maximum nodes in a full 4-ary tree of height MAX_DEPTH: (4^(6+1) - 1) / 3 = 5,461.
    static constexpr std::size_t MAX_NODES = 5461;

    struct Node {
        AABB boundary{};
        int depth = 0;
        int count = 0;
        int entityIndices[CAPACITY]{};
        int childIndex = -1;     // Base index of 4 contiguous children; -1 if leaf
        int overflowHead = -1;   // Head index into overflow arena for MAX_DEPTH leaves

        bool isLeaf() const { return childIndex == -1; }
    };

    struct OverflowEntry {
        int entityIdx = -1;
        int next = -1;
    };

private:
    std::vector<Node> nodes;
    std::vector<OverflowEntry> overflow;
    const std::vector<Entity>* entitiesRef = nullptr;

    void appendEntity(int nodeIdx, int entityIdx) {
        Node& node = nodes[nodeIdx];
        if (node.count < CAPACITY) {
            node.entityIndices[node.count++] = entityIdx;
            return;
        }
        int entryIdx = static_cast<int>(overflow.size());
        overflow.push_back(OverflowEntry{entityIdx, node.overflowHead});
        nodes[nodeIdx].overflowHead = entryIdx;
    }

    void subdivide(int nodeIdx) {
        // Copy fields by value before resize may reallocate nodes.
        const AABB b = nodes[nodeIdx].boundary;
        const int d = nodes[nodeIdx].depth + 1;
        const int existingCount = nodes[nodeIdx].count;
        int existing[CAPACITY]{};
        for (int i = 0; i < existingCount; ++i) {
            existing[i] = nodes[nodeIdx].entityIndices[i];
        }

        const int nextChildIdx = static_cast<int>(nodes.size());
        nodes[nodeIdx].childIndex = nextChildIdx;
        nodes[nodeIdx].count = 0;
        nodes.resize(static_cast<std::size_t>(nextChildIdx) + 4);

        const float w = b.halfW * 0.5f;
        const float h = b.halfH * 0.5f;

        nodes[nextChildIdx + 0] = Node{{b.x - w, b.y - h, w, h}, d}; // NW
        nodes[nextChildIdx + 1] = Node{{b.x + w, b.y - h, w, h}, d}; // NE
        nodes[nextChildIdx + 2] = Node{{b.x - w, b.y + h, w, h}, d}; // SW
        nodes[nextChildIdx + 3] = Node{{b.x + w, b.y + h, w, h}, d}; // SE

        for (int i = 0; i < existingCount; ++i) {
            insertIntoChildren(nodeIdx, existing[i]);
        }
    }

    bool insertIntoChildren(int parentIdx, int entityIdx) {
        const int base = nodes[parentIdx].childIndex;
        const Vec2& p = (*entitiesRef)[entityIdx].pos;

        for (int i = 0; i < 4; ++i) {
            if (nodes[base + i].boundary.contains(p)) {
                return insertInternal(base + i, entityIdx);
            }
        }
        return false;
    }

    bool insertInternal(int nodeIdx, int entityIdx) {
        if (!nodes[nodeIdx].isLeaf()) {
            return insertIntoChildren(nodeIdx, entityIdx);
        }

        if (nodes[nodeIdx].count < CAPACITY || nodes[nodeIdx].depth >= MAX_DEPTH) {
            appendEntity(nodeIdx, entityIdx);
            return true;
        }

        subdivide(nodeIdx);
        return insertIntoChildren(nodeIdx, entityIdx);
    }

public:
    QuadtreePool() {
        nodes.reserve(MAX_NODES);
        overflow.reserve(256);
    }

    void reset(AABB rootBoundary, const std::vector<Entity>& entities) {
        nodes.clear();
        overflow.clear();
        entitiesRef = &entities;
        nodes.push_back(Node{rootBoundary, 0});
    }

    bool insert(int entityIdx) {
        if (!entitiesRef || nodes.empty()) {
            return false;
        }
        if (entityIdx < 0 || static_cast<std::size_t>(entityIdx) >= entitiesRef->size()) {
            return false;
        }
        if (!nodes[0].boundary.contains((*entitiesRef)[entityIdx].pos)) {
            return false;
        }
        return insertInternal(0, entityIdx);
    }

    void query(const AABB& range, std::vector<int>& results, int nodeIdx = 0) const {
        if (!entitiesRef || nodeIdx < 0 || static_cast<std::size_t>(nodeIdx) >= nodes.size()) {
            return;
        }
        const Node& node = nodes[nodeIdx];

        if (!node.boundary.intersects(range)) {
            return;
        }

        for (int i = 0; i < node.count; ++i) {
            const int eIdx = node.entityIndices[i];
            if (range.contains((*entitiesRef)[eIdx].pos)) {
                results.push_back(eIdx);
            }
        }

        for (int ov = node.overflowHead; ov != -1; ov = overflow[ov].next) {
            const int eIdx = overflow[ov].entityIdx;
            if (range.contains((*entitiesRef)[eIdx].pos)) {
                results.push_back(eIdx);
            }
        }

        if (!node.isLeaf()) {
            for (int i = 0; i < 4; ++i) {
                query(range, results, node.childIndex + i);
            }
        }
    }

    const std::vector<Node>& getAllNodes() const { return nodes; }
    std::size_t overflowSize() const { return overflow.size(); }
};
