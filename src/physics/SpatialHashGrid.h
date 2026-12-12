#ifndef SPATIAL_HASH_GRID_H
#define SPATIAL_HASH_GRID_H

#include "RigidBody.h"
#include "../math/Vec3.h"
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>
#include <cmath>
#include <cfloat>
#include <algorithm>

// =====================================================================
// Axis-aligned bounding box, in world space.
// =====================================================================
struct AABB {
    Vec3 min;
    Vec3 max;
};

// Computes a tight world-space AABB for a body.
// Spheres: trivial. Boxes: transform all 8 corners by the orientation
// and take the min/max — cheap and correct for any rotation.
inline AABB ComputeWorldAABB(const RigidBody& body) {
    if (body.shapeType == ShapeType::SPHERE) {
        Vec3 r(body.radius, body.radius, body.radius);
        return AABB{ body.position - r, body.position + r };
    }

    Vec3 he = body.halfExtents;
    Vec3 corners[8] = {
        Vec3(-he.x, -he.y, -he.z), Vec3( he.x, -he.y, -he.z),
        Vec3( he.x,  he.y, -he.z), Vec3(-he.x,  he.y, -he.z),
        Vec3(-he.x, -he.y,  he.z), Vec3( he.x, -he.y,  he.z),
        Vec3( he.x,  he.y,  he.z), Vec3(-he.x,  he.y,  he.z)
    };

    Vec3 mn( FLT_MAX,  FLT_MAX,  FLT_MAX);
    Vec3 mx(-FLT_MAX, -FLT_MAX, -FLT_MAX);
    for (int i = 0; i < 8; i++) {
        Vec3 w = body.position + body.orientation.rotate(corners[i]);
        mn.x = std::min(mn.x, w.x); mn.y = std::min(mn.y, w.y); mn.z = std::min(mn.z, w.z);
        mx.x = std::max(mx.x, w.x); mx.y = std::max(mx.y, w.y); mx.z = std::max(mx.z, w.z);
    }
    return AABB{ mn, mx };
}

// =====================================================================
// Uniform spatial hash grid.
//
// Bodies are inserted into every cell their AABB overlaps (important for
// bodies that straddle a cell boundary, or that are larger than a cell).
// Candidate pairs are gathered by walking every cell's bucket; a pair
// that shares more than one cell is deduplicated via a per-frame set.
//
// This is a broad phase only — it produces "these might be touching"
// pairs. Narrow phase (SphereSphereContacts, BoxBoxContacts, etc.) still
// does the exact test, same as before.
// =====================================================================
class SpatialHashGrid {
public:
    // cellSize should be roughly the size of your average/largest body.
    // Too small -> a body spans many cells (more insert work).
    // Too large -> each cell holds many bodies (more pair tests, closer
    // to brute force). A good starting point is ~2x the average body
    // bounding radius.
    explicit SpatialHashGrid(float cellSize) : cellSize(cellSize) {}

    void setCellSize(float newCellSize) { cellSize = newCellSize; }

    // Clears and rebuilds the grid from scratch. Call once per frame
    // before querying pairs.
    void build(const std::vector<RigidBody>& bodies) {
        cells.clear();
        for (int i = 0; i < (int)bodies.size(); i++) {
            AABB box = ComputeWorldAABB(bodies[i]);
            insert(i, box);
        }
    }

    // Fills outPairs with every (i, j), i < j, whose AABBs share at
    // least one grid cell. Cleared internally, so just read it after.
    void computeCandidatePairs(std::vector<std::pair<int, int>>& outPairs) {
        outPairs.clear();
        seenPairs.clear();

        for (auto& entry : cells) {
            const std::vector<int>& indices = entry.second;
            for (size_t a = 0; a < indices.size(); a++) {
                for (size_t b = a + 1; b < indices.size(); b++) {
                    int i = indices[a];
                    int j = indices[b];
                    if (i > j) std::swap(i, j);

                    uint64_t pairKey = (uint64_t(uint32_t(i)) << 32) | uint32_t(j);
                    if (seenPairs.insert(pairKey).second) {
                        outPairs.emplace_back(i, j);
                    }
                }
            }
        }
    }

private:
    float cellSize;
    std::unordered_map<int64_t, std::vector<int>> cells;
    std::unordered_set<uint64_t> seenPairs;

    void insert(int bodyIndex, const AABB& box) {
        int minX = (int)std::floor(box.min.x / cellSize);
        int minY = (int)std::floor(box.min.y / cellSize);
        int minZ = (int)std::floor(box.min.z / cellSize);
        int maxX = (int)std::floor(box.max.x / cellSize);
        int maxY = (int)std::floor(box.max.y / cellSize);
        int maxZ = (int)std::floor(box.max.z / cellSize);

        for (int x = minX; x <= maxX; x++)
            for (int y = minY; y <= maxY; y++)
                for (int z = minZ; z <= maxZ; z++)
                    cells[Key(x, y, z)].push_back(bodyIndex);
    }

    // Standard "large prime" spatial hash (Teschner et al.), XOR-combined
    // into a single 64-bit key. Doesn't need a bounded world size and
    // handles negative coordinates fine.
    static int64_t Key(int x, int y, int z) {
        const int64_t P1 = 73856093;
        const int64_t P2 = 19349663;
        const int64_t P3 = 83492791;
        return (int64_t(x) * P1) ^ (int64_t(y) * P2) ^ (int64_t(z) * P3);
    }
};

#endif
