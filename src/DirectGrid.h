#pragma once

// DirectGrid.h — fixed dense-array spatial grid for neighbor queries.

#include "Boid.h"        // Boid
#include "raylib.h"     // Vector2

#include <cstddef>       // std::size_t
#include <vector>        // std::vector

// Same partitioning and query as SpatialHash, 
// but the container is one flat std::vector w/
// cellsX * cellsY entries reached by index arithmetic 
// instead of hashing. 
// Direct grid properties: 
// worst-case O(1) lookup and contiguous buckets, 
// Cell size equals the perception radius, so queries span at most a 3x3 cell block.
// Rebuild always has to rebuild all C cells, whether or not they're empty.


class DirectGrid {
public:
    explicit DirectGrid(float cellSize);   // clamps non-positive sizes to 1

    // Refills all buckets for this frame. O(N + C) time and space.
    // versus O(N) for spatial hashing.

    void Rebuild(const std::vector<Boid>& boids);

    // Read-only grid facts for the HUD overlay. All O(1).
    float CellSize() const;
    int CellsX() const;
    int CellsY() const;
    int CountAt(int cx, int cy) const;

    // Same visitor definition as SpatialHash::ForEachNeighbor:
    // true neighbors only
    // O(1) cells visited (3x3), O(k) total work, k being cell density.
    template <typename Visitor>
    void ForEachNeighbor(Vector2 center, float radius, Visitor&& visit) const {
        const int minCx = CellIndexOf(center.x - radius);
        const int maxCx = CellIndexOf(center.x + radius);
        const int minCy = CellIndexOf(center.y - radius);
        const int maxCy = CellIndexOf(center.y + radius);
        //min and max search radius.
        for (int cy = minCy; cy <= maxCy; ++cy) {
            for (int cx = minCx; cx <= maxCx; ++cx) {
                const std::vector<const Boid*>& bucket = cells_[CellSlot(cx, cy)];
                for (const Boid* boid : bucket) {
                    visit(*boid);
                }
                //calculates the cell's slot with CellSlot.
            }
        }
    }

private:
    static int CellIndexOf(float coordinate, float cellSize);
    int CellIndexOf(float coordinate) const;

    // Folds raw cell indices into the grid range and returns their array slot.
    std::size_t CellSlot(int cx, int cy) const;

    float cellSize_;
    int cellsX_ = 0;
    int cellsY_ = 0;

    std::vector<std::vector<const Boid*>> cells_;   // one bucket per cell
};
