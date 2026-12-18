#include "SpatialHash.h"   // the declarations this file implements

#include <cmath>          // std::ceil, std::floor

// ---------------------------------------------------------------------------
// SpatialHash constructor — stores the cell size, clamped for safety.
// ---------------------------------------------------------------------------
SpatialHash::SpatialHash(float cellSize)
    : cellSize_(cellSize > 0.0f ? cellSize : 1.0f) {
}

// ---------------------------------------------------------------------------
// Rebuild — refill the grid for this frame.
//
// Two phases:
//   1. Size the grid from the CURRENT window dimensions (cheap raylib
//      property reads) so a resized window still divides correctly.
//   2. Clear last frame's buckets, then insert every boid into the one cell
//      containing its position: compute the cell index per axis, pack the
//      pair into a key (Key folds indices toroidally), append the pointer.
//
// buckets_.reserve() pre-sizes the hash table's bucket array so the N inserts
// of this frame do not trigger repeated rehash-growth passes — the same
// reserve-before-fill idea SpawnBoids applies to its std::vector.
//
// Clearing and reinserting each frame is the standard approach for moving
// agents: updating individual entries as boids cross cell borders costs more
// bookkeeping than a plain O(N) refill.
//
// Time complexity: O(N) average (N inserts into an average-O(1) map).
// Space complexity: O(N) across all buckets.
// ---------------------------------------------------------------------------
void SpatialHash::Rebuild(const std::vector<Boid>& boids) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    cellsX_ = static_cast<int>(std::ceil(width / cellSize_));
    cellsY_ = static_cast<int>(std::ceil(height / cellSize_));
    if (cellsX_ < 1) cellsX_ = 1;   // degenerate/tiny windows still yield a grid
    if (cellsY_ < 1) cellsY_ = 1;

    buckets_.clear();
    buckets_.reserve(boids.size());

    for (const Boid& boid : boids) {
        const int cx = CellIndexOf(boid.position.x);
        const int cy = CellIndexOf(boid.position.y);
        buckets_[Key(cx, cy)].push_back(&boid);   // operator[] default-creates the bucket on first use
    }
}

// ---------------------------------------------------------------------------
// CellIndexOf — cell index along one axis for a world-space coordinate.
// Dividing by cellSize_ and flooring yields the correct cell for any input
// sign; out-of-range indices are folded back into the grid by Key below.
// Time complexity: O(1).
// ---------------------------------------------------------------------------
int SpatialHash::CellIndexOf(float coordinate, float cellSize) {
    return static_cast<int>(std::floor(coordinate / cellSize));
}

int SpatialHash::CellIndexOf(float coordinate) const {
    return CellIndexOf(coordinate, cellSize_);
}

// ---------------------------------------------------------------------------
// Key — packs a cell (cx, cy) into one integer hash-table key.
//
// Fold first: ((index % dim) + dim) % dim maps any integer — including the
// out-of-range and negative values a toroidal query produces — onto
// [0, dim), stitching screen edges together (column cellsX_ becomes 0).
// Pack second: column * rows + row gives every cell a distinct non-negative
// key with no custom hash function for a pair type.
// Time complexity: O(1).
// ---------------------------------------------------------------------------
std::size_t SpatialHash::Key(int cx, int cy) const {
    const int fx = ((cx % cellsX_) + cellsX_) % cellsX_;
    const int fy = ((cy % cellsY_) + cellsY_) % cellsY_;
    return static_cast<std::size_t>(fx) * static_cast<std::size_t>(cellsY_)
         + static_cast<std::size_t>(fy);
}
