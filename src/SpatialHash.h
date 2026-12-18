#pragma once

// SpatialHash.h — uniform-grid spatial hash for neighbor queries.
//
// This is the data-structure centerpiece of the project: it answers "which
// boids are near this position?" without scanning the whole flock. The
// public surface is deliberately tiny — construct, Rebuild() once per frame,
// then ForEachNeighbor() for each boid — so the simulation code stays
// independent of how neighbors are found (mirroring the naive path).

#include "Boid.h"        // Boid: the indexed element type
#include "raylib.h"     // Vector2

#include <cstddef>       // std::size_t
#include <unordered_map> // std::unordered_map: the hash table of cell -> boids
#include <vector>        // std::vector: each cell's bucket of Boid pointers

// ---------------------------------------------------------------------------
// class SpatialHash — buckets boids into a uniform grid of square cells.
//
// Layout: the screen is divided into cells of side length `cellSize`, and a
// hash table maps each occupied cell to the boids standing inside it. A query
// then only has to look at the cells overlapping the query circle instead of
// every boid on screen.
//
// Cell-size choice (the key design decision): cellSize is set equal to the
// flock's perception radius. A circle of radius r centered anywhere overlaps
// at most a 3x3 block of cells when r <= cellSize, so every possible
// neighbor of a boid is guaranteed to live in one of those 9 cells — the
// query can never miss a neighbor, and never needs to touch farther cells.
//
// std::unordered_map<std::size_t, std::vector<const Boid*>> is the table:
// std::unordered_map is the standard library's average-O(1) hash map; each
// value is a std::vector holding pointers to the boids in that cell
// (pointers are 8 bytes and never null — cheap to store and copy). Only
// OCCUPIED cells exist in the map, so sparse screens cost almost nothing.
//
// Toroidal folding: cell coordinates are reduced modulo the grid dimensions
// before hashing, so column 0 and the last column are treated as adjacent.
// Together with wrapped (toroidal) distance tests in Boid.cpp, a boid near
// the right edge perceives neighbors just past the left edge exactly as the
// naive mode does — the two modes produce the same neighbors.
// ---------------------------------------------------------------------------
class SpatialHash {
public:
    // cellSize: side length of one grid cell, in pixels. Non-positive values
    // are clamped to 1 so division below can never divide by zero.
    explicit SpatialHash(float cellSize);

    // Re-buckets every boid for the current frame. Called once per frame,
    // BEFORE any queries, because boids move every frame.
    // Time complexity: O(N) average — one hash-table insert per boid.
    // Space complexity: O(N) — every boid lands in exactly one bucket.
    void Rebuild(const std::vector<Boid>& boids);

    // Calls visit(boid) for every boid stored in the cells overlapping the
    // query circle (center, radius). This is a superset of the true
    // neighbors: distance filtering (perception radius, toroidal deltas)
    // stays in Boid.cpp, which applies the same tests the naive mode uses.
    // The visitor pattern (a callable parameter) lets the caller gather
    // whatever it needs per neighbor without this class knowing about
    // flocking rules — keeping the data structure free of simulation logic.
    //
    // With radius <= cellSize the loop spans at most 3x3 cells (see the
    // class comment), so cost is proportional to boids in those cells —
    // local density — not to total flock size N.
    // Time complexity: O(1) cells visited; O(k) work where k is the number
    // of boids actually living in those cells.
    template <typename Visitor>
    void ForEachNeighbor(Vector2 center, float radius, Visitor&& visit) const {
        const int minCx = CellIndexOf(center.x - radius);
        const int maxCx = CellIndexOf(center.x + radius);
        const int minCy = CellIndexOf(center.y - radius);
        const int maxCy = CellIndexOf(center.y + radius);

        // At most 3x3 iterations per axis pair because radius <= cellSize_.
        for (int cy = minCy; cy <= maxCy; ++cy) {
            for (int cx = minCx; cx <= maxCx; ++cx) {
                const auto found = buckets_.find(Key(cx, cy));
                if (found == buckets_.end()) continue;   // empty cell: skip
                for (const Boid* boid : found->second) {
                    visit(*boid);   // hand the boid to the caller's callback
                }
            }
        }
    }

private:
    // Maps one world-space coordinate to its cell index along that axis.
    // std::floor-style integer division of coordinate / cellSize_ gives the
    // cell a point belongs to for any sign of the input (out-of-range and
    // wrapped inputs are folded later, in Key).
    static int CellIndexOf(float coordinate, float cellSize);

    int CellIndexOf(float coordinate) const;

    // Folds a raw cell index into the valid grid range and packs the
    // (x, y) cell pair into one integer table key. Folding is the toroidal
    // trick: index cellsX_ is remapped to 0, -1 to cellsX_ - 1, so screen
    // edges behave as stitched together. Packing two 2D indices into one
    // number avoids writing a custom hash for a pair type.
    std::size_t Key(int cx, int cy) const;

    float cellSize_;   // side length of one cell in pixels
    int cellsX_ = 0;   // grid columns  (ceil(screenWidth  / cellSize_))
    int cellsY_ = 0;   // grid rows     (ceil(screenHeight / cellSize_))

    // Hash table: packed cell key -> boids standing in that cell.
    std::unordered_map<std::size_t, std::vector<const Boid*>> buckets_;
};
