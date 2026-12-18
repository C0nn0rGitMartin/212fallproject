#pragma once

// SpatialHash.h — uniform-grid spatial hash for neighbor queries.

#include "Boid.h"        // Boid
#include "raylib.h"     // Vector2

#include <cstddef>       // std::size_t
#include <unordered_map> // std::unordered_map
#include <vector>        // std::vector

// Buckets boids into square cells of side `cellSize` (set to the perception
// radius, so a query circle overlaps at most a 3x3 cell block and every
// possible neighbor is found there). The table maps packed cell keys to
// buckets and holds ONLY occupied cells, so sparse screens cost little.
// Cell indices fold modulo grid dimensions, making screen edges adjacent 
// (0 and right/bottom edge) (toroidal),
class SpatialHash {
public:
    explicit SpatialHash(float cellSize); //stores cell size, pushes very small values to 1 to avoid
                                          //divide by zero later

    // Refills all buckets for this frame. O(N) average time, O(N) space.
    void Rebuild(const std::vector<Boid>& boids);

    // Read-only grid facts for the HUD overlay. All O(1).
    float CellSize() const;
    int CellsX() const;
    int CellsY() const;
    int CountAt(int cx, int cy) const;   // boids stored in one cell
    // for DrawGridOverlay

    // Calls visit(boid) for every boid in the cells overlapping the circle
    // (center, radius): a superset of true neighbors; radius filtering stays
    // in Boid.cpp. O(1) cells visited (3x3), O(k) total work.

    // compile time optimization suggested by CLINE
    template <typename Visitor>
    void ForEachNeighbor(Vector2 center, float radius, Visitor&& visit) const {
        const int minCx = CellIndexOf(center.x - radius);
        const int maxCx = CellIndexOf(center.x + radius);
        //gives leftmost and rightmost cells the search circle can see
        const int minCy = CellIndexOf(center.y - radius);
        const int maxCy = CellIndexOf(center.y + radius);
        //top and bottom distances

        for (int cy = minCy; cy <= maxCy; ++cy) {
            for (int cx = minCx; cx <= maxCx; ++cx) {
                const auto found = buckets_.find(Key(cx, cy));
                if (found == buckets_.end()) continue;
                for (const Boid* boid : found->second) {
                    visit(*boid);
                }
                //reads over each cell (between min and max calculated), at most 3x3 as defined by radius<=cellsize
            
            }
        }
    }

private:
    static int CellIndexOf(float coordinate, float cellSize);
    int CellIndexOf(float coordinate) const;
    //in Rebuild and ForEachneighbor, cellsize isn't needed, so the overloaded definition can be called to avoid
    // reusing cellsize call

    // Folds raw cell indices into the grid range and packs them into one key.
    std::size_t Key(int cx, int cy) const;
    //table address calculation from center of the "circle" for a boid

    float cellSize_;
    int cellsX_ = 0;
    int cellsY_ = 0;

    std::unordered_map<std::size_t, std::vector<const Boid*>> buckets_;
    // the actual map of keys and the boids vector held in buckets.
};
