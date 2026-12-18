#include "DirectGrid.h"

#include <cmath>
// 1280x720 size, 
// 60x60 pixel cell, 
// 22 x 12 cells, or 264 cells. 
DirectGrid::DirectGrid(float cellSize)
    : cellSize_(cellSize > 0.0f ? cellSize : 1.0f) {
}
//just ensures cellSize stays constant^

//constructor, with cellSize 
// Sizes the grid, allocates one bucket slot per cell (dense array must hold
// empty cells too the O(C) term the hash avoids), clears them, and inserts
// each boid into its cell. O(N + C).
void DirectGrid::Rebuild(const std::vector<Boid>& boids) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    cellsX_ = static_cast<int>(std::ceil(width / cellSize_));
    cellsY_ = static_cast<int>(std::ceil(height / cellSize_));
    if (cellsX_ < 1) cellsX_ = 1;
    if (cellsY_ < 1) cellsY_ = 1;
    //position safety
    cells_.assign(static_cast<std::size_t>(cellsX_) * static_cast<std::size_t>(cellsY_),
                  std::vector<const Boid*>{});

    for (const Boid& boid : boids) {
        cells_[CellSlot(CellIndexOf(boid.position.x), CellIndexOf(boid.position.y))].push_back(&boid);
    }
}

int DirectGrid::CellIndexOf(float coordinate, float cellSize) {
    return static_cast<int>(std::floor(coordinate / cellSize));
}

int DirectGrid::CellIndexOf(float coordinate) const {
    return CellIndexOf(coordinate, cellSize_);
}
//redundant overload in case of cellSize being supplied by caller

// Folds indices modulo the grid dimensions (toroidal edges) and maps them to
// slot = column * rows + row — the whole worst-case-O(1) lookup. O(1).
std::size_t DirectGrid::CellSlot(int cx, int cy) const {
    const int fx = ((cx % cellsX_) + cellsX_) % cellsX_;
    const int fy = ((cy % cellsY_) + cellsY_) % cellsY_;
    return static_cast<std::size_t>(fx) * static_cast<std::size_t>(cellsY_)
         + static_cast<std::size_t>(fy);
         // forces wrap around for outside the cells, first modulo can give negative, then modulo again gives positive
         // wrapped equivalent (-1 to 21, 22 to 0, etc). 
         //same double modulo as hashing, but uses the integer as index in large grid array
}

float DirectGrid::CellSize() const {
    return cellSize_;
}

int DirectGrid::CellsX() const {
    return cellsX_;
}

int DirectGrid::CellsY() const {
    return cellsY_;
}

int DirectGrid::CountAt(int cx, int cy) const {
    return static_cast<int>(cells_[CellSlot(cx, cy)].size());
}
