// main.cpp — window, input, ownership of the flock and grids, timing, HUD.

// raylib supplies windowing/input/drawing/TextFormat and GetFrameTime/
// GetFPS/GetScreenWidth/Height; std::chrono supplies the step timer
// raylib required float type for math methods!

#include "Boid.h"          // project: boid types, QueryMode
#include "DirectGrid.h"    // project: dense grid
#include "SpatialHash.h"   // project: hash grid
#include "raylib.h"         // raylib: window, input, drawing, TextFormat
#include "resource_dir.h"   // raylib template helper: SearchAndSetResourceDir

#include <chrono>           // std::chrono: steady_clock step timing
#include <cstddef>          // std::size_t

// HUD label for the active QueryMode. O(1).
static const char* ModeLabel(QueryMode mode) {
    switch (mode) {
        case QueryMode::Naive:       return "Mode: Naive (O(N^2))";
        case QueryMode::SpatialHash: return "Mode: Spatial Hash (O(N))";
        case QueryMode::DirectGrid:  return "Mode: Direct Grid (O(N))";
    }
    return "Mode: Unknown";
}

// Project-defined renderer: draws the active grid's cells behind the flock —
// faint borders on empty cells, teal fills brightening with occupancy so
// the cell structure is visible. Reads only the O(1) overlay
// accessors; runs in the draw phase, outside the timed step. O(C) draw calls.
static void DrawGridOverlay(QueryMode mode, const SpatialHash& hash, const DirectGrid& grid) {
    if (mode == QueryMode::Naive) return;   // no active grid in naive mode

    const float cellSize = (mode == QueryMode::SpatialHash) ? hash.CellSize() : grid.CellSize();
    const int cellsX     = (mode == QueryMode::SpatialHash) ? hash.CellsX()  : grid.CellsX();
    const int cellsY     = (mode == QueryMode::SpatialHash) ? hash.CellsY()  : grid.CellsY();
    //chooses the cell size, location, and nearby count. Based on either hash or direct grid.
    for (int cy = 0; cy < cellsY; ++cy) {
        for (int cx = 0; cx < cellsX; ++cx) {
            const int count = (mode == QueryMode::SpatialHash) ? hash.CountAt(cx, cy)
                                                               : grid.CountAt(cx, cy);

            const Rectangle cellRect{static_cast<float>(cx) * cellSize,
                                     static_cast<float>(cy) * cellSize,
                                     cellSize, cellSize};
                //definition of the cell rectangle
            if (count > 0) {   
                const int fillAlpha = 40 + count * 12;
                const int clamped = fillAlpha > 170 ? 170 : fillAlpha;
                DrawRectangleRec(cellRect, Color{0, 200, 200, static_cast<unsigned char>(clamped)});
            }
            DrawRectangleLinesEx(cellRect, 1, Color{70, 90, 120, 110});
            //draws the rectangles based on nearby count
        }
    }
}

int main() {
    constexpr int screenWidth = 1280;
    constexpr int screenHeight = 720;
    constexpr std::size_t initialBoidCount = 500;
    constexpr std::size_t maxBoidCount = 4000;

    // Flags must be set before InitWindow; VSync maxes FPS to the refresh rate,
    // so Step ms (not FPS) is the trusted comparison metric.
    SetConfigFlags(FLAG_VSYNC_HINT | FLAG_WINDOW_HIGHDPI);
    InitWindow(screenWidth, screenHeight, "2D Boids: Spatial Hashing vs Naive");

    // Reads resources from raylib default library setup.
    SearchAndSetResourceDir("resources");

    BoidConfig config; //declaration of config: radius, weights, speed, turning strength)

    std::vector<Boid> boids = SpawnBoids(initialBoidCount, screenWidth, screenHeight); 
                       //boid declaration, creation!!

    // Active neighbor-query mode; M cycles Naive -> SpatialHash -> DirectGrid.
    QueryMode mode = QueryMode::Naive;

    // Grid structures, visually the same. Separate declarations for 
    // the active grid structure for each frame rebuild. 
    SpatialHash spatialHash(config.perceptionRadius); // config for both keeps search within 3x3
    DirectGrid directGrid(config.perceptionRadius);   // seen with teal squares

    bool showGridOverlay = false;   // toggled with G
    float smoothedStepMs = 0.0f;    // hud step update time, how long a simulation update took.
                                    // Smoothed by comparing 90% of the average of the last with the value of the current
                                    // helps lower sudden spikes, done as a float as per raylib convention

    while (!WindowShouldClose()) {
        // Input: population batches clamped to the cap, mode cycle, overlay.
        if (IsKeyPressed(KEY_UP) && boids.size() < maxBoidCount) {
            const std::size_t roomLeft = maxBoidCount - boids.size();
            //keeps check of how many possible, in order to see how many 
            // can be added when close to limit
            const std::size_t batch = roomLeft < 100 ? roomLeft : 100;
            std::vector<Boid> added = SpawnBoids(batch, screenWidth, screenHeight);
            //creates actual boids within the Window, interaction layer between data and screen
            boids.insert(boids.end(), added.begin(), added.end());
        }
        if (IsKeyPressed(KEY_DOWN) && boids.size() >= 100) {
            boids.resize(boids.size() - 100);
        }
        //delete 100 boids, the last 100 added, independent of location.
        if (IsKeyPressed(KEY_M)) {
            switch (mode) {
                case QueryMode::Naive:       mode = QueryMode::SpatialHash; break;
                case QueryMode::SpatialHash: mode = QueryMode::DirectGrid;  break;
                case QueryMode::DirectGrid:  mode = QueryMode::Naive;       break;
            }
        }
        //switches mode, raylib function
        if (IsKeyPressed(KEY_G)) {
            showGridOverlay = !showGridOverlay;
        }

        const float dt = GetFrameTime();
        //the duration of the last frame, for average to keep it independent of FPS

        // Timed simulation step: the active grid's erebuild is included on
        // purpose — refilling is a real per-frame cost of using that mode.
        // steady_clock is monotonic, not based on OS timing. duration<double, milli> yields ms from ticks.
        const auto stepStart = std::chrono::steady_clock::now();
        if (mode == QueryMode::SpatialHash) {
            spatialHash.Rebuild(boids);   // O(N)
        } else if (mode == QueryMode::DirectGrid) {
            directGrid.Rebuild(boids);   // O(N + C)
        }
        //Direct never rebuilds! Constant scanning required!!!

        UpdateBoids(boids, dt, config, mode, spatialHash, directGrid);
        //one frame of simulation, runs the Steering function for mode
        const auto stepEnd = std::chrono::steady_clock::now();
        const double stepMs = std::chrono::duration<double, std::milli>(stepEnd - stepStart).count();
                    //The current estimate of time, based on start and end of step in ms.
        smoothedStepMs += 0.1f * (static_cast<float>(stepMs) - smoothedStepMs); 
        //calculates the average, keeps 10% of new data and 90% of old average for smooth results. 
        
        //raylib work
        BeginDrawing();
        ClearBackground(Color{10, 12, 18, 255});

        // Overlay first so cell fills read as ground beneath the boids.
        if (showGridOverlay) {
            DrawGridOverlay(mode, spatialHash, directGrid);
        }

        DrawBoids(boids, config);

        // HUD: translucent panels keep the text readable over a dense flock.
        const Color panel{12, 16, 24, 200};
        const Color panelEdge{70, 82, 102, 255};
        DrawRectangle(12, 12, 286, 116, panel);
        DrawRectangleLinesEx(Rectangle{12, 12, 286, 116}, 1, panelEdge);
        DrawRectangle(12, screenHeight - 44, 560, 34, panel);
        DrawRectangleLinesEx(Rectangle{12, static_cast<float>(screenHeight) - 44, 560, 34}, 1, panelEdge);
            //for printing std::size_t
        DrawText(TextFormat("Boids: %zu", boids.size()), 20, 20, 20, RAYWHITE);
            //for printing int for FPS
        DrawText(TextFormat("FPS: %d", GetFPS()), 20, 48, 20, RAYWHITE);
        DrawText(ModeLabel(mode), 20, 76, 20, Color{255, 204, 92, 255});
        DrawText(TextFormat("Step: %.2f ms", static_cast<double>(smoothedStepMs)), 20, 104, 20, RAYWHITE);
            //for float/double
        DrawText("UP: +100 boids  DOWN: -100 boids  M: cycle mode  G: grid overlay",
                 20, screenHeight - 38, 18, Color{212, 218, 228, 255});
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
