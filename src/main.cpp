// main.cpp — program entry point and orchestration layer.
//
// Responsibilities kept deliberately narrow:
//   1. Open/configure the raylib window.
//   2. Own the flock (the std::vector<Boid>) and its config.
//   3. Feed user input and frame timing into the simulation/update calls.
//   4. Drive one frame: input -> update -> draw.
// All flock math lives in Boid.cpp; this file only wires pieces together.

#include "Boid.h"          // Boid, BoidConfig, Spawn/Update/Draw declarations
#include "raylib.h"         // window, input, drawing, TextFormat
#include "resource_dir.h"   // template helper: SearchAndSetResourceDir

#include <cstddef>          // std::size_t

int main() {
    constexpr int screenWidth = 1280;     // constexpr: fixed at compile time
    constexpr int screenHeight = 720;
    constexpr std::size_t initialBoidCount = 500;

    // Window setup. SetConfigFlags must run BEFORE InitWindow to take effect.
    // FLAG_VSYNC_HINT caps the frame rate to the monitor refresh; useful now,
    // but the performance-comparison runs will switch to uncapped FPS.
    // FLAG_WINDOW_HIGHDPI requests full-resolution rendering on HiDPI screens.
    SetConfigFlags(FLAG_VSYNC_HINT | FLAG_WINDOW_HIGHDPI);
    InitWindow(screenWidth, screenHeight, "2D Boids: Spatial Hashing vs Naive");

    // raylib template convention (resource_dir.h ships with the quickstart):
    // locate the "resources" directory near the executable and make it the
    // working directory, so asset loads use stable relative paths later.
    SearchAndSetResourceDir("resources");

    BoidConfig config;   // default-constructed with the values in Boid.h
    std::vector<Boid> boids = SpawnBoids(initialBoidCount, screenWidth, screenHeight);

    // Main loop: runs once per frame until the window is closed
    // (WindowShouldClose() is true on the OS close event or ESC by default).
    while (!WindowShouldClose()) {
        // --- Input ---------------------------------------------------------
        // Variable boid counts so both modes can later be shown scaling from
        // hundreds to 10,000+. IsKeyPressed done once per physical press.
        // Adding spawns a batch and appends it; removing uses resize() to
        // truncate the vector (destroying only the tail elements).
        if (IsKeyPressed(KEY_UP)) {
            std::vector<Boid> added = SpawnBoids(100, screenWidth, screenHeight);
            boids.insert(boids.end(), added.begin(), added.end());
        }
        if (IsKeyPressed(KEY_DOWN) && boids.size() >= 100) {
            boids.resize(boids.size() - 100);
        }

        // --- Simulate ------------------------------------------------------
        // GetFrameTime() returns last frame's duration in seconds; passing it
        // in keeps Boid.cpp free of raylib timing calls.
        const float dt = GetFrameTime();
        UpdateBoids(boids, dt, config);

        // --- Draw ----------------------------------------------------------
        // All drawing must sit between BeginDrawing/EndDrawing; raylib swaps
        // the finished frame to the screen at EndDrawing.
        BeginDrawing();
        ClearBackground(Color{10, 12, 18, 255});   // opaque near-black blue

        DrawBoids(boids, config);

        // Translucent backing panels keep the HUD readable when the flock
        // grows dense enough to cover the whole screen.
        const Color panel{12, 16, 24, 200};
        const Color panelEdge{70, 82, 102, 255};
        DrawRectangle(12, 12, 268, 92, panel);
        DrawRectangleLinesEx(Rectangle{12, 12, 268, 92}, 1, panelEdge);
        DrawRectangle(12, screenHeight - 44, 344, 34, panel);
        DrawRectangleLinesEx(Rectangle{12, static_cast<float>(screenHeight) - 44, 344, 34}, 1, panelEdge);

        // TextFormat is raylib's printf-style formatter; "%zu" prints a
        // std::size_t. This HUD is the start of the metrics requirement
        // (boid count, FPS, and mode now; step-time in ms later).
        DrawText(TextFormat("Boids: %zu", boids.size()), 20, 20, 20, RAYWHITE);
        DrawText(TextFormat("FPS: %d", GetFPS()), 20, 48, 20, RAYWHITE);
        // Mode line: states which neighbor-query implementation is running,
        // so a viewer of the demo can tell what they are looking at.
        DrawText("Mode: Naive (O(N^2))", 20, 76, 20, Color{255, 204, 92, 255});
        DrawText("UP: +100 boids  DOWN: -100 boids", 20, screenHeight - 38, 18, Color{212, 218, 228, 255});
        EndDrawing();
    }

    CloseWindow();   // releases the GL context and window
    return 0;
}
