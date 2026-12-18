// main.cpp — program entry point and orchestration layer.
//
// Responsibilities kept deliberately narrow:
//   1. Open/configure the raylib window.
//   2. Own the flock (the std::vector<Boid>) and its config.
//   3. Feed user input and frame timing into the simulation/update calls.
//   4. Drive one frame: input -> update (timed) -> draw.
// All flock math lives in Boid.cpp; this file only wires pieces together.

#include "Boid.h"          // Boid, BoidConfig, Spawn/Update/Draw declarations
#include "raylib.h"         // window, input, drawing, TextFormat
#include "resource_dir.h"   // template helper: SearchAndSetResourceDir

#include <chrono>           // std::chrono: wall-clock-independent step timing
#include <cstddef>          // std::size_t

int main() {
    constexpr int screenWidth = 1280;     // constexpr: fixed at compile time
    constexpr int screenHeight = 720;
    constexpr std::size_t initialBoidCount = 500;

    constexpr std::size_t maxBoidCount = 6000;;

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

    // Which neighbor-query implementation UpdateBoids uses. Starts on the
    // naive baseline; the M key flips it at runtime so both modes can be
    // observed and timed on the SAME live flock without respawning.
    bool useSpatialHash = false;

    // Exponentially smoothed update-step duration in milliseconds. Raw
    // per-frame timings jitter (OS scheduling, cache effects), so the HUD
    // shows a moving average: 10% weight to the newest sample, 90% kept from
    // history. This is the "average update step duration" metric.
    float smoothedStepMs = 0.0f;

    // Main loop: runs once per frame until the window is closed
    // (WindowShouldClose() is true on the OS close event or ESC by default).
    while (!WindowShouldClose()) {
        // --- Input ---------------------------------------------------------
        // Variable boid counts so both modes can be shown scaling from
        // hundreds up to maxBoidCount. IsKeyPressed done once per physical
        // press. Adding spawns a batch and appends it, clamped to the cap
        // (std::min keeps the batch from pushing the flock past the limit);
        // removing uses resize() to truncate the vector (destroying only
        // the tail elements).
        if (IsKeyPressed(KEY_UP) && boids.size() < maxBoidCount) {
            const std::size_t roomLeft = maxBoidCount - boids.size();
            const std::size_t batch = roomLeft < 100 ? roomLeft : 100;   // clamp this batch to the cap
            std::vector<Boid> added = SpawnBoids(batch, screenWidth, screenHeight);
            boids.insert(boids.end(), added.begin(), added.end());
        }
        if (IsKeyPressed(KEY_DOWN) && boids.size() >= 100) {
            boids.resize(boids.size() - 100);
        }
        if (IsKeyPressed(KEY_M)) {
            useSpatialHash = !useSpatialHash;   // toggle neighbor-query mode
        }

        // --- Simulate ------------------------------------------------------
        // GetFrameTime() returns last frame's duration in seconds; passing it
        // in keeps Boid.cpp free of raylib timing calls.
        const float dt = GetFrameTime();

        // Time exactly the simulation step, wrapped as close around the
        // UpdateBoids call as possible so input handling, drawing, and the
        // GPU wait do not pollute the measurement. std::chrono::steady_clock
        // is the correct clock for intervals: it is guaranteed monotonic
        // (never jumps when the OS resets wall time). Taking the difference
        // of two time_points yields a std::chrono::duration;
        // duration<double, std::milli> converts that tick count into
        // milliseconds as a double — no manual tick-to-seconds math.
        const auto stepStart = std::chrono::steady_clock::now();
        UpdateBoids(boids, dt, config, useSpatialHash);
        const auto stepEnd = std::chrono::steady_clock::now();
        const double stepMs = std::chrono::duration<double, std::milli>(stepEnd - stepStart).count();

        smoothedStepMs += 0.1f * (static_cast<float>(stepMs) - smoothedStepMs);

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
        DrawRectangle(12, 12, 286, 116, panel);
        DrawRectangleLinesEx(Rectangle{12, 12, 286, 116}, 1, panelEdge);
        DrawRectangle(12, screenHeight - 44, 470, 34, panel);
        DrawRectangleLinesEx(Rectangle{12, static_cast<float>(screenHeight) - 44, 470, 34}, 1, panelEdge);

        // TextFormat is raylib's printf-style formatter; "%zu" prints a
        // std::size_t. These four lines ARE the metrics requirement: boid
        // count, FPS, the active neighbor-query mode, and the smoothed
        // update-step duration in milliseconds.
        DrawText(TextFormat("Boids: %zu", boids.size()), 20, 20, 20, RAYWHITE);
        DrawText(TextFormat("FPS: %d", GetFPS()), 20, 48, 20, RAYWHITE);
        // Mode line names the running query implementation; amber separates
        // the headline result (which data structure is active) from counts.
        DrawText(useSpatialHash ? "Mode: Spatial Hash (O(N))" : "Mode: Naive (O(N^2))",
                 20, 76, 20, Color{255, 204, 92, 255});
        DrawText(TextFormat("Step: %.2f ms", static_cast<double>(smoothedStepMs)), 20, 104, 20, RAYWHITE);
        DrawText(TextFormat("UP: +100 boids  DOWN: -100 boids  M: switch mode  (max %zu)",
                           maxBoidCount),
                 20, screenHeight - 38, 18, Color{212, 218, 228, 255});
        EndDrawing();
    }

    CloseWindow();   // releases the GL context and window
    return 0;
}
