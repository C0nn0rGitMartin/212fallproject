#include "Boid.h"        // the declarations this file implements

#include <cmath>         // std::cos, std::atan2
#include <random>        // std::mt19937, std::random_device, distributions

// ---------------------------------------------------------------------------
// SpawnBoids — creates the starting flock.
//
// std::vector<Boid> (from <vector>) is a dynamic array: it grows as boids are
// added and frees its memory automatically when it goes out of scope. We
// reserve() capacity up front so push_back never has to reallocate mid-loop
// (an O(N) copying cost we can avoid because we know N in advance).
//
// Randomness: std::random_device asks the OS for a genuinely unpredictable
// seed; std::mt19937 is the Mersenne Twister engine it seeds, a fast,
// well-distributed generator that is the standard C++ choice for simulations;
// std::uniform_real_distribution<float> maps that engine's raw output onto a
// uniform float in [min, max]. This replaces C's rand(), which is slow and
// low quality — matters when spawning 10,000 boids.
// ---------------------------------------------------------------------------
std::vector<Boid> SpawnBoids(std::size_t count, int screenWidth, int screenHeight) {
    std::vector<Boid> boids;
    boids.reserve(count);

    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<float> xDist(20.0f, static_cast<float>(screenWidth) - 20.0f);
    std::uniform_real_distribution<float> yDist(20.0f, static_cast<float>(screenHeight) - 20.0f);
    std::uniform_real_distribution<float> heading(0.0f, 2.0f * PI);

    for (std::size_t i = 0; i < count; ++i) {
        const float angle = heading(rng);   // radians in [0, 2*PI)

        Boid boid;
        boid.position = Vector2{xDist(rng), yDist(rng)};
        // (std::cos, std::sin) from <cmath> turn the angle into a unit
        // direction: cos = x component, sin = y component. Length is 1 by
        // construction (cos^2 + sin^2 = 1), so this is the unit velocity.
        boid.velocity = Vector2{std::cos(angle), std::sin(angle)};
        boids.push_back(boid);   // append a copy to the vector
    }
    return boids;    // vector is moved out to the caller, no copy
}

// ---------------------------------------------------------------------------
// UpdateBoids — the simulation step, currently pure motion.
//
// dt is the elapsed time of the previous frame in seconds (raylib's
// GetFrameTime() in main.cpp). Multiplying velocity by dt makes motion
// frame-rate independent: a boid covers maxSpeed pixels per second whether
// the game runs at 60 or 144 FPS.
//
// Edge policy: instead of bouncing off walls, positions wrap around each
// edge (exceed the right edge by k pixels -> re-enter from the left k pixels
// in). This "toroidal world" is the standard choice for boids because walls
// would distort flock statistics by trapping agents in corners.
//
// GetScreenWidth()/GetScreenHeight() are raylib calls, cheap property reads.
//
// Time complexity: O(N) — one constant-time update per boid.
// ---------------------------------------------------------------------------
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    for (Boid& boid : boids) {   // range-for: visits every element by reference
        // position += unit-velocity * speed * dt  (component-wise)
        boid.position.x += boid.velocity.x * config.maxSpeed * dt;
        boid.position.y += boid.velocity.y * config.maxSpeed * dt;

        // Wrap each axis independently. Comparisons are ordered so a boid
        // exactly at width folds back to x == 0.
        if (boid.position.x < 0.0f) boid.position.x += width;
        if (boid.position.x >= width) boid.position.x -= width;
        if (boid.position.y < 0.0f) boid.position.y += height;
        if (boid.position.y >= height) boid.position.y -= height;
    }
}

// ---------------------------------------------------------------------------
// DrawBoids — presentation only; never mutates simulation state.
//
// std::atan2(y, x) from <cmath> converts the velocity direction back into an
// angle in radians; it is used instead of atan(y/x) because it also handles
// x == 0 and keeps quadrant information. RAD2DEG is a raylib constant
// (180/PI) because raylib's rotation parameters are in degrees.
// DrawPoly(center, sides, radius, rotation, color) is a raylib shape routine:
// it queues a 3-sided regular polygon (a triangle) rotated so one vertex
// points along the boid's heading. Draw calls are batched internally by
// raylib, so submitting N triangles is one GPU upload, not N.
//
// Time complexity: O(N).
// ---------------------------------------------------------------------------
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config) {
    const Color color{220, 224, 235, 255};
    for (const Boid& boid : boids) {   // const-ref: read-only iteration
        const float headingDeg = std::atan2(boid.velocity.y, boid.velocity.x) * RAD2DEG;
        DrawPoly(boid.position, 3, config.drawRadius, headingDeg, color);
    }
}
