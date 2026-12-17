#pragma once

// Boid.h — data + simulation behavior for one flocking agent.
// This file is a header (interface): it declares types and functions that
// other files (Boid.cpp and main.cpp) can use. It contains no implementation
// except for the small inline defaults below.
//
// Style note: this project uses K&R brace placement — the opening brace of
// every block sits at the end of the line that introduces it.

#include "raylib.h"     // raylib's master header: windowing, drawing, Vector2

#include <cstddef>      // std::size_t, the unsigned type used for counts/sizes
#include <vector>       // std::vector, the dynamic array holding all boids

// ---------------------------------------------------------------------------
// struct Boid — one agent of the flock.
//
// A struct is a plain bundle of public data with no hidden behavior. Keeping
// the agent as raw data (no methods, no raylib-specific state beyond the
// position type) separates the SIMULATION model from the PRESENTATION layer
// (drawing lives in main.cpp-driven code paths) and from the DATA STRUCTURE
// layer (the spatial hash will index these same objects later).
//
// Vector2 is NOT part of C++ itself. It is a raylib struct, defined in
// raylib.h as:  typedef struct Vector2 { float x; float y; } Vector2;
// It comes with helper math in raylib.h/raymath.h (Vector2Add, Vector2Scale,
// ...). We use it because our positions are literally screen coordinates and
// raylib's drawing functions take Vector2 arguments directly.
//
// The "{}" after each member is default member initialization: if a Boid is
// created without explicit values, both vectors start at {0, 0} rather than
// holding garbage memory.
// ---------------------------------------------------------------------------
struct Boid {
    Vector2 position{};   // location in window pixels: x grows right, y grows down
    Vector2 velocity{};   // direction of travel; stored as a UNIT vector
                          // (length 1). Speed is applied separately via
                          // BoidConfig::maxSpeed, so heading and speed stay
                          // independent and easy to tune.
};

// ---------------------------------------------------------------------------
// struct BoidConfig — tunable parameters shared by the whole flock.
// Collecting them in one struct (instead of loose constants scattered through
// files) means behavior can be changed in exactly one place, and later the
// separation/alignment/cohesion weights will live here too.
// ---------------------------------------------------------------------------
struct BoidConfig {
    float maxSpeed = 120.0f;   // cruising speed in pixels per second
    float drawRadius = 6.0f;   // visual radius of one boid's triangle
};

// Spawn `count` boids: uniformly random positions, uniformly random headings.
// Time complexity: O(N) — one constant-time spawn per boid.
// Space complexity: O(N) — the returned vector stores all N boids.
std::vector<Boid> SpawnBoids(std::size_t count, int screenWidth, int screenHeight);

// Advance the simulation one frame: move each boid along its heading and wrap
// positions around the window edges (toroidal world).
// Time complexity: O(N). No neighbor interactions yet — the naive O(N^2)
// pass and the spatial-hash alternative will be added inside this step in
// later commits.
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config);

// Render every boid as a small triangle rotated toward its heading.
// Pure presentation: it reads the boids and draws; it never mutates them.
// Time complexity: O(N).
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config);
