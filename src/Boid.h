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
// files) means behavior can be changed in exactly one place. The flocking
// rules' radii and weights live here, alongside the motion and drawing knobs.
// ---------------------------------------------------------------------------
struct BoidConfig {
    float maxSpeed = 120.0f;         // cruising speed in pixels per second
    float drawRadius = 6.0f;         // visual radius of one boid's triangle
    float perceptionRadius = 60.0f;  // neighbors closer than this influence the boid
    float separationRadius = 24.0f;  // inside this radius, neighbors push the boid away
    float separationWeight = 1.6f;   // how strongly boids avoid crowding
    float alignmentWeight = 1.0f;    // how strongly boids match neighbor headings
    float cohesionWeight = 0.9f;     // how strongly boids drift toward the flock center
    float steerGain = 2.0f;         // how quickly a heading bends toward its steering vector
};

// Spawn `count` boids: uniformly random positions, uniformly random headings.
// Time complexity: O(N) — one constant-time spawn per boid.
// Space complexity: O(N) — the returned vector stores all N boids.
std::vector<Boid> SpawnBoids(std::size_t count, int screenWidth, int screenHeight);

// Steering vector for one boid, computed by brute-force scanning the whole
// flock for neighbors within BoidConfig::perceptionRadius. Implements the
// three classic Reynolds flocking rules: separation, alignment, cohesion.
// In Boid.cpp this is factored into two file-local helpers — AccumulateRules
// (the O(N) scan) and BlendRules (the O(1) combination) — so the query and
// the rule math can each be read on their own.
// Time complexity: O(N) per call; the simulation calls it once per boid per
// frame, so the flock pays O(N^2) overall — the baseline the spatial-hash
// mode will replace with near-constant-time neighbor lookups.
// Space complexity: O(1) — running sums only, no neighbor list is stored.
Vector2 FlockSteerNaive(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config);

// Advance the simulation one frame, running a three-stage pipeline per boid:
// query neighbors for a steering vector, bend the heading toward it, then
// move along the heading and wrap positions around the window edges
// (toroidal world).
// Time complexity: O(N^2) — the neighbor query in FlockSteerNaive dominates;
// steering and movement are O(N) combined.
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config);

// Render every boid as a small triangle rotated toward its heading.
// Pure presentation: it reads the boids and draws; it never mutates them.
// Time complexity: O(N).
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config);
