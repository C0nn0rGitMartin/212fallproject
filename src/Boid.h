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

class SpatialHash;     // forward declaration: Boid.cpp takes a SpatialHash by
                       // reference, and a declaration is all this header
                       // needs — the full type lives in SpatialHash.h.

// ---------------------------------------------------------------------------
// struct Boid — one agent of the flock.
//
// A struct is a plain bundle of public data with no hidden behavior. Keeping
// the agent as raw data (no methods, no raylib-specific state beyond the
// position type) separates the SIMULATION model from the PRESENTATION layer
// (drawing lives in main.cpp-driven code paths) and from the DATA STRUCTURE
// layer (the spatial hash indexes these same objects later).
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

// Steering vector for one boid, computed by querying the spatial hash for
// the neighbors near boids[index] instead of scanning the whole flock.
// Produces the SAME rule sums as FlockSteerNaive — the per-neighbor math
// and the blending are shared helpers — so the two modes differ only in
// how neighbors are found, which is exactly the comparison the project
// measures.
// Time complexity: O(k) per call, where k is the number of boids in the
// 3x3 cell neighborhood of the query position; under bounded local density
// k is a small constant, and N such queries plus the O(N) hash rebuild
// give O(N) overall. Worst case degenerates to O(N^2) if every boid crowds
// into one cell — the hash cannot beat density itself.
// Space complexity: O(1) beyond the hash, which its owner already paid for.
Vector2 FlockSteerHash(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config, const SpatialHash& hash);

// Advance the simulation one frame, running a three-stage pipeline per boid:
// query neighbors for a steering vector (naive or spatial hash, chosen by
// useSpatialHash), bend the heading toward it, then move along the heading
// and wrap positions around the window edges (toroidal world). In hash mode
// this function also builds the hash once for the frame before querying.
// Time complexity: O(N^2) naive — the query dominates; O(N) expected in
// hash mode — one O(N) Rebuild plus N near-constant queries. Steering and
// movement are O(N) combined in both modes.
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config, bool useSpatialHash);

// Render every boid as a small triangle rotated toward its heading.
// Pure presentation: it reads the boids and draws; it never mutates them.
// Time complexity: O(N).
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config);
