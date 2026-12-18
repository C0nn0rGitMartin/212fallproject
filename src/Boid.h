#pragma once
// single inclusion convention for C++ ^, avoids double declarations

// Boid.h — boid data, flocking queries, and the simulation API.
//
//   Types used here:
//   raylib (from "raylib.h"): Vector2.
//   C++ standard library: std::size_t (<cstddef>), std::vector (<vector>).
//   Project-defined: Boid, BoidConfig, QueryMode, and all functions below.

#include "raylib.h"     // Vector2: raylib's {float x, y} struct
                        // gives Color, PI, RAD2DEG, DrawPoly, GetScreenWidth/Height
                        // window input/output.

#include <cstddef>      // std::size_t
#include <vector>       // std::vector

class SpatialHash;      // class declarations of cheaper approaches
class DirectGrid;       

// active neighbor-query implementation.
// Naive: O(N) per query, O(N^2) per frame.
// SpatialHash / DirectGrid: O(k) per query (k = local cell density),
// O(N) expected per frame including the rebuild.

// defines a type (which query mode), only in the scope of this enum.
enum class QueryMode {
    Naive,
    SpatialHash,
    DirectGrid,
};

// one flocking agent. 
// Velocity is a unit vector; speed lives only in BoidConfig::maxSpeed.
struct Boid {
    Vector2 position{}; //from raylib, describes 2D vector space in window
    Vector2 velocity{}; //defines heading for boid
};

// all flocking values for config
struct BoidConfig {
    float maxSpeed = 120.0f;         // cruising speed, px/s
    float drawRadius = 6.0f;         // triangle render radius
    float perceptionRadius = 60.0f;  // neighbor radius (also grid cell size), how far a "neighbor" is read
                                     // one grid length
    float separationRadius = 24.0f;  // repulsion radius
    //3 rules defined below: 
    float separationWeight = 1.6f;
    float alignmentWeight = 1.0f;
    float cohesionWeight = 0.9f;
    //how fast it turns
    float steerGain = 2.0f;         // heading turn rate
};

// Spawns `count` boids at random positions with random headings.
// O(N) time, O(N) space.
std::vector<Boid> SpawnBoids(std::size_t count, int screenWidth, int screenHeight);

// Steering vector for one boid via full-flock brute-force scan.
// O(N) per call, O(N^2) per frame.
Vector2 FlockSteerNaive(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config);
//takes in boids, index of individual boid, the configs give steering direction

// Same steering via hash-map grid query. O(k) per call; O(N) per frame with
// the caller's rebuild. Identical results to the naive mode.
Vector2 FlockSteerHash(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config, const SpatialHash& hash);

// Same steering via dense fixed-array grid query. Same complexity as the
// hash mode; differs only in lookup constants.
Vector2 FlockSteerGrid(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config, const DirectGrid& grid);

// One simulation step: query mode-selected neighbors, blend the heading,
// move, and wrap edges. Grids are rebuilt by the caller beforehand.
// O(N^2) naive; O(N) expected in either grid mode.
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config, QueryMode mode,
                 const SpatialHash& hash, const DirectGrid& grid);
                 //establishes current boid setups, the frame times, the config, mode, and if hash/grid/naive is used
                 //this is the general loop for simulation

// Draws each boid as a triangle rotated to its heading. O(N).
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config);
// renders the actual boids, called in main.cppto draw.
