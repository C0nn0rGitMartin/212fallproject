// Boid.cpp — implementation of the API declared in Boid.h.
//
//
//   raylib ("raylib.h", pulled in via Boid.h): Vector2, Color, PI, RAD2DEG,
//     DrawPoly, GetScreenWidth/Height.
//   C++ standard library: std::cos/std::sqrt/std::atan2 (<cmath>),
//     std::mt19937, std::random_device, std::uniform_real_distribution
//     (<random>), std::vector/std::size_t (via Boid.h).
//   Project types: Boid, BoidConfig, QueryMode, SpatialHash, DirectGrid.

#include "Boid.h"
#include "DirectGrid.h"
#include "SpatialHash.h"

#include <cmath>
#include <random>


// Returns v rescaled to length 1, or {0,0} if v is (near) zero. O(1).
// Keeps stored velocities unit-length so speed stays exactly maxSpeed.
static Vector2 Normalized(Vector2 v) {
    const float lengthSq = v.x * v.x + v.y * v.y;
    if (lengthSq <= 1e-8f) return Vector2{0.0f, 0.0f}; //if the length of the vector is VERY close to zero,
                                                      // return 0 float. 
    const float inv = 1.0f / std::sqrt(lengthSq); //defines creating a unit sized vector.
    return Vector2{v.x * inv, v.y * inv}; //gives the heading
}

// Offset from `from` to `to`, folded into +/- half the screen per axis, so
// neighbors across a wrapped edge measure as close (toroidal world). O(1).
static Vector2 ToroidalDelta(Vector2 from, Vector2 to, float width, float height) {
    float dx = to.x - from.x;
    float dy = to.y - from.y;
    if (dx > 0.5f * width) dx -= width;
    // if too far past width in x, in either direction, wraps to other side.
    else if (dx < -0.5f * width) dx += width;
    if (dy > 0.5f * height) dy -= height;
    else if (dy < -0.5f * height) dy += height;
    //returns this change at the end.
    return Vector2{dx, dy};
}


// --- Flocking rule math, shared by ALL three query modes. ---

// Adds one (self, other) pair's contributions to the Reynolds rule sums:
// alignment (neighbor heading), cohesion (offset toward the neighbor),
// separation (away-vector weighted 1/distSq inside separationRadius).
// All query modes funnel every candidate through this single function, so
// the modes differ only in neighbor discovery.
// Distances are compared squared against squared radii.
// O(1).
static void AccumulateOne(const Boid& self, const Boid& other, const BoidConfig& config,
                          float width, float height,
                          Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                          std::size_t& neighborCount) {
    const Vector2 delta = ToroidalDelta(self.position, other.position, width, height);
    const float distSq = delta.x * delta.x + delta.y * delta.y;
    const float perceptionSq = config.perceptionRadius * config.perceptionRadius;
    const float separationSq = config.separationRadius * config.separationRadius;

    if (distSq >= perceptionSq) return;   // outside perception: not a neighbor

    ++neighborCount;
    alignSum.x += other.velocity.x;
    alignSum.y += other.velocity.y;
    cohesionSum.x += delta.x;
    cohesionSum.y += delta.y;
    if (distSq < separationSq && distSq > 1e-6f) {   // guard: coincident boids
        separationSum.x -= delta.x / distSq;
        separationSum.y -= delta.y / distSq;
    }
    // reads neighbor, and calculates the movement of a boid from the other values of alignment,
    // cohesion, and separation (if too close)
}

// Naive candidate discovery: scans the ENTIRE flock once for one boid.
// O(N) per call — this untouched full sweep is the O(N^2) baseline.
static void AccumulateRules(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config,
                            Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                            std::size_t& neighborCount) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());
    const Boid& self = boids[index];

    for (std::size_t j = 0; j < boids.size(); ++j) {
        if (j == index) continue;
        AccumulateOne(self, boids[j], config, width, height,
                      alignSum, cohesionSum, separationSum, neighborCount);
    }
}
//for each boid, read values of each other boid in the vector every call. 

// Hash-grid candidate discovery: candidates come from
// SpatialHash::ForEachNeighbor, which visits only the cells overlapping the
// perception circle (at most 3x3 because cellSize == perceptionRadius).
// O(k) per call, k = boids stored in those cells (local density).
static void AccumulateRulesHash(const Boid& self, const BoidConfig& config, const SpatialHash& hash,
                                Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                                std::size_t& neighborCount) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    hash.ForEachNeighbor(self.position, config.perceptionRadius,
                         [&](const Boid& other) {
                             if (&other == &self) return;   // skip self by identity
                             AccumulateOne(self, other, config, width, height,
                                           alignSum, cohesionSum, separationSum, neighborCount);
                         });
                         //only will accumulate for nearby boids, not the entire grid to determine 
                         //behavior. based on density rather than total boid number!!!
}

// Direct-grid candidate discovery: same shape as the hash twin, with
// DirectGrid::ForEachNeighbor supplying candidates. O(k) per call.
static void AccumulateRulesGrid(const Boid& self, const BoidConfig& config, const DirectGrid& grid,
                                Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                                std::size_t& neighborCount) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    grid.ForEachNeighbor(self.position, config.perceptionRadius,
                         [&](const Boid& other) {
                             if (&other == &self) return;
                             AccumulateOne(self, other, config, width, height,
                                           alignSum, cohesionSum, separationSum, neighborCount);
                         });
} //builds a grid for the neighbor rather than a hash perception.

// Combines the three rule sums into one steering vector: average/normalize
// each rule direction, then combine with the config weights.

static Vector2 BlendRules(Vector2 alignSum, Vector2 cohesionSum, Vector2 separationSum,
                          std::size_t neighborCount, const BoidConfig& config) {
    if (neighborCount == 0) return Vector2{0.0f, 0.0f}; //steers boids towards top left if no neighbors found!

    const float count = static_cast<float>(neighborCount);
    const Vector2 align = Normalized(Vector2{alignSum.x / count, alignSum.y / count});
    const Vector2 cohesion = Normalized(cohesionSum);
    const Vector2 separation = Normalized(separationSum);
                        // return some required values
    return Vector2{
        config.alignmentWeight * align.x + config.cohesionWeight * cohesion.x + config.separationWeight * separation.x,
        config.alignmentWeight * align.y + config.cohesionWeight * cohesion.y + config.separationWeight * separation.y,
    };
    //calculates actual heading
}

// Query types:

// Naive query: full scan, O(N) per call. O(N^2) for total vector
Vector2 FlockSteerNaive(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config) {
    Vector2 alignSum{0.0f, 0.0f};
    Vector2 cohesionSum{0.0f, 0.0f};
    Vector2 separationSum{0.0f, 0.0f};
    std::size_t neighborCount = 0;

    AccumulateRules(boids, index, config, alignSum, cohesionSum, separationSum, neighborCount);
    //default rules for naive
    return BlendRules(alignSum, cohesionSum, separationSum, neighborCount, config);
}

// Hash query:  O(k) per call.
Vector2 FlockSteerHash(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config, const SpatialHash& hash) {
    Vector2 alignSum{0.0f, 0.0f};
    Vector2 cohesionSum{0.0f, 0.0f};
    Vector2 separationSum{0.0f, 0.0f};
    std::size_t neighborCount = 0;

    AccumulateRulesHash(boids[index], config, hash, alignSum, cohesionSum, separationSum, neighborCount);
    return BlendRules(alignSum, cohesionSum, separationSum, neighborCount, config);
}

// Direct-grid query: O(k) per call.
Vector2 FlockSteerGrid(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config, const DirectGrid& grid) {
    Vector2 alignSum{0.0f, 0.0f};
    Vector2 cohesionSum{0.0f, 0.0f};
    Vector2 separationSum{0.0f, 0.0f};
    std::size_t neighborCount = 0;

    AccumulateRulesGrid(boids[index], config, grid, alignSum, cohesionSum, separationSum, neighborCount);
    return BlendRules(alignSum, cohesionSum, separationSum, neighborCount, config);
}

// Motion helpers (shared by every mode).

// Normalizes vector between heading and rules (defined as blended by clide)
// velocity_new = normalize(velocity + steer * steerGain * dt).
// Keeps the stored velocity unit-length; keeps the old heading if the
// blend cancels to zero. O(1).
static Vector2 SteerHeading(Vector2 velocity, Vector2 steer, const BoidConfig& config, float dt) {
    const Vector2 blended{velocity.x + steer.x * config.steerGain * dt,
                          velocity.y + steer.y * config.steerGain * dt};
    const Vector2 heading = Normalized(blended);
    if (heading.x == 0.0f && heading.y == 0.0f) return velocity;
    return heading;
}

// Moves one boid along its heading (unit-velocity * speed * dt) and wraps
// coordinates that left the window back inside it. O(1).
static void MoveAndWrap(Boid& boid, float dt, const BoidConfig& config, float width, float height) {
    boid.position.x += boid.velocity.x * config.maxSpeed * dt;
    boid.position.y += boid.velocity.y * config.maxSpeed * dt;

    if (boid.position.x < 0.0f) boid.position.x += width;
    if (boid.position.x >= width) boid.position.x -= width;
    if (boid.position.y < 0.0f) boid.position.y += height;
    if (boid.position.y >= height) boid.position.y -= height;
}

// Spawn, update, draw:
// Creates the starting flock: reserve() avoids mid-loop reallocation; the
// <random> facilities (std::random_device seeding std::mt19937, mapped by
// std::uniform_real_distribution) give uniform positions and headings, with
// cos/sin turning each heading into a unit velocity. PI is a raylib constant.
// O(N).
std::vector<Boid> SpawnBoids(std::size_t count, int screenWidth, int screenHeight) {
    std::vector<Boid> boids;
    boids.reserve(count);

    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<float> xDist(20.0f, static_cast<float>(screenWidth) - 20.0f);
    std::uniform_real_distribution<float> yDist(20.0f, static_cast<float>(screenHeight) - 20.0f);
    std::uniform_real_distribution<float> heading(0.0f, 2.0f * PI);
    //distributes new boids randomly, using some standard library and raylib math.

    for (std::size_t i = 0; i < count; ++i) {
        const float angle = heading(rng);

        Boid boid;
        boid.position = Vector2{xDist(rng), yDist(rng)};
        boid.velocity = Vector2{std::cos(angle), std::sin(angle)};
        boids.push_back(boid);
    }
    // for every boid in the vector, spawn it, give it position/velocity, push it to vector.
    return boids;
    //actually pushes the boids to print
}

// One simulation step per boid: mode-selected query, heading blend, move and
// wrap. Only the query line varies by mode. Grids were rebuilt by the caller.
// O(N^2) naive; O(N) expected in either grid mode.
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config, QueryMode mode,
                 const SpatialHash& hash, const DirectGrid& grid) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    for (std::size_t i = 0; i < boids.size(); ++i) {
        Vector2 steer{0.0f, 0.0f};
        //default steer direction, then dicatated by flock steer type
        if (mode == QueryMode::Naive) {
            steer = FlockSteerNaive(boids, i, config);
        } else if (mode == QueryMode::SpatialHash) {
            steer = FlockSteerHash(boids, i, config, hash);
        } else {
            steer = FlockSteerGrid(boids, i, config, grid);
        }

        boids[i].velocity = SteerHeading(boids[i].velocity, steer, config, dt);
        MoveAndWrap(boids[i], dt, config, width, height);
    }
}

// Renders one triangle per boid, rotated to its heading: std::atan2 gives
// the heading angle, RAD2DEG and DrawPoly are raylib (rotation in degrees,
// batched shape submission). O(N).
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config) {
    const Color color{0, 200, 200, 255};
    for (const Boid& boid : boids) {
        const float headingDeg = std::atan2(boid.velocity.y, boid.velocity.x) * RAD2DEG;
        DrawPoly(boid.position, 3, config.drawRadius, headingDeg, color);
    }
    //for each boid, normalize to degrees from angle, then draw the boid itself!
}
