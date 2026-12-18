#include "Boid.h"        // the declarations this file implements
#include "SpatialHash.h" // SpatialHash: the neighbor-query data structure

#include <cmath>         // std::cos, std::sqrt, std::atan2
#include <random>        // std::mt19937, std::random_device, distributions

// ===========================================================================
// Small math helpers (file-local: 'static' marks them internal to this
// translation unit, so nothing outside Boid.cpp can call them).
// ===========================================================================

// Returns v rescaled to length 1, or {0, 0} when v is (near) zero-length.
// Keeping velocities unit-length is the project's core speed convention:
// direction lives in Boid::velocity, magnitude lives only in
// BoidConfig::maxSpeed, so renormalizing after steering guarantees every
// boid still travels at exactly that cruising speed.
// Time complexity: O(1).
static Vector2 Normalized(Vector2 v) {
    const float lengthSq = v.x * v.x + v.y * v.y;
    if (lengthSq <= 1e-8f) return Vector2{0.0f, 0.0f};
    const float inv = 1.0f / std::sqrt(lengthSq);
    return Vector2{v.x * inv, v.y * inv};
}

// Returns the offset from one position to another on the toroidal (wrapped)
// screen: the raw difference is folded into [-width/2, width/2] per axis, so
// a boid at the right edge measures a neighbor just past the LEFT edge as
// being a few pixels away — not a whole screen away. Using this in the
// neighbor scans keeps perception consistent with the wrap-around movement;
// without it, flocks would visually split whenever members straddle a border.
// Time complexity: O(1).
static Vector2 ToroidalDelta(Vector2 from, Vector2 to, float width, float height) {
    float dx = to.x - from.x;
    float dy = to.y - from.y;
    if (dx > 0.5f * width) dx -= width;
    else if (dx < -0.5f * width) dx += width;
    if (dy > 0.5f * height) dy -= height;
    else if (dy < -0.5f * height) dy += height;
    return Vector2{dx, dy};
}

// ===========================================================================
// Flocking rules — shared by BOTH neighbor-query implementations.
// ===========================================================================

// ---------------------------------------------------------------------------
// AccumulateOne — applies the three Reynolds rules for ONE (self, other)
// pair into the running sums. Both query modes funnel every candidate
// neighbor through this single function, which is what guarantees naive and
// hash mode compute identical steering for identical inputs: only neighbor
// DISCOVERY differs between the modes, never the rule math.
//
//   alignSum      — other's heading (unit vector) for Alignment.
//   cohesionSum   — offset toward other, for Cohesion (centroid direction).
//   separationSum — away-offset weighted 1/distSq, for Separation, only
//                   when other is closer than separationRadius.
//
// Distance checks compare squared distances against squared radii, which
// avoids a std::sqrt per pair — valid because both sides are non-negative.
// Time complexity: O(1).
// ---------------------------------------------------------------------------
static void AccumulateOne(const Boid& self, const Boid& other, const BoidConfig& config,
                          float width, float height,
                          Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                          std::size_t& neighborCount) {
    const Vector2 delta = ToroidalDelta(self.position, other.position, width, height);
    const float distSq = delta.x * delta.x + delta.y * delta.y;
    const float perceptionSq = config.perceptionRadius * config.perceptionRadius;
    const float separationSq = config.separationRadius * config.separationRadius;

    if (distSq >= perceptionSq) return;   // outside perception radius: not a neighbor

    ++neighborCount;
    alignSum.x += other.velocity.x;
    alignSum.y += other.velocity.y;
    cohesionSum.x += delta.x;
    cohesionSum.y += delta.y;
    if (distSq < separationSq && distSq > 1e-6f) {   // guard: avoid dividing by a boid at the same point
        separationSum.x -= delta.x / distSq;
        separationSum.y -= delta.y / distSq;
    }
}

// ---------------------------------------------------------------------------
// AccumulateRules — the O(N) scan half of NAIVE flocking.
//
// Walks the ENTIRE flock once and passes every boid except self through
// AccumulateOne. This untouched full-flock sweep is the entire difference
// between the two modes: the hash-based twin below visits only the boids
// that share the query boid's 3x3 cell neighborhood.
//
// Time complexity: O(N) — one pass over all boids for this ONE boid.
// Space complexity: O(1) — three sums and a counter, no neighbor list stored.
// ---------------------------------------------------------------------------
static void AccumulateRules(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config,
                            Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                            std::size_t& neighborCount) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());
    const Boid& self = boids[index];

    for (std::size_t j = 0; j < boids.size(); ++j) {
        if (j == index) continue;   // a boid never counts itself as a neighbor
        AccumulateOne(self, boids[j], config, width, height,
                      alignSum, cohesionSum, separationSum, neighborCount);
    }
}

// ---------------------------------------------------------------------------
// AccumulateRulesHash — the query half of SPATIAL-HASH flocking.
//
// Same signature and same sums as AccumulateRules, but candidates come from
// SpatialHash::ForEachNeighbor: it visits only the cells overlapping the
// circle (self.position, perceptionRadius) — at most a 3x3 cell block
// because the hash is built with cellSize == perceptionRadius. The visitor
// is a lambda (an inline callable): the hash hands it each stored boid, and
// the lambda applies the shared per-neighbor rule math. The pointer
// comparison skips self — identity, not distance, is the right test because
// the hash may return the boid itself from its own cell.
// ForEachNeighbor returns a superset of true neighbors (cell overlap is
// coarser than the radius), and AccumulateOne's perception-radius check
// filters exactly as the naive mode does, so results match.
//
// Time complexity: O(k) — k = boids actually stored in the visited cells,
// i.e. LOCAL density, independent of total flock size N.
// Space complexity: O(1) beyond the hash owned by UpdateBoids.
// ---------------------------------------------------------------------------
static void AccumulateRulesHash(const Boid& self, const BoidConfig& config, const SpatialHash& hash,
                                Vector2& alignSum, Vector2& cohesionSum, Vector2& separationSum,
                                std::size_t& neighborCount) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    hash.ForEachNeighbor(self.position, config.perceptionRadius,
                         [&](const Boid& other) {
                             if (&other == &self) return;   // skip the querying boid itself
                             AccumulateOne(self, other, config, width, height,
                                           alignSum, cohesionSum, separationSum, neighborCount);
                         });
}

// ---------------------------------------------------------------------------
// BlendRules — the combination half shared by BOTH flocking modes.
//
// Turns the accumulated sums into one steering vector:
//   Alignment  = average neighbor heading, normalized to a direction.
//   Cohesion   = centroid offset direction (the offset sum already points
//                from this boid toward its neighbors' center of mass).
//   Separation = normalized away-sum.
// Each direction is unit-length before weighting, so the three
// BoidConfig weights compare "pull strengths" on equal footing.
//
// Time complexity: O(1). Returns {0, 0} when no neighbors were found.
// ---------------------------------------------------------------------------
static Vector2 BlendRules(Vector2 alignSum, Vector2 cohesionSum, Vector2 separationSum,
                          std::size_t neighborCount, const BoidConfig& config) {
    if (neighborCount == 0) return Vector2{0.0f, 0.0f};

    const float count = static_cast<float>(neighborCount);
    const Vector2 align = Normalized(Vector2{alignSum.x / count, alignSum.y / count});
    const Vector2 cohesion = Normalized(cohesionSum);
    const Vector2 separation = Normalized(separationSum);

    return Vector2{
        config.alignmentWeight * align.x + config.cohesionWeight * cohesion.x + config.separationWeight * separation.x,
        config.alignmentWeight * align.y + config.cohesionWeight * cohesion.y + config.separationWeight * separation.y,
    };
}

// ---------------------------------------------------------------------------
// FlockSteerNaive — public entry point of the naive neighbor query.
//
// Composition of the two helpers above: scan the flock for this boid's
// neighbors (AccumulateRules), then combine the three rule sums into one
// steering vector (BlendRules).
//
// Time complexity: O(N) per call — the scan visits the entire flock once.
// Called for each of the N boids every frame, the simulation pays O(N^2)
// in total; that quadratic total is the BASELINE the spatial-hash mode
// replaces.
// Space complexity: O(1) beyond its inputs.
// ---------------------------------------------------------------------------
Vector2 FlockSteerNaive(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config) {
    Vector2 alignSum{0.0f, 0.0f};
    Vector2 cohesionSum{0.0f, 0.0f};
    Vector2 separationSum{0.0f, 0.0f};
    std::size_t neighborCount = 0;

    AccumulateRules(boids, index, config, alignSum, cohesionSum, separationSum, neighborCount);
    return BlendRules(alignSum, cohesionSum, separationSum, neighborCount, config);
}

// ---------------------------------------------------------------------------
// FlockSteerHash
//
// Same composition as FlockSteerNaive, with AccumulateRulesHash supplying
// the candidates: hash query for near-cell boids, shared rule math, shared
// blending. The symmetry is deliberate and is the project's comparison in
// miniature — identical flocking behavior, different neighbor discovery.
//
// Time complexity: O(k) per call as documented on AccumulateRulesHash;
// together with the per-frame O(N) Rebuild, hash-mode simulation runs in
// O(N) expected time versus the naive mode's O(N^2).
// Space complexity: O(1) beyond the hash passed in.
// ---------------------------------------------------------------------------
Vector2 FlockSteerHash(const std::vector<Boid>& boids, std::size_t index, const BoidConfig& config, const SpatialHash& hash) {
    Vector2 alignSum{0.0f, 0.0f};
    Vector2 cohesionSum{0.0f, 0.0f};
    Vector2 separationSum{0.0f, 0.0f};
    std::size_t neighborCount = 0;

    AccumulateRulesHash(boids[index], config, hash, alignSum, cohesionSum, separationSum, neighborCount);
    return BlendRules(alignSum, cohesionSum, separationSum, neighborCount, config);
}

// ===========================================================================
// Motion: turning the steering vector into movement.
// ===========================================================================

// ---------------------------------------------------------------------------
// SteerHeading — blends a steering vector into a boid's current heading.
//
// velocity_new = normalize(velocity_old + steer * steerGain * dt)
//
// The steerGain constant sets turn responsiveness and the dt factor makes
// turning frame-rate independent, exactly like the movement below.
// Renormalizing (via Normalized) keeps the stored velocity unit-length, so
// speed stays solely governed by BoidConfig::maxSpeed. The zero-check keeps
// the OLD heading when the blend cancels out to zero.
// Time complexity: O(1).
// ---------------------------------------------------------------------------
static Vector2 SteerHeading(Vector2 velocity, Vector2 steer, const BoidConfig& config, float dt) {
    const Vector2 blended{velocity.x + steer.x * config.steerGain * dt,
                          velocity.y + steer.y * config.steerGain * dt};
    const Vector2 heading = Normalized(blended);
    if (heading.x == 0.0f && heading.y == 0.0f) return velocity;
    return heading;
}

// ---------------------------------------------------------------------------
// MoveAndWrap — integrates one boid's position and wraps it toroidally.
//
// position += unit-velocity * speed * dt makes distance traveled per second
// equal maxSpeed regardless of frame rate. Edge handling then folds any
// coordinate that left the window back inside it, per axis independently,
// so boids leaving the right edge re-enter from the left (and likewise
// top/bottom) instead of piling up against walls.
// Time complexity: O(1).
// ---------------------------------------------------------------------------
static void MoveAndWrap(Boid& boid, float dt, const BoidConfig& config, float width, float height) {
    boid.position.x += boid.velocity.x * config.maxSpeed * dt;
    boid.position.y += boid.velocity.y * config.maxSpeed * dt;

    if (boid.position.x < 0.0f) boid.position.x += width;
    if (boid.position.x >= width) boid.position.x -= width;
    if (boid.position.y < 0.0f) boid.position.y += height;
    if (boid.position.y >= height) boid.position.y -= height;
}

// ===========================================================================
// Spawn, update, draw — the public API declared in Boid.h.
// ===========================================================================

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
// uniform float in [min, max].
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
// UpdateBoids — the simulation step, as a three-stage pipeline per boid:
//
//   1. Query neighbors and compute a steering vector — FlockSteerNaive or
//      FlockSteerHash, chosen by useSpatialHash. In hash mode, an O(N)
//      SpatialHash::Rebuild runs ONCE for the whole frame before any query,
//      because every boid then queries the same frame-consistent snapshot.
//   2. Bend the boid's heading toward that steering vector (SteerHeading).
//   3. Integrate position along the heading and wrap edges (MoveAndWrap).
//
// The if/else branches differ ONLY in stage 1; stages 2 and 3 are shared
// lines, so the two modes remain directly comparable performance-wise.
// GetScreenWidth()/GetScreenHeight() are raylib calls, cheap property reads.
//
// Time complexity: O(N^2) in naive mode — each of the N boids scans all N
// flock members; O(N) expected in hash mode — one Rebuild plus N queries
// whose cost follows local density, not flock size. Stages 2 and 3 are O(1)
// per boid in both modes.
// ---------------------------------------------------------------------------
void UpdateBoids(std::vector<Boid>& boids, float dt, const BoidConfig& config, bool useSpatialHash) {
    const float width = static_cast<float>(GetScreenWidth());
    const float height = static_cast<float>(GetScreenHeight());

    if (useSpatialHash) {
        // Built per frame and scoped to this branch: the table's memory is
        // freed when the frame ends, and naive mode never touches it.
        SpatialHash hash(config.perceptionRadius);   // cellSize == radius -> 3x3 query window
        hash.Rebuild(boids);

        for (std::size_t i = 0; i < boids.size(); ++i) {
            const Vector2 steer = FlockSteerHash(boids, i, config, hash);
            boids[i].velocity = SteerHeading(boids[i].velocity, steer, config, dt);
            MoveAndWrap(boids[i], dt, config, width, height);
        }
    } else {
        for (std::size_t i = 0; i < boids.size(); ++i) {
            const Vector2 steer = FlockSteerNaive(boids, i, config);
            boids[i].velocity = SteerHeading(boids[i].velocity, steer, config, dt);
            MoveAndWrap(boids[i], dt, config, width, height);
        }
    }
}

// ---------------------------------------------------------------------------
// DrawBoids — simulation drawn
//
// std::atan2(y, x) from <cmath> converts the velocity direction back into an
// angle in radians; RAD2DEG is a raylib constant method,
// (180/PI) because raylib's rotation parameters are in degrees.
// DrawPoly(center, sides, radius, rotation, color) is a raylib shape routine:
// it queues a 3-sided regular polygon (a triangle) rotated so one vertex
// points along the boid's heading. Draw calls are batched internally by
// raylib, so submitting N triangles is one GPU upload, not N.
//
// Time complexity: O(N).
// ---------------------------------------------------------------------------
void DrawBoids(const std::vector<Boid>& boids, const BoidConfig& config) {
    const Color color{0, 200, 200, 255};
    for (const Boid& boid : boids) {   // const-ref: read-only iteration
        const float headingDeg = std::atan2(boid.velocity.y, boid.velocity.x) * RAD2DEG;
        DrawPoly(boid.position, 3, config.drawRadius, headingDeg, color);
    }
}
