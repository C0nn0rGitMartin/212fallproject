Project Context & Goal
This is a C++ Data Structures class project simulating 2D Boids (flocking behavior).
The core objective is to empirically compare the performance (FPS, frame time, neighbor query time) of a Spatial Hashing approach against a Naive $O(N^2)$ brute-force approach.
The project is built on the standard Raylib template.

Tech Stack & Libraries
Language: C++17 (or C++20). Prefer standard library containers (std::vector, std::unordered_map, std::array) where appropriate, unless implementing custom structures for the spatial hash.
Graphics/UI: Raylib (and raygui if needed for on-screen toggles/sliders).
Keep rendering logic cleanly separated from simulation and data structure logic.

Architecture & Code Style
Modularity: Separate files into logical components (e.g., Boid.h/.cpp, SpatialHash.h/.cpp, Simulation.h/.cpp, main.cpp).
Clarity for Grading: Write clean, well-commented code. Explicitly document time and space complexity ($O(1)$, $O(N)$, $O(N^2)$) in comments above key spatial hashing and neighbor-lookup functions.
Toggleable Modes: Ensure the simulation supports switching between the Naive approach and Spatial Hashing at runtime (e.g., via keyboard shortcut or UI button) and spawning variable numbers of boids (e.g., 500 to 10,000+) to demonstrate scaling differences.
Metrics: Track and display real-time performance metrics on screen (Boid count, Current Mode, FPS, and average update step duration in milliseconds using std::chrono).

Cline Workflow & Git Rules (CRITICAL)
Small, Atomic Steps: Do NOT generate the entire project at once. Build and verify one small feature or module at a time. Create clear updates, and suggest when to compile and run to check before creating someting else, in order to reserve tokens.
Consistent Short Commits: After completing and verifying any small logical unit of work, pause and provide a concise, conventional commit message (under 60 characters) for me to commit before moving to the next step (e.g., feat: add basic Boid struct and movement, perf: add frame time timer with std::chrono).
Build Verification: Respect the existing Raylib template build system (Makefile / CMake / VS Code tasks). Always ensure the code compiles cleanly without warnings before suggesting a commit.