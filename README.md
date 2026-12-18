# 212fallProject

CSC212 (Data Structures) project: a 2D boid flocking simulation built with
raylib, built to empirically compare neighbor-query performance of a spatial
hash against naive O(N^2) brute force.

## Quick start

Requirements: `git`, a C/C++ toolchain with `make` (gcc/clang on Linux,
Xcode command line tools on macOS, MinGW-w64 on Windows), and internet access
for the first setup (raylib sources are downloaded automatically).

Linux / macOS:

```sh
./setup.sh        # one-time: downloads raylib, generates make files
make              # debug build -> bin/Debug/FinalProject
./bin/Debug/FinalProject
```

Windows (MinGW-w64):

```bat
setup.bat
mingw32-make
bin\Debug\FinalProject.exe
```

Windows (Visual Studio): run `build-VisualStudio2022.bat` (or the 2026 bat)
to generate `FinalProject.sln`, then open it in Visual Studio and build/run
the `FinalProject` project.

VS Code: install the C/C++ extensions, open this folder, and run the
**build debug** task, then start the debug launch configuration. The task
re-runs premake for you, so `setup.sh`/`setup.bat` are not needed first.

## Controls

- `UP` / `DOWN`: add / remove 100 boids (population caps at 6,000)
- `M`: cycle the neighbor query — naive O(N^2), spatial-hash grid, direct fixed-grid
- `G`: toggle a grid overlay that draws the active grid's cells behind the flock
- `ESC` or window close: quit

## Build configurations

```sh
make                      # debug x64 (default)
make config=release_x64   # optimized; use this for FPS comparisons
make clean                # remove build outputs
#run make config=release_x64 and ./bin/Debug/Finalproject
```

Re-run `./setup.sh` (or the VS Code build task) only after adding or renaming
files in `src/`, since premake bakes the source list into the make files.

## Repository layout

- `src/` — project sources (`Boid.h/.cpp`, `main.cpp`) plus the raylib
  template's `resource_dir.h` and Windows resource files
- `build/` — premake script and the `premake5` binaries used to generate
  make files; `build/external/` (raylib sources) is downloaded at setup time
  and not committed
- `resources/` — assets loaded via the template's resource-dir helper
- `.vscode/`, `.clangd` — editor/debug/clangd configuration


