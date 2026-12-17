#!/bin/sh
# One-time bootstrap: download raylib sources and generate the make files.
# Safe to re-run at any time.
set -e
cd "$(dirname "$0")/build"
./premake5 gmake
./premake5 ecc
cd ..
echo "Setup complete. Build with: make"
echo "Then run:       ./bin/Debug/FinalProject"
