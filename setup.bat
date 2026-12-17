@echo off
rem One-time bootstrap: download raylib sources and generate the make files.
rem Safe to re-run at any time.
cd build
premake5.exe gmake
premake5.exe ecc
cd ..
echo Setup complete. Build with: mingw32-make
echo Then run:       bin\Debug\FinalProject.exe
