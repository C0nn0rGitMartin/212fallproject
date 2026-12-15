#include "raylib.h"

int main()
{
	constexpr int screenWidth = 1280;
	constexpr int screenHeight = 720;

	SetConfigFlags(FLAG_VSYNC_HINT | FLAG_WINDOW_HIGHDPI);
	InitWindow(screenWidth, screenHeight, "2D Boids: Spatial Hashing vs Naive");

	while (!WindowShouldClose())
	{
		BeginDrawing();
		ClearBackground(Color{18, 20, 26, 255});
		DrawText("2D Boids Project - Build Ready", 20, 20, 20, RAYWHITE);
		EndDrawing();
	}

	CloseWindow();
	return 0;
}
