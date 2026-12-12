#pragma once
#include "dyncar.hpp"
#include "render.hpp"

void bar(int x, int y, int w, int h, float share, Color fill, const char* label);
// The panel at the bottom left: speed, gear, rpm, pedals, steering, the four wheels, the g circle.
void dash(const Telemetry& t, const Weather& wx);
