#pragma once

#include "ur5e.hpp"

enum class Mode { Position, Torque };
using ControlStep = void (*)(Ur5e&, Mode);

int showUr5e(int argc, char** argv, ControlStep control);
