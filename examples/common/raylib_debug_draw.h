#pragma once

#include "gekkophysics.h"
#include "raylib.h"

namespace Examples {

class RaylibDebugDraw {
  public:
    int detail = 12;

    GekkoDebugDraw Shapes();
    GekkoDebugDraw Contacts();
};

} // namespace Examples
