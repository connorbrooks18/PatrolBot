#pragma once
#include <stdint.h>

// Kept in a header so Arduino's auto-generated prototypes can see it.
struct RawImu { int16_t a[3]; int16_t t; int16_t g[3]; };
