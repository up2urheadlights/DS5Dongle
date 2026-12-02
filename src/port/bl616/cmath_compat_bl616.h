#pragma once

// BL616 toolchain (T-Head GCC 10.2 with newlib): <cmath> does not put the C99
// functions in namespace std. Shared code that calls them as std:: is given
// the float forms here; force-included for the units that need it
// (ports/bl616_haute/CMakeLists.txt), so the shared sources stay as upstream's.

#ifdef __cplusplus
#include <math.h>
#include <cmath>

namespace std {
inline float trunc(float x) { return ::truncf(x); }
} // namespace std
#endif
