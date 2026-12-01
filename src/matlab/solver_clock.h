#ifndef solver_clock_H
#define solver_clock_H
#include <windows.h>
static inline double solver_millis(void) {
 static double hz = 0.0;
 LARGE_INTEGER n;
 if (hz == 0.0) { QueryPerformanceFrequency(&n); hz = (double)n.QuadPart; }
 QueryPerformanceCounter(&n);
 return (double)n.QuadPart * (1000.0 / hz);
}
#endif
