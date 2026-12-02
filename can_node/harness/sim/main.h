/*
 * Stands in for the board's Core/Inc/main.h (HAL, pins) on the PC: gps.h and imu.h, the drivers' headers, include it
 * for the standard types only. "./node sim" passes -include of this file, and the same guard name makes the compiler
 * skip the real one.
 */
#ifndef MAIN_H
#define MAIN_H

#include <stdbool.h>
#include <stdint.h>

#endif /* MAIN_H */
