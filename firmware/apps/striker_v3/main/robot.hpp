// Striker v3 - descripción del robot elegido en menuconfig (BSP, capa 4).
//
// Un solo binario para Striker 1 y Striker 2 (docs/striker_v3/02_arquitectura_capas.md):
// la tabla de cada robot vive aquí y se elige con "Striker v3: robot y
// motores" en idf.py menuconfig. Por defecto, ninguno: no se configura ningún
// pin de motor. (Elegirlo desde NVS llega con ParamStore.)
#pragma once

#include "striker/robot_config.hpp"
#include "striker/types.hpp"

/// RobotConfig del robot elegido (variant Unknown si es "ninguno").
extern const striker::RobotConfig kRobotElegido;

/// Ganancias por defecto del PID de cada rueda (R, L, B): las del banco de
/// autotuning para Striker 1 (P5a); en cero sin robot.
extern const striker::WheelGains kGananciasBanco;

/// Nombre corto del robot: "ninguno" o "Striker 1".
const char* robot_nombre();

/// Nombre de cada motor para la consola: "derecho (R)", "izquierdo (L)", "trasero (B)".
const char* robot_nombre_motor(int i);
