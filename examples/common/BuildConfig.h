/**
 * @file BuildConfig.h
 * @brief Build-time configuration for examples.
 *
 * Define LOG_LEVEL via build_flags in platformio.ini, or accept defaults here.
 */

#pragma once

/// @brief Levels 2 through 4 enable info and warnings. The verbose command controls tracing.
#ifndef LOG_LEVEL
#define LOG_LEVEL 2
#endif
