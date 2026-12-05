#pragma once
// Driver-only A/B comparison: default 0 matches Vedant-style arcade; 1 restores heading assist.
// Override with EXTRA_CXXFLAGS=-DVALKYRIE_HEADING_HOLD=1, then perform a clean build.
#ifndef VALKYRIE_HEADING_HOLD
#define VALKYRIE_HEADING_HOLD 0
#endif
static_assert(VALKYRIE_HEADING_HOLD == 0 || VALKYRIE_HEADING_HOLD == 1);

// Phase 6A: accepted speed-priority behavior is the default on clean builds.
#ifndef VALKYRIE_HH_SPEED_PRIORITY
#define VALKYRIE_HH_SPEED_PRIORITY 1
#endif
static_assert(VALKYRIE_HH_SPEED_PRIORITY == 0 || VALKYRIE_HH_SPEED_PRIORITY == 1);
