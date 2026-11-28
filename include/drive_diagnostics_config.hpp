#pragma once
// Build-time A/B comparison: 1 preserves Phase 5C4D; 0 bypasses only HeadingHold::apply.
// Override with EXTRA_CXXFLAGS=-DVALKYRIE_HEADING_HOLD=0, then perform a clean build.
#ifndef VALKYRIE_HEADING_HOLD
#define VALKYRIE_HEADING_HOLD 1
#endif
static_assert(VALKYRIE_HEADING_HOLD == 0 || VALKYRIE_HEADING_HOLD == 1);

// Phase 6A: accepted speed-priority behavior is the default on clean builds.
#ifndef VALKYRIE_HH_SPEED_PRIORITY
#define VALKYRIE_HH_SPEED_PRIORITY 1
#endif
static_assert(VALKYRIE_HH_SPEED_PRIORITY == 0 || VALKYRIE_HH_SPEED_PRIORITY == 1);
