#pragma once
#include <convex_free_space/cover.hpp>

namespace convex_free_space::detail
{
    // Reused regions form a prefix. Preserve order and compact that prefix too.
    // Only whole regions are removed. Coverage and seed pools remain valid.
    void shortcutRegions(const Grid &grid, const Options &options, Result &result);
}
