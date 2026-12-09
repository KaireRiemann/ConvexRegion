#pragma once
#include <convex_free_space/cover.hpp>
#include <ostream>
namespace convex_free_space
{
    // Appends comma-prefixed JSON fields to an existing object.
    void writeProfileJson(std::ostream &out, const Result &result);
} // namespace convex_free_space
