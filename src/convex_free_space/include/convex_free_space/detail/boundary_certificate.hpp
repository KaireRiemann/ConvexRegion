#pragma once
#include <convex_free_space/detail/coverage_tracker.hpp>
#include <array>

namespace convex_free_space::detail
{
    // Snapshot-local refinement of the missing parts of a 2x2x2 certificate.
    // A bit certifies one whole child inside one retained region.
    class BoundaryCertificate
    {
        struct Cell
        {
            size_t index;
            Vec3 center;
            std::array<uint64_t, 8> bits{};
        };
        std::vector<Cell> cells_;
        std::vector<std::pair<size_t, size_t>> columns_;
        std::array<Vec3, 8> offsets_;
        size_t processed_{0}, removed_{0};
        size_t extra_{0}, full_{0};
        const Grid &grid_;
        int subdivisions_;
        size_t scale_;
        void initialize(const CoverageTracker &base);
        void add(const CoverageTracker &base, const Planes &planes);
    public:
        BoundaryCertificate(const Grid &grid, int subdivisions);
        void update(const CoverageTracker &base, Result &result);
        double lowerBound(const Result &r) const;
        void finalize(Result &r) const;
    };
}
