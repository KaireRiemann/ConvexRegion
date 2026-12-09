#pragma once
#include <chrono>
namespace convex_free_space::detail
{
    using Clock = std::chrono::steady_clock;
    inline double elapsed(Clock::time_point start)
    {
        return std::chrono::duration<double>(Clock::now() - start).count();
    }
    // Accounts for early returns as well as the successful path.
    struct ScopedTimer
    {
        double &seconds;
        Clock::time_point start{Clock::now()};
        explicit ScopedTimer(double &value) : seconds(value)
        {
        }
        ~ScopedTimer()
        {
            seconds += elapsed(start);
        }
    };
} // namespace convex_free_space::detail
