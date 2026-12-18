#pragma once

#include "ObstacleMap.hpp"

namespace cfs_w::detail {

/**
 * @brief 按绝对值降序用 FastTwoSum 取加法残差，仅在向下舍入时向上补一格。
 * @param a 第一个有限加数（米）。
 * @param b 第二个有限加数（米）。
 * @return 和的保守上界（米），精确可表示的和保持不变。
 */
inline long double upperSum(long double a, long double b) {
    if (std::abs(a) < std::abs(b)) {
        std::swap(a, b);
    }
    const long double sum = a + b;
    return b > sum - a ? std::nextafter(sum, std::numeric_limits<long double>::infinity()) : sum;
}

/** @brief 累加三项净空。 @param options 有效生成参数。 @return 所需净空上界（米）。 */
inline long double requiredPadding(const Options& options) {
    return upperSum(upperSum(options.robot_radius, options.safety_margin), options.certificate_margin);
}

/** @brief 扣除实体支撑半宽和净空后的截距上限，以及投影计算的绝对误差界（米）。 */
struct Projection {
    static constexpr long double roundoff = 16 * std::numeric_limits<long double>::epsilon();
    long double limit;
    long double error;

    /**
     * @brief 计入截距相减的误差，拒绝落入抵消误差带的证书。
     * @param bound 导出的世界面截距（米）。
     * @return 净空余量的保守下界严格为正时为真。
     */
    bool separates(double bound) const {
        return limit - bound > error + roundoff * std::abs(bound);
    }
};

/**
 * @brief 按各乘积绝对值之和估计点积、法向长度、支撑投影和相减的舍入误差。
 * @param normal 世界面外法向。
 * @param obstacle 原始球或体素外接球（米）。
 * @param half 体素半边长（米），球和点为零。
 * @param padding 实体要求的净空（米）。
 * @return 最小投影扣除净空后的截距上限及其误差界。
 */
inline Projection projectionLimit(const Vec3& normal, const Sphere& obstacle, long double half,
                                  long double padding) {
    const auto precise = normal.cast<long double>().eval();
    const auto products = precise.cwiseProduct(obstacle.center.cast<long double>()).eval();
    const long double length = precise.norm();
    const long double extent = half > 0 ? half * precise.cwiseAbs().sum() : obstacle.radius * length;
    const long double clearance = padding * length;
    const long double scale = products.cwiseAbs().sum() + extent + clearance;
    return {products.sum() - extent - clearance, Projection::roundoff * scale};
}

inline constexpr double infinity = std::numeric_limits<double>::infinity();
/**
 * @brief 高坐标或大跨度下用长双精度复算有向面距离，计入抵消误差上界。
 * @param face 世界半空间（米）。
 * @param point 有限世界点（米）。
 * @return 保守偏大的有向距离（米），不向不安全侧舍入。
 */
inline double safeSignedDistance(const Face& face, const Vec3& point) {
    constexpr long double roundoff = 16 * std::numeric_limits<long double>::epsilon();
    const auto normal = face.normal.cast<long double>().eval();
    const auto products = normal.cwiseProduct(point.cast<long double>()).eval();
    const long double scale = products.cwiseAbs().sum() + std::abs(static_cast<long double>(face.bound));
    const long double exact = products.sum() - static_cast<long double>(face.bound);
    const long double conservative = exact + roundoff * scale;
    double d = static_cast<double>(conservative);
    if (std::isfinite(d) && static_cast<long double>(d) < conservative) {
        d = std::nextafter(d, infinity);
    }
    return d;
}

} // namespace cfs_w::detail
