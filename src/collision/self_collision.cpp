// 自碰撞胶囊模型与距离监控实现：点云包络体拟合、线段-线段距离与逐拍最小距离统计。
#include "collision/self_collision.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>

namespace self_collision {
namespace {

// 圆周率（避免依赖 M_PI 宏）。
constexpr double kPi = 3.14159265358979323846;

// 单个候选胶囊及其体积；比较不同轴向及分段方案时均使用同一体积公式。
struct FitResult {
    Capsule capsule;  // 刚体局部坐标下的轴线段和半径 [m]。
    double volume = std::numeric_limits<double>::infinity();  // 包络体积 [m³]，初值表示尚无候选。
};

// 固定轴线后，各顶点的两个标量足以计算球冠对轴向长度的贡献。
struct Projection {
    double axial;    // 相对轴原点的有符号投影 [m]。
    double radial2;  // 到无限长轴线的距离平方 [m²]。
};

// 功能：为非空局部点集 points [m] 搜索紧凑的单胶囊，返回包住全部输入点的参数与体积。
// 候选包括局部坐标轴和形状主轴；仅在初始化时调用。
FitResult fitSingle(const std::vector<Eigen::Vector3d>& points) {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
        mean += p;
    }
    mean /= static_cast<double>(points.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& p : points) {
        const Eigen::Vector3d delta = p - mean;
        covariance += delta * delta.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    const std::array<Eigen::Vector3d, 4> directions{
        Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ(),
        solver.eigenvectors().col(2)};
    FitResult best;
    std::vector<Projection> projections(points.size());
    for (const auto& axis : directions) {
        // 用横截面包围框的中心定位轴线，减小三角网格疏密对轴位置的影响。
        const Eigen::Vector3d u = axis.unitOrthogonal();
        const Eigen::Vector3d v = axis.cross(u);
        Eigen::AlignedBox3d bounds;
        for (const auto& p : points) {
            const Eigen::Vector3d d = p - mean;
            bounds.extend(Eigen::Vector3d(d.dot(u), d.dot(v), d.dot(axis)));
        }
        const Eigen::Vector3d middle = bounds.center();
        const Eigen::Vector3d origin = mean + u * middle.x() + v * middle.y() + axis * middle.z();
        double min_radius2 = 0.0;     // 完整覆盖横截面所需的半径平方 [m²]。
        double sphere_radius2 = 0.0;  // 以轴原点为球心时覆盖全部顶点所需的半径平方 [m²]。
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Eigen::Vector3d d = points[i] - origin;
            const double z = d.dot(axis);
            const double radial2 = (d - z * axis).squaredNorm();
            projections[i] = {z, radial2};
            min_radius2 = std::max(min_radius2, radial2);
            sphere_radius2 = std::max(sphere_radius2, d.squaredNorm());
        }
        const double min_radius = std::sqrt(min_radius2);
        const double radius_range = std::sqrt(sphere_radius2) - min_radius;
        // 半径从最薄横截面到包围球取样，靠近细长胶囊的半径下界处加密。
        constexpr int kRadiusIntervals = 8;  // 半径搜索区间数，无量纲。
        for (int step = 0; step <= kRadiusIntervals; ++step) {
            const double fraction = static_cast<double>(step) / kRadiusIntervals;
            const double r = min_radius + radius_range * fraction * fraction;
            double a = std::numeric_limits<double>::infinity();
            double b = -std::numeric_limits<double>::infinity();
            for (const auto& p : projections) {
                // 球冠可覆盖轴向距离 h。线段必须与每个 [z-h,z+h] 相交；
                // 最小右端和最大左端给出满足全部约束的最短线段。
                const double h = std::sqrt(std::max(0.0, r * r - p.radial2));
                a = std::min(a, p.axial + h);
                b = std::max(b, p.axial - h);
            }
            if (a > b) {
                a = b = (a + b) * 0.5;
            }
            const double volume = kPi * r * r * (b - a + 4.0 * r / 3.0);
            if (volume < best.volume) {
                best = {{origin + a * axis, origin + b * axis, r}, volume};
            }
        }
    }
    return best;
}

}  // namespace

// 功能：拟合局部顶点 points [m]，按 options 的体积收益决定是否分段。
// edges 为需连续包住的网格边（顶点下标对）；返回一个或两个局部胶囊，空输入返回空列表。
std::vector<Capsule> fitCapsules(const std::vector<Eigen::Vector3d>& points,
                                 const FitOptions& options,
                                 const std::vector<std::pair<int, int>>& edges) {
    if (points.empty()) {
        return {};
    }
    const FitResult whole = fitSingle(points);
    const Eigen::Vector3d span = whole.capsule.b - whole.capsule.a;
    const auto min_points = static_cast<std::size_t>(std::max(1, options.min_points));
    if (options.two_capsule_gain <= 0.0 || points.size() / 2 < min_points || span.norm() <= 1e-12) {
        return {whole.capsule};
    }

    // 沿单胶囊中面切分，记录带符号投影 [m]，供跨面网格边线性插值。
    const Eigen::Vector3d normal = span.normalized();
    const Eigen::Vector3d center = (whole.capsule.a + whole.capsule.b) * 0.5;
    std::vector<double> offsets;
    std::vector<Eigen::Vector3d> low, high;
    offsets.reserve(points.size());
    for (const auto& p : points) {
        const double offset = (p - center).dot(normal);
        offsets.push_back(offset);
        if (offset <= 0.0) {
            low.push_back(p);
        }
        if (offset >= 0.0) {
            high.push_back(p);
        }
    }
    if (low.size() < min_points || high.size() < min_points) {
        return {whole.capsule};
    }
    for (const auto& [i, j] : edges) {
        const double a = offsets[i], b = offsets[j];
        if ((a < 0 && b > 0) || (a > 0 && b < 0)) {
            // 两段共用截面顶点。胶囊是凸集，因此各半面的整块裁剪多边形都在包络内。
            const Eigen::Vector3d cut = points[i] + (a / (a - b)) * (points[j] - points[i]);
            low.push_back(cut);
            high.push_back(cut);
        }
    }
    const FitResult first = fitSingle(low);
    const FitResult second = fitSingle(high);
    if (first.volume + second.volume < options.two_capsule_gain * whole.volume) {
        return {first.capsule, second.capsule};
    }
    return {whole.capsule};
}

// 功能：两条线段最短距离（Ericson《Real-Time Collision Detection》5.1.9 节算法）。
// 输入：p1/q1、p2/q2 - 两线段端点 [m]。
// 输出：最短距离 [m]；可选返回两条线段上的最近点参数 s/t（[0,1]）。
double segmentSegmentDistance(const Eigen::Vector3d& p1, const Eigen::Vector3d& q1,
                              const Eigen::Vector3d& p2, const Eigen::Vector3d& q2, double* s_out,
                              double* t_out) {
    const Eigen::Vector3d d1 = q1 - p1;
    const Eigen::Vector3d d2 = q2 - p2;
    const Eigen::Vector3d r = p1 - p2;
    const double a = d1.squaredNorm();
    const double e = d2.squaredNorm();
    const double f = d2.dot(r);
    constexpr double kEps = 1e-18;

    double s = 0.0;
    double t = 0.0;
    if (a <= kEps && e <= kEps) {
        s = 0.0;
        t = 0.0;
    } else if (a <= kEps) {
        s = 0.0;
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = d1.dot(r);
        if (e <= kEps) {
            t = 0.0;
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = d1.dot(d2);
            const double denom = a * e - b * b;
            s = denom > kEps ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    if (s_out != nullptr) {
        *s_out = s;
    }
    if (t_out != nullptr) {
        *t_out = t;
    }
    return ((p1 + s * d1) - (p2 + t * d2)).norm();
}

// 功能：两个胶囊的表面最短距离；负值表示穿透深度。
double capsuleDistance(const Capsule& first, const Capsule& second) {
    return segmentSegmentDistance(first.a, first.b, second.a, second.b) - first.radius -
           second.radius;
}

// 功能：构造监控器并预生成全部有效胶囊对。
Monitor::Monitor(std::vector<Body> bodies, std::vector<std::pair<int, int>> excluded_body_pairs)
    : bodies_(std::move(bodies)) {
    // 1. 展平胶囊并记录所属刚体。
    std::size_t total = 0;
    for (int b = 0; b < static_cast<int>(bodies_.size()); ++b) {
        for (std::size_t c = 0; c < bodies_[b].capsules.size(); ++c) {
            capsule_body_.push_back(b);
            ++total;
        }
    }
    world_capsules_.resize(total);
    capsule_distance_.assign(total, std::numeric_limits<double>::infinity());
    body_distance_.assign(bodies_.size(), std::numeric_limits<double>::infinity());

    // 2. 规范化排除刚体对（小规模列表，顺序查找即可）。
    for (auto& pair : excluded_body_pairs) {
        if (pair.first > pair.second) {
            std::swap(pair.first, pair.second);
        }
    }
    const auto isExcluded = [&excluded_body_pairs](int a, int b) {
        for (const auto& pair : excluded_body_pairs) {
            if ((pair.first == a && pair.second == b) || (pair.first == b && pair.second == a)) {
                return true;
            }
        }
        return false;
    };

    // 3. 生成所有跨刚体且未被排除的胶囊对。
    for (std::size_t i = 0; i < total; ++i) {
        for (std::size_t j = i + 1; j < total; ++j) {
            const int body_i = capsule_body_[i];
            const int body_j = capsule_body_[j];
            if (body_i == body_j) {
                continue;
            }
            if (isExcluded(body_i, body_j)) {
                continue;
            }
            pairs_.emplace_back(static_cast<int>(i), static_cast<int>(j));
        }
    }
}

// 功能：按刚体世界位姿更新胶囊端点并计算全部有效胶囊对的最小距离。
UpdateStats Monitor::update(const std::vector<Eigen::Isometry3d>& pose) {
    UpdateStats stats;
    const auto start = std::chrono::steady_clock::now();
    if (pose.size() != bodies_.size()) {
        return stats;  // 位姿数量与刚体定义不匹配，返回无效结果。
    }

    // 1. 把局部胶囊变换到世界系。
    std::size_t index = 0;
    for (std::size_t b = 0; b < bodies_.size(); ++b) {
        for (const auto& local : bodies_[b].capsules) {
            Capsule& world = world_capsules_[index];
            world.a = pose[b] * local.a;
            world.b = pose[b] * local.b;
            world.radius = local.radius;
            ++index;
        }
    }

    // 2. 遍历预筛胶囊对，累计最小距离与各刚体/胶囊的最近距离缓存。
    std::fill(capsule_distance_.begin(), capsule_distance_.end(),
              std::numeric_limits<double>::infinity());
    std::fill(body_distance_.begin(), body_distance_.end(),
              std::numeric_limits<double>::infinity());
    for (const auto& pair : pairs_) {
        const double d = self_collision::capsuleDistance(world_capsules_[pair.first],
                                                         world_capsules_[pair.second]);
        if (d < stats.min.distance) {
            stats.min.distance = d;
            stats.min.capsule_a = pair.first;
            stats.min.capsule_b = pair.second;
        }
        capsule_distance_[pair.first] = std::min(capsule_distance_[pair.first], d);
        capsule_distance_[pair.second] = std::min(capsule_distance_[pair.second], d);
        const int body_a = capsule_body_[pair.first];
        const int body_b = capsule_body_[pair.second];
        body_distance_[body_a] = std::min(body_distance_[body_a], d);
        body_distance_[body_b] = std::min(body_distance_[body_b], d);
    }

    stats.update_us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    return stats;
}

}  // namespace self_collision
