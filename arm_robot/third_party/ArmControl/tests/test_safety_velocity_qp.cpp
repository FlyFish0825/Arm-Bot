#include "arm_ctrl/safety_velocity_qp.hpp"
#include "test_support.hpp"

#include <chrono>
#include <cmath>

using namespace arm_ctrl;

namespace {

void checkSingleArm(double dt, const JointLimits& limits) {
    MultiArmVelocityQP<1, 0> qp(dt, {limits});
    MultiArmVelocityQP<1, 0>::Input input{};
    input.arms[0].J.setIdentity();
    input.arms[0].desired_twist[0] = 0.8;
    const auto result = qp.solve(input);
    static_assert(decltype(result.dq)::SizeAtCompileTime == kArmDof);
    require(result.status == VelocityQPStatus::Solved &&
            std::abs(result.dq[0] - 0.8 / 1.0001) < 1e-8,
            "single-arm QP did not solve only the six joint variables");
    input.arms[0].q[0] = 1.9995;
    const auto limited = qp.solve(input);
    require(limited.status == VelocityQPStatus::Solved &&
            std::abs(limited.dq[0] - 0.25) < 1e-7,
            "single-arm QP omitted the position bound");

    MultiArmVelocityQP<1, 1> with_row(dt, {limits});
    MultiArmVelocityQP<1, 1>::Input constrained{};
    constrained.arms[0].J.setIdentity();
    constrained.contact_count = 1;
    constrained.contacts[0].row[1] = 1.0;
    constrained.contacts[0].lower_bound = 0.2;
    constrained.contacts[0].soft = false;
    const auto point_constraint = with_row.solve(constrained);
    require(point_constraint.status == VelocityQPStatus::Solved &&
            std::abs(point_constraint.dq[1] - 0.2) < 1e-7,
            "single-arm QP ignored an additional speed constraint");
}

void checkThreeArms(double dt, const JointLimits& limits) {
    MultiArmVelocityQP<3, 2> qp(dt, {limits, limits, limits});
    MultiArmVelocityQP<3, 2>::Input input{};
    for (auto& arm : input.arms) {
        arm.J.setIdentity();
    }
    input.arms[0].desired_twist[0] = 0.9;
    input.arms[1].locked = true;
    input.arms[1].known_dq[0] = 0.18;
    input.arms[2].desired_twist[0] = -0.5;

    input.contact_count = 2;
    auto& pair = input.contacts[0];
    pair.row[0] = -1.0;
    pair.row[2 * kArmDof] = 1.0;
    pair.lower_bound = 0.3;
    pair.soft = false;
    auto& other = input.contacts[1];
    other.row[2 * kArmDof + 1] = 1.0;
    other.lower_bound = 0.2;
    other.soft = false;

    const auto result = qp.solve(input);
    static_assert(decltype(result.dq)::SizeAtCompileTime == 3 * kArmDof);
    require(result.status == VelocityQPStatus::Solved &&
            std::abs(pair.row.dot(result.dq) - 0.3) < 1e-7 &&
            std::abs(other.row.dot(result.dq) - 0.2) < 1e-7 &&
            result.dq.segment<kArmDof>(kArmDof).isApprox(input.arms[1].known_dq, 1e-8),
            "three-arm constraint offsets or locked speed changed");

    ++input.contact_count;
    require(qp.solve(input).status == VelocityQPStatus::InvalidInput,
            "a custom constraint capacity was ignored");
    input.contact_count = 1;
    input.arms[0].locked = true;
    input.arms[2].locked = true;
    pair.soft = true;
    const auto soft = qp.solve(input);
    require(soft.status == VelocityQPStatus::SoftConstraintViolated &&
            std::abs(soft.max_soft_violation - 0.3) < 1e-6,
            "three-arm QP did not report soft slack");
    pair.soft = false;
    require(qp.solve(input).status == VelocityQPStatus::Infeasible,
            "three-arm QP accepted an impossible hard row");
}

void checkFourArms(double dt, const JointLimits& limits) {
    MultiArmVelocityQP<4, 0> qp(dt, {limits, limits, limits, limits});
    MultiArmVelocityQP<4, 0>::Input input{};
    input.arms.back().J.setIdentity();
    input.arms.back().desired_twist[0] = 0.3;
    const auto result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved &&
            std::abs(result.dq[3 * kArmDof] - 0.3 / 1.0001) < 1e-8,
            "fourth arm was not included in the optimization");
}

}  // namespace

int main() {
    constexpr double dt = 0.002;
    JointLimits limits;
    limits.position_min.setConstant(-2.0);
    limits.position_max.setConstant(2.0);
    limits.max_velocity.setConstant(1.0);
    checkSingleArm(dt, limits);
    checkThreeArms(dt, limits);
    checkFourArms(dt, limits);
    SafetyVelocityQP qp(dt, {limits, limits});
    [[maybe_unused]] const NoEigenMalloc guard;

    DualArmQPInput input;
    input.arms[0].J.setIdentity();
    input.arms[1].J.setIdentity();
    input.arms[0].desired_twist[0] = 0.8;
    input.arms[1].desired_twist[0] = -0.4;
    auto result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved && result.solver_code == 1, "DAQP free solve failed");
    require(std::abs(result.dq[0] - 0.8 / 1.0001) < 1e-8 &&
            std::abs(result.dq[kArmDof] + 0.4 / 1.0001) < 1e-8, "free minimizer disagrees");

    input.contact_count = 1;
    auto& pair = input.contacts[0];
    pair.row[0] = -1.0;
    pair.row[kArmDof] = 1.0;
    pair.lower_bound = 0.5;
    pair.soft = false;
    result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved, "coupled contact solve failed");
    require(std::abs(pair.row.dot(result.dq) - 0.5) < 1e-7, "contact was not satisfied at optimum");

    input.arms[1].locked = true;
    input.arms[1].known_dq[0] = 0.18;
    result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved, "locked arm made feasible problem fail");
    require(result.dq.tail<kArmDof>().isApprox(input.arms[1].known_dq, 1e-8), "known arm speed changed");
    require(std::abs(result.dq[0] + 0.32) < 1e-7, "free arm did not yield to the known arm");

    input.arms[0].locked = true;
    pair.soft = true;
    result = qp.solve(input);
    require(result.status == VelocityQPStatus::SoftConstraintViolated, "positive slack was not reported");
    require(std::abs(result.max_soft_violation - 0.32) < 1e-6, "physical slack magnitude is wrong");
    require(result.dq.head<kArmDof>().isZero(1e-7) &&
            result.dq.tail<kArmDof>().isApprox(input.arms[1].known_dq, 1e-7), "soft row overrode locked speeds");

    pair.soft = false;
    result = qp.solve(input);
    require(result.status == VelocityQPStatus::Infeasible, "hard contradiction did not report infeasible");

    input.arms[0].locked = false;
    input.arms[1].locked = false;
    input.contact_count = 0;
    input.arms[0].q[0] = 1.9995;
    result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved, "solver retained stale contact or locking state");
    require(std::abs(result.dq[0] - 0.25) < 1e-7, "one-step position limit was omitted");
    input.arms[0].q[0] = 2.01;
    require(qp.solve(input).status == VelocityQPStatus::Infeasible, "unrecoverable one-step limit accepted");

    input.arms[0].q.setZero();
    for (auto& contact : input.contacts) {
        contact = pair;
        contact.lower_bound = 0.25;
        contact.soft = true;
    }
    input.contact_count = input.contacts.size();
    result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved, "full contact pool failed");
    ++input.contact_count;
    require(qp.solve(input).status == VelocityQPStatus::InvalidInput, "contact overflow was ignored");

    input.contact_count = 1;
    constexpr int trials = 1000;
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < trials; ++i) {
        pair.lower_bound = (i % 2 == 0) ? 0.20 : 0.30;
        result = qp.solve(input);
        require(result.status == VelocityQPStatus::Solved, "reused QP workspace failed");
    }
    const std::chrono::duration<double, std::micro> elapsed = std::chrono::steady_clock::now() - begin;
    std::cout << "DAQP " << trials << " reused 12-axis solves, mean " << elapsed.count()/trials << " us\n";
}
