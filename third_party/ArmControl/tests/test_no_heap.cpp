#include "arm_ctrl/position_controller.hpp"
#include "arm_ctrl/robot_model.hpp"
#include "arm_ctrl/safety_velocity_qp.hpp"
#include "serial_chain_fixture.hpp"
#include "test_support.hpp"

#include <cstddef>

namespace {

bool counting = false;
std::size_t allocations = 0;

void countAllocation() {
    if (counting) {
        ++allocations;
    }
}

template <int JointCount>
struct AxisProbe {
    arm_ctrl::RobotModelFor<JointCount> model{arm_ctrl::test::serialChain<JointCount>()};
    arm_ctrl::JointLimitsFor<JointCount> limits = arm_ctrl::test::limitsFor(model);
    arm_ctrl::PositionControllerFor<JointCount> position{0.002, limits};
    arm_ctrl::JointMotionStateFor<JointCount> ref{model.home()};

    AxisProbe() {
        auto target = model.home();
        target[JointCount - 1] += 0.2;
        require(position.reset(ref) && position.setTarget(target), "could not initialize multi-axis OTG");
    }

    bool step(arm_ctrl::ArmVelocityTaskFor<JointCount>& task) {
        const auto status = position.update(ref);
        const auto kin = model.kinematics(ref.q);
        task.q = ref.q;
        task.J = model.toolJacobian(kin);
        task.desired_twist = task.J * ref.dq;
        return status == arm_ctrl::PositionStepStatus::Working || status == arm_ctrl::PositionStepStatus::Finished;
    }
};

}  // namespace

// GNU/MinGW 链接器重定位静态库对 C 分配器及 C++ new 的调用。
extern "C" {
void* __real_malloc(std::size_t);
void* __real_calloc(std::size_t, std::size_t);
void* __real_realloc(void*, std::size_t);
void* __real__Znwy(std::size_t);
void* __real__Znay(std::size_t);

void* __wrap_malloc(std::size_t size) {
    countAllocation();
    return __real_malloc(size);
}
void* __wrap_calloc(std::size_t count, std::size_t size) {
    countAllocation();
    return __real_calloc(count, size);
}
void* __wrap_realloc(void* buffer, std::size_t size) {
    countAllocation();
    return __real_realloc(buffer, size);
}
void* __wrap__Znwy(std::size_t size) {
    countAllocation();
    return __real__Znwy(size);
}
void* __wrap__Znay(std::size_t size) {
    countAllocation();
    return __real__Znay(size);
}
}

int main() {
    using namespace arm_ctrl;
    constexpr double dt = 0.002;
    const RobotModel robot;

    JointLimits limits;
    limits.position_min = -robot.angleLimits();
    limits.position_max = robot.angleLimits();
    limits.max_velocity.setConstant(2.0);
    limits.max_acceleration.setConstant(10.0);
    limits.max_jerk.setConstant(80.0);

    PositionController trajectory(dt, limits);
    SafetyVelocityQP qp(dt, {limits, limits});
    MultiArmVelocityQP<1, 0> single_qp(dt, {limits});
    MultiArmVelocityQP<3, 24> three_qp(dt, {limits, limits, limits});
    AxisProbe<7> seven;
    AxisProbe<8> eight;
    using MixedQP = JointGroupVelocityQP<16, 6, 7, 8>;
    MixedQP mixed_qp(dt, {limits, seven.limits, eight.limits});
    JointMotionState ref{robot.home()};
    require(trajectory.reset(ref), "allocation test trajectory initialization failed");
    JointVec target = robot.home();
    target[1] += 0.35;
    require(trajectory.setTarget(target), "allocation test target rejected");

    // 防止分配钩子未被链接时测试误通过。
    void* (*volatile allocator)(std::size_t) = &std::malloc;
    counting = true;
    void* probe = allocator(16);
    counting = false;
    std::free(probe);
    require(allocations == 1, "allocation counting hook was not active");

    allocations = 0;
    counting = true;
    bool valid = true;
    DualArmQPInput request;
    request.contact_count = 1;
    request.contacts[0].row[0] = -1.0;
    request.contacts[0].row[kArmDof] = 1.0;
    MultiArmVelocityQP<1, 0>::Input single_request{};
    MultiArmVelocityQP<3, 24>::Input three_request{};
    three_request.contact_count = 1;
    three_request.contacts[0].row[0] = -1.0;
    three_request.contacts[0].row[2 * kArmDof] = 1.0;
    three_request.arms[1].locked = true;
    MixedQP::Input mixed_input{};
    for (int i = 0; i < 1000; ++i) {
        const auto step = trajectory.update(ref);
        const auto kin = robot.kinematics(ref.q);
        const auto J = robot.toolJacobian(kin);
        const auto G = robot.gravity(kin);
        const auto M = robot.massMatrix(kin);
        const Eigen::Vector3d p = kin.T_world_link[2].translation();
        const auto Jp = robot.pointJacobian(kin, 2, p);
        for (auto& arm : request.arms) {
            arm.q = ref.q;
            arm.J = J;
        }
        request.arms[0].desired_twist = J * ref.dq;
        request.contacts[0].lower_bound = (i % 2 == 0) ? 0.10 : 0.20;
        const auto solution = qp.solve(request);
        single_request.arms[0] = request.arms[0];
        const auto single_solution = single_qp.solve(single_request);
        three_request.arms[0] = request.arms[0];
        three_request.arms[2] = request.arms[1];
        three_request.contacts[0].lower_bound = request.contacts[0].lower_bound;
        const auto three_solution = three_qp.solve(three_request);
        std::get<0>(mixed_input.arms) = request.arms[0];
        const bool mixed_ready = seven.step(std::get<1>(mixed_input.arms)) &&
                                 eight.step(std::get<2>(mixed_input.arms));
        const auto mixed_solution = mixed_qp.solve(mixed_input);
        if ((step != PositionStepStatus::Working && step != PositionStepStatus::Finished) ||
            !G.allFinite() || !M.allFinite() || !Jp.allFinite() ||
            solution.status != VelocityQPStatus::Solved ||
            single_solution.status != VelocityQPStatus::Solved ||
            three_solution.status != VelocityQPStatus::Solved || !mixed_ready ||
            mixed_solution.status != VelocityQPStatus::Solved) {
            valid = false;
            break;
        }
    }
    counting = false;
    require(valid, "one of the library calls failed in the combined allocation test");
    std::cout << "RBDL + Ruckig + DAQP (including 6 + 7 + 8 joints), 1000 steps: "
              << allocations << " intercepted allocations\n";
    require(allocations == 0, "a tested library path allocated heap memory after initialization");
}
