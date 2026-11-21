#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <memory>
#include <stdexcept>

using Joints = std::array<mjtNum, 6>;
using Vec3 = std::array<mjtNum, 3>;

struct ArmState {
    mjtNum time;
    Joints q, dq, ddq, torque;
    Vec3 tcp_xyz;
    std::array<mjtNum, 9> tcp_rotation;  // Row-major, tool frame to world.
};

struct ArmDynamics {
    std::array<mjtNum, 36> mass_matrix;  // Row-major.
    Joints gravity, velocity_bias, passive;
};

class Ur5e {
public:
    explicit Ur5e(const char* scene) {
        char error[1024]{};
        model_.reset(mj_loadXML(scene, nullptr, error, sizeof(error)));
        if (!model_) {
            throw std::runtime_error(error);
        }
        if (model_->nq != 6 || model_->nv != 6 ||
            model_->nu != 6 || model_->njnt != 6) {
            throw std::runtime_error("Expected the six-axis Menagerie UR5e.");
        }
        for (int i = 0; i < 6; ++i) {
            if (model_->jnt_type[i] != mjJNT_HINGE ||
                model_->jnt_qposadr[i] != i || model_->jnt_dofadr[i] != i ||
                model_->actuator_trntype[i] != mjTRN_JOINT ||
                model_->actuator_trnid[2 * i] != i ||
                model_->actuator_gear[6 * i] != 1 ||
                !model_->actuator_ctrllimited[i] || !model_->actuator_forcelimited[i]) {
                throw std::runtime_error("Unexpected joint or actuator mapping.");
            }
        }
        home_ = mj_name2id(model(), mjOBJ_KEY, "home");
        tcp_ = mj_name2id(model(), mjOBJ_SITE, "attachment_site");
        if (home_ < 0 || tcp_ < 0) {
            throw std::runtime_error("Missing home keyframe or attachment_site.");
        }
        live_.reset(mj_makeData(model()));
        scratch_.reset(mj_makeData(model()));
        if (!live_ || !scratch_) {
            throw std::runtime_error("Cannot allocate MuJoCo state.");
        }
        reset();
    }

    void reset() {
        model_->opt.disableflags &= ~mjDSBL_ACTUATION;
        mj_resetDataKeyframe(model(), live_.get(), home_);
        mj_forward(model(), live_.get());
    }

    Joints home() const { return read<6>(model_->key_qpos + 6 * home_); }
    mjtNum dt() const { return model_->opt.timestep; }
    const mjModel* model() const { return model_.get(); }
    const mjData* data() const { return live_.get(); }
    mjData* data() { return live_.get(); }

    void stepPosition(const Joints& target) {
        model_->opt.disableflags &= ~mjDSBL_ACTUATION;
        for (int i = 0; i < 6; ++i) {
            live_->qfrc_applied[i] = 0;
            const auto* range = model_->actuator_ctrlrange + 2 * i;
            live_->ctrl[i] = std::clamp(target[i], range[0], range[1]);
        }
        step();
    }

    void stepTorque(const Joints& torque) {
        model_->opt.disableflags |= mjDSBL_ACTUATION;
        for (int i = 0; i < 6; ++i) {
            live_->ctrl[i] = 0;
            const auto* range = model_->actuator_forcerange + 2 * i;
            live_->qfrc_applied[i] = std::clamp(torque[i], range[0], range[1]);
        }
        step();
    }

    ArmState state() const {
        Joints torque{};
        for (int i = 0; i < 6; ++i) {
            torque[i] = live_->qfrc_actuator[i] + live_->qfrc_applied[i];
        }
        return {live_->time, read<6>(live_->qpos), read<6>(live_->qvel),
                read<6>(live_->qacc), torque, read<3>(live_->site_xpos + 3 * tcp_),
                read<9>(live_->site_xmat + 9 * tcp_)};
    }

    Joints gravity() {
        std::copy_n(live_->qpos, 6, scratch_->qpos);
        mj_forward(model(), scratch_.get());
        return read<6>(scratch_->qfrc_bias);
    }

    ArmDynamics dynamics() {
        ArmDynamics result{};
        mj_fullM(model(), data(), result.mass_matrix.data());
        result.gravity = gravity();
        result.passive = read<6>(live_->qfrc_passive);
        for (int i = 0; i < 6; ++i) {
            result.velocity_bias[i] = live_->qfrc_bias[i] - result.gravity[i];
        }
        return result;
    }

private:
    template <std::size_t N>
    static std::array<mjtNum, N> read(const mjtNum* values) {
        std::array<mjtNum, N> result{};
        std::copy_n(values, N, result.begin());
        return result;
    }

    void step() {
        mj_step(model(), live_.get());
        mj_forward(model(), live_.get());  // Update pose and forces at the new q and dq.
    }

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> live_{nullptr, mj_deleteData};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> scratch_{nullptr, mj_deleteData};
    int home_{};
    int tcp_{};
};
