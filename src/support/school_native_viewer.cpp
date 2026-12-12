// 官方 MuJoCo Simulate 与学校双臂控制的适配层。
// 复用原生界面与历史缓冲；窗口线程以模型步长 [s] 推进控制，HUD 显示世界系末端位置 [m]。
#include "school_viewer.hpp"

#include <glfw_adapter.h>
#include <simulate.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <memory>
#include <sstream>

namespace {

// 官方 GLFW 适配器的项目扩展。输入、控制步和叠加渲染均在窗口线程执行。
// 仿真对象和回调在窗口退出前有效，MuJoCo 的模型、状态和历史缓冲无需跨线程同步。
class SchoolViewerAdapter final : public mujoco::GlfwAdapter {
public:
    // 功能：创建 GLFW 窗口并绑定项目回调。
    // 输入：arm - 双臂模型与数据；control - 仿真步回调；overlay - 可选的胶囊与统计叠加回调。
    // 输出：完成构造的适配器；由 Simulate 接管窗口生命周期。
    // keys 为虚拟双臂的可选按键回调，窗口关闭前有效。
    SchoolViewerAdapter(school::SchoolArm& arm, ControlStep control, SceneOverlay overlay,
                        void (*keys)(int))
        : arm_(arm), control_(control), overlay_(overlay), keys_(keys) {}

    // 功能：让官方界面先处理输入，再推进受墙钟预算限制的一批仿真步。
    // 输入：无；官方 RenderLoop 在模型载入后调用。
    // 输出：更新仿真状态和历史，为随后的官方场景同步与渲染准备数据。
    void PollEvents() override {
        auto& sim = *static_cast<mujoco::Simulate*>(state().userdata);
        if (!native_event_) {
            native_event_ = event_callback_;
            SetEventCallback(onEvent);
        }
        GlfwAdapter::PollEvents();
        if (sim.exitrequest.load() || ShouldCloseWindow()) {
            return;
        }
        if (sim.uiloadrequest.exchange(0)) {
            showSceneMessage(sim);
        }

        const bool reset = sim.pending_.reset;
        const bool scrub = sim.pending_.load_from_history;
        const bool changed_pose = reset || scrub || sim.pending_.load_key ||
                                  sim.qpos_ != sim.qpos_prev_;
        if (scrub) {
            history_offset_ = sim.scrub_index;
        }
        if (changed_pose || sim.ctrl_ != sim.ctrl_prev_ || sim.pending_.zero_ctrl) {
            // 在控制读取状态前应用关节滑块、手动力矩或历史选点。
            sim.Sync();
            if (reset) {
                arm_.reset();
                if (keys_) keys_('R');
                sim.pert.active = 0;
                history_offset_ = 0;
                sim.history_cursor_ = 0;
                mj_getState(arm_.model(), arm_.data(), sim.history_.data(), mjSTATE_INTEGRATION);
                for (int i = 1; i < sim.nhistory_; ++i) {
                    mju_copy(sim.history_.data() + i * sim.state_size_, sim.history_.data(), sim.state_size_);
                }
            } else {
                mj_forward(arm_.model(), arm_.data());
            }
            restart_control_ |= changed_pose;
            refresh_overlay_ |= changed_pose;
        }
        if (print_requested_) {
            printSchoolState(arm_);
            print_requested_ = false;
        }

        const auto now = mujoco::Simulate::Clock::now();
        const double elapsed = std::chrono::duration<double>(now - wall_time_).count();  // 墙钟间隔 [s]。
        wall_time_ = now;
        const double dt = arm_.dt();  // 当前物理积分步长 [s]。
        const double speed = sim.percentRealTime[sim.real_time_index] / 100.0;
        if (!(dt > 0.0) || !std::isfinite(dt)) {
            sim.run = 0;
            sim.pending_.ui_update_simulation = true;
        }
        if (dt != previous_dt_) {
            previous_dt_ = dt;
            restart_control_ = true;
        }
        if (sim.speed_changed || !sim.run || changed_pose) {
            remaining_ = 0.0;
            rate_wall_ = 0.0;
            rate_sim_ = 0.0;
            sim.measured_slowdown = static_cast<float>(1.0 / speed);
            sim.speed_changed = false;
        } else {
            remaining_ = std::min(remaining_ + elapsed * speed, std::max(0.05, dt));
        }
        if (!sim.run && step_requested_ && dt > 0.0 && std::isfinite(dt)) {
            step(sim);
        }
        step_requested_ = false;

        // 给窗口事件和渲染留出时间，跟不上目标倍率时允许仿真低于目标速度运行。
        const auto deadline = now + std::chrono::milliseconds(8);
        const double previous_time = arm_.time();  // 用本帧仿真时间增量计算实际倍率 [s]。
        while (sim.run && remaining_ >= dt && mujoco::Simulate::Clock::now() < deadline) {
            step(sim);
            remaining_ -= dt;
        }
        if (sim.run) {
            // 跨多帧估算倍率，避免单帧整数步数使原生速度标签抖动。
            rate_wall_ += elapsed;
            rate_sim_ += std::max(0.0, arm_.time() - previous_time);
            if (rate_wall_ >= 0.25) {
                sim.measured_slowdown = static_cast<float>(rate_wall_ / std::max(rate_sim_, 1e-9));
                rate_wall_ = 0.0;
                rate_sim_ = 0.0;
            }
        }
        frame_ready_ = true;
    }

    // 功能：在官方 Simulate 完成 mjv_updateScene 后追加胶囊几何，并汇总当前帧的状态文字。
    // 输入：无；官方 Render 在检查视口尺寸时调用。
    // 输出：更新胶囊与 HUD，返回基础适配器给出的渲染缓冲区尺寸变更状态。
    bool EnsureContextSize() override {
        const bool resized = GlfwAdapter::EnsureContextSize();
        if (!frame_ready_) {
            return resized;  // 窗口重绘事件可能重用同一场景，避免重复追加胶囊。
        }
        frame_ready_ = false;
        auto& sim = *static_cast<mujoco::Simulate*>(state().userdata);
        if (keys_) {
            // 原生面板已显示运行状态，仅补充被测控制器反馈和鼠标扰动量。
            hud_.clear();
            if (mode_ == Mode::Manual) {
                hud_ = "Manual torque [Nm] | Control panel";
            } else if (overlay_) {
                overlay_(arm_, sim.scn, hud_, refresh_overlay_);
            }
            if (sim.pert.select > 0) {
                const int body = sim.pert.select;
                const char* name = mj_id2name(arm_.model(), mjOBJ_BODY, body);
                const auto* wrench = arm_.data()->xfrc_applied + 6 * body;
                std::ostringstream load;
                load << '\n' << (name ? name : "Selected body") << std::fixed << std::setprecision(2)
                     << "    " << (sim.pert.active ? mju_norm3(wrench) : 0.0) << " N    "
                     << (sim.pert.active ? mju_norm3(wrench + 3) : 0.0) << " Nm";
                hud_ += load.str();
            }
            hud_ += "\nF8 Point   F9 Trajectory   F10 Manual   F11 User   F12 Print";
            refresh_overlay_ = false;
            return resized;
        }
        const Eigen::Vector3d left = arm_.leftToolPose().translation();    // 左末端世界系位置 [m]。
        const Eigen::Vector3d right = arm_.rightToolPose().translation();  // 右末端世界系位置 [m]。
        std::ostringstream status;
        status << std::fixed << std::setprecision(3)
               << (mode_ == Mode::Position ? "Position PD" : mode_ == Mode::Torque ? "Torque" : "Manual")
               << (sim.run ? " | Running" : " | Paused") << "   t = " << arm_.time() << " s"
               << "\nL XYZ [m] " << left.transpose() << "   R XYZ [m] " << right.transpose();
        if (overlay_ && show_capsules_) {
            std::string hud;
            overlay_(arm_, sim.scn, hud, refresh_overlay_);
            refresh_overlay_ = false;
            if (!hud.empty()) {
                status << '\n' << hud;
            }
        }
        status << "\nF8 Position   F9 Torque   F10 Manual   F11 Capsules   F12 Print";
        hud_ = status.str();
        return resized;
    }

    // 功能：在交换缓冲区前绘制项目 HUD，按官方图表宽度避让右侧数据区。
    // 输入：无；官方 Render 完成场景、面板和图表绘制后调用。
    // 输出：将包含 HUD 的画面显示到 GLFW 窗口。
    void SwapBuffers() override {
        const auto& sim = *static_cast<const mujoco::Simulate*>(state().userdata);
        mjrRect viewport = sim.uistate.rect[3];  // 官方三维视口 [px]，排除左右控制面板。
        if (sim.profiler) {
            viewport.width -= viewport.width / 4;
        }
        if (sim.sensor) {
            viewport.width -= viewport.width / (sim.profiler ? 3 : 4);
        }
        if (!hud_.empty() && viewport.width > 0 && viewport.height > 0) {
            mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOM, viewport, hud_.c_str(), nullptr, &mjr_context());
        }
        GlfwAdapter::SwapBuffers();
    }

private:
    // 功能：拦截项目快捷键、受控单步及拖入文件，其余事件交给官方处理。
    // 输入：ui - 官方界面事件及 Simulate 所有者指针。
    // 输出：记录本帧待执行的项目操作；未消费的事件继续走原生处理。
    static void onEvent(mjuiState* ui) {
        auto& sim = *static_cast<mujoco::Simulate*>(ui->userdata);
        auto& self = static_cast<SchoolViewerAdapter&>(*sim.platform_ui);
        if (ui->type == mjEVENT_FILESDROP) {
            showSceneMessage(sim);
            return;
        }
        // 原生方向键保留历史回看和单步，Ctrl 加方向键调节点目标，编辑框优先。
        if (self.keys_ && ui->type == mjEVENT_KEY && !ui->alt && !ui->shift &&
            !sim.ui0.editsect && !sim.ui1.editsect) {
            if (ui->control && ui->key >= mjKEY_RIGHT && ui->key <= mjKEY_UP) {
                self.keys_(ui->key);
                return;
            }
            if (!ui->control && (ui->key == mjKEY_F8 || ui->key == mjKEY_F9 ||
                                 ui->key == mjKEY_F11)) {
                self.setMode(sim, Mode::Position);
                self.keys_(ui->key == mjKEY_F8 ? '1' : ui->key == mjKEY_F9 ? '2' : '3');
                sim.pending_.reset = true;
                return;
            }
        }
        if (ui->type == mjEVENT_KEY && !ui->control && !ui->alt && !ui->shift &&
            !sim.ui0.editsect && !sim.ui1.editsect) {
            switch (ui->key) {
                case mjKEY_F8: self.setMode(sim, Mode::Position); return;
                case mjKEY_F9: self.setMode(sim, Mode::Torque); return;
                case mjKEY_F10: self.setMode(sim, Mode::Manual); return;
                case mjKEY_F11: self.show_capsules_ = !self.show_capsules_; return;
                case mjKEY_F12: self.print_requested_ = true; return;
                case mjKEY_RIGHT:
                    // 历史游标内仍走原生前进，回到最新帧后才执行项目控制。
                    if (!sim.run && sim.scrub_index >= 0) {
                        self.step_requested_ = true;
                        return;
                    }
                    break;
                default: break;
            }
        }
        self.native_event_(ui);
    }

    // 功能：提示如何在项目控制器绑定的场景外选择新模型。
    // 输入：sim - 当前官方查看器；输出：写入原生提示区。
    static void showSceneMessage(mujoco::Simulate& sim) {
        std::snprintf(sim.load_error, sizeof(sim.load_error),
                      "Restart this demo with a scene path to load a model.");
    }

    // 功能：切换项目控制模式；进入手动模式时暂停并清空原控制器输入。
    // 输入：sim - 官方查看器；mode - 新的控制模式；输出：下一拍按当前姿态重新对齐控制参考。
    void setMode(mujoco::Simulate& sim, Mode mode) {
        if (mode_ == mode) {
            return;
        }
        mode_ = mode;
        restart_control_ = true;
        if (mode_ == Mode::Manual) {
            sim.run = 0;
            sim.pending_.zero_ctrl = true;
            sim.pending_.ui_update_simulation = true;
        }
    }

    // 功能：执行项目控制并记录一帧仿真状态，回放中恢复控制时从当前历史帧续算。
    // 输入：sim - 官方查看器；输出：推进一个仿真步，更新原生历史与项目胶囊统计。
    void step(mujoco::Simulate& sim) {
        if (history_offset_ != 0) {
            sim.history_cursor_ = (sim.history_cursor_ + history_offset_ + sim.nhistory_) % sim.nhistory_;
            history_offset_ = 0;
            sim.scrub_index = 0;
            sim.pending_.ui_update_simulation = true;
        }
        // 每帧可能推进多拍，按当前姿态和速度逐拍重算扰动力，松手后下一拍撤力。
        if (keys_) {
            mju_zero(arm_.data()->xfrc_applied, 6 * arm_.model()->nbody);
            mjv_applyPerturbPose(arm_.model(), arm_.data(), &sim.pert, 0);
            mjv_applyPerturbForce(arm_.model(), arm_.data(), &sim.pert);
        }
        if (mode_ == Mode::Manual) {
            sim.InjectNoise(sim.key);
        }
        control_(arm_, mode_, restart_control_);
        restart_control_ = false;
        refresh_overlay_ = false;
        sim.AddToHistory();
    }

    school::SchoolArm& arm_;  // 双臂模型与当前状态，借用至窗口关闭。
    ControlStep control_;  // 推进一拍并更新项目统计。
    SceneOverlay overlay_;  // 可选的项目显示回调。
    void (*keys_)(int);  // 虚拟硬件试验台按键回调，空指针沿用原演示快捷键。
    double previous_dt_ = 0.0;  // 上次使用的物理步长 [s]，原生面板改值后重新配置控制器。
    void (*native_event_)(mjuiState*) = nullptr;  // 官方事件入口，首次轮询时保存。
    Mode mode_ = Mode::Position;  // 启动后默认运行位置控制。
    bool restart_control_ = true;  // 下一拍从当前关节角重新对齐参考。
    bool show_capsules_ = true;  // 胶囊和距离文字的显示开关。
    bool refresh_overlay_ = true;  // 初次显示或姿态被编辑后刷新胶囊缓存。
    bool frame_ready_ = false;  // 当前帧尚未追加项目几何体。
    bool step_requested_ = false;  // 暂停时的单步请求。
    bool print_requested_ = false;  // 输出当前关节和末端状态到终端。
    std::string hud_;  // 当前帧的项目状态与快捷键文字。
    int history_offset_ = 0;  // 当前回放姿态相对最新历史帧的偏移，最新为 0。
    double remaining_ = 0.0;  // 尚未推进的仿真时间 [s]。
    double rate_wall_ = 0.0;  // 倍率统计窗口累计墙钟时间 [s]。
    double rate_sim_ = 0.0;  // 倍率统计窗口累计物理时间 [s]。
    mujoco::Simulate::Clock::time_point wall_time_ = mujoco::Simulate::Clock::now();  // 上帧墙钟时刻。
};

}  // namespace

// 功能：将已加载的双臂模型交给官方 Simulate，启动窗口主循环。
// 输入：arm - 双臂模型与数据；scene - 场景文件路径；control - 推进回调；overlay - 可选叠加回调。
// 输出：关闭窗口后返回，异常时释放渲染场景并向上抛出。
// keys 为应用按键回调，空指针沿用演示快捷键。
void runNativeSchoolViewer(school::SchoolArm& arm, const char* scene,
                           ControlStep control, SceneOverlay overlay, void (*keys)(int)) {
    mjvCamera camera{};
    mjvOption option{};
    mjvPerturb perturb{};
    mjv_defaultPerturb(&perturb);
    auto sim = std::make_unique<mujoco::Simulate>(
        std::make_unique<SchoolViewerAdapter>(arm, control, overlay, keys),
        &camera, &option, &perturb, false);

    // 官方主循环会在第一帧从该请求载入模型，模型所有权仍由 SchoolArm 管理。
    std::snprintf(sim->filename, sizeof(sim->filename), "%s", scene);
    sim->mnew_ = arm.model();
    sim->dnew_ = arm.data();
    sim->loadrequest = 1;
    try {
        sim->RenderLoop();
    } catch (...) {
        mjv_freeScene(&sim->scn);
        throw;
    }
}
