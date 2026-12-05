// 上层导纳漂移监督：同拍平移/姿态误差持续越过进入门限时暂停虚拟动力学；
// 双通道均回到退出门限且应用允许释放时恢复。该状态机只处理跟踪漂移。
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {
// 具有持续时间与双门限滞回的漂移监督器；单线程逐拍调用，定长状态。
class DriftFreeze {
public:
    // 功能：配置进入/退出阈值。位置单位 [m]、姿态单位 [rad]、持续时间 dwell [s]。
    // 各退出阈值须小于进入阈值，非法配置抛出 invalid_argument。
    DriftFreeze(double pos_on, double pos_off, double rot_on, double rot_off, double dwell)
        : pos_on_(pos_on), pos_off_(pos_off), rot_on_(rot_on), rot_off_(rot_off), dwell_(dwell) {
        if (!std::isfinite(pos_on) || !std::isfinite(pos_off) || !std::isfinite(rot_on) ||
            !std::isfinite(rot_off) || !std::isfinite(dwell) || pos_off < 0 || rot_off < 0 ||
            pos_on <= pos_off || rot_on <= rot_off || dwell <= 0) throw std::invalid_argument("Invalid drift hysteresis");
    }
    // 功能：按同拍误差模长 [m, rad] 和周期 [s] 更新；allow_release 为应用确认可恢复。
    // 输出：true 表示暂停动力学并继续回拉；输入异常立即冻结。
    bool update(double position, double rotation, double dt, bool allow_release) {
        if (!std::isfinite(position) || !std::isfinite(rotation) || !std::isfinite(dt) ||
            position < 0 || rotation < 0 || dt <= 0) {
            frozen_ = true;
            elapsed_ = 0;
        } else if (frozen_) {
            if (allow_release && position <= pos_off_ && rotation <= rot_off_) {
                frozen_ = false;
                elapsed_ = 0;
            }
        } else {
            elapsed_ = position >= pos_on_ || rotation >= rot_on_ ? std::min(dwell_, elapsed_ + dt) : 0.0;
            frozen_ = elapsed_ >= dwell_;
        }
        return frozen_;
    }
private:
    double pos_on_, pos_off_; // 平移进入、退出门限 [m]。
    double rot_on_, rot_off_; // 转动进入、退出门限 [rad]。
    double dwell_;            // 连续超限时长 [s]。
    double elapsed_ = 0;      // 已累计的超限时间 [s]。
    bool frozen_ = false;     // 初始允许正常积分。
};
}  // namespace arm_ctrl
