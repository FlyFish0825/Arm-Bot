// 六维力/力矩传感器抽象接口（L1 预留）：当前仓库尚无硬件实现，仅定义稳定类型边界。
// 用途：为后续末端力控、碰撞感知提供统一的旁路传感器入口。传感器数据不进入伺服反馈帧，
// 由上层按自己的频率读取，与 500 Hz 控制拍解耦。
// 线程约定：读取可能阻塞等待新数据，只允许在采集线程调用，不得在实时控制拍内直接调用。
// 单位约定：力 [N]、力矩 [N·m]；参考坐标系为传感器坐标系，安装姿态需在接入标定中确定。
#pragma once

#include <cstdint>

namespace arm_hal {

// 六维力/力矩传感器读数：三轴力 + 三轴力矩 + 有效性 + 采样时刻。
struct Wrench6 {
    double fx = 0.0;            // 传感器坐标系 X 轴力 [N]。
    double fy = 0.0;            // 传感器坐标系 Y 轴力 [N]。
    double fz = 0.0;            // 传感器坐标系 Z 轴力 [N]。
    double mx = 0.0;            // 绕传感器坐标系 X 轴力矩 [N·m]。
    double my = 0.0;            // 绕传感器坐标系 Y 轴力矩 [N·m]。
    double mz = 0.0;            // 绕传感器坐标系 Z 轴力矩 [N·m]。
    bool valid = false;         // 本帧读数是否有效：通信与解析都成功时置 true。
    uint64_t timestamp_ns = 0;  // 采样时刻 [ns]，单调时钟。
};

// 传感器接口调用结果：与驱动器接口保持一致的失败分类，便于上层统一处理。
enum class ForceSensorStatus : uint8_t {
    Ok = 0,          // 读取成功。
    Timeout,         // 在约定时间内没有收到数据。
    TransportError,  // 通信链路本身失败（断线、总线错误等）。
    ProtocolError,   // 数据帧格式或长度不符合协议。
    NotInitialized   // 尚未成功初始化。
};

// 六维力/力矩传感器抽象接口：各品牌实现本接口后，上层力控算法不感知具体传感器与总线。
class IForceSensor {
public:
    virtual ~IForceSensor() = default;

    // 功能：建立与传感器的通信并完成必要配置；成功后才能调用其余接口。
    // 输入：无。输出：成功返回 true。
    virtual bool initialize() = 0;

    // 功能：读取一帧最新的六维力/力矩数据。
    // 输入：无。
    // 输出：wrench - 成功时写入读数与采样时刻并置 valid；
    //       返回值 - Ok / Timeout / TransportError / ProtocolError / NotInitialized。
    virtual ForceSensorStatus read(Wrench6& wrench) = 0;

    // 功能：零点标定（去皮）：把当前载荷设为零点，后续读数相对该零点。
    // 输入：无。输出：Ok 表示传感器已接受标定请求。
    virtual ForceSensorStatus zero() = 0;
};

}  // namespace arm_hal
