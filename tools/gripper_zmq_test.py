# 夹爪 ZeroMQ 接口实测脚本（在 minipc 上运行，依赖已安装的 parm_sdk）。
# 流程：连接左右两块控制板的 Gripper 服务 → 订阅 gripper.state 5 s 统计频率 →
#       左右各做一次小范围开合（当前全开 100% → 95% → 恢复），核对终态与耗时。
# 安全约束：只做 5% 开度变化；动作前要求当前开度 ≥ 99%，否则跳过该侧，
#           避免在夹持物体时误动作。
import time

import parm_sdk as p

LEFT_HOST = "192.168.3.118"   # 左夹爪所在的双臂执行板
RIGHT_HOST = "192.168.3.182"  # 右夹爪所在的底盘/升降板
SAMPLE_S = 5.0                # 状态订阅采样时长 [s]
TEST_TARGET = 95.0            # 小范围测试目标开度 [%]：0=全闭，100=全开
TEST_SPEED = 20.0             # 测试速度档位 [%]，范围 [1, 100]


def describe(state):
    """把 get_state() 的单手快照格式化为一行文本；None 表示该手无设备在线。"""
    if not state:
        return "无状态（设备不在线或快照缺失）"
    si = state.get("state_interfaces") or {}
    return (
        f"state={state.get('device_state')} "
        f"pos={si.get('gripper/position')}% "
        f"force={si.get('gripper/force')}% "
        f"speed={si.get('gripper/speed')}% "
        f"err={state.get('error')}"
    )


def subscribe_stats(client, hand, duration):
    """统计该手在 duration 秒内的状态帧频率。

    以 update_time 变化作为“新帧”判据（服务端 PUB 帧自带 Unix 秒级时间戳，
    同帧重复读取不计数）。
    返回 (频率 Hz, 最后一帧单手快照或 None)。
    """
    t0 = time.time()
    last_update = None
    frames = 0
    latest = None
    while time.time() - t0 < duration:
        snapshot = client.get_state()
        current = snapshot.get(hand) if snapshot else None
        if current:
            latest = current
            ut = current.get("update_time")
            if ut != last_update:
                last_update = ut
                frames += 1
        time.sleep(0.02)
    return frames / duration, latest


def small_move(client, hand, target, speed, timeout=15.0):
    """同步移动并返回 (终态响应 dict, 端到端耗时 ms)；服务端业务错误抛 ParmAPIError。"""
    t0 = time.perf_counter()
    resp = client.move(hand, target, speed=speed, timeout=timeout)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    return resp, dt_ms


def final_position(resp):
    """从 move() 的终态响应中取 devices.<device_id>.state_interfaces 的开度 [%]。"""
    dev = (resp.get("devices") or {}).get(resp.get("device_id")) or {}
    si = dev.get("state_interfaces") or {}
    return si.get("gripper/position")


def main():
    print(f"连接左夹爪 {LEFT_HOST} …")
    left = p.Gripper(host=LEFT_HOST)
    print(f"连接右夹爪 {RIGHT_HOST} …")
    right = p.Gripper(host=RIGHT_HOST)
    try:
        print("\n== 状态订阅 %.0f s ==" % SAMPLE_S)
        left_rate, left_state = subscribe_stats(left, 1, SAMPLE_S)
        right_rate, right_state = subscribe_stats(right, 2, SAMPLE_S)
        print(f"左: {left_rate:.1f} Hz  {describe(left_state)}")
        print(f"右: {right_rate:.1f} Hz  {describe(right_state)}")

        print("\n== 小范围开合（100 -> %.0f -> 100, 速度 %.0f%%）==" % (TEST_TARGET, TEST_SPEED))
        sides = (("左", left, 1, left_state), ("右", right, 2, right_state))
        for name, client, hand, state in sides:
            if not state:
                print(f"{name}夹爪无状态，跳过动作测试")
                continue
            start = (state.get("state_interfaces") or {}).get("gripper/position")
            if start is None or start < 99.0:
                print(f"{name}夹爪当前开度 {start}%，非全开，跳过动作测试（避免误夹）")
                continue
            try:
                resp, dt = small_move(client, hand, TEST_TARGET, TEST_SPEED)
                print(
                    f"{name} close -> {TEST_TARGET}%: status={resp.get('status')} "
                    f"终态={final_position(resp)}% 耗时={dt:.0f} ms"
                )
                resp2, dt2 = small_move(client, hand, start, TEST_SPEED)
                print(
                    f"{name} open  -> {start}%: status={resp2.get('status')} "
                    f"终态={final_position(resp2)}% 耗时={dt2:.0f} ms"
                )
            except Exception as exc:  # SDK 业务错误/超时：打印后继续测另一侧
                print(f"{name}夹爪动作失败: {exc!r}")
    finally:
        left.close()
        right.close()


if __name__ == "__main__":
    main()
