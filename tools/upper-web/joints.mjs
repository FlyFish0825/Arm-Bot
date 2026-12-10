// 定义 ABCP 线序和整机 URDF 关节名称的映射。索引 0～6 为左臂，7～13 为右臂。
export const JOINT_NAMES = Object.freeze([
    'left_arm_joint1', 'left_arm_joint2', 'left_arm_joint3', 'left_arm_joint4',
    'left_arm_joint5', 'left_arm_joint6', 'left_arm_joint7',
    'right_arm_joint1', 'right_arm_joint2', 'right_arm_joint3', 'right_arm_joint4',
    'right_arm_joint5', 'right_arm_joint6', 'right_arm_joint7',
]);

// 板端 ABCP 电机坐标与本机 URDF/MuJoCo 坐标的方向系数。零位一致，只有左臂 J2、J4、J6 的方向相反。
// 下标与 JOINT_NAMES 对应。位置 [rad]、速度 [rad/s] 都乘该系数，回写到板端时使用同一逆变换。
export const MOTOR_JOINT_DIRECTION = Object.freeze([
    1, -1, 1, -1, 1, -1, 1,
    1, 1, 1, 1, 1, 1, 1,
]);

// 角度换算系数。ABCP 与 URDF 用 [rad]，旧驱动和界面显示用 [°]。
export const DEG_TO_RAD = Math.PI / 180;
