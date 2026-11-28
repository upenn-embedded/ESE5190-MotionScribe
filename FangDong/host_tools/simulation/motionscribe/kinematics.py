"""Purpose: Provide a planar two-link kinematics prototype for host-side simulation.
Core Logic: Convert between joint angles and end-effector coordinates using ideal link lengths.
Hardware Interface: None; the dimensions are assumptions and are not calibrated for the robot.
Run/Verify: Imported by test_motion.py for PC-only numerical and trajectory checks.
"""
import math

# 假设的平面两连杆机械臂（单位：mm），不是 Adeept 的真实参数
L1 = 100.0
L2 = 100.0


def forward_kinematics(theta1_deg, theta2_deg):
    """FK：关节角度（度） → 笔尖坐标（mm）。"""
    t1 = math.radians(theta1_deg)  # Python 三角函数使用弧度
    t2 = math.radians(theta2_deg)

    # 第二根连杆的全局方向 = 第一关节角度 + 第二关节相对角度
    x = L1 * math.cos(t1) + L2 * math.cos(t1 + t2)
    y = L1 * math.sin(t1) + L2 * math.sin(t1 + t2)
    return x, y


def inverse_kinematics(x, y):
    """IK：笔尖目标坐标（mm） → 一组关节角度（度）。"""
    # 根据余弦定理求第二关节角度的 cos 值
    c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2)

    # cos 不可能超出 [-1, 1]；超出表示几何上不可达
    if c2 < -1.0 - 1e-9 or c2 > 1.0 + 1e-9:
        raise ValueError(f"目标点 ({x}, {y}) mm 不可达")

    # 处理浮点误差；选取 theta2 >= 0 的一支 IK 解
    c2 = max(-1.0, min(1.0, c2))
    t2 = math.acos(c2)
    t1 = math.atan2(y, x) - math.atan2(
        L2 * math.sin(t2), L1 + L2 * math.cos(t2)
    )
    return math.degrees(t1), math.degrees(t2)
