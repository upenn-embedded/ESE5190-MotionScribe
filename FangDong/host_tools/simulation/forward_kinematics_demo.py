"""Purpose: Demonstrate forward kinematics for an ideal two-link arm on the host.
Core Logic: Evaluate one sample pose using assumed link lengths in centimeters.
Hardware Interface: None; this standalone example has no MCU or servo output.
Run/Verify: Run this Python file to print the sample end-effector position.
"""

import math

# 连杆长度（厘米）
L1 = 10.0
L2 = 10.0

def forward_kinematics(theta1_deg, theta2_deg):

    # 将角度转换为弧度
    theta1 = math.radians(theta1_deg)
    theta2 = math.radians(theta2_deg)

    # 计算末端执行器坐标
    x = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
    y = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)

    return x, y


# 简单验证
x, y = forward_kinematics(0, 90)

print(f"End-effector position: ({x:.2f}, {y:.2f}) cm")