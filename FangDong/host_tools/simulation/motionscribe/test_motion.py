"""Purpose: Test planar two-link IK/FK consistency and rejection of unreachable points.
Core Logic: Generate square-path joint commands and save numerical/plot evidence.
Hardware Interface: None; this test is host-only and does not drive physical servos.
Run/Verify: Run with Python from this folder; outputs are written to results/.
"""
import csv
import math
from pathlib import Path

from kinematics import forward_kinematics, inverse_kinematics

# 纸张坐标系中的正方形顶点（单位 mm）；最后一点回到起点
PAPER_POINTS = [(50, 60), (90, 60), (60, 80), (50, 80), (50, 60)]

# 假设纸张原点相对机器人底座偏移（mm），且纸张没有旋转
OFFSET_X = 0.0
OFFSET_Y = 0.0

# 演示用的命令间隔；不是经过真实舵机验证的安全速度
COMMAND_INTERVAL_MS = 200
ERROR_TOLERANCE_MM = 1e-6
OUTPUT_DIR = Path(__file__).resolve().parent / "results"


def main():
    OUTPUT_DIR.mkdir(exist_ok=True)
    commands = []
    target_path, checked_path = [], []

    print("=== MotionScribe: 正方形路径软件测试 ===")

    for index, (paper_x, paper_y) in enumerate(PAPER_POINTS):
        # ① 纸张坐标 → 机器人底座坐标（此处只做平移）
        robot_x = OFFSET_X + paper_x
        robot_y = OFFSET_Y + paper_y

        # ② IK：目标坐标 → 关节角度
        joint1, joint2 = inverse_kinematics(robot_x, robot_y)

        # ③ FK：把关节角度转换回坐标，检查 IK 计算是否自洽
        check_x, check_y = forward_kinematics(joint1, joint2)
        error_mm = math.hypot(check_x - robot_x, check_y - robot_y)
        if error_mm >= ERROR_TOLERANCE_MM:
            raise AssertionError(f"点 {index} 的 FK/IK 验证失败：误差 {error_mm} mm")

        # ④ 记录供运动队列后续使用的数据；当前不会驱动真实舵机
        command = {
            "time_ms": index * COMMAND_INTERVAL_MS,
            "x_mm": robot_x,
            "y_mm": robot_y,
            "joint1_deg": joint1,
            "joint2_deg": joint2,
            "fk_error_mm": error_mm,
        }
        commands.append(command)
        target_path.append((robot_x, robot_y))
        checked_path.append((check_x, check_y))

        print(f"P{index}: ({robot_x:.1f}, {robot_y:.1f}) mm"
              f" → ({joint1:.2f}°, {joint2:.2f}°)"
              f" → FK误差 {error_mm:.2e} mm [PASS]")

    # ⑤ 负面测试：超出总臂长的点必须报错
    try:
        inverse_kinematics(300, 0)
    except ValueError:
        print("不可达点 (300, 0) mm：正确拒绝 [PASS]")
    else:
        raise AssertionError("不可达点没有被拒绝 [FAIL]")

    # ⑥ 将关节命令保存为 CSV，作为迭代评审的测试证据
    csv_path = OUTPUT_DIR / "joint_commands.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=commands[0].keys())
        writer.writeheader()
        writer.writerows(commands)
    print(f"命令已保存：{csv_path}")

    # ⑦ 可选：画图对比目标路径和 FK 还原路径
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("未安装 matplotlib：跳过画图。可运行 py -m pip install matplotlib")
    else:
        tx, ty = zip(*target_path)
        fx, fy = zip(*checked_path)
        plt.figure(figsize=(6, 5))
        plt.plot(tx, ty, "o-", label="Target path")
        plt.plot(fx, fy, "x--", label="FK reconstructed")
        plt.axis("equal")
        plt.grid(True)
        plt.xlabel("X (mm)")
        plt.ylabel("Y (mm)")
        plt.title("MotionScribe: FK-IK Consistency Test")
        plt.legend()
        plt.tight_layout()
        plot_path = OUTPUT_DIR / "square_test.png"
        plt.savefig(plot_path, dpi=160)
        plt.close()
        print(f"轨迹图已保存：{plot_path}")

    print("全部软件测试通过 [PASS]")


if __name__ == "__main__":
    main()
