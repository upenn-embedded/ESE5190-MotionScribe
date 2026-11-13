import math

# Robot dimensions (cm)
L1 = 10.0
L2 = 10.0

def forward_kinematics(theta1_deg, theta2_deg):

    # Convert degrees to radians
    theta1 = math.radians(theta1_deg)
    theta2 = math.radians(theta2_deg)

    # Calculate end-effector position
    x = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
    y = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)

    return x, y


# Test
x, y = forward_kinematics(0, 90)

print(f"End-effector position: ({x:.2f}, {y:.2f}) cm")