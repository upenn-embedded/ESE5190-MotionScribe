#ifndef MOTIONSCRIBE_V4_CALIBRATION_CONFIG_H
#define MOTIONSCRIBE_V4_CALIBRATION_CONFIG_H

/* 实体标定只修改本文件。角度定义详见 v4_kinematics.h。
 * 各数组顺序均为 S1、S2、S3、S4。参考角为与参考 PWM 配对的关节角，允许为 0。
 * PWM、斜率、限位和有效弹簧行程中的 0 表示待测，核实后才可启用 PWM。 */
#define V4_MECHANICAL_PWM_CONFIRMED 0
/* 1450 us zero is recorded; confirm Roll slope and safe travel before PWM. */
#define V4_COMPAT_ROLL_PWM_CONFIRMED 0
#define V4_WRIST_ZERO_US 1450U
#define V4_COMPAT_ROLL_SLOPE_US_PER_RAD (-V4_NOMINAL_ROLL_SLOPE)
#define V4_COMPAT_ROLL_LOW_US 1317U
#define V4_COMPAT_ROLL_HIGH_US 1583U
#define V4_HALF_PI 1.5707963267948966f
#define V4_RAD(deg) ((deg) * 0.017453292519943295f)

#define V4_BASE_TOP_MM 10.0f
#define V4_BASE_TO_S1_MM 38.0f
#define V4_S1_TO_S2_MM 40.0f
#define V4_UPPER_ARM_MM 65.0f
#define V4_FOREARM_MM 60.0f
#define V4_WRIST_TO_CLAMP_MM 58.0f
#define V4_PEN_LENGTH_MM 73.0f
#define V4_SHOULDER_HEIGHT_MM (V4_BASE_TOP_MM + V4_BASE_TO_S1_MM + V4_S1_TO_S2_MM)
#define V4_SHOULDER_FORWARD_MM 0.0f
#define V4_SHOULDER_SIDE_MM 0.0f
/* Historical commanded posture expressed in the mechanical model. */
#define V4_MECHANICAL_HOME_RAD {0.0f, V4_RAD(17.119594f), V4_RAD(60.551185f), 0.0f}
/* Exact Home-only command allowed with nominal calibration. */
#define V4_NOMINAL_HOME_US {1472U, 1486U, 1164U, V4_WRIST_ZERO_US}
#define V4_MEASURED_HOME_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_REF_ANGLE_RAD {0.0f, 0.0f, 0.0f, 0.0f}
#define V4_MEASURED_REF_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_SLOPE_US_PER_RAD {0.0f, 0.0f, 0.0f, 0.0f}
/* User-confirmed installed travel: S1 about -20.5 to +17.3 deg, S2 0 to 80 deg,
 * S3 about 25 to 63 deg and S4 about -12 to +12 deg.
 * These PWM bounds are computed using the nominal map. Zero means unavailable. */
#define V4_NOMINAL_SAFE_LOW_US {1294U, 1309U, 1137U, 1317U}
#define V4_NOMINAL_SAFE_HIGH_US {1683U, 2134U, 1533U, 1583U}
#define V4_MEASURED_SAFE_LOW_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_SAFE_HIGH_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_WORK_LOW_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_WORK_HIGH_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_TRANSIT_LOW_US {0U, 0U, 0U, 0U}
#define V4_MEASURED_TRANSIT_HIGH_US {0U, 0U, 0U, 0U}
#define V4_HOME_FIT_TOLERANCE_US 2
#define V4_UPPER_RADIUS_MM NAN
#define V4_FOREARM_RADIUS_MM NAN
#define V4_HOLDER_RADIUS_MM NAN
#define V4_RIGID_EXTENSION_MM NAN

#define V4_PAPER_Z_MM 75.0f
#define V4_PEN_PRELOAD_MM 0.0f
/* Zero standoff places the uncompressed pen tip at the paper plane. */
#define V4_DRAW_STANDOFF_MM 0.0f
#define V4_PEN_LIFT_MM 5.0f
#define V4_TRANSIT_CLEARANCE_MM 10.0f
#define V4_SPRING_STROKE_MM NAN

/* Only host regression builds override this nominal contact tilt. */
#ifndef MOTIONSCRIBE_CONTACT_TILT_DEG
#define MOTIONSCRIBE_CONTACT_TILT_DEG 25.0f
#endif
#define V4_WRITING_CENTER_X_MM 156.0f
#define V4_WRITING_MM_PER_PIXEL 0.124959f
#define V4_LIFT_TILT_DEG 30.0f
#define V4_TRANSIT_TILT_DEG 35.0f
#define V4_WRIST_ROLL_CAP_DEG 12.0f
#define V4_ROLL_SEARCH_STEP_DEG 3.0f

/* 老版固定腕兼容基线。签名斜率以下方机械角定义为准。
 * S4 使用上方独立的机械零位。试算斜率只用于 PWM-off。 */
#define V4_LEGACY_SHOULDER_MM 96.0f
#define V4_LEGACY_ALTERNATE_FORWARD_MM 100.0f
#define V4_LEGACY_REF_TIP {150.0f, 0.0f, 110.0f}
#define V4_LEGACY_REF_US {1472U, 1492U, 1162U}
#define V4_LEGACY_START_TIP {150.0f, 0.0f, 112.0f}
#define V4_LEGACY_DRAW_Z_MM 112.0f
#define V4_LEGACY_CLEARANCE_MM 3.0f
#define V4_LEGACY_SLOPE (1856.0f / 3.14159265358979323846f)
#define V4_LEGACY_SIGNED_SLOPE {-V4_LEGACY_SLOPE, V4_LEGACY_SLOPE, -V4_LEGACY_SLOPE}
#define V4_NOMINAL_ROLL_SLOPE (11.111f / V4_RAD(1.0f))
#define V4_LEGACY_WORK {{1345, 1425, 1101}, {1600, 1552, 1225}}
/* Compatibility demo workspace. S4 direction and range are assembly-confirmed;
 * slope magnitude remains nominal. */
#define V4_COMPAT_ROLL_WORK {{1295, 1409, 1088}, {1649, 1572, 1269}}
#define V4_LEGACY_OUTER {{1265, 1375, 990}, {1680, 1585, 1315}}

#endif
