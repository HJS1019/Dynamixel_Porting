/**
 * Palletrone manual maximum climb height
 *
 * Position: upper boundary above arm height, latched on Position entry.
 * Legacy manual/Altitude: maximum integrated RC height offset.
 * Does not limit AUTO or legacy ROS position offsets.
 *
 * @unit m
 * @min 0
 * @max 100
 * @decimal 2
 * @group Palletrone
 */
PARAM_DEFINE_FLOAT(PAL_RC_HGT, 1.5f);

/**
 * Palletrone manual vertical stick speed
 *
 * Maximum RC ascent/descent speed in Position and legacy manual/Altitude.
 * Also limited by MPC_Z_VEL_MAX_UP/DN and the Position takeoff ramp.
 * Does not change AUTO or legacy ROS velocity commands.
 *
 * @unit m/s
 * @min 0.01
 * @max 10
 * @decimal 2
 * @group Palletrone
 */
PARAM_DEFINE_FLOAT(PAL_RC_VZ, 0.2f);

/**
 * Palletrone manual Position stop detection speed
 *
 * XY and Z independently enter position hold after measured speed stays
 * below this value for 0.3 s with zero reference velocity.
 *
 * @unit m/s
 * @min 0.01
 * @max 0.5
 * @decimal 2
 * @group Palletrone
 */
PARAM_DEFINE_FLOAT(PAL_RC_STOP, 0.05f);

/**
 * Palletrone manual stick center deadzone
 *
 * Normalized manual XYZ deadzone in Position, and Z in legacy manual/Altitude.
 * The larger of this and MPC_HOLD_DZ is used, including Position takeoff intent.
 * Remaining stick travel is rescaled to full range; XY also uses MPC_XY_MAN_EXPO.
 * Does not change yaw, RC calibration, AUTO or Offboard commands.
 *
 * @min 0
 * @max 0.5
 * @decimal 2
 * @group Palletrone
 */
PARAM_DEFINE_FLOAT(PAL_RC_DZ, 0.2f);

/**
 * Palletrone manual Position horizontal speed limit
 *
 * Full-stick XY vector speed in Position, also bounded by MPC_VEL_MANUAL
 * and MPC_XY_VEL_MAX. Smaller backward/sideways limits remain effective.
 * Limits reference and final feedback velocity; acceleration limits still apply.
 * Does not change AUTO, Offboard or legacy attitude stick commands.
 *
 * @unit m/s
 * @min 0.1
 * @max 10
 * @decimal 2
 * @group Palletrone
 */
PARAM_DEFINE_FLOAT(PAL_RC_VXY, 2.0f);
