#ifndef LG_MAGIC_AIRMOUSE_H
#define LG_MAGIC_AIRMOUSE_H

#include <linux/types.h>

#define LGMAGIC_FP_SHIFT	16
#define LGMAGIC_FP_ONE		(1LL << LGMAGIC_FP_SHIFT)

/* Fixed size of the F9 17 sensor calibration table. */
#define LGMAGIC_SCD_SIZE	260

/* Accepted report period: 1..100 ms.  Both calibration sources provide it. */
#define LGMAGIC_DT_MIN_Q16	65
#define LGMAGIC_DT_MAX_Q16	6554

#define LGMAGIC_EARTH_G_Q16	642689	/* 9.80665 m/s^2 */
#define LGMAGIC_ACCEL_GATE_Q16	(3 * LGMAGIC_EARTH_G_Q16 / 20)	/* 0.15 g */

/* On-disk calibration blob, little-endian Q16.16.  Keep in sync with
 * scripts/convert_calib.py.  Only version 2 is read by the kernel; the
 * converter upgrades v1 and legacy data.
 */
#define LGMAGIC_CALIB_MAGIC_V2	0x3343474c	/* "LGC3" */
#define LGMAGIC_CALIB_VERSION_V2	2

struct lgmagic_calib_blob_v2
{
	__le32 magic;
	__le16 version;
	__le16 size;
	__le32 gyro_bias[3];
	__le32 gyro_matrix[9];
	__le32 accel_bias[3];
	__le32 accel_matrix[9];
	__le32 sample_dt;
};

/* Parsed calibration: gyro in rad/s per count, accel in m/s^2 per count. */
struct lgmagic_calib_data
{
	u8 accel_valid;
	s64 gyro_bias[3];
	s64 gyro_matrix[3][3];
	s64 accel_bias[3];
	s64 accel_matrix[3][3];
	s64 sample_dt;		/* seconds per report */
};

int lgmagic_parse_calib_blob(const u8 *blob, size_t size,
			     struct lgmagic_calib_data *out);

s64 lgmagic_degps_to_radps(s64 degps);

s64 lgmagic_radps_to_degps(s64 radps);

/*
 * Parse the SCD gyro matrix (rad/s per count), the accelerometer rotation,
 * the per-axis accelerometer scale in counts per g and the sample period.
 * The accelerometer scale is zero when the SCD tail is not recognized.
 */
int lgmagic_parse_scd(const u8 *scd, size_t size,
			       s64 gyro_matrix[3][3],
			       s64 accel_remap[3][3],
			       s64 accel_counts_per_g[3],
			       s64 *sample_dt);

/*
 * Build the accelerometer transform in m/s^2 per count from the SCD rotation
 * and per-axis counts-per-g values.
 */
void lgmagic_build_accel_transform(s64 out[3][3],
				   const s64 remap[3][3],
				   const s64 counts_per_g[3]);

/*
 * Air mouse state, all Q16.16.
 *
 * The gravity path builds an instantaneous basis from the accelerometer up
 * vector and the fixed pointing axis.  It has no stored screen-forward or
 * initial yaw.  Before gravity is available the fallback axes still allow
 * cursor motion as soon as the shake enters pointer mode.
 *
 * gyro_matrix always carries the gyro scale.  accel_matrix carries the
 * accelerometer scale when one is known; otherwise it is a pure rotation and
 * only the normalized direction is used.
 */
struct lg_magic_airmouse_state
{
	s64 gyro_bias[3];	/* counts */
	s64 gyro_matrix[3][3];	/* rad/s per count, includes remap */
	s64 accel_matrix[3][3];	/* m/s^2 per count, or rotation without scale */
	s64 accel_bias[3];	/* raw-axis counts */
	s64 sensitivity_x;	/* pixels per radian */
	s64 sensitivity_y;	/* pixels per radian */
	s64 dt;			/* seconds per report */
	s64 gravity[3];		/* unit vector, accelerometer up */
	s64 gravity_gain;	/* accelerometer correction, per second */
	s64 gravity_gain_fast;	/* correction until the estimate is settled */
	s64 accel_gate;		/* accepted deviation from 1 g, Q16.16 m/s^2 */
	s64 pointing[3];	/* unit vector, pointing axis */
	s64 fallback_right[3];	/* device direction of raw +z, pre-gravity X */
	s64 fallback_vertical[3];/* device direction of raw +x, pre-gravity Y */
	s64 deadzone;		/* rad/s */
	s64 threshold;		/* rad/s, shake-to-enable */
	s64 bias_beta;		/* Q16.16 auto-bias update weight */
	s64 zero_rate;		/* rad/s, still threshold */
	u8 auto_bias;
	u8 gravity_valid;
	u8 gravity_settled;
	u8 accel_matrix_valid;
};

void lgmagic_airmouse_init(struct lg_magic_airmouse_state *state);
void lgmagic_airmouse_set_gyro_frame(struct lg_magic_airmouse_state *state,
				const s64 matrix[3][3]);
/* Install a blob gyro matrix and derive the raw-axis fallback in its frame. */
void lgmagic_airmouse_set_blob_frame(struct lg_magic_airmouse_state *state,
				    const s64 gyro_matrix[3][3]);
int lgmagic_calc_mouse_gravity(struct lg_magic_airmouse_state *state,
			       const s16 *gyro, const s16 *accel,
			       s16 *mouse);

#endif
