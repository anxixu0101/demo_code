#include "kalman_position.h"

#include <math.h>
#include <stddef.h>

#if KF_POSITION_DEBUG
#include <stdio.h>
#endif

/* Indoor-human defaults, all in metres and seconds. */
#define KF_DEFAULT_POSITION_PROCESS_NOISE 0.02f
#define KF_DEFAULT_VELOCITY_PROCESS_NOISE 0.80f
#define KF_DEFAULT_MEASUREMENT_NOISE 0.0225f /* sigma = 0.15 m */
#define KF_INITIAL_POSITION_VARIANCE 0.0400f /* sigma = 0.20 m */
#define KF_INITIAL_VELOCITY_VARIANCE 1.0000f /* sigma = 1.00 m/s */
#define KF_MIN_DT_S 0.001f
#define KF_MAX_DT_S 0.250f
#define KF_MIN_DETERMINANT 1.0e-9f
#define KF_BASE_OUTLIER_DISTANCE_M 0.45f
#define KF_MAX_REASONABLE_SPEED_MPS 3.0f
#define KF_RELOCK_OUTLIER_FRAMES 3U
#define KF_RELOCK_CLUSTER_RADIUS_M 0.35f
#define KF_REACQUIRE_RESET_DISTANCE_M 1.0f
#define KF_MAX_ABS_COORDINATE_M 20.0f
#define KF_MIN_VARIANCE 1.0e-7f

typedef struct {
  float state[4];
  float covariance[4][4];
  float position_process_noise;
  float velocity_process_noise;
  float measurement_noise;
  float lost_time_s;
  float outlier_candidate_x;
  float outlier_candidate_y;
  uint32_t missing_frames;
  uint32_t outlier_frames;
  bool initialized;
  bool output_valid;
  bool outlier_candidate_valid;
} KalmanPositionFilter;

static KalmanPositionFilter g_filter = {
    .position_process_noise = KF_DEFAULT_POSITION_PROCESS_NOISE,
    .velocity_process_noise = KF_DEFAULT_VELOCITY_PROCESS_NOISE,
    .measurement_noise = KF_DEFAULT_MEASUREMENT_NOISE,
};

static bool kf_finite(float value) {
  return isfinite(value) != 0;
}

static bool kf_valid_coordinate(float x, float y) {
  return kf_finite(x) && kf_finite(y) &&
         fabsf(x) <= KF_MAX_ABS_COORDINATE_M &&
         fabsf(y) <= KF_MAX_ABS_COORDINATE_M;
}

static float kf_clamp_dt(float dt) {
  if (!kf_finite(dt) || dt <= 0.0f) return KF_MIN_DT_S;
  if (dt < KF_MIN_DT_S) return KF_MIN_DT_S;
  if (dt > KF_MAX_DT_S) return KF_MAX_DT_S;
  return dt;
}

static void kf_set_initial_covariance(void) {
  uint32_t row;
  uint32_t column;

  for (row = 0U; row < 4U; row++) {
    for (column = 0U; column < 4U; column++) {
      g_filter.covariance[row][column] = 0.0f;
    }
  }
  g_filter.covariance[0][0] = KF_INITIAL_POSITION_VARIANCE;
  g_filter.covariance[1][1] = KF_INITIAL_POSITION_VARIANCE;
  g_filter.covariance[2][2] = KF_INITIAL_VELOCITY_VARIANCE;
  g_filter.covariance[3][3] = KF_INITIAL_VELOCITY_VARIANCE;
}

void KalmanPosition_Reset(float x, float y) {
  if (!kf_valid_coordinate(x, y)) {
    g_filter.initialized = false;
    g_filter.output_valid = false;
    return;
  }

  g_filter.state[0] = x;
  g_filter.state[1] = y;
  g_filter.state[2] = 0.0f;
  g_filter.state[3] = 0.0f;
  kf_set_initial_covariance();
  g_filter.lost_time_s = 0.0f;
  g_filter.missing_frames = 0U;
  g_filter.outlier_frames = 0U;
  g_filter.outlier_candidate_valid = false;
  g_filter.initialized = true;
  g_filter.output_valid = true;
}

void KalmanPosition_Init(float initial_x, float initial_y) {
  KalmanPosition_Reset(initial_x, initial_y);
}

void KalmanPosition_SetNoise(float position_process_noise,
                             float velocity_process_noise,
                             float measurement_noise) {
  if (kf_finite(position_process_noise) && position_process_noise > 0.0f) {
    g_filter.position_process_noise = position_process_noise;
  }
  if (kf_finite(velocity_process_noise) && velocity_process_noise > 0.0f) {
    g_filter.velocity_process_noise = velocity_process_noise;
  }
  if (kf_finite(measurement_noise) && measurement_noise > 0.0f) {
    g_filter.measurement_noise = measurement_noise;
  }
}

static void kf_predict(float dt) {
  float old[4][4];
  float dt_squared = dt * dt;
  uint32_t row;
  uint32_t column;

  g_filter.state[0] += dt * g_filter.state[2];
  g_filter.state[1] += dt * g_filter.state[3];

  for (row = 0U; row < 4U; row++) {
    for (column = 0U; column < 4U; column++) {
      old[row][column] = g_filter.covariance[row][column];
    }
  }

  /* P = F P F^T + Q for F=[I dt*I; 0 I]. */
  g_filter.covariance[0][0] =
      old[0][0] + dt * (old[0][2] + old[2][0]) + dt_squared * old[2][2];
  g_filter.covariance[0][1] =
      old[0][1] + dt * (old[0][3] + old[2][1]) + dt_squared * old[2][3];
  g_filter.covariance[0][2] = old[0][2] + dt * old[2][2];
  g_filter.covariance[0][3] = old[0][3] + dt * old[2][3];
  g_filter.covariance[1][0] =
      old[1][0] + dt * (old[1][2] + old[3][0]) + dt_squared * old[3][2];
  g_filter.covariance[1][1] =
      old[1][1] + dt * (old[1][3] + old[3][1]) + dt_squared * old[3][3];
  g_filter.covariance[1][2] = old[1][2] + dt * old[3][2];
  g_filter.covariance[1][3] = old[1][3] + dt * old[3][3];
  g_filter.covariance[2][0] = old[2][0] + dt * old[2][2];
  g_filter.covariance[2][1] = old[2][1] + dt * old[2][3];
  g_filter.covariance[2][2] = old[2][2];
  g_filter.covariance[2][3] = old[2][3];
  g_filter.covariance[3][0] = old[3][0] + dt * old[3][2];
  g_filter.covariance[3][1] = old[3][1] + dt * old[3][3];
  g_filter.covariance[3][2] = old[3][2];
  g_filter.covariance[3][3] = old[3][3];

  g_filter.covariance[0][0] +=
      g_filter.position_process_noise * dt_squared;
  g_filter.covariance[1][1] +=
      g_filter.position_process_noise * dt_squared;
  g_filter.covariance[2][2] += g_filter.velocity_process_noise * dt;
  g_filter.covariance[3][3] += g_filter.velocity_process_noise * dt;
}

static void kf_decay_velocity(float dt) {
  float decay_steps = dt / 0.1f;
  float factor = 1.0f - (1.0f - KF_VELOCITY_DECAY) * decay_steps;

  if (factor < 0.0f) factor = 0.0f;
  if (factor > 1.0f) factor = 1.0f;
  g_filter.state[2] *= factor;
  g_filter.state[3] *= factor;
}

static bool kf_measurement_is_outlier(float residual_x, float residual_y,
                                      float dt) {
  float residual_distance =
      sqrtf(residual_x * residual_x + residual_y * residual_y);
  float speed = sqrtf(g_filter.state[2] * g_filter.state[2] +
                      g_filter.state[3] * g_filter.state[3]);
  float threshold;

  if (speed > KF_MAX_REASONABLE_SPEED_MPS) {
    speed = KF_MAX_REASONABLE_SPEED_MPS;
  }
  threshold = KF_BASE_OUTLIER_DISTANCE_M +
              (KF_MAX_REASONABLE_SPEED_MPS + speed) * dt;
  return residual_distance > threshold;
}

static bool kf_track_outlier_cluster(float measured_x, float measured_y) {
  float dx;
  float dy;

  if (!g_filter.outlier_candidate_valid) {
    g_filter.outlier_candidate_x = measured_x;
    g_filter.outlier_candidate_y = measured_y;
    g_filter.outlier_frames = 1U;
    g_filter.outlier_candidate_valid = true;
    return false;
  }

  dx = measured_x - g_filter.outlier_candidate_x;
  dy = measured_y - g_filter.outlier_candidate_y;
  if (dx * dx + dy * dy >
      KF_RELOCK_CLUSTER_RADIUS_M * KF_RELOCK_CLUSTER_RADIUS_M) {
    g_filter.outlier_candidate_x = measured_x;
    g_filter.outlier_candidate_y = measured_y;
    g_filter.outlier_frames = 1U;
    return false;
  }

  g_filter.outlier_candidate_x =
      0.5f * (g_filter.outlier_candidate_x + measured_x);
  g_filter.outlier_candidate_y =
      0.5f * (g_filter.outlier_candidate_y + measured_y);
  g_filter.outlier_frames++;
  return g_filter.outlier_frames >= KF_RELOCK_OUTLIER_FRAMES;
}

static bool kf_correct(float measured_x, float measured_y, float *residual_x,
                       float *residual_y) {
  float old[4][4];
  float gain[4][2];
  float s00;
  float s01;
  float s10;
  float s11;
  float determinant;
  float inverse00;
  float inverse01;
  float inverse10;
  float inverse11;
  uint32_t row;
  uint32_t column;

  *residual_x = measured_x - g_filter.state[0];
  *residual_y = measured_y - g_filter.state[1];
  s00 = g_filter.covariance[0][0] + g_filter.measurement_noise;
  s01 = g_filter.covariance[0][1];
  s10 = g_filter.covariance[1][0];
  s11 = g_filter.covariance[1][1] + g_filter.measurement_noise;
  determinant = s00 * s11 - s01 * s10;
  if (!kf_finite(determinant) || fabsf(determinant) < KF_MIN_DETERMINANT) {
    return false;
  }

  inverse00 = s11 / determinant;
  inverse01 = -s01 / determinant;
  inverse10 = -s10 / determinant;
  inverse11 = s00 / determinant;
  for (row = 0U; row < 4U; row++) {
    gain[row][0] = g_filter.covariance[row][0] * inverse00 +
                   g_filter.covariance[row][1] * inverse10;
    gain[row][1] = g_filter.covariance[row][0] * inverse01 +
                   g_filter.covariance[row][1] * inverse11;
  }

  for (row = 0U; row < 4U; row++) {
    g_filter.state[row] +=
        gain[row][0] * *residual_x + gain[row][1] * *residual_y;
  }

  for (row = 0U; row < 4U; row++) {
    for (column = 0U; column < 4U; column++) {
      old[row][column] = g_filter.covariance[row][column];
    }
  }
  for (row = 0U; row < 4U; row++) {
    for (column = 0U; column < 4U; column++) {
      g_filter.covariance[row][column] =
          old[row][column] - gain[row][0] * old[0][column] -
          gain[row][1] * old[1][column];
    }
  }

  /* Limit round-off drift: P should stay symmetric with positive diagonal. */
  for (row = 0U; row < 4U; row++) {
    if (!kf_finite(g_filter.covariance[row][row]) ||
        g_filter.covariance[row][row] < KF_MIN_VARIANCE) {
      g_filter.covariance[row][row] = KF_MIN_VARIANCE;
    }
    for (column = row + 1U; column < 4U; column++) {
      float symmetric = 0.5f * (g_filter.covariance[row][column] +
                                g_filter.covariance[column][row]);
      g_filter.covariance[row][column] = symmetric;
      g_filter.covariance[column][row] = symmetric;
    }
  }
  return true;
}

KalmanPositionOutput KalmanPosition_Update(float measured_x, float measured_y,
                                           float dt,
                                           bool measurement_valid) {
  KalmanPositionOutput output = {0.0f, 0.0f, 0.0f, 0.0f, false};
  float residual_x = 0.0f;
  float residual_y = 0.0f;
  float residual_distance;
  float elapsed_dt;
  bool accepted = false;

  elapsed_dt = (!kf_finite(dt) || dt <= 0.0f) ? KF_MIN_DT_S : dt;
  dt = kf_clamp_dt(dt);
  measurement_valid =
      measurement_valid && kf_valid_coordinate(measured_x, measured_y);

  if (!g_filter.initialized) {
    if (!measurement_valid) return output;
    KalmanPosition_Init(measured_x, measured_y);
    accepted = true;
  } else {
    kf_predict(dt);

    if (measurement_valid) {
      residual_x = measured_x - g_filter.state[0];
      residual_y = measured_y - g_filter.state[1];
      residual_distance =
          sqrtf(residual_x * residual_x + residual_y * residual_y);

      if (g_filter.lost_time_s * 1000.0f >= (float)KF_INVALID_TIME_MS &&
          residual_distance > KF_REACQUIRE_RESET_DISTANCE_M) {
        KalmanPosition_Reset(measured_x, measured_y);
        accepted = true;
      } else if (kf_measurement_is_outlier(residual_x, residual_y, dt)) {
        if (kf_track_outlier_cluster(measured_x, measured_y)) {
          KalmanPosition_Reset(g_filter.outlier_candidate_x,
                               g_filter.outlier_candidate_y);
          accepted = true;
        }
      } else {
        accepted = kf_correct(measured_x, measured_y, &residual_x, &residual_y);
        if (accepted) {
          g_filter.outlier_frames = 0U;
          g_filter.outlier_candidate_valid = false;
        }
      }

      if (accepted) {
        g_filter.lost_time_s = 0.0f;
        g_filter.missing_frames = 0U;
        g_filter.output_valid = true;
      }
    } else {
      g_filter.lost_time_s += elapsed_dt;
      g_filter.missing_frames++;
      if (g_filter.lost_time_s * 1000.0f >
          (float)KF_MAX_PREDICT_TIME_MS) {
        kf_decay_velocity(dt);
      }
      if (g_filter.lost_time_s * 1000.0f > (float)KF_INVALID_TIME_MS) {
        g_filter.output_valid = false;
      }
    }
  }

  output.x = g_filter.state[0];
  output.y = g_filter.state[1];
  output.vx = g_filter.state[2];
  output.vy = g_filter.state[3];
  output.valid = g_filter.output_valid;

#if KF_POSITION_DEBUG
  printf("[KF] raw=(%.3f,%.3f) filtered=(%.3f,%.3f) v=(%.3f,%.3f) "
         "innovation=(%.3f,%.3f) accepted=%u missing=%lu outliers=%lu\r\n",
         measured_x, measured_y, output.x, output.y, output.vx, output.vy,
         residual_x, residual_y, accepted ? 1U : 0U,
         (unsigned long)g_filter.missing_frames,
         (unsigned long)g_filter.outlier_frames);
#else
  (void)accepted;
  (void)residual_x;
  (void)residual_y;
#endif
  return output;
}
