#ifndef SENSOR_KALMAN_POSITION_H_
#define SENSOR_KALMAN_POSITION_H_

#include <stdbool.h>
#include <stdint.h>

/* All position-related parameters use metres; time passed to Update uses
 * seconds and velocity uses metres/second. */
#ifndef KF_POSITION_DEBUG
#define KF_POSITION_DEBUG 0
#endif

#define KF_MAX_PREDICT_TIME_MS 400U
#define KF_INVALID_TIME_MS 1600U
#define KF_VELOCITY_DECAY 0.85f

typedef struct {
  float x;
  float y;
  float vx;
  float vy;
  bool valid;
} KalmanPositionOutput;

void KalmanPosition_Init(float initial_x, float initial_y);

KalmanPositionOutput KalmanPosition_Update(float measured_x,
                                           float measured_y,
                                           float dt,
                                           bool measurement_valid);

void KalmanPosition_Reset(float x, float y);

/* Arguments are variances/noise intensities in the metre/second unit system:
 * position_process_noise: position variance growth intensity (m^2/s^2)
 * velocity_process_noise: velocity variance growth intensity ((m/s)^2/s)
 * measurement_noise: radar position measurement variance (m^2) */
void KalmanPosition_SetNoise(float position_process_noise,
                             float velocity_process_noise,
                             float measurement_noise);

#endif /* SENSOR_KALMAN_POSITION_H_ */
