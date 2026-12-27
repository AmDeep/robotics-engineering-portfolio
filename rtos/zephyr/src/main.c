/*
 * Zephyr integration example. Replace read_board_sample() with a sensor
 * adapter for the selected devicetree board.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

struct telemetry_sample {
  int32_t temperature_millidegrees;
  int32_t encoder_ticks;
};

K_MSGQ_DEFINE(sample_queue, sizeof(struct telemetry_sample), 16, 4);
K_MUTEX_DEFINE(monitor_mutex);
K_THREAD_STACK_DEFINE(sensor_stack, 1024);
K_THREAD_STACK_DEFINE(monitor_stack, 1024);
static struct k_thread sensor_thread;
static struct k_thread monitor_thread;
static atomic_t dropped_samples;

static int read_board_sample(struct telemetry_sample *sample) {
  ARG_UNUSED(sample);
  return -ENOTSUP;
}

static void sensor_task(void *a, void *b, void *c) {
  ARG_UNUSED(a);
  ARG_UNUSED(b);
  ARG_UNUSED(c);
  while (true) {
    struct telemetry_sample sample;
    if (read_board_sample(&sample) == 0 &&
        k_msgq_put(&sample_queue, &sample, K_NO_WAIT) != 0) {
      atomic_inc(&dropped_samples);
    }
    k_sleep(K_MSEC(10));
  }
}

static void monitor_task(void *a, void *b, void *c) {
  ARG_UNUSED(a);
  ARG_UNUSED(b);
  ARG_UNUSED(c);
  while (true) {
    struct telemetry_sample sample;
    if (k_msgq_get(&sample_queue, &sample, K_FOREVER) == 0) {
      if (k_mutex_lock(&monitor_mutex, K_MSEC(20)) == 0) {
        /* Add bounded processing here; do not block while holding the mutex. */
        ARG_UNUSED(sample);
        k_mutex_unlock(&monitor_mutex);
      }
    }
  }
}

int main(void) {
  k_thread_create(&sensor_thread, sensor_stack, K_THREAD_STACK_SIZEOF(sensor_stack),
                  sensor_task, NULL, NULL, NULL, 3, 0, K_NO_WAIT);
  k_thread_create(&monitor_thread, monitor_stack,
                  K_THREAD_STACK_SIZEOF(monitor_stack), monitor_task, NULL, NULL,
                  NULL, 2, 0, K_NO_WAIT);
  return 0;
}
