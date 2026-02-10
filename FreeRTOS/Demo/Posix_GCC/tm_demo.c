#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define ANSI_RESET "\033[0m"
#define ANSI_PINK "\033[38;5;213m"
#define ANSI_RED "\033[31m"
#define ANSI_GREEN "\033[32m"
#define ANSI_BLUE "\033[34m"

typedef enum {
    CH_OBC_TEMP = 0,
    CH_BAT_VOLT = 1,
    CH_MAG_RATE = 2,
    CH_COUNT
} ChannelId;

// Helper struct for the Sensor task to know when to sample
typedef struct {
    TickType_t timestamp;
    float value;
} Sample;

typedef struct {
    TickType_t t;
    float v;
} TMPoint;

typedef struct {
    const char *name;
    const char *base_color;

    float upper_lim;
    float lower_lim;

    float rate_threshold;  // value/s
    uint32_t rate_window;  // samples

    TMPoint history[8];
    uint32_t hist_len;

    // last value the sampler used (optional, for startup / missing mailbox
    // case)
    bool have_last;
    Sample last_used;
} TMChannelCfg;

// 1-slot mailbox per channel (latest sample only)
static QueueHandle_t qMailbox[CH_COUNT] = {0};
static TMChannelCfg gCh[CH_COUNT];

// ---------------- random noise helpers ----------------

// returns a random number between 0 and 1,
static float rand_uniform_0_1(void) {
    return (float)rand() / (float)RAND_MAX;
}

// Generate a random uniform number between range of a and b
static float rand_uniform(float a, float b) {
    return a + (b - a) * rand_uniform_0_1();
}

// Generated signed noise to add to a sensors base value, both + and -
static float noise_delta(float range, float noise_pct) {
    float mag = fabsf(range) * rand_uniform(0.0f, noise_pct);
    float sign = (rand() & 1) ? 1.0f : -1.0f;
    return sign * mag;
}

// ---------------- history + ROC  ----------------

// sliding window, drop oldest from the front,
// append newest at the back
static void history_push(TMChannelCfg *cfg, TickType_t t, float v) {
    uint32_t cap = cfg->rate_window + 1U;
    if (cap > (uint32_t)(sizeof(cfg->history) / sizeof(cfg->history[0])))
        cap = (uint32_t)(sizeof(cfg->history) / sizeof(cfg->history[0]));

    if (cfg->hist_len < cap) {
        cfg->history[cfg->hist_len++] = (TMPoint){.t = t, .v = v};
    } else {
        for (uint32_t i = 1; i < cap; i++)
            cfg->history[i - 1] = cfg->history[i];
        cfg->history[cap - 1] = (TMPoint){.t = t, .v = v};
    }
}
// find roc over the window and flag a fault if
// it exceeds the threshold. Uses the oldest sample in the window vs the newest

static bool check_rate_fault(TMChannelCfg *cfg,
                             TickType_t now,
                             float newest_v,
                             float *roc_out) {
    // Need at least (rate_window + 1) points to compute a slope across the
    // window.
    const uint32_t required_points = cfg->rate_window + 1U;
    if (cfg->hist_len < required_points) {
        if (roc_out)
            *roc_out = NAN;
        return false;
    }

    // oldest point in  window
    const TMPoint oldest = cfg->history[0];

    // time diff in secs
    const TickType_t dt_ticks = now - oldest.t;
    if (dt_ticks == 0) {
        if (roc_out)
            *roc_out = NAN;
        return false;
    }

    // ticks -> seconds
    const float dt_s = (float)dt_ticks / (float)configTICK_RATE_HZ;

    // roc in "value per second"
    const float roc = fabsf((newest_v - oldest.v) / dt_s);

    if (roc_out)
        *roc_out = roc;
    // true if roc is higher than threshold of passed in sensor
    return (roc > cfg->rate_threshold);
}

// ---------------- sensor tasks  ----------------
// Sensor config store
typedef struct {
    ChannelId ch;
    TickType_t period_ticks;

    float lower_lim;
    float upper_lim;
    float noise_pct;
    float base_value;
} SensorCfg;

/* Sensor tasks run at their own rates*/
static void SensorTask(void *arg) {
    // Apply the passed in arguments as the config
    const SensorCfg *cfg = (const SensorCfg *)arg;
    TickType_t last_wake = xTaskGetTickCount();

    float range = cfg->upper_lim - cfg->lower_lim;

    for (;;) {
        // Sleep until next wake point to preserve CPU cycles
        vTaskDelayUntil(&last_wake, cfg->period_ticks);

        Sample s;
        s.timestamp = xTaskGetTickCount();
        s.value = cfg->base_value + noise_delta(range, cfg->noise_pct);

        // Mailbox write its values to a queue for the sensor
        (void)xQueueOverwrite(qMailbox[cfg->ch], &s);
    }
}

// sampler task (fixed sampling rate per sensor)

typedef struct {
    TickType_t period_ticks;  // sampler frequency
} SamplerCfg;

static void SamplerTask(void *arg) {
    const SamplerCfg *scfg = (const SamplerCfg *)arg;

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t start = last_wake;

    for (;;) {
        vTaskDelayUntil(&last_wake, scfg->period_ticks);

        // Sample every channel created
        for (int ch = 0; ch < (int)CH_COUNT; ch++) {
            Sample s;
            bool have = (xQueuePeek(qMailbox[ch], &s, 0) == pdPASS);
            if (!have)
                continue;

            TMChannelCfg *cfg = &gCh[ch];

            // Skip if sensor has not produced a newer timestamp since last time
            if (cfg->have_last && (s.timestamp == cfg->last_used.timestamp)) {
                continue;
            }

            cfg->have_last = true;
            cfg->last_used = s;

            history_push(cfg, s.timestamp, s.value);

            bool fault_range =
                (s.value > cfg->upper_lim) || (s.value < cfg->lower_lim);

            float roc = NAN;
            bool fault_rate = check_rate_fault(cfg, s.timestamp, s.value, &roc);

            const char *flags = "OK";
            if (fault_range && fault_rate)
                flags = "RANGE,RATE";
            else if (fault_range)
                flags = "RANGE";
            else if (fault_rate)
                flags = "RATE";

            const char *color =
                (fault_range || fault_rate) ? ANSI_RED : cfg->base_color;
            // create timestamp print number
            float t_s =
                (float)(s.timestamp - start) / (float)configTICK_RATE_HZ;

            if (isnan(roc)) {
                printf("%s[%6.2fs] %12s value=%8.3f roc=%8s flags=%s%s\r\n",
                       color,
                       (double)t_s,
                       cfg->name,
                       (double)s.value,
                       "n/a",
                       flags,
                       ANSI_RESET);
            } else {
                printf("%s[%6.2fs] %12s value=%8.3f roc=%8.3f flags=%s%s\r\n",
                       color,
                       (double)t_s,
                       cfg->name,
                       (double)s.value,
                       (double)roc,
                       flags,
                       ANSI_RESET);
            }
        }
    }
}

// ---------------- startup ----------------

void TM_Demo_Init(void) {
    srand(1234);

    // Create 1-slot mailboxes
    for (int i = 0; i < (int)CH_COUNT; i++)
        qMailbox[i] = xQueueCreate(1, sizeof(Sample));

    // Sampler-owned fault config
    gCh[CH_OBC_TEMP] = (TMChannelCfg){.name = "OBC TEMP",
                                      .base_color = ANSI_PINK,
                                      .upper_lim = 80.0f,
                                      .lower_lim = -20.0f,
                                      .rate_threshold = 5.0f,
                                      .rate_window = 3,
                                      .hist_len = 0,
                                      .have_last = false};
    gCh[CH_BAT_VOLT] = (TMChannelCfg){.name = "BAT VOLT",
                                      .base_color = ANSI_GREEN,
                                      .upper_lim = 8.4f,
                                      .lower_lim = 6.4f,
                                      .rate_threshold = 0.3f,
                                      .rate_window = 3,
                                      .hist_len = 0,
                                      .have_last = false};
    gCh[CH_MAG_RATE] = (TMChannelCfg){.name = "MAG RATE",
                                      .base_color = ANSI_BLUE,
                                      .upper_lim = 80.0f,
                                      .lower_lim = 10.0f,
                                      .rate_threshold = 30.0f,
                                      .rate_window = 5,
                                      .hist_len = 0,
                                      .have_last = false};

    // Sensor configs, This is the "Simulation", so range should be above the
    // sampler's limits
    static const SensorCfg s1 = {.ch = CH_OBC_TEMP,
                                 .period_ticks = pdMS_TO_TICKS(1000),
                                 .lower_lim = -60.0f,
                                 .upper_lim = 120.0f,
                                 .noise_pct = 0.02f,
                                 .base_value = 30.0f};

    static const SensorCfg s2 = {.ch = CH_BAT_VOLT,
                                 .period_ticks = pdMS_TO_TICKS(333),
                                 .lower_lim = 5.0f,
                                 .upper_lim = 9.0f,
                                 .noise_pct = 0.05f,
                                 .base_value = (8.4f + 6.4f) * 0.5f};

    static const SensorCfg s3 = {.ch = CH_MAG_RATE,
                                 .period_ticks = pdMS_TO_TICKS(100),
                                 .lower_lim = 5.0f,
                                 .upper_lim = 90.0f,
                                 .noise_pct = 0.01f,
                                 .base_value = 13.0f};

    // Sampler frequency, should be higher than the sensors in order to
    // accurately sample them.
    static const SamplerCfg sampler = {
        .period_ticks = pdMS_TO_TICKS(100)};  // 10 Hz sampler

    // Tasks: sampler higher priority typically
    (void)xTaskCreate(SamplerTask,
                      "Sampler",
                      768,
                      (void *)&sampler,
                      tskIDLE_PRIORITY + 3,
                      NULL);
    (void)xTaskCreate(
        SensorTask, "OBC TEMP", 384, (void *)&s1, tskIDLE_PRIORITY + 2, NULL);
    (void)xTaskCreate(
        SensorTask, "BAT VOLT", 384, (void *)&s2, tskIDLE_PRIORITY + 2, NULL);
    (void)xTaskCreate(
        SensorTask, "MAG RATE", 384, (void *)&s3, tskIDLE_PRIORITY + 2, NULL);
}
