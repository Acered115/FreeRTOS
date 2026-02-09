/* rw_demo.c */
#include <math.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

/* FreeRTOS kernel includes. */
#include "FreeRTOS.h"
#include "task.h"
/* Local includes. */
#include "console.h"
#include "timers.h"
#include "semphr.h"

/* ---------------- Parameters / constants ---------------- */
#define RATE_LIMIT (0.2)  // deg/s
#define RW_MAX_RPM (3500.0)
#define RW_I (1e-4)  // kg*m^2
#define SC_I (0.1)   // kg*m^2

#define CONTROL_HZ (10.0)
#define DT_S (1.0 / CONTROL_HZ)  // 1/s
#define K (0.02)                 // N*m per (rad/s)

// Initial Values
#define RW_INIT 0.0
#define SC_INIT 20.0

/* ---------------- Helpers ---------------- */
double deg_to_rad(double deg) {
    return (deg * (M_PI / 180.0));
}
double rad_to_deg(double rad) {
    return (rad * (180.0 / M_PI));
}
double rpm_to_rad_s(double rpm) {
    return (rpm * ((2.0 * M_PI) / 60.0));
}
double rad_s_to_rpm(double rad_s) {
    return (rad_s * (60.0 / (2.0 * M_PI)));
}

/* ---------------- Request/Response messages ---------------- */
typedef enum { SC_REQ_GET_OMEGA = 0, SC_REQ_APPLY_TORQUE = 1 } ScReqType;

typedef struct {
    ScReqType type;
    float tau;
    float dt;
} ScRequest;

typedef struct {
    float omega_rad_s;
} ScResponse;

typedef enum { RW_REQ_APPLY_TORQUE = 0 } RwReqType;

typedef struct {
    RwReqType type;
    float tau_cmd;
    float dt;
} RwRequest;

typedef struct {
    float tau_actual;
    float rpm;
} RwResponse;

// Tau Command Message type
typedef struct {
    double tau_cmd;  // The Reuqested torque
    double dt;       // time step
} TauCmdMsg;

// Tau Command Message type
typedef struct {
    double tau_actual;
    double wheel_rpm;
} TauActMsg;

// Omega message type
typedef struct {
    float omega_rad_s;
} OmegaMsg;

/* ---------------- Queues ---------------- */
// Spacecraft
static QueueHandle_t qScReq = NULL;
static QueueHandle_t qScResp = NULL;

// ReacitonWheel
static QueueHandle_t qRwReq = NULL;
static QueueHandle_t qRwResp = NULL;

/* ---------------- Body state ---------------- */
// RW state
typedef struct {
    double rpm;
    double I;  // kg*m^2 - Moment of Inertia
} RWState;

// SC state
typedef struct {
    double omega;  // rad/s
    double I;      // kg*m^2 - Moment of Inertia
} SCState;

static void Spacecraft_ApplyTorque(SCState *sc, float tau, float dt) {
    const float alpha = tau / sc->I; /* rad/s^2 */
    sc->omega += alpha * dt;
}
static float RW_ApplyTorque(RWState *rw,
                            float *rpm_out,
                            float tau_cmd,
                            float dt) {
    float tau_actual = tau_cmd;
    if (dt <= 0.0f)
        tau_actual = 0.0f;
    else {
        float omega = rpm_to_rad_s(rw->rpm);
        const float omega_max = rpm_to_rad_s(RW_MAX_RPM);

        float omega_pred = omega + ((-tau_cmd) / rw->I) * dt;

        //  If the next step rads are greater than ROMEGA_MAX_RPM, limit the
        //  applied torque
        if (omega_pred > omega_max)
            tau_actual = (omega - omega_max) * rw->I / dt;
        else if (omega_pred < -omega_max)
            tau_actual = (omega + omega_max) * rw->I / dt;
        // Calculate next omega value for wheel
        float omega_next = omega + ((-tau_actual) / rw->I) * dt;
        rw->rpm = rad_s_to_rpm(omega_next);
        *rpm_out = rw->rpm;
    }
    return tau_actual;
}

static void ControlTask(void *arg) {
    (void)arg;

    // Convert frequency to a period for the tick rate, e.g 10hz -> 100ms
    const TickType_t period_ticks =
        pdMS_TO_TICKS((uint32_t)(1000.0f / CONTROL_HZ));
    TickType_t last_wake = xTaskGetTickCount();

    const float rate_limit = deg_to_rad(RATE_LIMIT);

    for (;;) {
        // Sleep the control loop until the desired hz has been reached.
        vTaskDelayUntil(&last_wake, period_ticks);

        // Request sensor input (omega from spacecraft)
        {
            ScRequest sc_req = {
                .type = SC_REQ_GET_OMEGA, .tau = 0.0f, .dt = 0.0f};
            xQueueSend(qScReq, &sc_req, portMAX_DELAY);
        }

        ScResponse sc_resp;
        if (xQueueReceive(qScResp, &sc_resp, pdMS_TO_TICKS(200)) != pdPASS) {
            printf("SC timeout\n");
            fflush(stdout);
            continue;
        }

        const float omega = sc_resp.omega_rad_s;
        printf("Sensor val (omega): %.3f deg/s\n", (double)rad_to_deg(omega));

        //  Decide torque command
        float tau_cmd = 0.0f;
        if (fabsf(omega) > rate_limit) {
            tau_cmd = -K * omega;
            printf("Torque request (tau): %.6f N*m\n", (double)tau_cmd);

            /* 3) Request wheel to apply torque (returns actual + rpm) */
            {
                RwRequest rw_req = {.type = RW_REQ_APPLY_TORQUE,
                                    .tau_cmd = tau_cmd,
                                    .dt = DT_S};
                xQueueSend(qRwReq, &rw_req, portMAX_DELAY);
            }

            RwResponse rw_resp;
            if (xQueueReceive(qRwResp, &rw_resp, pdMS_TO_TICKS(200)) !=
                pdPASS) {
                printf("RW timeout\n");
                fflush(stdout);
                continue;
            }

            /* Tell spacecraft to apply the actual torque and return updated
             * omega */
            {
                ScRequest sc_req = {.type = SC_REQ_APPLY_TORQUE,
                                    .tau = rw_resp.tau_actual,
                                    .dt = DT_S};
                xQueueSend(qScReq, &sc_req, portMAX_DELAY);
            }

            if (xQueueReceive(qScResp, &sc_resp, pdMS_TO_TICKS(200)) !=
                pdPASS) {
                printf("SC timeout (apply)\n");
                fflush(stdout);
                continue;
            }

            /* 5) Telemetry */
            const float sat = (fabsf(rw_resp.rpm) / RW_MAX_RPM) * 100.0f;

            printf("Torque actual: %.6f N*m\n", (double)rw_resp.tau_actual);
            printf("Wheel speed:   %.1f rpm, %.2f %% saturation\n",
                   (double)rw_resp.rpm,
                   (double)sat);
            printf("New omega:%.3f deg/s\n",
                   (double)rad_to_deg(sc_resp.omega_rad_s));
            printf("\n");
        } else {
            printf("Within limit\n");
        }
        fflush(stdout);
    }
}
static void SpacecraftTask(void *arg) {
    (void)arg;

    SCState sc = {.omega = deg_to_rad(SC_INIT), .I = SC_I};

    for (;;) {
        ScRequest req;
        xQueueReceive(qScReq, &req, portMAX_DELAY);

        if (req.type == SC_REQ_GET_OMEGA) {
            ScResponse resp = {.omega_rad_s = sc.omega};
            xQueueSend(qScResp, &resp, portMAX_DELAY);
        } else if (req.type == SC_REQ_APPLY_TORQUE) {
            Spacecraft_ApplyTorque(&sc, req.tau, req.dt);

            /* Reply with updated omega (simple ack + data) */
            ScResponse resp = {.omega_rad_s = sc.omega};
            xQueueSend(qScResp, &resp, portMAX_DELAY);
        } else {
            /* Unknown request: reply with current omega anyway */
            ScResponse resp = {.omega_rad_s = sc.omega};
            xQueueSend(qScResp, &resp, portMAX_DELAY);
        }
    }
}
static void ReactionWheelTask(void *arg) {
    (void)arg;

    RWState rw = {.rpm = 0.0f, .I = RW_I};

    for (;;) {
        RwRequest req;
        xQueueReceive(qRwReq, &req, portMAX_DELAY);

        if (req.type == RW_REQ_APPLY_TORQUE) {
            float rpm = 0.0f;
            const float tau_actual =
                RW_ApplyTorque(&rw, &rpm, req.tau_cmd, req.dt);
            RwResponse resp = {.tau_actual = tau_actual, .rpm = rpm};
            xQueueSend(qRwResp, &resp, portMAX_DELAY);
        } else {
            /* Unknown request: reply with zeros */
            RwResponse resp = {.tau_actual = 0.0f, .rpm = rw.rpm};
            xQueueSend(qRwResp, &resp, portMAX_DELAY);
        }
    }
}

void AOCS_Demo_Init(void) {
    /* Request/response queues. All length one as the Control loop does all the
    sequencing. */
    qScReq = xQueueCreate(1, sizeof(ScRequest));
    qScResp = xQueueCreate(1, sizeof(ScResponse));
    qRwReq = xQueueCreate(1, sizeof(RwRequest));
    qRwResp = xQueueCreate(1, sizeof(RwResponse));
    configASSERT(qScReq && qScResp && qRwReq && qRwResp);
    printf("starting");
    /* Accessor tasks (“IO servers”) */
    xTaskCreate(SpacecraftTask,
                "SC",
                configMINIMAL_STACK_SIZE + 256,
                NULL,
                tskIDLE_PRIORITY + 2,
                NULL);
    xTaskCreate(ReactionWheelTask,
                "RW",
                configMINIMAL_STACK_SIZE + 256,
                NULL,
                tskIDLE_PRIORITY + 2,
                NULL);

    /* Control loop */
    xTaskCreate(ControlTask,
                "Ctrl",
                configMINIMAL_STACK_SIZE + 256,
                NULL,
                tskIDLE_PRIORITY + 1,
                NULL);
}