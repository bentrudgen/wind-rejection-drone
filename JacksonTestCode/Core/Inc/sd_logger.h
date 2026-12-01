/*
 * sd_logger.h - Flight-data logger: RAM ring buffer -> CSV file on SD (via FatFs).
 * Place in Core/Inc/
 *
 * Intended use in the final firmware:
 *   Logger_Init();                  // once at boot: mounts the card only, no file is created
 *   ...
 *   Logger_NewFile();               // on ARM: creates the next LOGnnnn.CSV and starts logging
 *   Logger_Push(&record);           // from the control loop, every cycle while logging. Never touches the SD card.
 *   Logger_Service();               // from a low-priority context, as often as possible
 *   Logger_Close();                 // on DISARM: drains the buffer, closes the file, stops logging
 *   ...                             // each ARM -> DISARM cycle is its own file
 *
 * Threading: Logger_Push is the single producer, Logger_Service the single consumer.
 * They may run in different contexts (e.g. Push from a timer interrupt, Service from main)
 * but each must only ever be called from one context.
 */
#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include "main.h"
#include "ff.h"
#include <stdint.h>

/* One row of the log. To add/remove a column: edit this struct, LOG_HEADER, and the
 * snprintf in Logger_Push (sd_logger.c). Keep the three in the same order. */
typedef struct {
    uint32_t t_ms;
    uint8_t  arm_tx;     /* 1 = arm signal sent (AUX1 high) */
    uint8_t  fc_armed;   /* the FC's own armed state (MSP_STATUS), refreshed ~every 180 ms */
    uint8_t  link_ok;    /* pilot link alive */
    uint16_t thr_tx;     /* throttle sent to the FC, us */

    /* Roll / pitch / yaw */
    uint16_t tx_roll;    /* sent to the FC (after scaling; roll/pitch include the correction bias), us 1000..2000 */
    uint16_t tx_pitch;
    uint16_t tx_yaw;
    int16_t  att_roll;   /* drone attitude from the FC: roll/pitch in 0.1 deg */
    int16_t  att_pitch;
    int16_t  att_yaw;    /* heading, whole degrees (0..359) */

    /* Correction and accelerometer (counts: about 2048 = 1 g) */
    uint8_t  corr;           /* 1 = correction switch (R3) on */
    int16_t  acc_x_lp;       /* FC accelerometer x, about 0.2 s low-pass */
    int16_t  acc_y_lp;       /* FC accelerometer y, about 0.2 s low-pass */
    int16_t  acc_dx;         /* x shift from the accelerometer baseline (about 1 s filtered) */
    int16_t  acc_dy;         /* y shift from the accelerometer baseline */
    int16_t  acc_bias_roll;  /* accelerometer part of the roll bias, us */
    int16_t  acc_bias_pitch; /* accelerometer part of the pitch bias, us */
    int16_t  bias_roll;      /* total bias added to roll, us (tilt + accelerometer) */
    int16_t  bias_pitch;     /* total bias added to pitch, us */

    /* Altitude hold (FC barometer) */
    int16_t  alt_cm;         /* altitude estimate from the FC, cm (relative to where it armed) */
    int16_t  alt_tgt_cm;     /* altitude target, cm (follows the drone while not holding) */
    int16_t  alt_trim;       /* throttle trim added, us */
    uint8_t  alt_state;      /* 0 off/waiting, 1 holding, 2 pilot override, 3 guard tripped */

    /* Tracking columns for the results (pilot effort, correction effort, stability, response time, events) */
    uint8_t  airborne;       /* 1 = flying (motor average above the airborne threshold): use it to gate the statistics */
    uint16_t pilot_roll;     /* pilot's roll stick as the board sees it, before the bias, us (1500 = centre) */
    uint16_t pilot_pitch;    /* pilot's pitch stick, before the bias, us */
    uint8_t  ovr_roll;       /* 1 = roll stick is outside the correction dead zone (pilot owns the axis) */
    uint8_t  ovr_pitch;      /* 1 = pitch stick is outside the dead zone */
    int16_t  delta_roll;     /* attitude minus the level baseline, 0.1 deg (what the tilt correction sees) */
    int16_t  delta_pitch;
    int16_t  gyro_roll;      /* filtered body rotation rate, deg/s */
    int16_t  gyro_pitch;
    uint8_t  acc_guard;      /* 1 = the accelerometer guard has switched the accelerometer correction off */
    uint16_t loop_ms;        /* work time of the previous loop, ms (target 20) */
} log_record_t;

typedef enum {
    LOG_OK = 0,
    LOG_ERR_NO_CARD,     /* card-detect says empty */
    LOG_ERR_MOUNT,       /* f_mount failed */
    LOG_ERR_NAME,        /* LOG0001..LOG9999 all exist */
    LOG_ERR_OPEN,        /* f_open / header write failed */
    LOG_ERR_WRITE
} logger_status_t;

typedef enum { LOGGER_IDLE = 0, LOGGER_RUNNING, LOGGER_ERROR } logger_state_t;

/* Watch these in Live Expressions. */
typedef struct {
    uint32_t records_pushed;
    uint32_t records_dropped;   /* ring full, logger in error, or row too long */
    uint32_t bytes_written;
    uint32_t errors;
    uint32_t max_write_ms;      /* longest single f_write */
    uint32_t max_sync_ms;       /* longest single f_sync */
    uint32_t max_push_us;       /* longest Logger_Push (formatting + copy) */
    uint32_t ring_high_water;   /* peak bytes held in ring (size is LOG_RING_SIZE) */
    FRESULT  last_res;          /* last FatFs result that was not FR_OK */
} logger_stats_t;

extern volatile logger_stats_t logger_stats;

logger_status_t Logger_Init(void);      /* mount the card only; no file yet */
logger_status_t Logger_NewFile(void);   /* start the next LOGnnnn.CSV and begin logging; call on each arm */
void            Logger_Push(const log_record_t *r);
void            Logger_Service(void);
logger_status_t Logger_Close(void);
logger_state_t  Logger_GetState(void);
const char     *Logger_FileName(void);

#endif /* SD_LOGGER_H */
