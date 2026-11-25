/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Logging. The driver writes each line to the system log (slog2) and to
 * standard error; the declaration is portable so that portable code can
 * log too.
 */

#ifndef IMU_LOG_H
#define IMU_LOG_H

#define IMU_LOG_ERR   0
#define IMU_LOG_WARN  1
#define IMU_LOG_INFO  2
#define IMU_LOG_DEBUG 3

/*
 * Logs one line at the given level, if the level is enabled. The line
 * gets the driver name in front and no newline at the end.
 */
void imu_log(int level, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));

#endif /* IMU_LOG_H */
