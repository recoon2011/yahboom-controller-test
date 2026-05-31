// Copyright 2026 Sergei Kleimenov
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Output of the perception task: direction and distance of the farthest obstacle.
typedef struct {
    float    max_dist_angle;   // °, 0–360
    uint16_t max_dist_mm;
} perception_info_t;

// Output of the planning task: target heading and speed for the control task.
typedef struct {
    float angle;   // °, 0–360
    int   speed;   // ticks/s
} trajectory_info_t;

// Depth-1 queues — writers use xQueueOverwrite, readers use xQueueReceive.
extern QueueHandle_t g_perception_queue;   // perception_info_t
extern QueueHandle_t g_trajectory_queue;   // trajectory_info_t
