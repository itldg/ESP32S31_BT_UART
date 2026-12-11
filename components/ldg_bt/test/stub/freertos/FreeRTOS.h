#pragma once
#include <stdint.h>
#include <stddef.h>

typedef uint32_t TickType_t;
typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);

#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define portMAX_DELAY 0xFFFFFFFFu
#define pdPASS 1

int xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack_depth,
                void *arg, unsigned int prio, TaskHandle_t *handle);
void vTaskDelay(TickType_t ticks);
