/*
 * Licensed to the Apache Software Foundation (ASF) under one
 * or more contributor license agreements.  See the NOTICE file
 * distributed with this work for additional information
 * regarding copyright ownership.  The ASF licenses this file
 * to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance
 * with the License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing,
 * software distributed under the License is distributed on an
 * "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
 * KIND, either express or implied.  See the License for the
 * specific language governing permissions and limitations
 * under the License.
 */

#pragma once

#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <stdint.h>

typedef uint8_t StackType_t;
typedef sem_t StaticSemaphore_t;
typedef StaticSemaphore_t* SemaphoreHandle_t;
typedef struct {
  pthread_t thread;
  void (*entry)(void*);
  void* arg;
} StaticTask_t;
typedef StaticTask_t* TaskHandle_t;

#define portMAX_DELAY UINT32_MAX
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS pdTRUE
#define configASSERT assert
#define taskYIELD() sched_yield()

// Shared test controls. Only change fault injection between launches.
typedef struct {
  int fail_start_sem, fail_done_sem, fail_task, fail_start, timeout_once;
  int joins, workers, misplaced;
} HostFreeRTOS;

extern HostFreeRTOS host_rtos;
extern _Thread_local int host_core;
static inline int xPortGetCoreID(void) { return host_core; }
void host_rtos_shutdown(void);

SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t* storage);
int xSemaphoreTake(SemaphoreHandle_t sem, uint32_t ticks);
int xSemaphoreGive(SemaphoreHandle_t sem);
TaskHandle_t xTaskCreateStaticPinnedToCore(void (*entry)(void*), const char* name, uint32_t depth,
                                           void* arg, unsigned priority, StackType_t* stack,
                                           StaticTask_t* task, int core);
