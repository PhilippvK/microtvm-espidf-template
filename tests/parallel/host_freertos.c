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

#include "host_freertos.h"

HostFreeRTOS host_rtos;
_Thread_local int host_core;
static int shutdown_worker;
static TaskHandle_t helper;
static SemaphoreHandle_t start, done;

SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t* storage) {
  if (start ? host_rtos.fail_done_sem : host_rtos.fail_start_sem) return NULL;
  assert(sem_init(storage, 0, 0) == 0);
  if (!start) {
    start = storage;
  } else {
    assert(!done);
    done = storage;
  }
  return storage;
}

int xSemaphoreTake(SemaphoreHandle_t sem, uint32_t ticks) {
  assert(ticks == portMAX_DELAY);
  if (sem == done && host_rtos.timeout_once) {
    host_rtos.timeout_once = 0;
    return pdFALSE;
  }
  assert(sem_wait(sem) == 0);
  if (sem == start) host_core = host_rtos.misplaced ? 0 : 1;
  if (sem == start && shutdown_worker) pthread_exit(NULL);
  if (sem == done) ++host_rtos.joins;
  return pdTRUE;
}

int xSemaphoreGive(SemaphoreHandle_t sem) {
  if (sem == start && host_rtos.fail_start) return pdFALSE;
  assert(sem_post(sem) == 0);
  return pdTRUE;
}

static void* worker(void* arg) {
  TaskHandle_t task = arg;
  task->entry(task->arg);
  return NULL;
}

TaskHandle_t xTaskCreateStaticPinnedToCore(void (*entry)(void*), const char* name, uint32_t depth,
                                           void* arg, unsigned priority, StackType_t* stack,
                                           StaticTask_t* task, int core) {
  assert(name && depth && priority && stack && core == 1);
  if (host_rtos.fail_task) return NULL;
  assert(host_rtos.workers == 0);
  ++host_rtos.workers;
  task->entry = entry;
  task->arg = arg;
  assert(pthread_create(&task->thread, NULL, worker, task) == 0);
  helper = task;
  return task;
}

void host_rtos_shutdown(void) {
  if (!helper) return;
  // End the host thread at its next idle wait, after the last joined launch.
  shutdown_worker = 1;
  assert(sem_post(start) == 0);
  assert(pthread_join(helper->thread, NULL) == 0);
  assert(sem_destroy(start) == 0);
  assert(sem_destroy(done) == 0);
}
