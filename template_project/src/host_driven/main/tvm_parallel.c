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

#include <stdatomic.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#if CONFIG_IDF_TARGET_ESP32P4
#include "esp_pie.h"
#endif

#include <tvm/runtime/c_backend_api.h>

#if !CONFIG_ESP_SYSTEM_SINGLE_CORE_MODE && !CONFIG_FREERTOS_UNICORE && configNUMBER_OF_CORES != 1
#define TVM_USE_HELPER 1
#else
#define TVM_USE_HELPER 0
#endif

#if TVM_USE_HELPER
#define TVM_WORKER_STACK_BYTES 4096
#define TVM_WORKER_PRIORITY 5

typedef struct {
  FTVMParallelLambda flambda;
  void* cdata;
  TVMParallelGroupEnv env;
  atomic_int counters[2];
  atomic_int status[2];
  SemaphoreHandle_t worker_start;
  SemaphoreHandle_t worker_done;
} TVMFreeRTOSParallelState;

static int tvm_run_task(TVMFreeRTOSParallelState* st, int id) {
  // A misplaced helper must wake a peer already waiting at the barrier.
  int rc = xPortGetCoreID() == id ? st->flambda(id, &st->env, st->cdata) : -1;
  // A peer may still be waiting at a barrier this task will never reach.
  atomic_store_explicit(&st->status[id], rc, memory_order_release);
  return rc;
}

static void tvm_worker_main(void* arg) {
#if CONFIG_IDF_TARGET_ESP32P4
  enable_esp_pie();
#endif
  TVMFreeRTOSParallelState* st = arg;
  for (;;) {
    if (xSemaphoreTake(st->worker_start, portMAX_DELAY) != pdTRUE) continue;
    tvm_run_task(st, 1);
    xSemaphoreGive(st->worker_done);
  }
}

static int tvm_start_worker(TVMFreeRTOSParallelState* st) {
  static StaticSemaphore_t start_buf, done_buf;
  static StaticTask_t tcb;
  static StackType_t stack[TVM_WORKER_STACK_BYTES / sizeof(StackType_t)];
  static TaskHandle_t worker;

  if (worker) return 0;
  if (!st->worker_start) st->worker_start = xSemaphoreCreateBinaryStatic(&start_buf);
  if (!st->worker_start) return -1;
  if (!st->worker_done) st->worker_done = xSemaphoreCreateBinaryStatic(&done_buf);
  if (!st->worker_done) return -1;

  worker = xTaskCreateStaticPinnedToCore(tvm_worker_main, "tvm_worker1", TVM_WORKER_STACK_BYTES, st,
                                         TVM_WORKER_PRIORITY, stack, &tcb, 1);
  return worker ? 0 : -1;
}

static int tvm_launch_pair(FTVMParallelLambda flambda, void* cdata) {
  static TVMFreeRTOSParallelState state;
  TVMFreeRTOSParallelState* st = &state;
  if (tvm_start_worker(st) != 0) return -1;

  st->flambda = flambda;
  st->cdata = cdata;
  st->env.num_task = 2;
  st->env.sync_handle = st;
  for (int i = 0; i < 2; ++i) {
    atomic_store_explicit(&st->counters[i], 0, memory_order_relaxed);
    atomic_store_explicit(&st->status[i], 0, memory_order_relaxed);
  }

  if (xSemaphoreGive(st->worker_start) != pdTRUE) return -1;
  int caller = tvm_run_task(st, 0);
  // The helper may still use the caller's stack. Always join, even on failure.
  while (xSemaphoreTake(st->worker_done, portMAX_DELAY) != pdTRUE) {
    // A timed-out wait must not release the closure or re-run either task.
  }
  // Prefer the lowest failing logical task ID, regardless of completion order.
  return caller ? caller : atomic_load_explicit(&st->status[1], memory_order_acquire);
}
#endif

int TVMBackendParallelLaunch(FTVMParallelLambda flambda, void* cdata, int num_task) {
  // The caller participates on CPU 0. Guard one-task launches too, since an
  // overlapping launch could otherwise reuse the same CRT workspace or PIE state.
  static atomic_flag busy = ATOMIC_FLAG_INIT;
  if (!flambda || num_task < 0 || xPortGetCoreID() != 0) return -1;
  if (atomic_flag_test_and_set_explicit(&busy, memory_order_acquire)) return -1;
  int status;
#if TVM_USE_HELPER
  // Preserve the CRT convention that an unspecified team uses all workers.
  if (num_task != 1) {
    status = tvm_launch_pair(flambda, cdata);
  } else
#endif
  {
    TVMParallelGroupEnv env = {.num_task = 1};
    status = flambda(0, &env, cdata);
  }
  atomic_flag_clear_explicit(&busy, memory_order_release);
  return status;
}

int TVMBackendParallelBarrier(int task_id, TVMParallelGroupEnv* penv) {
#if TVM_USE_HELPER
  if (penv->num_task == 1) return 0;
  TVMFreeRTOSParallelState* st = penv->sync_handle;
  int peer = 1 - task_id;
  int previous = atomic_fetch_add_explicit(&st->counters[task_id], 1, memory_order_release);
  for (;;) {
    // Read the counter after status so that an already completed barrier wins
    // over a later failure in the peer's next phase.
    int status = atomic_load_explicit(&st->status[peer], memory_order_acquire);
    if (atomic_load_explicit(&st->counters[peer], memory_order_acquire) > previous) return 0;
    if (status) return status;
    taskYIELD();
  }
#else
  (void)task_id;
  (void)penv;
  return 0;
#endif
}
