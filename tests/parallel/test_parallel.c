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

// Exercise the real worker loop on a second host thread.
#include <stdio.h>
#include <stdlib.h>
#include <tvm/runtime/c_backend_api.h>

#include "host_freertos.h"

typedef struct {
  int tasks;
  int status[2];
  int calls[2];
  int wait_for_error;
  int nested;
} Trial;

static int callback(int id, TVMParallelGroupEnv* env, void* data) {
  Trial* t = data;
  assert(env->num_task == t->tasks && id >= 0 && id < t->tasks);
  ++t->calls[id];
  assert(t->calls[id] == 1);
  assert(xPortGetCoreID() == id);
  if (t->nested) {
    for (int request = 0; request <= 2; ++request) {
      Trial inner = {.tasks = 1};
      assert(TVMBackendParallelLaunch(callback, &inner, request) == -1);
      assert(!inner.calls[0] && !inner.calls[1]);
    }
  }
  if (t->wait_for_error) {
    if (t->status[id]) return t->status[id];
    int rc = TVMBackendParallelBarrier(id, env);
    assert(rc != 0);
    return rc;
  }
  for (int i = 0; i < 3; ++i) assert(!TVMBackendParallelBarrier(id, env));
  return t->status[id];
}

static void check(int requested, int tasks, int caller, int helper, int wait, int nested) {
  Trial t = {.tasks = tasks, .status = {caller, helper}, .wait_for_error = wait, .nested = nested};
  int before = host_rtos.joins;
  int rc = TVMBackendParallelLaunch(callback, &t, requested);
  int expected = caller ? caller : helper;
  if (rc != expected) {
    fprintf(stderr, "requested %d, caller %d, helper %d, returned %d (expected %d)\n", requested,
            caller, helper, rc, expected);
    exit(1);
  }
  assert(host_rtos.joins == before + (tasks == 2));
  assert(t.calls[0] == 1 && t.calls[1] == (tasks == 2));
}

#if !CONFIG_ESP_SYSTEM_SINGLE_CORE_MODE
static void reject(int* fault) {
  Trial t = {.tasks = 2};
  int before = host_rtos.joins;
  *fault = 1;
  assert(TVMBackendParallelLaunch(callback, &t, 0) == -1);
  *fault = 0;
  assert(host_rtos.joins == before && !t.calls[0] && !t.calls[1]);
}
#endif

static int hold(int id, TVMParallelGroupEnv* env, void* data) {
  (void)env;
  assert(id == 0);
  assert(sem_post((sem_t*)data) == 0);
  assert(sem_wait((sem_t*)data + 1) == 0);
  return -17;
}

static void* launch(void* data) {
  assert(TVMBackendParallelLaunch(hold, data, 1) == -17);
  return NULL;
}

static void check_concurrent(void) {
  sem_t events[2];
  pthread_t other;
  for (int i = 0; i < 2; ++i) assert(!sem_init(&events[i], 0, 0));
  assert(!pthread_create(&other, NULL, launch, events));
  assert(!sem_wait(&events[0]));
  Trial t = {.tasks = 1};
  for (int request = 0; request <= 2; ++request)
    assert(TVMBackendParallelLaunch(callback, &t, request) == -1);
  assert(!t.calls[0] && !t.calls[1]);
  assert(!sem_post(&events[1]));
  assert(!pthread_join(other, NULL));
  for (int i = 0; i < 2; ++i) assert(!sem_destroy(&events[i]));
}

int main(void) {
  check_concurrent();
  assert(TVMBackendParallelLaunch(NULL, NULL, 1) == -1);
  assert(TVMBackendParallelLaunch(callback, NULL, -1) == -1);
  check(1, 1, 0, 0, 0, 1);
#if CONFIG_ESP_SYSTEM_SINGLE_CORE_MODE
  check(0, 1, -17, 0, 0, 0);
  check(2, 1, 0, 0, 0, 0);
  assert(!host_rtos.workers);
  puts("single core passed");
#else
  check(1, 1, -17, 0, 0, 0);
  check(1, 1, 0, 0, 0, 0);
  assert(!host_rtos.workers);
  reject(&host_rtos.fail_start_sem);
  reject(&host_rtos.fail_done_sem);
  reject(&host_rtos.fail_task);
  reject(&host_rtos.fail_start);
  host_rtos.timeout_once = 1;
  check(0, 2, -17, 0, 0, 0);
  assert(!host_rtos.timeout_once);
  check(2, 2, 0, -23, 0, 0);
  check(4, 2, -17, -23, 0, 0);
  check(2, 2, -17, 0, 1, 0);
  check(2, 2, 0, -23, 1, 0);
  check(2, 2, 0, 0, 0, 1);
  host_core = 1;
  for (int request = 0; request <= 2; ++request)
    assert(TVMBackendParallelLaunch(callback, NULL, request) == -1);
  host_core = 0;
  host_rtos.misplaced = 1;
  Trial misplaced = {.tasks = 2, .wait_for_error = 1};
  assert(TVMBackendParallelLaunch(callback, &misplaced, 2) == -1);
  assert(misplaced.calls[0] == 1 && misplaced.calls[1] == 0);
  host_rtos.misplaced = 0;
  for (int i = 0; i < 100; ++i) {
    check(0, 2, 0, -23, 0, 0);
    check(0, 2, 0, 0, 0, 0);
  }
  check(1, 1, -17, 0, 0, 0);
  assert(host_rtos.workers == 1);
  host_rtos_shutdown();
  puts("two cores passed");
#endif
  return 0;
}
