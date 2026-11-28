#ifndef PARALLEL_TRACER_H
#define PARALLEL_TRACER_H

#include <pthread.h>
#include <stdatomic.h>
#include <sys/mman.h>
#include <unistd.h>

#include "assert.h"
#include "debug.h"
#include "gc-atomics.h"
#include "gc-inline.h"
#include "gc-tracepoint.h"
#include "root-worklist.h"
#include "shared-worklist.h"
#include "spin.h"
#include "tracer.h"

#ifdef VERBOSE_LOGGING
#define LOG(...) fprintf (stderr, "LOG: " __VA_ARGS__)
#else
#define LOG(...) do { } while (0)
#endif

struct gc_heap;
struct gc_trace_worker {
  struct gc_heap *heap;
  struct gc_tracer *tracer;
  size_t id;
  size_t steal_id;
  pthread_t thread;
  struct shared_worklist shared;
  struct gc_trace_worker_data *data;
};

static inline struct gc_trace_worker_data*
gc_trace_worker_data(struct gc_trace_worker *worker) {
  return worker->data;
}

#define TRACE_WORKERS_MAX_COUNT 8

struct gc_tracer {
  struct gc_heap *heap;
  size_t worker_count;
  // Protected by lock. Helpers can enter an open trace once per epoch.
  size_t active_helpers;
  int trace_open;
  unsigned long epoch;
  pthread_mutex_t lock;
  pthread_cond_t cond;
  int trace_roots_only;
  struct root_worklist roots;
  struct gc_trace_worker workers[TRACE_WORKERS_MAX_COUNT];
};

static int
trace_worker_init(struct gc_trace_worker *worker, struct gc_heap *heap,
                  struct gc_tracer *tracer, size_t id) {
  worker->heap = heap;
  worker->tracer = tracer;
  worker->id = id;
  worker->steal_id = 0;
  worker->thread = 0;
  worker->data = NULL;
  return shared_worklist_init(&worker->shared);
}

static void trace_worker_trace(struct gc_trace_worker *worker);

static void*
trace_worker_thread(void *data) {
  struct gc_trace_worker *worker = data;
  struct gc_tracer *tracer = worker->tracer;
  unsigned long trace_epoch = 0;

  pthread_mutex_lock(&tracer->lock);
  while (1) {
    while (!tracer->trace_open || trace_epoch == tracer->epoch)
      pthread_cond_wait(&tracer->cond, &tracer->lock);
    trace_epoch = tracer->epoch;
    tracer->active_helpers++;
    pthread_mutex_unlock(&tracer->lock);
    trace_worker_trace(worker);
    pthread_mutex_lock(&tracer->lock);
    tracer->active_helpers--;
  }
  return NULL;
}

static int
trace_worker_spawn(struct gc_trace_worker *worker) {
  if (pthread_create(&worker->thread, NULL, trace_worker_thread, worker)) {
    perror("spawning tracer thread failed");
    return 0;
  }

  return 1;
}

static int
gc_tracer_init(struct gc_tracer *tracer, struct gc_heap *heap,
               size_t parallelism) {
  tracer->heap = heap;
  tracer->active_helpers = 0;
  tracer->trace_open = 0;
  tracer->epoch = 0;
  tracer->trace_roots_only = 0;
  pthread_mutex_init(&tracer->lock, NULL);
  pthread_cond_init(&tracer->cond, NULL);
  root_worklist_init(&tracer->roots);
  size_t desired_worker_count = parallelism;
  ASSERT(desired_worker_count);
  if (desired_worker_count > TRACE_WORKERS_MAX_COUNT)
    desired_worker_count = TRACE_WORKERS_MAX_COUNT;
  if (!trace_worker_init(&tracer->workers[0], heap, tracer, 0))
    return 0;
  tracer->worker_count++;
  for (size_t i = 1; i < desired_worker_count; i++) {
    if (!trace_worker_init(&tracer->workers[i], heap, tracer, i))
      break;
    if (trace_worker_spawn(&tracer->workers[i]))
      tracer->worker_count++;
    else
      break;
  }
  return 1;
}

static void gc_tracer_prepare(struct gc_tracer *tracer) {
  for (size_t i = 0; i < tracer->worker_count; i++)
    tracer->workers[i].steal_id = (i + 1) % tracer->worker_count;
}
static void gc_tracer_release(struct gc_tracer *tracer) {
  for (size_t i = 0; i < tracer->worker_count; i++)
    shared_worklist_release(&tracer->workers[i].shared);
}

static inline void
gc_tracer_add_root(struct gc_tracer *tracer, struct gc_root root) {
  root_worklist_push(&tracer->roots, root);
}

// Caller holds tracer->lock.
static inline void
tracer_unpark_all_workers(struct gc_tracer *tracer) {
  tracer->epoch++;
  DEBUG("starting trace; %zu workers; epoch=%lu\n", tracer->worker_count,
        tracer->epoch);
  GC_TRACEPOINT(trace_unpark_all);
  pthread_cond_broadcast(&tracer->cond);
}

static inline void
tracer_maybe_unpark_workers(struct gc_tracer *tracer) {
  pthread_mutex_lock(&tracer->lock);
  if (tracer->active_helpers + 1 < tracer->worker_count)
    tracer_unpark_all_workers(tracer);
  pthread_mutex_unlock(&tracer->lock);
}

static inline void
gc_trace_worker_enqueue(struct gc_trace_worker *worker, struct gc_ref ref) {
  ASSERT(gc_ref_is_heap_object(ref));
  shared_worklist_push(&worker->shared, ref);
}

static struct gc_ref
tracer_steal_from_worker(struct gc_tracer *tracer, size_t id) {
  ASSERT(id < tracer->worker_count);
  return shared_worklist_steal(&tracer->workers[id].shared);
}

static int
tracer_can_steal_from_worker(struct gc_tracer *tracer, size_t id) {
  ASSERT(id < tracer->worker_count);
  return shared_worklist_can_steal(&tracer->workers[id].shared);
}

static struct gc_ref
trace_worker_steal_from_any(struct gc_trace_worker *worker,
                            struct gc_tracer *tracer) {
  for (size_t i = 0; i < tracer->worker_count; i++) {
    LOG("tracer #%zu: stealing from #%zu\n", worker->id, worker->steal_id);
    struct gc_ref obj = tracer_steal_from_worker(tracer, worker->steal_id);
    if (!gc_ref_is_null(obj)) {
      LOG("tracer #%zu: stealing got %p\n", worker->id,
            gc_ref_heap_object(obj));
      return obj;
    }
    worker->steal_id = (worker->steal_id + 1) % tracer->worker_count;
  }
  LOG("tracer #%zu: failed to steal\n", worker->id);
  return gc_ref_null();
}

static int
trace_worker_can_steal_from_any(struct gc_trace_worker *worker,
                                struct gc_tracer *tracer) {
  LOG("tracer #%zu: checking if any worker has tasks\n", worker->id);
  for (size_t i = 0; i < tracer->worker_count; i++) {
    int res = tracer_can_steal_from_worker(tracer, worker->steal_id);
    if (res) {
      LOG("tracer #%zu: worker #%zu has tasks!\n", worker->id,
            worker->steal_id);
      return 1;
    }
    worker->steal_id = (worker->steal_id + 1) % tracer->worker_count;
  }
  LOG("tracer #%zu: nothing to steal\n", worker->id);
  return 0;
}

static int
trace_worker_should_continue(struct gc_trace_worker *worker, size_t spin_count) {
  // Helper workers should park themselves immediately if they have no work.
  if (worker->id != 0)
    return 0;

  struct gc_tracer *tracer = worker->tracer;

  // Close the trace under the same lock helpers use to enter it. A
  // delayed wakeup can then never race the reset of the root worklist.
  GC_TRACEPOINT(trace_check_termination_begin);
  pthread_mutex_lock(&tracer->lock);
  int done = !tracer->active_helpers &&
    (tracer->trace_roots_only || !trace_worker_can_steal_from_any(worker, tracer));
  if (done)
    tracer->trace_open = 0;
  pthread_mutex_unlock(&tracer->lock);
  GC_TRACEPOINT(trace_check_termination_end);
  if (done)
    return 0;

  LOG("checking for termination: work pending, spinning #%zu\n", spin_count);
  yield_for_spin(spin_count);
  return 1;
}

static struct gc_ref
trace_worker_steal(struct gc_trace_worker *worker) {
  struct gc_tracer *tracer = worker->tracer;

  GC_TRACEPOINT(trace_steal);
  LOG("tracer #%zu: trying to steal\n", worker->id);
  struct gc_ref obj = trace_worker_steal_from_any(worker, tracer);
  if (!gc_ref_is_null(obj))
    return obj;

  return gc_ref_null();
}

static void
trace_with_data(struct gc_tracer *tracer,
                struct gc_heap *heap,
                struct gc_trace_worker *worker,
                struct gc_trace_worker_data *data) {
  worker->data = data;

  LOG("tracer #%zu: running trace loop\n", worker->id);

  {
    LOG("tracer #%zu: tracing roots\n", worker->id);
    size_t n = 0;
    do {
      struct gc_root root = root_worklist_pop(&tracer->roots);
      if (root.kind == GC_ROOT_KIND_NONE)
        break;
      trace_root(root, heap, worker);
      n++;
    } while (1);

    LOG("tracer #%zu: done tracing roots, %zu roots traced\n", worker->id, n);
  }

  if (tracer->trace_roots_only) {
    // Unlike the full trace where work is generated during the trace, a
    // roots-only trace consumes work monotonically; any object enqueued as a
    // result of marking roots isn't ours to deal with.  However we do need to
    // wait for helper workers to finish the roots they took.
    size_t spin_count = 0;
    while (trace_worker_should_continue(worker, spin_count++))
      ;
  } else {
    LOG("tracer #%zu: tracing objects\n", worker->id);
    GC_TRACEPOINT(trace_objects_begin);
    size_t n = 0;
    size_t spin_count = 0;
    do {
      while (1) {
        struct gc_ref ref = shared_worklist_try_pop(&worker->shared);
        if (gc_ref_is_null(ref)) {
          ref = trace_worker_steal(worker);
          if (gc_ref_is_null(ref))
            break;
        }
        trace_one(ref, heap, worker);
        n++;
        if (worker->id == 0 && n % 128 == 0
            && shared_worklist_can_steal(&worker->shared))
          tracer_maybe_unpark_workers(tracer);
      }
    } while (trace_worker_should_continue(worker, spin_count++));
    GC_TRACEPOINT(trace_objects_end);

    LOG("tracer #%zu: done tracing, %zu objects traced\n", worker->id, n);
  }

  worker->data = NULL;
}

static void
trace_worker_trace(struct gc_trace_worker *worker) {
  GC_TRACEPOINT(trace_worker_begin);
  gc_trace_worker_call_with_data(trace_with_data, worker->tracer,
                                 worker->heap, worker);
  GC_TRACEPOINT(trace_worker_end);
}

static inline int
gc_tracer_should_parallelize(struct gc_tracer *tracer) {
  return 1;
}

static inline void
gc_tracer_trace(struct gc_tracer *tracer) {
  LOG("starting trace; %zu workers\n", tracer->worker_count);

  pthread_mutex_lock(&tracer->lock);
  tracer->trace_open = 1;

  if (gc_tracer_should_parallelize(tracer)) {
    LOG("waking workers\n");
    tracer_unpark_all_workers(tracer);
  } else {
    LOG("starting in local-only mode\n");
  }
  pthread_mutex_unlock(&tracer->lock);

  trace_worker_trace(&tracer->workers[0]);
  root_worklist_reset(&tracer->roots);

  LOG("trace finished\n");
}

static inline void
gc_tracer_trace_roots(struct gc_tracer *tracer) {
  LOG("starting roots-only trace\n");

  GC_TRACEPOINT(trace_roots_begin);
  tracer->trace_roots_only = 1;
  gc_tracer_trace(tracer);
  tracer->trace_roots_only = 0;
  GC_TRACEPOINT(trace_roots_end);
  
  GC_ASSERT_EQ(tracer->active_helpers, 0);
  LOG("roots-only trace finished\n");
}

#endif // PARALLEL_TRACER_H
