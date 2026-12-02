/*
 * Test of the simulator's background tasks and node_lock (run by "./node check", not an app). Expected output order:
 * the app thread first, then the tasks in start order, and a warning for sleeping while holding the lock.
 */
#include "node_api.h"

static uint32_t shared;

static void worker(void)
{
    for (;;) {
        node_lock();
        shared++;
        node_sleep_ms(1);               /* the mistake the simulator must report */
        node_unlock();
        node_sleep_ms(10);
    }
}

static void short_job(void)
{
    node_log("short job starts");
    node_sleep_ms(5);
    node_log("short job ends");
}

static void never_started(void)
{
}

void user_setup(void)
{
    bool a = node_task_start("worker", worker);
    bool b = node_task_start("short", short_job);
    bool c = node_task_start("third", never_started);

    node_log("tasks started: %d %d %d", a, b, c);      /* 1 1 0: only NODE_TASKS_MAX tasks */
}

void user_loop(void)
{
    node_lock();
    node_log("loop at %u, shared %u", (unsigned)node_millis(), (unsigned)shared);
    node_unlock();
}
