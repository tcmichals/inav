/* SPDX-License-Identifier: GPL-3.0-or-later
 * Replaces INAV's scheduler/scheduler.c ([SPEC-FLIGHT-15] item 3): same functions as scheduler.h, but nothing here
 * decides what runs next. AbstractX coroutines (abx_scheduler.cpp) do, and call port_run_task(). */
// @from inav scheduler/scheduler.c: getCheckFuncInfo, getTaskInfo, rescheduleTask, getTaskDeltaTime, schedulerResetTaskStatistics | same [SPEC-IR-03]: INAV's CLI, Configurator and tasks call them
// @from inav scheduler/scheduler.c: setTaskEnabled, schedulerInit | different [SPEC-IR-03]: an on/off mark per task, no queue
// @from inav scheduler/scheduler.c: taskSystem | different [SPEC-IR-03]: load is run time over elapsed time, not waiting tasks
// @from inav scheduler/scheduler.c: scheduler | different [SPEC-IR-03]: AbstractX decides what runs; port_run_task() keeps its bookkeeping
// @from inav scheduler/scheduler.c: queueClear, queueSize, queueContains, queueAdd, queueRemove, queueFirst, queueNext | dropped [SPEC-IR-03]: no queue
#include "platform.h"
#include "scheduler/scheduler.h"
#include "common/maths.h"
#include "common/utils.h"
#include "drivers/time.h"
#include "fc/config.h"
#include "sensors/gyro.h"
#include "inav_port.h"

uint16_t averageSystemLoadPercent = 0;
static cfTask_t *currentTask = &cfTasks[TASK_SYSTEM];
static bool enabled[TASK_COUNT];
static cfCheckFuncInfo_t checkInfo;
static timeUs_t busyUs, loadWindowStart;
static uint32_t tasksRun;

static cfTask_t *taskOf(cfTaskId_e id) { return id == TASK_SELF ? currentTask : (id < TASK_COUNT ? &cfTasks[id] : NULL); }

void getCheckFuncInfo(cfCheckFuncInfo_t *i) { *i = checkInfo; }
void getTaskInfo(cfTaskId_e id, cfTaskInfo_t *i)
{
    const cfTask_t *t = &cfTasks[id];
    i->taskName = t->taskName;
    i->isEnabled = enabled[id];
    i->staticPriority = t->staticPriority;
    i->desiredPeriod = t->desiredPeriod;
    i->maxExecutionTime = t->maxExecutionTime;
    i->totalExecutionTime = t->totalExecutionTime;
    i->averageExecutionTime = t->movingSumExecutionTime / 32;
    i->latestDeltaTime = t->taskLatestDeltaTime;
}
void rescheduleTask(cfTaskId_e id, timeDelta_t period)
{
    cfTask_t *t = taskOf(id);
    if (t) t->desiredPeriod = MAX(SCHEDULER_DELAY_LIMIT, period);
}
void setTaskEnabled(cfTaskId_e id, bool on)
{
    const cfTask_t *t = taskOf(id);
    if (t) enabled[t - cfTasks] = on && t->taskFunc;
}
timeDelta_t getTaskDeltaTime(cfTaskId_e id)
{
    const cfTask_t *t = taskOf(id);
    return t ? t->taskLatestDeltaTime : 0;
}
void schedulerResetTaskStatistics(cfTaskId_e id)
{
    cfTask_t *t = taskOf(id);
    if (t) t->movingSumExecutionTime = t->totalExecutionTime = t->maxExecutionTime = 0;
}
void schedulerInit(void)
{
    for (int i = 0; i < TASK_COUNT; i++) enabled[i] = false;
    enabled[TASK_SYSTEM] = true;
}
void taskSystem(timeUs_t now)
{
    if (loadWindowStart && now > loadWindowStart) averageSystemLoadPercent = MIN(100U, 100U * busyUs / (now - loadWindowStart));
    loadWindowStart = now;
    busyUs = 0;
}
void scheduler(void) { abx_run_once(); }

int port_task_index(port_task_t t)
{
    static const uint8_t map[] = { TASK_GYRO, TASK_PID, TASK_RX, TASK_GPS, TASK_COMPASS };
    return map[t];
}
int      port_task_count(void) { return TASK_COUNT; }
bool     port_task_enabled(int i) { return enabled[i]; }
const char *port_task_name(int i) { return cfTasks[i].taskName; }
uint32_t port_task_period_us(int i) { return cfTasks[i].desiredPeriod; }
uint64_t port_task_last_run_us(int i) { return cfTasks[i].lastExecutedAt; }
uint64_t port_micros(void) { return micros(); }
static uint32_t looptimeAtStart;                     /* asked once, at the start */
uint32_t port_pid_divider(void) { looptimeAtStart = getLooptime(); return constrain(getLooptime() / MAX(1U, getGyroLooptime()), 1, 16); }
bool     port_looptime_changed(void) { return looptimeAtStart != 0 && getLooptime() != looptimeAtStart; }
void     port_realtime_callbacks(void) { taskRunRealtimeCallbacks(micros()); }

void port_run_task(int i)
{
    if (!enabled[i]) return;
    cfTask_t *t = &cfTasks[i];
    const timeUs_t now = micros();
    if (t->checkFunc && !t->checkFunc(now, now - t->lastExecutedAt)) return;
    cfTask_t *const before = currentTask;
    currentTask = t;
    t->taskLatestDeltaTime = now - t->lastExecutedAt;
    t->lastExecutedAt = now;
    t->taskFunc(now);
    const timeUs_t took = micros() - now;
    t->movingSumExecutionTime += took - t->movingSumExecutionTime / 32;
    t->totalExecutionTime += took;
    t->maxExecutionTime = MAX(t->maxExecutionTime, took);
    busyUs += took;
    tasksRun++;
    currentTask = before;
}
uint32_t port_tasks_run(void) { return tasksRun; }
