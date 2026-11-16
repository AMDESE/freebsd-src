/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * Test release, detach, and owner exit when a busy target runs alone on
 * another CPU. The target exits after TARGET_LIFETIME seconds so a broken
 * kernel fails the time check instead of hanging.
 */

#include <sys/param.h>
#include <sys/cpuset.h>
#include <sys/procdesc.h>
#include <sys/wait.h>

#include <errno.h>
#include <pmc.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <atf-c.h>

#define	TARGET_LIFETIME	10	/* seconds */
#define	MAX_WAIT	3	/* seconds */

static const char *counting_events[] = {
	"instructions",
	"cycles",
	"branches",
	"unhalted-core-cycles",
	"inst_retired.any",
	"cpu_clk_unhalted.thread",
	"ls_not_halted_cyc",
	NULL
};

static int owner_cpu, target_cpu;

/* Pin the test to one CPU and pick another for the target. */
static void
pick_cpus(void)
{
	cpuset_t mask;

	ATF_REQUIRE(cpuset_getaffinity(CPU_LEVEL_WHICH, CPU_WHICH_PID, -1,
	    sizeof(mask), &mask) == 0);
	if (CPU_COUNT(&mask) < 2)
		atf_tc_skip("needs at least two CPUs");
	owner_cpu = CPU_FFS(&mask) - 1;
	target_cpu = CPU_FLS(&mask) - 1;

	CPU_ZERO(&mask);
	CPU_SET(owner_cpu, &mask);
	ATF_REQUIRE(cpuset_setaffinity(CPU_LEVEL_WHICH, CPU_WHICH_PID, -1,
	    sizeof(mask), &mask) == 0);
}

/* Find a usable process-mode counting event, or skip. */
static const char *
counting_event(void)
{
	pmc_id_t id;
	int i;

	if (pmc_init() != 0)
		atf_tc_skip("hwpmc(4) is not available: %s", strerror(errno));

	for (i = 0; counting_events[i] != NULL; i++) {
		if (pmc_allocate(counting_events[i], PMC_MODE_TC, 0,
		    PMC_CPU_ANY, &id, 0) == 0) {
			ATF_REQUIRE(pmc_release(id) == 0);
			return (counting_events[i]);
		}
	}
	atf_tc_skip("no allocatable process-mode counting event "
	    "(no vPMU?)");
	return (NULL); /* not reached */
}

/* Fork a child that waits on wakefd, then spins on target_cpu. */
static pid_t
start_target(int *wakefd)
{
	cpuset_t mask;
	pid_t pid;
	int fd[2];
	char c;

	ATF_REQUIRE(pipe(fd) == 0);
	pid = fork();
	ATF_REQUIRE(pid != -1);
	if (pid == 0) {
		close(fd[1]);
		CPU_ZERO(&mask);
		CPU_SET(target_cpu, &mask);
		if (cpuset_setaffinity(CPU_LEVEL_WHICH, CPU_WHICH_PID, -1,
		    sizeof(mask), &mask) != 0)
			_exit(1);
		alarm(TARGET_LIFETIME);
		if (read(fd[0], &c, 1) != 1)
			_exit(1);
		for (;;)
			;
	}
	close(fd[0]);
	*wakefd = fd[1];
	return (pid);
}

static void
stop_target(pid_t pid)
{
	(void)kill(pid, SIGKILL);
	(void)waitpid(pid, NULL, 0);
}

/* Attach and start a counting PMC, then wake the target. */
static pmc_id_t
attach_and_start(const char *event, pid_t pid, int wakefd)
{
	pmc_id_t id;

	ATF_REQUIRE(pmc_allocate(event, PMC_MODE_TC, 0, PMC_CPU_ANY, &id,
	    0) == 0);
	ATF_REQUIRE(pmc_attach(id, pid) == 0);
	ATF_REQUIRE(pmc_start(id) == 0);
	ATF_REQUIRE(write(wakefd, "x", 1) == 1);
	/* Let the target load the PMC. */
	usleep(500 * 1000);
	return (id);
}

static double
now(void)
{
	struct timespec ts;

	ATF_REQUIRE(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
	return (ts.tv_sec + ts.tv_nsec / 1e9);
}

static void
check_elapsed(const char *what, double start)
{
	double elapsed;

	elapsed = now() - start;
	ATF_CHECK_MSG(elapsed < MAX_WAIT,
	    "%s took %.1f s: the owner waited for a busy target to switch "
	    "out", what, elapsed);
}

ATF_TC(release_busy_target);
ATF_TC_HEAD(release_busy_target, tc)
{
	atf_tc_set_md_var(tc, "descr",
	    "Releasing a PMC whose target has a CPU to itself does not wait "
	    "for the target to switch out");
}
ATF_TC_BODY(release_busy_target, tc)
{
	const char *event;
	pmc_id_t id;
	pid_t pid;
	double start;
	int wakefd;

	pick_cpus();
	event = counting_event();
	pid = start_target(&wakefd);
	id = attach_and_start(event, pid, wakefd);

	start = now();
	ATF_CHECK(pmc_release(id) == 0);
	check_elapsed("pmc_release()", start);

	stop_target(pid);
}

ATF_TC(detach_busy_target);
ATF_TC_HEAD(detach_busy_target, tc)
{
	atf_tc_set_md_var(tc, "descr",
	    "Detaching a PMC from its last target, which has a CPU to "
	    "itself, does not wait for the target to switch out");
}
ATF_TC_BODY(detach_busy_target, tc)
{
	const char *event;
	pmc_id_t id;
	pid_t pid;
	double start;
	int wakefd;

	pick_cpus();
	event = counting_event();
	pid = start_target(&wakefd);
	id = attach_and_start(event, pid, wakefd);

	start = now();
	ATF_CHECK(pmc_detach(id, pid) == 0);
	check_elapsed("pmc_detach()", start);
	ATF_CHECK(pmc_release(id) == 0);

	stop_target(pid);
}

ATF_TC(owner_exit_busy_target);
ATF_TC_HEAD(owner_exit_busy_target, tc)
{
	atf_tc_set_md_var(tc, "descr",
	    "An owner killed while its PMC is loaded on a target that has a "
	    "CPU to itself exits without waiting for the target");
}
ATF_TC_BODY(owner_exit_busy_target, tc)
{
	const char *event;
	pmc_id_t id;
	pid_t owner, pid;
	double start;
	int fd[2], wakefd;
	char c;

	pick_cpus();
	event = counting_event();
	pid = start_target(&wakefd);

	ATF_REQUIRE(pipe(fd) == 0);
	owner = fork();
	ATF_REQUIRE(owner != -1);
	if (owner == 0) {
		close(fd[0]);
		if (pmc_init() != 0 ||
		    pmc_allocate(event, PMC_MODE_TC, 0, PMC_CPU_ANY, &id,
		    0) != 0 || pmc_attach(id, pid) != 0 ||
		    pmc_start(id) != 0 || write(wakefd, "x", 1) != 1)
			_exit(1);
		(void)write(fd[1], "x", 1);
		for (;;)
			pause();
	}
	close(fd[1]);
	ATF_REQUIRE_MSG(read(fd[0], &c, 1) == 1,
	    "owner failed to set up its PMC");
	usleep(500 * 1000);

	start = now();
	ATF_REQUIRE(kill(owner, SIGKILL) == 0);
	ATF_REQUIRE(waitpid(owner, NULL, 0) == owner);
	check_elapsed("owner exit", start);

	stop_target(pid);
}

static void *
migrate(void *arg __unused)
{
	cpuset_t mask;
	int cpu;

	cpu = target_cpu;
	for (;;) {
		CPU_ZERO(&mask);
		CPU_SET(cpu, &mask);
		if (cpuset_setaffinity(CPU_LEVEL_WHICH, CPU_WHICH_TID, -1,
		    sizeof(mask), &mask) != 0)
			_exit(1);
		cpu = cpu == target_cpu ? owner_cpu : target_cpu;
	}
}

ATF_TC(group_release_stress);
ATF_TC_HEAD(group_release_stress, tc)
{
	atf_tc_set_md_var(tc, "descr",
	    "Release groups as target threads migrate");
	atf_tc_set_md_var(tc, "require.config", "pmc_stress");
	atf_tc_set_md_var(tc, "timeout", "1800");
}
ATF_TC_BODY(group_release_stress, tc)
{
	const char *event;
	pthread_t worker;
	pmc_id_t id;
	uint32_t gid;
	pid_t pid;
	int fd[2], i, pd, status;
	char ready;

	pick_cpus();
	event = counting_event();
	ATF_REQUIRE(pipe(fd) == 0);
	pid = pdfork(&pd, 0);
	ATF_REQUIRE(pid >= 0);
	if (pid == 0) {
		close(fd[0]);
		if (pthread_create(&worker, NULL, migrate, NULL) != 0 ||
		    write(fd[1], "x", 1) != 1)
			_exit(1);
		migrate(NULL);
	}
	close(fd[1]);
	ATF_REQUIRE(read(fd[0], &ready, 1) == 1);
	close(fd[0]);
	for (i = 0; i < 10000; i++) {
		ATF_REQUIRE(pmc_allocate_group(event, PMC_MODE_TC, 0,
		    PMC_CPU_ANY, &id, 0) == 0);
		ATF_REQUIRE(pmc_group_create(&gid) == 0);
		ATF_REQUIRE(pmc_group_add(gid, id, 1) == 0);
		ATF_REQUIRE(pmc_group_commit(gid) == 0);
		ATF_REQUIRE(pmc_attach(id, pid) == 0);
		ATF_REQUIRE(pmc_start(id) == 0);
		ATF_REQUIRE(pmc_release(id) == 0);
	}
	ATF_REQUIRE(pdkill(pd, SIGKILL) == 0);
	ATF_REQUIRE(waitpid(pid, &status, 0) == pid);
	ATF_REQUIRE(WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL);
	close(pd);
}

ATF_TP_ADD_TCS(tp)
{
	ATF_TP_ADD_TC(tp, group_release_stress);
	ATF_TP_ADD_TC(tp, release_busy_target);
	ATF_TP_ADD_TC(tp, detach_busy_target);
	ATF_TP_ADD_TC(tp, owner_exit_busy_target);

	return (atf_no_error());
}
