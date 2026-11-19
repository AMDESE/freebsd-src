/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2003-2008 Joseph Koshy
 * Copyright (c) 2007 The FreeBSD Foundation
 * Copyright (c) 2018 Matthew Macy
 * All rights reserved.
 *
 * Portions of this software were developed by A. Joseph Koshy under
 * sponsorship from the FreeBSD Foundation and Google, Inc.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/domainset.h>
#include <sys/eventhandler.h>
#include <sys/fail.h>
#include <sys/jail.h>
#include <sys/kernel.h>
#include <sys/kthread.h>
#include <sys/limits.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mount.h>
#include <sys/mutex.h>
#include <sys/pmc.h>
#include <sys/pmckern.h>
#include <sys/pmclog.h>
#include <sys/priv.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/resourcevar.h>
#include <sys/rwlock.h>
#include <sys/sched.h>
#include <sys/signalvar.h>
#include <sys/smp.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/sysent.h>
#include <sys/syslog.h>
#include <sys/taskqueue.h>
#include <sys/vnode.h>

#define	EXTERR_CATEGORY	EXTERR_CAT_HWPMC_MOD
#include <sys/exterrvar.h>

#include <sys/linker.h>		/* needs to be after <sys/malloc.h> */

#include <machine/atomic.h>
#include <machine/md_var.h>

#include <vm/vm.h>
#include <vm/vm_extern.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>
#include <vm/vm_object.h>

#include "hwpmc_soft.h"
#include "hwpmc_pmu.h"

CTASSERT(sizeof(struct pmc_group_member) == 16);
CTASSERT(sizeof(struct pmc_op_pmcgroupread) == 48);

#define PMC_EPOCH_ENTER()						\
    struct epoch_tracker pmc_et;					\
    epoch_enter_preempt(global_epoch_preempt, &pmc_et)

#define PMC_EPOCH_EXIT()						\
    epoch_exit_preempt(global_epoch_preempt, &pmc_et)

/*
 * Types
 */

/* See enum pmc_flags in hwpmc_pmu.h. */

/*
 * The offset in sysent where the syscall is allocated.
 */
static int pmc_syscall_num = NO_SYSCALL;

struct pmc_cpu		**pmc_pcpu;	 /* per-cpu state */
pmc_value_t		*pmc_pcpu_saved; /* saved PMC values: CSW handling */

#define	PMC_PCPU_SAVED(C, R)	pmc_pcpu_saved[(R) + md->pmd_npmc * (C)]

struct mtx_pool		*pmc_mtxpool;
static int		*pmc_pmcdisp;	 /* PMC row dispositions */

#define	PMC_ROW_DISP_IS_FREE(R)		(pmc_pmcdisp[(R)] == 0)
#define	PMC_ROW_DISP_IS_THREAD(R)	(pmc_pmcdisp[(R)] > 0)
#define	PMC_ROW_DISP_IS_STANDALONE(R)	(pmc_pmcdisp[(R)] < 0)

#define	PMC_MARK_ROW_FREE(R) do {					  \
	pmc_pmcdisp[(R)] = 0;						  \
} while (0)

#define	PMC_MARK_ROW_STANDALONE(R) do {					  \
	KASSERT(pmc_pmcdisp[(R)] <= 0, ("[pmc,%d] row disposition error", \
		    __LINE__));						  \
	atomic_add_int(&pmc_pmcdisp[(R)], -1);				  \
	KASSERT(pmc_pmcdisp[(R)] >= (-pmc_cpu_max_active()),		  \
		("[pmc,%d] row disposition error", __LINE__));		  \
} while (0)

#define	PMC_UNMARK_ROW_STANDALONE(R) do { 				  \
	atomic_add_int(&pmc_pmcdisp[(R)], 1);				  \
	KASSERT(pmc_pmcdisp[(R)] <= 0, ("[pmc,%d] row disposition error", \
		    __LINE__));						  \
} while (0)

#define	PMC_MARK_ROW_THREAD(R) do {					  \
	KASSERT(pmc_pmcdisp[(R)] >= 0, ("[pmc,%d] row disposition error", \
		    __LINE__));						  \
	atomic_add_int(&pmc_pmcdisp[(R)], 1);				  \
} while (0)

#define	PMC_UNMARK_ROW_THREAD(R) do {					  \
	atomic_add_int(&pmc_pmcdisp[(R)], -1);				  \
	KASSERT(pmc_pmcdisp[(R)] >= 0, ("[pmc,%d] row disposition error", \
		    __LINE__));						  \
} while (0)

/* various event handlers */
static eventhandler_tag	pmc_exit_tag, pmc_fork_tag, pmc_kld_load_tag,
    pmc_kld_unload_tag;

/* Module statistics */
struct pmc_driverstats pmc_stats;

/* Machine/processor dependent operations */
static struct pmc_mdep  *md;

/*
 * Hash tables mapping owner processes and target threads to PMCs.
 */
struct mtx pmc_processhash_mtx;		/* spin mutex */
static u_long pmc_processhashmask;
static LIST_HEAD(pmc_processhash, pmc_process) *pmc_processhash;

/*
 * Hash table of PMC owner descriptors.  This table is protected by
 * the shared PMC "sx" lock.
 */
static u_long pmc_ownerhashmask;
static LIST_HEAD(pmc_ownerhash, pmc_owner) *pmc_ownerhash;

/*
 * List of PMC owners with system-wide sampling PMCs.
 */
static CK_LIST_HEAD(, pmc_owner) pmc_ss_owners;

/*
 * List of free thread entries. This is protected by the spin
 * mutex.
 */
static struct mtx pmc_threadfreelist_mtx;	/* spin mutex */
static LIST_HEAD(, pmc_thread) pmc_threadfreelist;
static int pmc_threadfreelist_entries = 0;
#define	THREADENTRY_SIZE	(sizeof(struct pmc_thread) +		\
    (md->pmd_npmc * sizeof(struct pmc_threadpmcstate)))

/*
 * Task to free thread descriptors
 */
static struct task free_task;

/*
 * A map of row indices to classdep structures.
 */
static struct pmc_classdep **pmc_rowindex_to_classdep;

/*
 * Prototypes
 */

#ifdef HWPMC_DEBUG
static int	pmc_debugflags_sysctl_handler(SYSCTL_HANDLER_ARGS);
static int	pmc_debugflags_parse(char *newstr, char *fence);
static int	pmc_test_gate_sysctl_handler(SYSCTL_HANDLER_ARGS);
static int	pmc_test_handle_failpoint_sysctl_handler(SYSCTL_HANDLER_ARGS);
static int	pmc_test_group_state_sysctl_handler(SYSCTL_HANDLER_ARGS);
static int	pmc_test_inject_kernel_sample_sysctl_handler(
		    SYSCTL_HANDLER_ARGS);
static int	pmc_test_pause_system_start_group_state_sysctl_handler(
		    SYSCTL_HANDLER_ARGS);
static int	pmc_test_pause_system_start_sample_counts_sysctl_handler(
		    SYSCTL_HANDLER_ARGS);
static int	pmc_test_residual_state_sysctl_handler(SYSCTL_HANDLER_ARGS);
static int	pmc_test_sample_counts_sysctl_handler(SYSCTL_HANDLER_ARGS);
#endif

static void	pmc_multipart_add(struct pmc_sample *ps, int type,
    int length);
static void	pmc_multipart_copydata(struct pmc_sample *ps,
    struct pmc_multipart *mp);

static int	load(struct module *module, int cmd, void *arg);
static int	pmc_add_sample(ring_type_t ring, struct pmc *pm,
    struct trapframe *tf, struct pmc_multipart *mp);
static void	pmc_add_thread_descriptors_from_proc(struct proc *p,
    struct pmc_process *pp);
int	pmc_attach_process(struct proc *p, struct pmc *pm);
static struct pmc *pmc_allocate_pmc_descriptor(void);
static struct pmc_owner *pmc_allocate_owner_descriptor(struct proc *p);
static int	pmc_attach_one_process(struct proc *p, struct pmc *pm);
static bool	pmc_can_allocate_row(int ri, enum pmc_mode mode);
static bool	pmc_can_allocate_rowindex(struct proc *p, unsigned int ri,
    int cpu);
static void	pmc_capture_user_callchain(int cpu, int soft,
    struct trapframe *tf);
static void	pmc_cleanup(void);
static int	pmc_detach_process(struct proc *p, struct pmc *pm,
    struct pmc_processhash *dead);
static int	pmc_detach_one_process(struct proc *p, struct pmc *pm,
    struct pmc_processhash *dead);
static void	pmc_destroy_owner_descriptor(struct pmc_owner *po);
static void	pmc_destroy_pmc_descriptor(struct pmc *pm);
static void	pmc_destroy_process_descriptor(struct pmc_process *pp);
static void	pmc_reclaim_pmc_from_cpu(struct pmc *pm,
    struct pmc_process *pp, int cpu);
static struct pmc_owner *pmc_find_owner_descriptor(struct proc *p);
static int	pmc_find_pmc(pmc_id_t pmcid, struct pmc **pm);
static struct pmc *pmc_find_pmc_descriptor_in_process(struct pmc_owner *po,
    pmc_id_t pmc);
static struct pmc_process *pmc_find_process_descriptor(struct proc *p,
    uint32_t mode);
static struct pmc_thread *pmc_find_thread_descriptor(struct pmc_process *pp,
    struct thread *td, uint32_t mode);
static void	pmc_force_context_switch(void);
static void	pmc_force_switch_out(struct pmc *pm);
static void	pmc_link_target_process(struct pmc *pm,
    struct pmc_process *pp);
#ifdef SMP
static void	pmc_load_running_threads(struct pmc *pm);
#endif
static void	pmc_log_all_process_mappings(struct pmc_owner *po);
static void	pmc_log_kernel_mappings(struct pmc *pm);
static void	pmc_log_process_mappings(struct pmc_owner *po, struct proc *p);
static bool	pmc_group_needs_mapping(pmu_group_t *pg);
static void	pmc_log_group_mapping(struct pmc_process *pp, pid_t pid,
    uintfptr_t start, uintfptr_t end, const char *path);
static void	pmc_maybe_remove_owner(struct pmc_owner *po);
static struct proc *pmc_next_descendant(struct proc *top, struct proc *p);
static void	pmc_post_callchain_callback(void);
static void	pmc_process_allproc(struct pmc *pm);
static void	pmc_process_csw_start_all(int cpu);
static void	pmc_process_csw_stop_all(int cpu);
static void	pmc_process_csw_in(struct thread *td);
static void	pmc_process_csw_in_flags(struct thread *td, bool reload);
static void	pmc_process_csw_out(struct thread *td);
static void	pmc_process_exec(struct thread *td,
    struct pmckern_procexec *pk);
static void	pmc_process_exit(void *arg, struct proc *p);
static void	pmc_process_fork(void *arg, struct proc *p1,
    struct proc *p2, int n);
static void	pmc_process_proccreate(struct proc *p);
static void	pmc_process_samples(int cpu, ring_type_t soft);
static void	pmc_process_threadcreate(struct thread *td);
static void	pmc_process_threadexit(struct thread *td);
static void	pmc_process_thread_add(struct thread *td);
static void	pmc_process_thread_delete(struct thread *td);
static void	pmc_process_thread_userret(struct thread *td);
static void	pmc_reclaim_processes(struct pmc_processhash *dead);
static void	pmc_release_pmc_descriptor(struct pmc *pmc);
static void	pmc_release_pmu_group(pmu_group_t *pg);
static void	pmc_remove_owner(struct pmc_owner *po);
static void	pmc_remove_process_descriptor(struct pmc_process *pp);
static int	pmc_start(struct pmc *pm);
static int	pmc_stop(struct pmc *pm);
static int	pmc_syscall_handler(struct thread *td, void *syscall_args);
static void	pmc_runcount_add(struct pmc *pm, int64_t delta);
static struct pmc_thread *pmc_thread_descriptor_pool_alloc(void);
static void	pmc_thread_descriptor_pool_drain(void);
static void	pmc_thread_descriptor_pool_free(struct pmc_thread *pt);
static void	pmc_unlink_target_process(struct pmc *pmc,
    struct pmc_process *pp);
static void	pmc_wait_for_readers(void);

static int	generic_switch_in(struct pmc_cpu *pc, struct pmc_process *pp);
static int	generic_switch_out(struct pmc_cpu *pc, struct pmc_process *pp);
static struct pmc_mdep *pmc_generic_cpu_initialize(void);
static void	pmc_generic_cpu_finalize(struct pmc_mdep *md);

/*
 * Kernel tunables and sysctl(8) interface.
 */

SYSCTL_DECL(_kern_hwpmc);
SYSCTL_NODE(_kern_hwpmc, OID_AUTO, stats, CTLFLAG_RW | CTLFLAG_MPSAFE, 0,
    "HWPMC stats");

/* Stats. */
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, intr_ignored, CTLFLAG_RW,
    &pmc_stats.pm_intr_ignored,
    "# of interrupts ignored");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, intr_processed, CTLFLAG_RW,
    &pmc_stats.pm_intr_processed,
    "# of interrupts processed");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, intr_bufferfull, CTLFLAG_RW,
    &pmc_stats.pm_intr_bufferfull,
    "# of interrupts where buffer was full");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, syscalls, CTLFLAG_RW,
    &pmc_stats.pm_syscalls,
    "# of syscalls");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, syscall_errors, CTLFLAG_RW,
    &pmc_stats.pm_syscall_errors,
    "# of syscall_errors");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, buffer_requests, CTLFLAG_RW,
    &pmc_stats.pm_buffer_requests,
    "# of buffer requests");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, buffer_requests_failed,
    CTLFLAG_RW, &pmc_stats.pm_buffer_requests_failed,
    "# of buffer requests which failed");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, log_sweeps, CTLFLAG_RW,
    &pmc_stats.pm_log_sweeps,
    "# of times samples were processed");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, merges, CTLFLAG_RW,
    &pmc_stats.pm_merges,
    "# of times kernel stack was found for user trace");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, overwrites, CTLFLAG_RW,
    &pmc_stats.pm_overwrites,
    "# of times a sample was overwritten before being logged");
SYSCTL_COUNTER_U64(_kern_hwpmc_stats, OID_AUTO, group_fork_attach_failures,
    CTLFLAG_RW, &pmc_stats.pm_group_fork_attach_failures,
    "# of groups a fork could not follow, leaving the child unmonitored");

static int pmc_callchaindepth = PMC_CALLCHAIN_DEPTH;
SYSCTL_INT(_kern_hwpmc, OID_AUTO, callchaindepth, CTLFLAG_RDTUN,
    &pmc_callchaindepth, 0,
    "depth of call chain records");

char pmc_cpuid[PMC_CPUID_LEN];
SYSCTL_STRING(_kern_hwpmc, OID_AUTO, cpuid, CTLFLAG_RD,
    pmc_cpuid, 0,
    "cpu version string");

#ifdef HWPMC_DEBUG
struct pmc_test_gate {
	u_int	ptg_request;
	u_int	ptg_ack;
};

struct pmc_test_handle_failpoint {
	u_int	pth_request;
	u_int	pth_ack;
};

struct pmc_test_sample_counts {
	uint64_t	ptsc_handle;
	uint32_t	ptsc_pid;
	uint32_t	ptsc_tid;
	uint64_t	ptsc_accepted;
	uint64_t	ptsc_emitted;
	uint64_t	ptsc_dropped;
	uint64_t	ptsc_run_refs;
};

struct pmc_test_group_state {
	uint64_t	ptgs_handle;
	uint32_t	ptgs_running;
	uint32_t	ptgs_assigned;
	uint32_t	ptgs_sys_listed;
	uint32_t	ptgs_sscounted;
	uint32_t	ptgs_nevents;
	uint32_t	ptgs_running_members;
	uint32_t	ptgs_stopped_members;
	uint32_t	ptgs_allocated_members;
};

enum pmc_test_residual_operation {
	PMC_TEST_RESIDUAL_GET_SAVED = 1,
	PMC_TEST_RESIDUAL_GET_LIVE,
	PMC_TEST_RESIDUAL_SET_LIVE,
	PMC_TEST_RESIDUAL_SET_SAVED
};

enum pmc_test_residual_kind {
	PMC_TEST_RESIDUAL_UNINITIALIZED,
	PMC_TEST_RESIDUAL_VALID,
	PMC_TEST_RESIDUAL_OVERFLOW_PENDING
};

struct pmc_test_residual_query {
	uint64_t	ptrq_handle;
	uint64_t	ptrq_value;
	uint32_t	ptrq_pid;
	uint32_t	ptrq_tid;
	uint32_t	ptrq_operation;
	uint32_t	ptrq_state;
	uint32_t	ptrq_assigned;
	uint32_t	ptrq_reserved;
};

struct pmc_debugflags pmc_debugflags = PMC_DEBUG_DEFAULT_FLAGS;
char	pmc_debugstr[PMC_DEBUG_STRSIZE];
static counter_u64_t pmc_test_counters[PMC_TEST_COUNTER_COUNT];
static struct pmc_test_gate pmc_test_hold_resident;
static struct pmc_test_gate pmc_test_hold_evicted;
static struct pmc_test_gate pmc_test_pause_descendants;
static struct pmc_test_gate pmc_test_descendants_exit;
static struct pmc_test_gate pmc_test_pause_system_start;
static struct pmc_test_gate pmc_test_pause_system_start_inject;
static struct pmc_test_gate pmc_test_pause_sample;
static struct pmc_test_handle_failpoint pmc_test_fail_callchain_log;
static struct mtx pmc_test_pause_mtx;
MTX_SYSINIT(pmc_test_pause_mtx, &pmc_test_pause_mtx, "pmc-test-pause",
    MTX_DEF);
static struct pmc_test_group_state pmc_test_pause_system_start_state;
static struct pmc_test_sample_counts pmc_test_pause_system_start_samples;
static struct pmc *pmc_test_pause_system_start_leader;
static u_int pmc_test_pause_descendants_targets;
static u_int pmc_test_pause_system_start_count;
static u_int pmc_test_pause_sample_schedule_out_ack;

TUNABLE_STR(PMC_SYSCTL_NAME_PREFIX "debugflags", pmc_debugstr,
    sizeof(pmc_debugstr));
SYSCTL_PROC(_kern_hwpmc, OID_AUTO, debugflags,
    CTLTYPE_STRING | CTLFLAG_RWTUN | CTLFLAG_NOFETCH | CTLFLAG_MPSAFE,
    0, 0, pmc_debugflags_sysctl_handler, "A",
    "debug flags");

SYSCTL_NODE(_kern_hwpmc, OID_AUTO, test, CTLFLAG_RW | CTLFLAG_MPSAFE, 0,
    "HWPMC deterministic test support");
SYSCTL_COUNTER_U64(_kern_hwpmc_test, OID_AUTO, live_pmc_targets, CTLFLAG_RD,
    &pmc_test_counters[PMC_TEST_LIVE_PMC_TARGETS],
    "live pmc_target objects");
SYSCTL_COUNTER_U64(_kern_hwpmc_test, OID_AUTO, live_group_targets, CTLFLAG_RD,
    &pmc_test_counters[PMC_TEST_LIVE_GROUP_TARGETS],
    "live pmu_group_target objects");
SYSCTL_COUNTER_U64(_kern_hwpmc_test, OID_AUTO, live_target_processes,
    CTLFLAG_RD, &pmc_test_counters[PMC_TEST_LIVE_TARGET_PROCESSES],
    "live target pmc_process descriptors");
SYSCTL_COUNTER_U64(_kern_hwpmc_test, OID_AUTO, live_residual_entries,
    CTLFLAG_RD, &pmc_test_counters[PMC_TEST_LIVE_RESIDUAL_ENTRIES],
    "live saved per-thread residual entries");
SYSCTL_COUNTER_U64(_kern_hwpmc_test, OID_AUTO, live_rotation_refs, CTLFLAG_RD,
    &pmc_test_counters[PMC_TEST_LIVE_ROTATION_REFS],
    "active rotation references");
SYSCTL_COUNTER_U64(_kern_hwpmc_test, OID_AUTO, live_run_refs, CTLFLAG_RD,
    &pmc_test_counters[PMC_TEST_LIVE_RUN_REFS],
    "nonzero PMC run-count references");
static SYSCTL_NODE(_debug_fail_point, OID_AUTO, hwpmc,
    CTLFLAG_RW | CTLFLAG_MPSAFE, 0,
    "HWPMC deterministic test fail points");
KFAIL_POINT_DEFINE(_debug_fail_point_hwpmc, group_target_alloc,
    FAIL_POINT_NONSLEEPABLE);
static KFAIL_POINT_DEFINE(_debug_fail_point_hwpmc, target_link_alloc,
    FAIL_POINT_NONSLEEPABLE);
static KFAIL_POINT_DEFINE(_debug_fail_point_hwpmc, attach_authorization,
    FAIL_POINT_NONSLEEPABLE);
KFAIL_POINT_DEFINE(_debug_fail_point_hwpmc, system_start,
    FAIL_POINT_NONSLEEPABLE);

static void
pmc_test_failpoints_fini(void *arg __unused)
{
	struct fail_point *fps[] = {
		&_FAIL_POINT_NAME(group_target_alloc),
		&_FAIL_POINT_NAME(target_link_alloc),
		&_FAIL_POINT_NAME(attach_authorization),
		&_FAIL_POINT_NAME(system_start),
	};
	size_t i;

	/*
	 * SYSUNINIT runs after linker_file_unregister_sysctls(), so no sysctl
	 * handler can race here.  Clear fp_setting before fail_point_destroy()
	 * because fail_point_drain() restores a non-NULL fp_setting and leaves
	 * an armed entry on fp_setting_garbage after module unload.
	 */
	for (i = 0; i < nitems(fps); i++) {
		fps[i]->fp_setting = NULL;
		fail_point_destroy(fps[i]);
	}
}
SYSUNINIT(pmc_test_failpoints, SI_SUB_KLD, SI_ORDER_ANY,
    pmc_test_failpoints_fini, NULL);
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, hold_group_resident,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE, &pmc_test_hold_resident, 0,
    pmc_test_gate_sysctl_handler, "IU",
    "group ID to keep resident; zero disables");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, hold_group_resident_ack, CTLFLAG_RD,
    &pmc_test_hold_resident.ptg_ack, 0,
    "group ID observed resident and held");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, hold_group_evicted,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE, &pmc_test_hold_evicted, 0,
    pmc_test_gate_sysctl_handler, "IU",
    "group ID to keep evicted; zero disables");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, hold_group_evicted_ack, CTLFLAG_RD,
    &pmc_test_hold_evicted.ptg_ack, 0,
    "group ID observed evicted and held");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, pause_descendants_attach,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE, &pmc_test_pause_descendants, 0,
    pmc_test_gate_sysctl_handler, "IU",
    "Group ID to pause after descendant enumeration (zero releases). "
    "Holds pmc_sx and proctree_lock for up to 30 s and stops fork and exit on "
    "the whole system. For HWPMC_DEBUG kernels only.");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_descendants_attach_ack,
    CTLFLAG_RD, &pmc_test_pause_descendants.ptg_ack, 0,
    "group ID paused after descendant enumeration");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_descendants_target_count,
    CTLFLAG_RD, &pmc_test_pause_descendants_targets, 0,
    "number of targets in the paused descendants snapshot");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, descendants_exit_pid,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE, &pmc_test_descendants_exit, 0,
    pmc_test_gate_sysctl_handler, "IU",
    "pid whose process-exit entry should be acknowledged; zero disables");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, descendants_exit_ack, CTLFLAG_RD,
    &pmc_test_descendants_exit.ptg_ack, 0,
    "pid observed after the process-exit P_HWPMC snapshot");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, pause_system_start_after_first,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE,
    &pmc_test_pause_system_start, 0, pmc_test_gate_sysctl_handler, "IU",
    "Group ID to pause after its first system member starts (zero releases). "
    "Holds pmc_sx for up to 30 s. For HWPMC_DEBUG kernels only.");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_system_start_after_first_ack,
    CTLFLAG_RD, &pmc_test_pause_system_start.ptg_ack, 0,
    "group ID paused after its first system member started");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_system_start_member_count,
    CTLFLAG_RD, &pmc_test_pause_system_start_count, 0,
    "number of system-group members started at the pause");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, pause_system_start_group_state,
    CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_MPSAFE, 0, 0,
    pmc_test_pause_system_start_group_state_sysctl_handler,
    "S,pmc_test_group_state",
    "Captured group state at the first-member system start pause");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, pause_system_start_sample_counts,
    CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_MPSAFE, 0, 0,
    pmc_test_pause_system_start_sample_counts_sysctl_handler,
    "S,pmc_test_sample_counts",
    "Leader sample counts during or at exit of the first-member system start "
    "pause");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, pause_system_start_inject_sample,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE,
    &pmc_test_pause_system_start_inject, 0, pmc_test_gate_sysctl_handler, "IU",
    "Group ID that gets one leader kernel sample at the first-member system "
    "start pause (zero disables)");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_system_start_inject_sample_ack,
    CTLFLAG_RD, &pmc_test_pause_system_start_inject.ptg_ack, 0,
    "Group ID whose leader kernel sample was written at the first-member "
    "system start pause");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, pause_sample_worker,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE, &pmc_test_pause_sample, 0,
    pmc_test_gate_sysctl_handler, "IU",
    "group ID whose accepted sample worker is paused; zero releases");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_sample_worker_ack, CTLFLAG_RD,
    &pmc_test_pause_sample.ptg_ack, 0,
    "group ID with an accepted sample held before worker consumption");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, pause_sample_schedule_out_ack,
    CTLFLAG_RD, &pmc_test_pause_sample_schedule_out_ack, 0,
    "paused-sample group ID observed in system schedule-out");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, fail_callchain_log_handle,
    CTLTYPE_UINT | CTLFLAG_RW | CTLFLAG_MPSAFE,
    &pmc_test_fail_callchain_log, 0,
    pmc_test_handle_failpoint_sysctl_handler, "IU",
    "PMC handle whose next callchain log reservation fails");
SYSCTL_UINT(_kern_hwpmc_test, OID_AUTO, fail_callchain_log_handle_ack,
    CTLFLAG_RD, &pmc_test_fail_callchain_log.pth_ack, 0,
    "PMC handle whose callchain log reservation was failed");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, sample_counts,
    CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_MPSAFE, 0, 0,
    pmc_test_sample_counts_sysctl_handler, "S,pmc_test_sample_counts",
    "write a PMC handle and read accepted/emitted/dropped sample counts");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, inject_kernel_sample,
    CTLTYPE_U64 | CTLFLAG_WR | CTLFLAG_MPSAFE, 0, 0,
    pmc_test_inject_kernel_sample_sysctl_handler, "QU",
    "write a sampling PMC handle to emit one kernel-mode callchain record");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, group_state,
    CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_MPSAFE, 0, 0,
    pmc_test_group_state_sysctl_handler, "S,pmc_test_group_state",
    "write a leader handle and read logical and resident group state");
SYSCTL_PROC(_kern_hwpmc_test, OID_AUTO, residual_state,
    CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_MPSAFE, 0, 0,
    pmc_test_residual_state_sysctl_handler, "S,pmc_test_residual_query",
    "write a sampling handle, PID, TID, and operation to inspect or inject "
    "test residual state");

static int
pmc_test_gate_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_gate *gate;
	u_int value;
	int error;

	gate = arg1;
	value = atomic_load_acq_int(&gate->ptg_request);
	error = sysctl_handle_32(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);

	if (gate == &pmc_test_pause_system_start) {
		mtx_lock(&pmc_test_pause_mtx);
		atomic_store_rel_int(&gate->ptg_ack, 0);
		atomic_store_rel_int(&pmc_test_pause_system_start_count, 0);
		if (value != 0) {
			memset(&pmc_test_pause_system_start_state, 0,
			    sizeof(pmc_test_pause_system_start_state));
			memset(&pmc_test_pause_system_start_samples, 0,
			    sizeof(pmc_test_pause_system_start_samples));
		}
		atomic_store_rel_int(&gate->ptg_request, value);
		wakeup(&gate->ptg_request);
		mtx_unlock(&pmc_test_pause_mtx);
		return (0);
	}
	atomic_store_rel_int(&gate->ptg_ack, 0);
	if (gate == &pmc_test_pause_descendants)
		atomic_store_rel_int(&pmc_test_pause_descendants_targets, 0);
	if (gate == &pmc_test_pause_sample)
		atomic_store_rel_int(&pmc_test_pause_sample_schedule_out_ack, 0);
	atomic_store_rel_int(&gate->ptg_request, value);
	wakeup(&gate->ptg_request);
	return (0);
}

static int
pmc_test_handle_failpoint_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_handle_failpoint *failpoint;
	u_int value;
	int error;

	failpoint = arg1;
	value = atomic_load_acq_int(&failpoint->pth_request);
	error = sysctl_handle_32(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);

	atomic_store_rel_int(&failpoint->pth_ack, PMC_ID_INVALID);
	atomic_store_rel_int(&failpoint->pth_request, value);
	return (0);
}

void
pmc_test_counter_add(enum pmc_test_counter counter, int64_t delta)
{

	KASSERT((u_int)counter < PMC_TEST_COUNTER_COUNT,
	    ("invalid hwpmc test counter %d", counter));
	counter_u64_add(pmc_test_counters[counter], delta);
}

static bool
pmc_test_group_gate_match(struct pmc_test_gate *gate, pmu_group_t *pg,
    bool assigned)
{
	u_int group_id;

	if (pg == NULL || pg->pg_assigned != assigned)
		return (false);
	group_id = atomic_load_acq_int(&gate->ptg_request);
	if (group_id == 0 || group_id != pg->pg_id)
		return (false);
	atomic_store_rel_int(&gate->ptg_ack, group_id);
	return (true);
}

bool
pmc_test_group_hold_resident(pmu_group_t *pg)
{

	return (pmc_test_group_gate_match(&pmc_test_hold_resident, pg, true));
}

bool
pmc_test_group_hold_evicted(pmu_group_t *pg)
{

	return (pmc_test_group_gate_match(&pmc_test_hold_evicted, pg, false));
}

void
pmc_test_descendants_attach_pause(pmu_group_t *pg, u_int ntargets)
{
	sbintime_t deadline, now;
	u_int group_id;
	int error;

	if (pg == NULL)
		return;
	group_id = atomic_load_acq_int(&pmc_test_pause_descendants.ptg_request);
	if (group_id == 0 || group_id != pg->pg_id)
		return;

	atomic_store_rel_int(&pmc_test_pause_descendants_targets, ntargets);
	atomic_store_rel_int(&pmc_test_pause_descendants.ptg_ack, group_id);
	deadline = getsbinuptime() + 30 * SBT_1S;
	while (atomic_load_acq_int(
	    &pmc_test_pause_descendants.ptg_request) == group_id) {
		now = getsbinuptime();
		if (now >= deadline) {
			(void)atomic_cmpset_int(
			    &pmc_test_pause_descendants.ptg_request,
			    group_id, 0);
			break;
		}
		error = tsleep_sbt(&pmc_test_pause_descendants.ptg_request,
		    PCATCH, "pmctatt", MIN(SBT_1S, deadline - now), 0, 0);
		if (error == EINTR || error == ERESTART) {
			(void)atomic_cmpset_int(
			    &pmc_test_pause_descendants.ptg_request,
			    group_id, 0);
			break;
		}
	}
}

void
pmc_test_descendants_exit_observed(struct proc *p)
{
	u_int pid;

	pid = atomic_load_acq_int(&pmc_test_descendants_exit.ptg_request);
	if (pid != 0 && pid == (u_int)p->p_pid)
		atomic_store_rel_int(&pmc_test_descendants_exit.ptg_ack, pid);
}

static void
pmc_test_capture_group_state_locked(pmu_group_t *pg,
    struct pmc_test_group_state *state)
{
	pmu_event_t *pe;

	sx_assert(&pmc_sx, SX_XLOCKED);
	memset(state, 0, sizeof(*state));
	if (pg == NULL || pg->pg_leader == NULL ||
	    pg->pg_leader->pe_pmc == NULL)
		return;
	state->ptgs_handle = pg->pg_leader->pe_pmc->pm_handle;
	state->ptgs_running = pg->pg_running;
	state->ptgs_assigned = pg->pg_assigned;
	state->ptgs_sys_listed = pg->pg_sys_listed;
	state->ptgs_sscounted = pg->pg_sscounted;
	state->ptgs_nevents = pg->pg_nevents;
	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		if (pe->pe_pmc->pm_state == PMC_STATE_RUNNING)
			state->ptgs_running_members++;
		else if (pe->pe_pmc->pm_state == PMC_STATE_STOPPED)
			state->ptgs_stopped_members++;
		else if (pe->pe_pmc->pm_state == PMC_STATE_ALLOCATED)
			state->ptgs_allocated_members++;
	}
}

static int
pmc_test_capture_sample_counts(struct pmc *pm,
    struct pmc_test_sample_counts *counts)
{
	pmu_event_t *pe;

	memset(counts, 0, sizeof(*counts));
	if (pm == NULL)
		return (EINVAL);
	pe = pmu_event_from_pmc(pm);
	if (pe == NULL)
		return (EINVAL);
	counts->ptsc_handle = pm->pm_handle;
	counts->ptsc_pid = atomic_load_acq_int(&pe->pe_test_sample_pid);
	counts->ptsc_tid = atomic_load_acq_int(&pe->pe_test_sample_tid);
	counts->ptsc_accepted = counter_u64_fetch(pe->pe_samples);
	counts->ptsc_emitted = counter_u64_fetch(pe->pe_samples_emitted);
	counts->ptsc_dropped = counter_u64_fetch(pe->pe_samples_dropped);
	counts->ptsc_run_refs = counter_u64_fetch(pm->pm_runcount);
	return (0);
}

static int
pmc_test_inject_kernel_sample_locked(struct pmc *pm)
{
	struct pmc_sample sample;
	uintptr_t pc;
	int error;

	sx_assert(&pmc_sx, SX_XLOCKED);
	if (pm == NULL ||
	    !PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)) ||
	    pm->pm_state != PMC_STATE_RUNNING ||
	    pm->pm_owner == NULL ||
	    (pm->pm_owner->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
		return (EINVAL);

	error = 0;
	pc = (uintptr_t)pmc_test_inject_kernel_sample_locked;
	memset(&sample, 0, sizeof(sample));
	sample.ps_nsamples = 1;
	sample.ps_tid = 0;
	sample.ps_pid = -1;
	sample.ps_td = curthread;
	sample.ps_pmc = pm;
	sample.ps_pc = &pc;
	spinlock_enter();
	sample.ps_cpu = curcpu;
	sample.ps_tsc = pmc_rdtsc();
	if (!pmclog_process_callchain(pm, &sample))
		error = ENOMEM;
	spinlock_exit();
	return (error);
}

void
pmc_test_system_start_pause(pmu_group_t *pg, u_int nstarted)
{
	struct pmc_test_group_state state;
	struct pmc_test_sample_counts counts;
	struct pmc *leader;
	sbintime_t deadline, now;
	u_int group_id, inject_id;
	int error;

	sx_assert(&pmc_sx, SX_XLOCKED);
	if (pg == NULL || nstarted != 1)
		return;
	group_id =
	    atomic_load_acq_int(&pmc_test_pause_system_start.ptg_request);
	if (group_id == 0 || group_id != pg->pg_id)
		return;

	leader = pg->pg_leader != NULL ? pg->pg_leader->pe_pmc : NULL;
	pmc_test_capture_group_state_locked(pg, &state);
	(void)pmc_test_capture_sample_counts(leader, &counts);

	inject_id = atomic_load_acq_int(
	    &pmc_test_pause_system_start_inject.ptg_request);
	if (inject_id != 0 && inject_id == group_id &&
	    pmc_test_inject_kernel_sample_locked(leader) == 0) {
		atomic_store_rel_int(
		    &pmc_test_pause_system_start_inject.ptg_ack, group_id);
	}

	mtx_lock(&pmc_test_pause_mtx);
	pmc_test_pause_system_start_state = state;
	pmc_test_pause_system_start_samples = counts;
	pmc_test_pause_system_start_leader = leader;

	atomic_store_rel_int(&pmc_test_pause_system_start_count, nstarted);
	atomic_store_rel_int(&pmc_test_pause_system_start.ptg_ack, group_id);
	deadline = getsbinuptime() + 30 * SBT_1S;
	while (atomic_load_acq_int(
	    &pmc_test_pause_system_start.ptg_request) == group_id) {
		now = getsbinuptime();
		if (now >= deadline) {
			(void)atomic_cmpset_int(
			    &pmc_test_pause_system_start.ptg_request,
			    group_id, 0);
			break;
		}
		error = msleep_sbt(&pmc_test_pause_system_start.ptg_request,
		    &pmc_test_pause_mtx, PCATCH, "pmctsst",
		    MIN(SBT_1S, deadline - now), 0, 0);
		if (error == EINTR || error == ERESTART) {
			(void)atomic_cmpset_int(
			    &pmc_test_pause_system_start.ptg_request,
			    group_id, 0);
			break;
		}
	}

	(void)pmc_test_capture_sample_counts(leader, &counts);
	pmc_test_pause_system_start_samples = counts;
	pmc_test_pause_system_start_leader = NULL;
	mtx_unlock(&pmc_test_pause_mtx);
}

void
pmc_test_sample_accepted(struct pmc *pm, uint32_t pid, uint32_t tid)
{
	pmu_event_t *pe;
	pmu_group_t *pg;
	u_int group_id;

	pe = pmu_event_from_pmc(pm);
	if (pe == NULL || pe->pe_group == NULL)
		return;
	pg = pe->pe_group;
	group_id = atomic_load_acq_int(&pmc_test_pause_sample.ptg_request);
	if (group_id != 0 && group_id == pg->pg_id) {
		atomic_store_rel_int(&pe->pe_test_sample_pid, pid);
		atomic_store_rel_int(&pe->pe_test_sample_tid, tid);
		atomic_store_rel_int(&pmc_test_pause_sample.ptg_ack, group_id);
	}
}

bool
pmc_test_sample_worker_paused(struct pmc *pm)
{
	pmu_group_t *pg;
	u_int group_id;

	pg = pmu_group_from_pmc(pm);
	if (pg == NULL)
		return (false);
	group_id = atomic_load_acq_int(&pmc_test_pause_sample.ptg_request);
	return (group_id != 0 && group_id == pg->pg_id &&
	    atomic_load_acq_int(&pmc_test_pause_sample.ptg_ack) == group_id);
}

void
pmc_test_sample_schedule_out(pmu_group_t *pg)
{
	u_int group_id;

	if (pg == NULL)
		return;
	group_id = atomic_load_acq_int(&pmc_test_pause_sample.ptg_request);
	if (group_id != 0 && group_id == pg->pg_id &&
	    atomic_load_acq_int(&pmc_test_pause_sample.ptg_ack) == group_id)
		atomic_store_rel_int(&pmc_test_pause_sample_schedule_out_ack,
		    group_id);
}

bool
pmc_test_callchain_log_should_fail(struct pmc *pm)
{
	u_int handle;

	handle = pm->pm_handle;
	if (handle == PMC_ID_INVALID ||
	    atomic_load_acq_int(&pmc_test_fail_callchain_log.pth_request) !=
	    handle)
		return (false);
	if (!atomic_cmpset_int(&pmc_test_fail_callchain_log.pth_request,
	    handle, PMC_ID_INVALID))
		return (false);
	atomic_store_rel_int(&pmc_test_fail_callchain_log.pth_ack, handle);
	return (true);
}

void
pmc_test_sample_dropped(struct pmc *pm)
{
	pmu_event_t *pe;

	pe = pmu_event_from_pmc(pm);
	if (pe != NULL)
		counter_u64_add(pe->pe_samples_dropped, 1);
}

void
pmc_test_sample_done(struct pmc *pm, bool emitted)
{
	pmu_event_t *pe;

	pe = pmu_event_from_pmc(pm);
	if (pe == NULL)
		return;
	counter_u64_add(emitted ? pe->pe_samples_emitted :
	    pe->pe_samples_dropped, 1);
}

static int
pmc_test_inject_kernel_sample_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc *pm;
	uint64_t handle;
	int error;

	if (req->newptr == NULL || req->newlen != sizeof(handle))
		return (EINVAL);
	error = SYSCTL_IN(req, &handle, sizeof(handle));
	if (error != 0)
		return (error);
	if ((uint64_t)(pmc_id_t)handle != handle)
		return (EINVAL);

	sx_xlock(&pmc_sx);
	error = pmc_find_pmc((pmc_id_t)handle, &pm);
	if (error == 0)
		error = pmc_test_inject_kernel_sample_locked(pm);
	sx_xunlock(&pmc_sx);
	return (error);
}

static int
pmc_test_pause_system_start_group_state_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_group_state state;

	mtx_lock(&pmc_test_pause_mtx);
	state = pmc_test_pause_system_start_state;
	mtx_unlock(&pmc_test_pause_mtx);
	return (SYSCTL_OUT(req, &state, sizeof(state)));
}

static int
pmc_test_pause_system_start_sample_counts_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_sample_counts counts;

	mtx_lock(&pmc_test_pause_mtx);
	if (pmc_test_pause_system_start_leader != NULL)
		(void)pmc_test_capture_sample_counts(
		    pmc_test_pause_system_start_leader, &counts);
	else
		counts = pmc_test_pause_system_start_samples;
	mtx_unlock(&pmc_test_pause_mtx);
	return (SYSCTL_OUT(req, &counts, sizeof(counts)));
}

static int
pmc_test_sample_counts_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_sample_counts counts;
	struct pmc *pm;
	uint64_t handle;
	int error;

	if (req->newptr == NULL || req->newlen != sizeof(handle))
		return (EINVAL);
	error = SYSCTL_IN(req, &handle, sizeof(handle));
	if (error != 0)
		return (error);
	if ((uint64_t)(pmc_id_t)handle != handle)
		return (EINVAL);

	memset(&counts, 0, sizeof(counts));
	sx_xlock(&pmc_sx);
	error = pmc_find_pmc((pmc_id_t)handle, &pm);
	if (error == 0)
		error = pmc_test_capture_sample_counts(pm, &counts);
	sx_xunlock(&pmc_sx);
	if (error != 0)
		return (error);
	return (SYSCTL_OUT(req, &counts, sizeof(counts)));
}

static int
pmc_test_group_state_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_group_state state;
	pmu_group_t *pg;
	struct pmc *pm;
	uint64_t handle;
	int error;

	if (req->newptr == NULL || req->newlen != sizeof(handle))
		return (EINVAL);
	error = SYSCTL_IN(req, &handle, sizeof(handle));
	if (error != 0)
		return (error);
	if ((uint64_t)(pmc_id_t)handle != handle)
		return (EINVAL);

	memset(&state, 0, sizeof(state));
	sx_xlock(&pmc_sx);
	error = pmc_find_pmc((pmc_id_t)handle, &pm);
	if (error == 0) {
		pg = pmu_group_from_pmc(pm);
		if (pg == NULL || pg->pg_leader == NULL ||
		    pg->pg_leader->pe_pmc != pm)
			error = EINVAL;
		else
			pmc_test_capture_group_state_locked(pg, &state);
	}
	sx_xunlock(&pmc_sx);
	if (error != 0)
		return (error);
	return (SYSCTL_OUT(req, &state, sizeof(state)));
}

static int
pmc_test_residual_state_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	struct pmc_test_residual_query query;
	struct pmu_group_target *pgt;
	struct pmc_process *pp;
	struct pmc_thread *pt;
	pmu_event_t *pe;
	pmu_group_t *pg;
	struct pmc *pm;
	pmc_value_t value;
	int error, ri;

	if (req->newptr == NULL || req->newlen != sizeof(query))
		return (EINVAL);
	error = SYSCTL_IN(req, &query, sizeof(query));
	if (error != 0)
		return (error);
	if ((uint64_t)(pmc_id_t)query.ptrq_handle != query.ptrq_handle ||
	    query.ptrq_pid == 0 || query.ptrq_tid == 0 ||
	    query.ptrq_operation < PMC_TEST_RESIDUAL_GET_SAVED ||
	    query.ptrq_operation > PMC_TEST_RESIDUAL_SET_SAVED)
		return (EINVAL);

	query.ptrq_assigned = 0;
	query.ptrq_reserved = 0;
	sx_xlock(&pmc_sx);
	error = pmc_find_pmc((pmc_id_t)query.ptrq_handle, &pm);
	if (error != 0)
		goto out;
	pe = pmu_event_from_pmc(pm);
	pg = pmu_group_from_pmc(pm);
	if (pe == NULL || pg == NULL || PMC_TO_MODE(pm) != PMC_MODE_TS) {
		error = EINVAL;
		goto out;
	}

	pp = NULL;
	LIST_FOREACH(pgt, &pg->pg_targets, pgt_group_next) {
		if ((uint32_t)pgt->pgt_pp->pp_proc->p_pid == query.ptrq_pid) {
			pp = pgt->pgt_pp;
			break;
		}
	}
	if (pp == NULL) {
		error = ESRCH;
		goto out;
	}

	pt = NULL;
	mtx_lock_spin(pp->pp_tdslock);
	LIST_FOREACH(pt, &pp->pp_tds, pt_next) {
		if ((uint32_t)pt->pt_td->td_tid == query.ptrq_tid)
			break;
	}
	if (pt == NULL) {
		mtx_unlock_spin(pp->pp_tdslock);
		error = ESRCH;
		goto out;
	}

	query.ptrq_assigned = pg->pg_assigned;
	if (query.ptrq_operation == PMC_TEST_RESIDUAL_SET_LIVE ||
	    query.ptrq_operation == PMC_TEST_RESIDUAL_SET_SAVED) {
		switch (query.ptrq_state) {
		case PMC_TEST_RESIDUAL_UNINITIALIZED:
		case PMC_TEST_RESIDUAL_OVERFLOW_PENDING:
			if (query.ptrq_value != 0) {
				error = EINVAL;
				goto unlock;
			}
			break;
		case PMC_TEST_RESIDUAL_VALID:
			if (query.ptrq_value == 0 ||
			    query.ptrq_value > pm->pm_sc.pm_reloadcount) {
				error = EINVAL;
				goto unlock;
			}
			break;
		default:
			error = EINVAL;
			goto unlock;
		}
	}
	if (query.ptrq_operation == PMC_TEST_RESIDUAL_GET_SAVED ||
	    query.ptrq_operation == PMC_TEST_RESIDUAL_SET_SAVED) {
		uint8_t state;

		mtx_unlock_spin(pp->pp_tdslock);
		if (query.ptrq_operation == PMC_TEST_RESIDUAL_SET_SAVED)
			error = pmu_event_set_thread_residual(pm, pp,
			    (lwpid_t)query.ptrq_tid, query.ptrq_value,
			    (uint8_t)query.ptrq_state);
		if (error == 0)
			error = pmu_event_get_thread_residual(pm, pp,
			    (lwpid_t)query.ptrq_tid, &value, &state);
		if (error != 0)
			goto out;
		query.ptrq_value = value;
		query.ptrq_state = state;
		goto out;
	} else {
		if (!pg->pg_assigned || PMC_ROW_IS_UNASSIGNED(pm)) {
			error = EBUSY;
			goto unlock;
		}
		ri = PMC_TO_ROWINDEX(pm);
		if (pp->pp_pmcs[ri].pp_pmc != pm) {
			error = EBUSY;
			goto unlock;
		}
		if (query.ptrq_operation == PMC_TEST_RESIDUAL_SET_LIVE)
			pt->pt_pmcs[ri].pt_pmcval = query.ptrq_value;
		value = pt->pt_pmcs[ri].pt_pmcval;
		mtx_unlock_spin(pp->pp_tdslock);
	}

	query.ptrq_value = value;
	query.ptrq_state = value > 0 &&
	    value <= pm->pm_sc.pm_reloadcount ?
	    PMC_TEST_RESIDUAL_VALID : PMC_TEST_RESIDUAL_UNINITIALIZED;
	goto out;
unlock:
	mtx_unlock_spin(pp->pp_tdslock);
out:
	sx_xunlock(&pmc_sx);
	if (error != 0)
		return (error);
	return (SYSCTL_OUT(req, &query, sizeof(query)));
}
#endif

/*
 * kern.hwpmc.hashsize -- determines the number of rows in the
 * of the hash table used to look up threads
 */
static int pmc_hashsize = PMC_HASH_SIZE;
SYSCTL_INT(_kern_hwpmc, OID_AUTO, hashsize, CTLFLAG_RDTUN,
    &pmc_hashsize, 0,
    "rows in hash tables");

/*
 * kern.hwpmc.nsamples --- number of PC samples/callchain stacks per CPU
 */
static int pmc_nsamples = PMC_NSAMPLES;
SYSCTL_INT(_kern_hwpmc, OID_AUTO, nsamples, CTLFLAG_RDTUN,
    &pmc_nsamples, 0,
    "number of PC samples per CPU");

static uint64_t pmc_sample_mask = PMC_NSAMPLES - 1;

/*
 * kern.hwpmc.mtxpoolsize -- number of mutexes in the mutex pool.
 */
static int pmc_mtxpool_size = PMC_MTXPOOL_SIZE;
SYSCTL_INT(_kern_hwpmc, OID_AUTO, mtxpoolsize, CTLFLAG_RDTUN,
    &pmc_mtxpool_size, 0,
    "size of spin mutex pool");

/*
 * kern.hwpmc.threadfreelist_entries -- number of free entries
 */
SYSCTL_INT(_kern_hwpmc, OID_AUTO, threadfreelist_entries, CTLFLAG_RD,
    &pmc_threadfreelist_entries, 0,
    "number of available thread entries");

/*
 * kern.hwpmc.threadfreelist_max -- maximum number of free entries
 */
static int pmc_threadfreelist_max = PMC_THREADLIST_MAX;
SYSCTL_INT(_kern_hwpmc, OID_AUTO, threadfreelist_max, CTLFLAG_RW,
    &pmc_threadfreelist_max, 0,
    "maximum number of available thread entries before freeing some");

/*
 * kern.hwpmc.mincount -- minimum sample count
 */
static u_int pmc_mincount = 1000;
SYSCTL_INT(_kern_hwpmc, OID_AUTO, mincount, CTLFLAG_RWTUN,
    &pmc_mincount, 0,
    "minimum count for sampling counters");

/*
 * security.bsd.unprivileged_syspmcs -- allow non-root processes to
 * allocate system-wide PMCs.
 *
 * Allowing unprivileged processes to allocate system PMCs is convenient
 * if system-wide measurements need to be taken concurrently with other
 * per-process measurements.  This feature is turned off by default.
 */
static int pmc_unprivileged_syspmcs = 0;
SYSCTL_INT(_security_bsd, OID_AUTO, unprivileged_syspmcs, CTLFLAG_RWTUN,
    &pmc_unprivileged_syspmcs, 0,
    "allow unprivileged process to allocate system PMCs");

/*
 * Hash function.  Discard the lower 2 bits of the pointer since
 * these are always zero for our uses.  The hash multiplier is
 * round((2^LONG_BIT) * ((sqrt(5)-1)/2)).
 */
#if	LONG_BIT == 64
#define	_PMC_HM		11400714819323198486u
#elif	LONG_BIT == 32
#define	_PMC_HM		2654435769u
#else
#error 	Must know the size of 'long' to compile
#endif

#define	PMC_HASH_PTR(P,M)	((((unsigned long) (P) >> 2) * _PMC_HM) & (M))

/*
 * Syscall structures
 */

/* The `sysent' for the new syscall */
static struct sysent pmc_sysent = {
	.sy_narg =	2,
	.sy_call =	pmc_syscall_handler,
};

static struct syscall_module_data pmc_syscall_mod = {
	.chainevh =	load,
	.chainarg =	NULL,
	.offset =	&pmc_syscall_num,
	.new_sysent =	&pmc_sysent,
	.old_sysent =	{ .sy_narg = 0, .sy_call = NULL },
	.flags =	SY_THR_STATIC_KLD,
};

static moduledata_t pmc_mod = {
	.name =		PMC_MODULE_NAME,
	.evhand =	syscall_module_handler,
	.priv =		&pmc_syscall_mod,
};

#ifdef EARLY_AP_STARTUP
DECLARE_MODULE(pmc, pmc_mod, SI_SUB_SYSCALLS, SI_ORDER_ANY);
#else
DECLARE_MODULE(pmc, pmc_mod, SI_SUB_SMP, SI_ORDER_ANY);
#endif
MODULE_VERSION(pmc, PMC_VERSION);

#ifdef HWPMC_DEBUG
enum pmc_dbgparse_state {
	PMCDS_WS,		/* in whitespace */
	PMCDS_MAJOR,		/* seen a major keyword */
	PMCDS_MINOR
};

static int
pmc_debugflags_parse(char *newstr, char *fence)
{
	struct pmc_debugflags *tmpflags;
	size_t kwlen;
	char c, *p, *q;
	int error, *newbits, tmp;
	int found;

	tmpflags = malloc(sizeof(*tmpflags), M_PMC, M_WAITOK | M_ZERO);

	error = 0;
	for (p = newstr; p < fence && (c = *p); p++) {
		/* skip white space */
		if (c == ' ' || c == '\t')
			continue;

		/* look for a keyword followed by "=" */
		for (q = p; p < fence && (c = *p) && c != '='; p++)
			;
		if (c != '=') {
			error = EINVAL;
			goto done;
		}

		kwlen = p - q;
		newbits = NULL;

		/* lookup flag group name */
#define	DBG_SET_FLAG_MAJ(S,F)						\
		if (kwlen == sizeof(S)-1 && strncmp(q, S, kwlen) == 0)	\
			newbits = &tmpflags->pdb_ ## F;

		DBG_SET_FLAG_MAJ("cpu",		CPU);
		DBG_SET_FLAG_MAJ("csw",		CSW);
		DBG_SET_FLAG_MAJ("logging",	LOG);
		DBG_SET_FLAG_MAJ("module",	MOD);
		DBG_SET_FLAG_MAJ("md", 		MDP);
		DBG_SET_FLAG_MAJ("owner",	OWN);
		DBG_SET_FLAG_MAJ("pmc",		PMC);
		DBG_SET_FLAG_MAJ("process",	PRC);
		DBG_SET_FLAG_MAJ("sampling", 	SAM);
#undef DBG_SET_FLAG_MAJ

		if (newbits == NULL) {
			error = EINVAL;
			goto done;
		}

		p++;		/* skip the '=' */

		/* Now parse the individual flags */
		tmp = 0;
	newflag:
		for (q = p; p < fence && (c = *p); p++)
			if (c == ' ' || c == '\t' || c == ',')
				break;

		/* p == fence or c == ws or c == "," or c == 0 */

		if ((kwlen = p - q) == 0) {
			*newbits = tmp;
			continue;
		}

		found = 0;
#define	DBG_SET_FLAG_MIN(S,F)						\
		if (kwlen == sizeof(S)-1 && strncmp(q, S, kwlen) == 0)	\
			tmp |= found = (1 << PMC_DEBUG_MIN_ ## F)

		/* a '*' denotes all possible flags in the group */
		if (kwlen == 1 && *q == '*')
			tmp = found = ~0;
		/* look for individual flag names */
		DBG_SET_FLAG_MIN("allocaterow", ALR);
		DBG_SET_FLAG_MIN("allocate",	ALL);
		DBG_SET_FLAG_MIN("attach",	ATT);
		DBG_SET_FLAG_MIN("bind",	BND);
		DBG_SET_FLAG_MIN("config",	CFG);
		DBG_SET_FLAG_MIN("exec",	EXC);
		DBG_SET_FLAG_MIN("exit",	EXT);
		DBG_SET_FLAG_MIN("find",	FND);
		DBG_SET_FLAG_MIN("flush",	FLS);
		DBG_SET_FLAG_MIN("fork",	FRK);
		DBG_SET_FLAG_MIN("getbuf",	GTB);
		DBG_SET_FLAG_MIN("hook",	PMH);
		DBG_SET_FLAG_MIN("init",	INI);
		DBG_SET_FLAG_MIN("intr",	INT);
		DBG_SET_FLAG_MIN("linktarget",	TLK);
		DBG_SET_FLAG_MIN("mayberemove", OMR);
		DBG_SET_FLAG_MIN("ops",		OPS);
		DBG_SET_FLAG_MIN("read",	REA);
		DBG_SET_FLAG_MIN("register",	REG);
		DBG_SET_FLAG_MIN("release",	REL);
		DBG_SET_FLAG_MIN("remove",	ORM);
		DBG_SET_FLAG_MIN("sample",	SAM);
		DBG_SET_FLAG_MIN("scheduleio",	SIO);
		DBG_SET_FLAG_MIN("select",	SEL);
		DBG_SET_FLAG_MIN("signal",	SIG);
		DBG_SET_FLAG_MIN("swi",		SWI);
		DBG_SET_FLAG_MIN("swo",		SWO);
		DBG_SET_FLAG_MIN("start",	STA);
		DBG_SET_FLAG_MIN("stop",	STO);
		DBG_SET_FLAG_MIN("syscall",	PMS);
		DBG_SET_FLAG_MIN("unlinktarget", TUL);
		DBG_SET_FLAG_MIN("write",	WRI);
#undef DBG_SET_FLAG_MIN
		if (found == 0) {
			/* unrecognized flag name */
			error = EINVAL;
			goto done;
		}

		if (c == 0 || c == ' ' || c == '\t') {	/* end of flag group */
			*newbits = tmp;
			continue;
		}

		p++;
		goto newflag;
	}

	/* save the new flag set */
	bcopy(tmpflags, &pmc_debugflags, sizeof(pmc_debugflags));
done:
	free(tmpflags, M_PMC);
	return (error);
}

static int
pmc_debugflags_sysctl_handler(SYSCTL_HANDLER_ARGS)
{
	char *fence, *newstr;
	int error;
	u_int n;

	n = sizeof(pmc_debugstr);
	newstr = malloc(n, M_PMC, M_WAITOK | M_ZERO);
	strlcpy(newstr, pmc_debugstr, n);

	error = sysctl_handle_string(oidp, newstr, n, req);

	/* if there is a new string, parse and copy it */
	if (error == 0 && req->newptr != NULL) {
		fence = newstr + (n < req->newlen ? n : req->newlen + 1);
		error = pmc_debugflags_parse(newstr, fence);
		if (error == 0)
			strlcpy(pmc_debugstr, newstr, sizeof(pmc_debugstr));
	}
	free(newstr, M_PMC);

	return (error);
}
#endif

/*
 * Map a row index to a classdep structure and return the adjusted row
 * index for the PMC class index.
 */
static struct pmc_classdep *
pmc_ri_to_classdep(struct pmc_mdep *md __unused, int ri, int *adjri)
{
	struct pmc_classdep *pcd;

	KASSERT(ri >= 0 && ri < md->pmd_npmc,
	    ("[pmc,%d] illegal row-index %d", __LINE__, ri));

	pcd = pmc_rowindex_to_classdep[ri];
	KASSERT(pcd != NULL,
	    ("[pmc,%d] ri %d null pcd", __LINE__, ri));

	*adjri = ri - pcd->pcd_ri;
	KASSERT(*adjri >= 0 && *adjri < pcd->pcd_num,
	    ("[pmc,%d] adjusted row-index %d", __LINE__, *adjri));

	return (pcd);
}

/*
 * Concurrency Control
 *
 * The driver manages the following data structures:
 *
 *   - target process descriptors, one per target process
 *   - owner process descriptors (and attached lists), one per owner process
 *   - lookup hash tables for owner and target processes
 *   - PMC descriptors (and attached lists)
 *   - per-cpu hardware state
 *   - the 'hook' variable through which the kernel calls into
 *     this module
 *   - the machine hardware state (managed by the MD layer)
 *
 * These data structures are accessed from:
 *
 * - thread context-switch code
 * - interrupt handlers (possibly on multiple cpus)
 * - kernel threads on multiple cpus running on behalf of user
 *   processes doing system calls
 * - this driver's private kernel threads
 *
 * = Locks and Locking strategy =
 *
 * The driver uses four locking strategies for its operation:
 *
 * - The global SX lock "pmc_sx" is used to protect internal
 *   data structures.
 *
 *   Calls into the module by syscall() start with this lock being
 *   held in exclusive mode.  Depending on the requested operation,
 *   the lock may be downgraded to 'shared' mode to allow more
 *   concurrent readers into the module.  Calls into the module from
 *   other parts of the kernel acquire the lock in shared mode.
 *
 *   This SX lock is held in exclusive mode for any operations that
 *   modify the linkages between the driver's internal data structures.
 *
 *   The 'pmc_hook' function pointer is also protected by this lock.
 *   It is only examined with the sx lock held in exclusive mode.  The
 *   kernel module is allowed to be unloaded only with the sx lock held
 *   in exclusive mode.  In normal syscall handling, after acquiring the
 *   pmc_sx lock we first check that 'pmc_hook' is non-null before
 *   proceeding.  This prevents races between the thread unloading the module
 *   and other threads seeking to use the module.
 *
 * - Lookups of target process structures and owner process structures
 *   cannot use the global "pmc_sx" SX lock because these lookups need
 *   to happen during context switches and in other critical sections
 *   where sleeping is not allowed.  We protect these lookup tables
 *   with their own private spin-mutexes, "pmc_processhash_mtx" and
 *   "pmc_ownerhash_mtx".
 *
 *   pmc_processhash_mtx protects the lookup, not the lifetime of the
 *   descriptor.  Readers without pmc_sx must enter global_epoch or
 *   global_epoch_preempt before the lookup.  Stay in that epoch through
 *   the last use of the descriptor and its PMC pointers.  Remove the
 *   descriptor from the hash, then call pmc_wait_for_readers() before
 *   you free it.
 *
 * - Interrupt handlers work in a lock free manner.  At interrupt
 *   time, handlers look at the PMC pointer (phw->phw_pmc) configured
 *   when the PMC was started.  If this pointer is NULL, the interrupt
 *   is ignored after updating driver statistics.  We ensure that this
 *   pointer is set (using an atomic operation if necessary) before the
 *   PMC hardware is started.  Conversely, this pointer is unset atomically
 *   only after the PMC hardware is stopped.
 *
 *   We ensure that everything needed for the operation of an
 *   interrupt handler is available without it needing to acquire any
 *   locks.  We also ensure that a PMC's software state is destroyed only
 *   after the PMC is taken off hardware (on all CPUs).
 *
 * - Context-switch handling with process-private PMCs needs more
 *   care.
 *
 *   A given process may be the target of multiple PMCs.  For example,
 *   PMCATTACH and PMCDETACH may be requested by a process on one CPU
 *   while the target process is running on another.  A PMC could also
 *   be getting released because its owner is exiting.  We tackle
 *   these situations in the following manner:
 *
 *   - each target process structure 'pmc_process' has an array
 *     of 'struct pmc *' pointers, one for each hardware PMC.
 *
 *   - At context switch IN time, each "target" PMC in RUNNING state
 *     gets started on hardware and a pointer to each PMC is copied into
 *     the per-cpu phw array.  The 'runcount' for the PMC is
 *     incremented.
 *
 *   - At context switch OUT time, all process-virtual PMCs are stopped
 *     on hardware.  The saved value is added to the PMCs value field
 *     only if the PMC is in a non-deleted state (the PMCs state could
 *     have changed during the current time slice).
 *
 *     Note that since in-between a switch IN on a processor and a switch
 *     OUT, the PMC could have been released on another CPU.  Therefore
 *     context switch OUT always looks at the hardware state to turn
 *     OFF PMCs and will update a PMC's saved value only if reachable
 *     from the target process record.
 *
 *   - OP PMCRELEASE could be called on a PMC at any time (the PMC could
 *     be attached to many processes at the time of the call and could
 *     be active on multiple CPUs).
 *
 *     We prevent further scheduling of the PMC by marking it as in
 *     state 'DELETED'.  If the runcount of the PMC is non-zero then
 *     this PMC is currently running on a CPU somewhere.  The thread
 *     doing the PMCRELEASE operation waits by repeatedly doing a
 *     pause() till the runcount comes to zero.
 *
 * The contents of a PMC descriptor (struct pmc) are protected using
 * a spin-mutex.  In order to save space, we use a mutex pool.
 *
 * In terms of lock types used by witness(4), we use:
 * - Type "pmc-sx", used by the global SX lock.
 * - Type "pmc-sleep", for sleep mutexes used by logger threads.
 * - Type "pmc-per-proc", for protecting PMC owner descriptors.
 * - Type "pmc-leaf", used for all other spin mutexes.
 */

/*
 * Save the CPU binding of the current kthread.
 */
void
pmc_save_cpu_binding(struct pmc_binding *pb)
{
	PMCDBG0(CPU,BND,2, "save-cpu");
	thread_lock(curthread);
	pb->pb_bound = sched_is_bound(curthread);
	pb->pb_cpu   = curthread->td_oncpu;
	pb->pb_priority = curthread->td_priority;
	thread_unlock(curthread);
	PMCDBG1(CPU,BND,2, "save-cpu cpu=%d", pb->pb_cpu);
}

/*
 * Restore the CPU binding of the current thread.
 */
void
pmc_restore_cpu_binding(struct pmc_binding *pb)
{
	PMCDBG2(CPU,BND,2, "restore-cpu curcpu=%d restore=%d",
	    curthread->td_oncpu, pb->pb_cpu);
	thread_lock(curthread);
	sched_bind(curthread, pb->pb_cpu);
	if (!pb->pb_bound)
		sched_unbind(curthread);
	sched_prio(curthread, pb->pb_priority);
	thread_unlock(curthread);
	PMCDBG0(CPU,BND,2, "restore-cpu done");
}

/*
 * Move execution over to the specified CPU and bind it there.
 */
void
pmc_select_cpu(int cpu)
{
	KASSERT(cpu >= 0 && cpu < pmc_cpu_max(),
	    ("[pmc,%d] bad cpu number %d", __LINE__, cpu));

	/* Never move to an inactive CPU. */
	KASSERT(pmc_cpu_is_active(cpu), ("[pmc,%d] selecting inactive "
	    "CPU %d", __LINE__, cpu));

	PMCDBG1(CPU,SEL,2, "select-cpu cpu=%d", cpu);
	thread_lock(curthread);
	sched_prio(curthread, PRI_MIN);
	sched_bind(curthread, cpu);
	thread_unlock(curthread);

	KASSERT(curthread->td_oncpu == cpu,
	    ("[pmc,%d] CPU not bound [cpu=%d, curr=%d]", __LINE__,
		cpu, curthread->td_oncpu));

	PMCDBG1(CPU,SEL,2, "select-cpu cpu=%d ok", cpu);
}

/*
 * Force a context switch.
 *
 * We do this by pause'ing for 1 tick -- invoking mi_switch() is not
 * guaranteed to force a context switch.
 */
static void
pmc_force_context_switch(void)
{

	pause("pmcctx", 1);
}

/*
 * Preempt CPUs that still hold this process-mode PMC so switch-out
 * unloads it. The caller must stop new loads first.
 */
static void
pmc_force_switch_out(struct pmc *pm)
{
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc *phw_pm;
	int adjri, cpu;
	bool bound;

	KASSERT(PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)),
	    ("[pmc,%d] pm=%p is not a process-mode PMC", __LINE__, pm));

	pcd = pmc_ri_to_classdep(md, PMC_TO_ROWINDEX(pm), &adjri);
	bound = false;
	CPU_FOREACH(cpu) {
		if (!pmc_cpu_is_active(cpu))
			continue;
		phw_pm = NULL;
		(void)(*pcd->pcd_get_config)(cpu, adjri, &phw_pm);
		if (phw_pm != pm)
			continue;
		if (!bound) {
			pmc_save_cpu_binding(&pb);
			bound = true;
		}
		pmc_select_cpu(cpu);
	}
	if (bound)
		pmc_restore_cpu_binding(&pb);
}

void
hwpmc_pmu_force_context_switch(void)
{

	pmc_force_context_switch();
}

uint64_t
pmc_rdtsc(void)
{
	return (get_cyclecount());
}

/*
 * Get the file name for an executable.  This is a simple wrapper
 * around vn_fullpath(9).
 */
static void
pmc_getfilename(struct vnode *v, char **fullpath, char **freepath)
{

	*fullpath = "unknown";
	*freepath = NULL;
	vn_fullpath(v, fullpath, freepath);
}

/*
 * Remove a process owning PMCs.
 */
void
pmc_remove_owner(struct pmc_owner *po)
{
	struct pmc *pm, *tmp;
	pmu_group_t *pg;

	sx_assert(&pmc_sx, SX_XLOCKED);

	PMCDBG1(OWN,ORM,1, "remove-owner po=%p", po);

	/* Remove descriptor from the owner hash table */
	LIST_REMOVE(po, po_next);

	/* Release groups before standalone PMCs. */
	while ((pg = LIST_FIRST(&po->po_groups)) != NULL) {
		if (pg->pg_releasing) {
			(void)sx_sleep(&pg->pg_releasing, &pmc_sx, 0,
			    "pmugrp", 1);
			continue;
		}
		pmc_release_pmu_group(pg);
	}

	/* Release all remaining owned PMC descriptors. */
	LIST_FOREACH_SAFE(pm, &po->po_pmcs, pm_next, tmp) {
		PMCDBG1(OWN,ORM,2, "pmc=%p", pm);
		KASSERT(pm->pm_owner == po,
		    ("[pmc,%d] owner %p != po %p", __LINE__, pm->pm_owner, po));

		pmc_release_pmc_descriptor(pm);	/* will unlink from the list */
		pmc_destroy_pmc_descriptor(pm);
	}

	KASSERT(po->po_sscount == 0,
	    ("[pmc,%d] SS count not zero", __LINE__));
	KASSERT(LIST_EMPTY(&po->po_pmcs),
	    ("[pmc,%d] PMC list not empty", __LINE__));
	KASSERT(LIST_EMPTY(&po->po_groups),
	    ("[pmc,%d] group list not empty", __LINE__));

	/* de-configure the log file if present */
	if (po->po_flags & PMC_PO_OWNS_LOGFILE)
		pmclog_deconfigure_log(po);
}

/*
 * Remove an owner process record if all conditions are met.
 */
static void
pmc_maybe_remove_owner(struct pmc_owner *po)
{

	PMCDBG1(OWN,OMR,1, "maybe-remove-owner po=%p", po);

	/*
	 * Remove owner record if
	 * - this process does not own any PMCs
	 * - this process has not allocated a system-wide sampling buffer
	 */
	if (LIST_EMPTY(&po->po_pmcs) && LIST_EMPTY(&po->po_groups) &&
	    LIST_EMPTY(&po->po_deferred_handles) &&
	    ((po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)) {
		pmc_remove_owner(po);
		pmc_destroy_owner_descriptor(po);
	}
}

/*
 * Add an association between a target process and a PMC.
 */
static void
pmc_runcount_add(struct pmc *pm, int64_t delta)
{

	counter_u64_add(pm->pm_runcount, delta);
	pmc_test_counter_add(PMC_TEST_LIVE_RUN_REFS, delta);
}

struct pmc_target *
pmc_target_object_alloc(int malloc_flags, bool inject_failure)
{
	struct pmc_target *pt;

#ifdef HWPMC_DEBUG
	if (inject_failure) {
		KFAIL_POINT_EVAL(target_link_alloc, return (NULL));
	}
#else
	(void)inject_failure;
#endif
	pt = malloc(sizeof(*pt), M_PMC, malloc_flags | M_ZERO);
	if (pt != NULL)
		pmc_test_counter_add(PMC_TEST_LIVE_PMC_TARGETS, 1);
	return (pt);
}

void
pmc_target_object_free(struct pmc_target *pt)
{

	if (pt == NULL)
		return;
	pmc_test_counter_add(PMC_TEST_LIVE_PMC_TARGETS, -1);
	free(pt, M_PMC);
}

/*
 * Publish a preallocated row-indexed target link. Call this only
 * after all fallible work in a multi-target group transaction is
 * done.
 */
void
pmc_link_target_process_preallocated(struct pmc *pm, struct pmc_process *pp,
    struct pmc_target *pt)
{
	struct pmc_thread *pt_td __diagused;
	int ri;

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(pm != NULL && pp != NULL && pt != NULL,
	    ("[pmc,%d] invalid preallocated target link", __LINE__));
	KASSERT(PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)),
	    ("[pmc,%d] attaching non-virtual pmc=%p to pid=%d", __LINE__, pm,
	    pp->pp_proc->p_pid));
	KASSERT(pp->pp_refcnt >= 0 &&
	    pp->pp_refcnt <= ((int)md->pmd_npmc - 1),
	    ("[pmc,%d] illegal reference count %d for process record %p",
	    __LINE__, pp->pp_refcnt, (void *)pp));

	ri = PMC_TO_ROWINDEX(pm);
	KASSERT(!PMC_ROW_IS_UNASSIGNED(pm),
	    ("[pmc,%d] linking unassigned pmc=%p", __LINE__, pm));
	KASSERT(pp->pp_pmcs[ri].pp_pmc == NULL,
	    ("[pmc,%d] linking pmc=%p into busy pp=%p row=%d", __LINE__, pm,
	    pp, ri));
#ifdef HWPMC_DEBUG
	struct pmc_target *existing;

	LIST_FOREACH(existing, &pm->pm_targets, pt_next) {
		KASSERT(existing->pt_process != pp,
		    ("[pmc,%d] pp %p already in pmc %p targets", __LINE__, pp,
		    pm));
	}
#endif

	pt->pt_process = pp;
	LIST_INSERT_HEAD(&pm->pm_targets, pt, pt_next);

	atomic_store_rel_ptr((uintptr_t *)&pp->pp_pmcs[ri].pp_pmc,
	    (uintptr_t)pm);

	if (pm->pm_owner->po_owner == pp->pp_proc)
		pm->pm_flags |= PMC_F_ATTACHED_TO_OWNER;

	/*
	 * Initialize the per-process values at this row index.
	 */
	pp->pp_pmcs[ri].pp_pmcval = PMC_TO_MODE(pm) == PMC_MODE_TS ?
	    pm->pm_sc.pm_reloadcount : 0;
	pp->pp_refcnt++;

#ifdef INVARIANTS
	/* Confirm that the per-thread values at this row index are cleared. */
	if (PMC_TO_MODE(pm) == PMC_MODE_TS) {
		mtx_lock_spin(pp->pp_tdslock);
		LIST_FOREACH(pt_td, &pp->pp_tds, pt_next) {
			KASSERT(pt_td->pt_pmcs[ri].pt_pmcval == (pmc_value_t)0,
			    ("[pmc,%d] pt_pmcval not cleared for pid=%d at "
			    "ri=%d", __LINE__, pp->pp_proc->p_pid, ri));
		}
		mtx_unlock_spin(pp->pp_tdslock);
	}
#endif
}

/*
 * Link a target process to a PMC.
 */
static void
pmc_link_target_process(struct pmc *pm, struct pmc_process *pp)
{
	struct pmc_target *pt;

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(pm != NULL && pp != NULL,
	    ("[pmc,%d] Null pm %p or pp %p", __LINE__, pm, pp));
	pt = pmc_target_object_alloc(M_WAITOK, false);
	pmc_link_target_process_preallocated(pm, pp, pt);
}

static void
pmc_drain_pmc_cpu(struct pmc *pm, int cpu)
{

	pmc_select_cpu(cpu);
	pmc_force_context_switch();
	if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
		/* hardclock() consumes the same rings on this CPU. */
		spinlock_enter();
		pmc_process_samples(cpu, PMC_HR);
		pmc_process_samples(cpu, PMC_SR);
		pmc_process_samples(cpu, PMC_UR);
		spinlock_exit();
	}
}

void
pmc_rotation_drain_set(struct pmc *pm, bool drain)
{
	u_int old;

	old = atomic_load_acq_int(&pm->pm_rotation_drain);
	if (old == drain)
		return;
	atomic_store_rel_int(&pm->pm_rotation_drain, drain);
}

/*
 * Wait until no CPU or sample refers to this PMC.
 */
void
pmc_rotation_drain(struct pmc *pm)
{
	struct pmc_binding pb;
	int cpu;
	bool visited;
#ifdef INVARIANTS
	int maxloop = 100 * pmc_cpu_max();
#endif

	sx_assert(&pmc_sx, SX_XLOCKED);

	/*
	 * Migrate to each CPU running the target to force a context
	 * switch and drain the PMC run count.
	 */
	pmc_save_cpu_binding(&pb);
	while (counter_u64_fetch(pm->pm_runcount) > 0) {
#ifdef INVARIANTS
		KASSERT(maxloop-- > 0,
		    ("[pmc,%d] pm=%p stuck runcount=%ju in rotation drain",
		    __LINE__, pm,
		    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));
#endif
		visited = false;
		for (cpu = 0; cpu < pmc_cpu_max(); cpu++) {
			if (!pmc_cpu_is_active(cpu) ||
			    pm->pm_pcpu_state[cpu].pps_cpustate == 0)
				continue;
			if (counter_u64_fetch(pm->pm_runcount) == 0)
				break;
			pmc_drain_pmc_cpu(pm, cpu);
			visited = true;
		}
		if (!visited && counter_u64_fetch(pm->pm_runcount) > 0) {
			if ((pm->pm_owner->po_flags &
			    PMC_PO_OWNS_LOGFILE) != 0)
				pmclog_flush(pm->pm_owner, 1);
			pause("pmcdrn", 1);
		}
	}
	pmc_restore_cpu_binding(&pb);
	pmc_rotation_drain_set(pm, false);
}

/*
 * Drain a system PMC from its known bound CPU.
 * The system clears pps_cpustate before it drains samples.
 * Do not use pps_cpustate to find the CPU again here.
 */
void
pmc_rotation_drain_cpu(struct pmc *pm, int cpu)
{
	struct pmc_binding pb;
	uint64_t after, before;
#ifdef INVARIANTS
	int maxloop = 100 * pmc_cpu_max();
#endif

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(cpu >= 0 && cpu < pmc_cpu_max(),
	    ("[pmc,%d] invalid drain cpu=%d", __LINE__, cpu));
	if (counter_u64_fetch(pm->pm_runcount) == 0) {
		pmc_rotation_drain_set(pm, false);
		return;
	}
	KASSERT(pmc_cpu_is_active(cpu),
	    ("[pmc,%d] inactive drain cpu=%d", __LINE__, cpu));

	pmc_save_cpu_binding(&pb);
	while ((before = counter_u64_fetch(pm->pm_runcount)) > 0) {
#ifdef INVARIANTS
		KASSERT(maxloop-- > 0,
		    ("[pmc,%d] pm=%p stuck runcount=%ju in cpu drain",
		    __LINE__, pm, (uintmax_t)before));
#endif
		pmc_drain_pmc_cpu(pm, cpu);
		after = counter_u64_fetch(pm->pm_runcount);
		if (after >= before && after > 0) {
			if (pm->pm_owner != NULL &&
			    (pm->pm_owner->po_flags &
			    PMC_PO_OWNS_LOGFILE) != 0)
				pmclog_flush(pm->pm_owner, 1);
			pause("pmcsdr", 1);
		}
	}
	pmc_restore_cpu_binding(&pb);
	pmc_rotation_drain_set(pm, false);
}

/*
 * Detach a PMC from a target process.
 * The caller must hold pmc_sx, and must stop and drain the PMC first.
 */
void
pmc_rotation_detach(struct pmc *pm, struct pmc_process *pp)
{
	struct pmc_target *ptgt;
	struct pmc_thread *pt;
	int ri;

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(pm != NULL && pp != NULL,
	    ("[pmc,%d] null pm/pp in rotation detach", __LINE__));
	KASSERT(!PMC_ROW_IS_UNASSIGNED(pm),
	    ("[pmc,%d] rotation detach on unassigned pm=%p", __LINE__, pm));

	ri = PMC_TO_ROWINDEX(pm);
	KASSERT(pp->pp_pmcs[ri].pp_pmc == pm,
	    ("[pmc,%d] rotation detach pm=%p ri=%d pp_pmcs=%p",
	    __LINE__, pm, ri, pp->pp_pmcs[ri].pp_pmc));

	if (PMC_TO_MODE(pm) == PMC_MODE_TS)
		pmu_event_save_residual(pm, pp, ri);

	pp->pp_pmcs[ri].pp_pmc = NULL;
	pp->pp_pmcs[ri].pp_pmcval = (pmc_value_t)0;
	if (PMC_TO_MODE(pm) == PMC_MODE_TS) {
		mtx_lock_spin(pp->pp_tdslock);
		LIST_FOREACH(pt, &pp->pp_tds, pt_next)
			pt->pt_pmcs[ri].pt_pmcval = (pmc_value_t)0;
		mtx_unlock_spin(pp->pp_tdslock);
	}

	LIST_FOREACH(ptgt, &pm->pm_targets, pt_next)
		if (ptgt->pt_process == pp)
			break;
	if (ptgt != NULL) {
		LIST_REMOVE(ptgt, pt_next);
		pmc_target_object_free(ptgt);
	}
	pp->pp_refcnt--;

	if (pm->pm_owner != NULL && pm->pm_owner->po_owner == pp->pp_proc)
		pm->pm_flags &= ~PMC_F_ATTACHED_TO_OWNER;
}

/*
 * Re-attach a PMC after rotation. Restart sampling residuals.
 */
void
pmc_rotation_attach(struct pmc *pm, struct pmc_process *pp)
{
	struct pmc_target *ptgt;
	int ri;

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(pm != NULL && pp != NULL,
	    ("[pmc,%d] null pm/pp in rotation attach", __LINE__));
	KASSERT(!PMC_ROW_IS_UNASSIGNED(pm),
	    ("[pmc,%d] rotation attach unassigned pm=%p", __LINE__, pm));

	ri = PMC_TO_ROWINDEX(pm);
	KASSERT(pp->pp_pmcs[ri].pp_pmc == NULL,
	    ("[pmc,%d] rotation attach into busy slot ri=%d", __LINE__, ri));

	ptgt = pmc_target_object_alloc(M_WAITOK, false);
	KASSERT(ptgt != NULL, ("[pmc,%d] target allocation failed", __LINE__));
	ptgt->pt_process = pp;
	LIST_INSERT_HEAD(&pm->pm_targets, ptgt, pt_next);

	atomic_store_rel_ptr((uintptr_t *)&pp->pp_pmcs[ri].pp_pmc,
	    (uintptr_t)pm);
	if (PMC_TO_MODE(pm) == PMC_MODE_TS) {
		pp->pp_pmcs[ri].pp_pmcval = pmu_event_restore_residual(pm);
		pmu_event_restore_thread_residual(pm, pp, ri);
	} else
		pp->pp_pmcs[ri].pp_pmcval = 0;
	pp->pp_refcnt++;

	if (pm->pm_owner != NULL && pm->pm_owner->po_owner == pp->pp_proc)
		pm->pm_flags |= PMC_F_ATTACHED_TO_OWNER;
}

static void
pmc_unlink_target_process(struct pmc *pm, struct pmc_process *pp)
{
	int ri;
	struct proc *p;
	struct pmc_target *ptgt;
	struct pmc_thread *pt;

	sx_assert(&pmc_sx, SX_XLOCKED);

	KASSERT(pm != NULL && pp != NULL,
	    ("[pmc,%d] Null pm %p or pp %p", __LINE__, pm, pp));

	KASSERT(pp->pp_refcnt >= 1 && pp->pp_refcnt <= (int) md->pmd_npmc,
	    ("[pmc,%d] Illegal ref count %d on process record %p",
		__LINE__, pp->pp_refcnt, (void *) pp));

	ri = PMC_TO_ROWINDEX(pm);

	PMCDBG3(PRC,TUL,1, "unlink-target pmc=%p ri=%d pmc-process=%p",
	    pm, ri, pp);

	KASSERT(pp->pp_pmcs[ri].pp_pmc == pm,
	    ("[pmc,%d] PMC ri %d mismatch pmc %p pp->[ri] %p", __LINE__,
		ri, pm, pp->pp_pmcs[ri].pp_pmc));

	atomic_store_rel_ptr((uintptr_t *)&pp->pp_pmcs[ri].pp_pmc,
	    (uintptr_t)NULL);
	pp->pp_pmcs[ri].pp_pmcval = (pmc_value_t)0;

	/* Clear the per-thread values at this row index. */
	if (PMC_TO_MODE(pm) == PMC_MODE_TS) {
		mtx_lock_spin(pp->pp_tdslock);
		LIST_FOREACH(pt, &pp->pp_tds, pt_next)
			pt->pt_pmcs[ri].pt_pmcval = (pmc_value_t)0;
		mtx_unlock_spin(pp->pp_tdslock);
	}

	/* Remove owner-specific flags */
	if (pm->pm_owner->po_owner == pp->pp_proc) {
		pp->pp_flags &= ~PMC_PP_ENABLE_MSR_ACCESS;
		pm->pm_flags &= ~PMC_F_ATTACHED_TO_OWNER;
	}

	pp->pp_refcnt--;

	/* Remove the target process from the PMC structure */
	LIST_FOREACH(ptgt, &pm->pm_targets, pt_next)
		if (ptgt->pt_process == pp)
			break;

	KASSERT(ptgt != NULL, ("[pmc,%d] process %p (pp: %p) not found "
		    "in pmc %p", __LINE__, pp->pp_proc, pp, pm));

	LIST_REMOVE(ptgt, pt_next);
	pmc_target_object_free(ptgt);

	/* if the PMC now lacks targets, send the owner a SIGIO */
	if (LIST_EMPTY(&pm->pm_targets)) {
		p = pm->pm_owner->po_owner;
		PROC_LOCK(p);
		kern_psignal(p, SIGIO);
		PROC_UNLOCK(p);

		PMCDBG2(PRC,SIG,2, "signalling proc=%p signal=%d", p, SIGIO);
	}
}

/*
 * A PMC may follow its target across a credential-changing exec only if
 * the PMC owner is privileged.
 */
static bool
pmc_owner_can_follow_exec(struct pmc *pm)
{
	struct proc *owner;
	struct ucred *cred;
	bool allowed;

	owner = pm->pm_owner->po_owner;
	PROC_LOCK(owner);
	cred = crhold(owner->p_ucred);
	PROC_UNLOCK(owner);
	allowed = priv_check_cred(cred, PRIV_DEBUG_DIFFCRED) == 0;
	crfree(cred);
	return (allowed);
}

static void
pmc_group_log_attach(pmu_group_t *pg, struct proc *p)
{
	pmu_event_t *pe;
	struct pmc *pm;
	struct pmc_owner *po;
	char *fullpath, *freepath;
	bool sampling;

	po = pg->pg_owner;
	sampling = false;
	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		pm = pe->pe_pmc;
		pm->pm_flags |= PMC_F_ATTACH_DONE; /* mark as attached */
		if (!PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)))
			continue;
		sampling = true;
		if (pm->pm_owner->po_owner != p)
			pm->pm_flags |= PMC_F_NEEDS_LOGFILE;
	}
	if ((po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
		return;
	if ((p->p_flag & P_KPROC) == 0) {
		pmc_getfilename(p->p_textvp, &fullpath, &freepath);
		TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling)
			pmclog_process_pmcattach(pe->pe_pmc, p->p_pid, fullpath);
		free(freepath, M_TEMP);
	}
	if (sampling)
		pmc_log_process_mappings(po, p);
}

/*
 * Log a PMCATTACH record for each member the child inherits.
 * pmcstat -R also needs the child's mappings to resolve sampled PCs.
 */
static void
pmc_group_log_inherit(struct pmc_process *ppnew, struct proc *p1,
    struct proc *newproc)
{
	struct pmu_group_target *pgt;
	struct pmc_owner *po;

	LIST_FOREACH(pgt, &ppnew->pp_pmu_targets, pgt_process_next) {
		po = pgt->pgt_group->pg_owner;
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
			continue;
		if (po->po_sscount == 0)
			pmclog_process_procfork(po, p1->p_pid,
			    newproc->p_pid);
		pmc_group_log_attach(pgt->pgt_group, newproc);
	}
}

/*
 * Upper limit for missed group leaders recorded per fork. Above this
 * limit, the system still caps the per-group stream records. The
 * driver statistic still counts every miss.
 */
#define	PMC_FORK_MISS_LOG_MAX	PMC_GROUP_MAX_MEMBERS

/*
 * Report a child that a group could not follow.
 * The driver statistic is always the floor value.
 * If a log file exists, the system also logs the miss beside the fork.
 * The system logs the miss as a PMCGROUPINHERITMISS record with the
 * leader name. This lets -R analysis show the real gap. Without this
 * record, -R analysis would show a total that looks complete, but is
 * not.
 */
static void
pmc_group_log_inherit_miss(struct pmc **missed_leaders, u_int nmissed,
    struct proc *newproc)
{
	struct pmc_owner *po;
	struct pmc *pm;
	u_int i;

	for (i = 0; i < nmissed; i++) {
		pm = missed_leaders[i];
		if (pm == NULL)
			continue;
		po = pm->pm_owner;
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
			continue;
		pmclog_process_pmcgroupinheritmiss(pm, newproc->p_pid);
	}
}

/*
 * Attach a process to a PMC.
 */
static int
pmc_attach_one_process(struct proc *p, struct pmc *pm)
{
	pmu_group_t *pg;
	int ri, error;
	char *fullpath, *freepath;
	struct pmc_process	*pp;

	sx_assert(&pmc_sx, SX_XLOCKED);
	pg = pmu_group_from_pmc(pm);
#ifdef HWPMC_DEBUG
	if (pg != NULL) {
		KFAIL_POINT_EVAL(attach_authorization,
		    return (RETURN_VALUE != 0 ? RETURN_VALUE : EPERM));
	}
#endif

	/*
	 * Deferred group member. Mark it attached, and register it on
	 * the process group list, without a hardware row assignment.
	 */
	if (PMC_ROW_IS_UNASSIGNED(pm)) {
		error = pmu_group_on_attach(pm, p);
		if (error != 0)
			return (error);
		KASSERT(pg != NULL,
		    ("[pmc,%d] unassigned PMC without group", __LINE__));
		pmc_group_log_attach(pg, p);
		PROC_LOCK(p);
		p->p_flag |= P_HWPMC;
		PROC_UNLOCK(p);
		PMCDBG3(PRC, ATT, 2,
		    "attach-deferred pm=%p proc=%p (%d)", pm, p, p->p_pid);
		return (0);
	}

	PMCDBG5(PRC,ATT,2, "attach-one pm=%p ri=%d proc=%p (%d, %s)", pm,
	    PMC_TO_ROWINDEX(pm), p, p->p_pid, p->p_comm);

	/*
	 * Locate the process descriptor corresponding to process 'p',
	 * allocating space as needed.
	 *
	 * Verify that rowindex 'pm_rowindex' is free in the process
	 * descriptor.
	 *
	 * If not, allocate space for a descriptor and link the
	 * process descriptor and PMC.
	 */
	ri = PMC_TO_ROWINDEX(pm);

	/* mark process as using HWPMCs */
	PROC_LOCK(p);
	p->p_flag |= P_HWPMC;
	PROC_UNLOCK(p);

	if ((pp = pmc_find_process_descriptor(p, PMC_FLAG_ALLOCATE)) == NULL) {
		error = ENOMEM;
		goto fail;
	}

	if (pp->pp_pmcs[ri].pp_pmc == pm) {/* already present at slot [ri] */
		error = EEXIST;
		goto fail;
	}

	if (pp->pp_pmcs[ri].pp_pmc != NULL) {
		error = EBUSY;
		goto fail;
	}

	error = pmu_group_on_attach(pm, p);
	if (error != 0)
		goto fail;
	pmc_link_target_process(pm, pp);
	if (pg != NULL) {
		pmc_group_log_attach(pg, p);
		return (0);
	}

	if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)) &&
	    (pm->pm_flags & PMC_F_ATTACHED_TO_OWNER) == 0)
		pm->pm_flags |= PMC_F_NEEDS_LOGFILE;

	pm->pm_flags |= PMC_F_ATTACH_DONE; /* mark as attached */

	/* issue an attach event to a configured log file */
	if (pm->pm_owner->po_flags & PMC_PO_OWNS_LOGFILE) {
		if (p->p_flag & P_KPROC) {
			fullpath = kernelname;
			freepath = NULL;
		} else {
			pmc_getfilename(p->p_textvp, &fullpath, &freepath);
			pmclog_process_pmcattach(pm, p->p_pid, fullpath);
		}
		free(freepath, M_TEMP);
		if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)))
			pmc_log_process_mappings(pm->pm_owner, p);
	}

	return (0);
fail:
	PROC_LOCK(p);
	p->p_flag &= ~P_HWPMC;
	PROC_UNLOCK(p);
	return (error);
}

/* Return the next process in a depth-first walk from top. */
static struct proc *
pmc_next_descendant(struct proc *top, struct proc *p)
{

	sx_assert(&proctree_lock, SX_SLOCKED);
	if (!LIST_EMPTY(&p->p_children))
		return (LIST_FIRST(&p->p_children));
	while (p != top) {
		if (LIST_NEXT(p, p_sibling) != NULL)
			return (LIST_NEXT(p, p_sibling));
		p = p->p_pptr;
	}
	return (NULL);
}

struct pmc_group_attach_target {
	struct proc			*pgat_proc;
	struct pmc_process		*pgat_pp;
	struct pmu_group_target		*pgat_edge;
	bool				pgat_new_pp;
};

/*
 * Attach a process and optionally its children
 */
static int
pmc_attach_group_processes(struct proc *top, struct pmc *pm)
{
	struct pmc_group_attach_target *targets;
	struct pmc_processhash dead = LIST_HEAD_INITIALIZER(dead);
	struct pmc_target **links;
	struct pmc_process *pp;
	struct pmu_group_target *pgt;
	pmu_event_t *pe;
	pmu_group_t *pg;
	struct proc *target;
	size_t link_index, nlinks;
	u_int event_index, i, ntargets;
	int error, ri;
	bool descendants;

	sx_assert(&pmc_sx, SX_XLOCKED);
	pg = pmu_group_from_pmc(pm);
	KASSERT(pg != NULL && pg->pg_committed && pg->pg_leader != NULL &&
	    pg->pg_leader->pe_pmc == pm,
	    ("[pmc,%d] invalid grouped attach pm=%p pg=%p", __LINE__, pm, pg));
	KASSERT(pg->pg_explicit_target == NULL && pg->pg_pp == NULL &&
	    LIST_EMPTY(&pg->pg_targets),
	    ("[pmc,%d] group %u already has targets", __LINE__, pg->pg_id));

	descendants = (pm->pm_flags & PMC_F_DESCENDANTS) != 0;
	if (descendants)
		sx_slock(&proctree_lock);

	ntargets = 1;
	if (descendants) {
		ntargets = 0;
		for (target = top; target != NULL;
		    target = pmc_next_descendant(top, target))
			ntargets++;
	}
	targets = mallocarray(ntargets, sizeof(*targets), M_TEMP,
	    M_WAITOK | M_ZERO);
	nlinks = pg->pg_assigned ? (size_t)ntargets * pg->pg_nevents : 0;
	links = nlinks != 0 ?
	    mallocarray(nlinks, sizeof(*links), M_TEMP, M_WAITOK | M_ZERO) :
	    NULL;

	error = 0;
	i = 0;
	for (target = top; target != NULL && i < ntargets;
	    target = descendants ? pmc_next_descendant(top, target) : NULL) {
		PROC_LOCK(target);
		if ((target->p_flag & P_WEXIT) != 0) {
			PROC_UNLOCK(target);
			error = ESRCH;
			break;
		}
		/* Each target must be debuggable, as in PMCATTACH. */
		error = p_candebug(curthread, target);
		PROC_UNLOCK(target);
#ifdef HWPMC_DEBUG
		if (error == 0) {
			KFAIL_POINT_EVAL(attach_authorization,
			    error = RETURN_VALUE != 0 ? RETURN_VALUE : EPERM);
		}
#endif
		if (error != 0)
			break;

		pp = pmc_find_process_descriptor(target, PMC_FLAG_NONE);
		if (pp == NULL) {
			pp = pmc_find_process_descriptor(target,
			    PMC_FLAG_ALLOCATE);
			targets[i].pgat_new_pp = true;
		}
		targets[i].pgat_proc = target;
		targets[i].pgat_pp = pp;
		pgt = pmu_group_target_alloc(pg, pp, i == 0, M_WAITOK);
		if (pgt == NULL) {
			error = ENOMEM;
			break;
		}
		targets[i].pgat_edge = pgt;

		if (pg->pg_assigned) {
			event_index = 0;
			TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
				ri = PMC_TO_ROWINDEX(pe->pe_pmc);
				KASSERT(ri >= 0 && ri < md->pmd_npmc,
				    ("[pmc,%d] invalid group row %d", __LINE__,
				    ri));
				if (pp->pp_pmcs[ri].pp_pmc != NULL) {
					error = EBUSY;
					break;
				}
				link_index = (size_t)i * pg->pg_nevents +
				    event_index++;
				links[link_index] =
				    pmc_target_object_alloc(M_WAITOK, true);
				if (links[link_index] == NULL) {
					error = ENOMEM;
					break;
				}
			}
			if (error != 0)
				break;
		}
		i++;
	}
	if (error != 0)
		goto fail;

	KASSERT(i == ntargets,
	    ("[pmc,%d] prepared %u of %u group targets", __LINE__, i,
	    ntargets));
	pmc_test_descendants_attach_pause(pg, ntargets);

	/* All operations that can fail must finish before publication. */
	for (i = 0; i < ntargets; i++)
		pmu_group_target_publish(targets[i].pgat_edge);
	if (pg->pg_assigned) {
		for (i = 0; i < ntargets; i++) {
			event_index = 0;
			TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
				link_index = (size_t)i * pg->pg_nevents +
				    event_index++;
				pmc_link_target_process_preallocated(pe->pe_pmc,
				    targets[i].pgat_pp, links[link_index]);
				links[link_index] = NULL;
			}
		}
	}
	for (i = 0; i < ntargets; i++) {
		PROC_LOCK(targets[i].pgat_proc);
		targets[i].pgat_proc->p_flag |= P_HWPMC;
		PROC_UNLOCK(targets[i].pgat_proc);
		pmc_group_log_attach(pg, targets[i].pgat_proc);
	}

	free(links, M_TEMP);
	free(targets, M_TEMP);
	if (descendants)
		sx_sunlock(&proctree_lock);
	return (0);

fail:
	for (link_index = 0; link_index < nlinks; link_index++)
		pmc_target_object_free(links[link_index]);
	for (i = 0; i < ntargets; i++) {
		pmu_group_target_discard(targets[i].pgat_edge);
		if (!targets[i].pgat_new_pp)
			continue;
		pp = targets[i].pgat_pp;
		KASSERT(pp != NULL && pp->pp_refcnt == 0 &&
		    LIST_EMPTY(&pp->pp_pmu_groups) &&
		    LIST_EMPTY(&pp->pp_pmu_targets),
		    ("[pmc,%d] prepared process descriptor became live",
		    __LINE__));
		pmc_remove_process_descriptor(pp);
		LIST_INSERT_HEAD(&dead, pp, pp_next);
	}
	free(links, M_TEMP);
	free(targets, M_TEMP);
	if (descendants)
		sx_sunlock(&proctree_lock);
	if (!LIST_EMPTY(&dead))
		pmc_reclaim_processes(&dead);
	return (error);
}

/*
 * Attach a process, and optionally its children.
 */
int
pmc_attach_process(struct proc *p, struct pmc *pm)
{
	pmu_group_t *pg;
	int error;
	struct proc *target, *top;
	struct pmc_processhash dead = LIST_HEAD_INITIALIZER(dead);
	u_int ntargets __pmcdbg_used;

	sx_assert(&pmc_sx, SX_XLOCKED);

	PMCDBG5(PRC,ATT,1, "attach pm=%p ri=%d proc=%p (%d, %s)", pm,
	    PMC_TO_ROWINDEX(pm), p, p->p_pid, p->p_comm);

	/*
	 * If this PMC successfully allowed a GETMSR operation
	 * in the past, disallow further ATTACHes.
	 */
	if ((pm->pm_flags & PMC_PP_ENABLE_MSR_ACCESS) != 0)
		return (EPERM);

	pg = pmu_group_from_pmc(pm);
	if (pg != NULL)
		return (pmc_attach_group_processes(p, pm));

	if ((pm->pm_flags & PMC_F_DESCENDANTS) == 0)
		return (pmc_attach_one_process(p, pm));

	/*
	 * Traverse all child processes, attaching them to
	 * this PMC.
	 */
	sx_slock(&proctree_lock);

	top = p;
	ntargets = 0;
	for (target = top; target != NULL;
	    target = pmc_next_descendant(top, target))
		ntargets++;
	pmc_test_descendants_attach_pause(NULL, ntargets);

	error = 0;
	for (target = top; target != NULL;
	    target = pmc_next_descendant(top, target)) {
		error = pmc_attach_one_process(target, pm);
		if (error != 0)
			break;
	}

	if (error != 0)
		(void)pmc_detach_process(top, pm, &dead);

	sx_sunlock(&proctree_lock);
	if (!LIST_EMPTY(&dead))
		pmc_reclaim_processes(&dead);
	return (error);
}

/*
 * Move to each CPU where a thread of 'p' runs.  The scheduler then
 * switches that thread out, and the switch-out removes its PMCs from
 * the CPU.  A detached PMC can otherwise stay on the row of a remote
 * CPU after a new PMC takes the row of 'p'.
 */
static void
pmc_switch_out_running_threads(struct proc *p)
{
	struct pmc_binding pb;
	struct thread *td;
	cpuset_t cpus;
	int cpu;

	sx_assert(&pmc_sx, SX_XLOCKED);
	CPU_ZERO(&cpus);
	PROC_LOCK(p);
	FOREACH_THREAD_IN_PROC(p, td) {
		if (td == curthread)
			continue;
		thread_lock(td);
		if (TD_IS_RUNNING(td))
			CPU_SET(td->td_oncpu, &cpus);
		thread_unlock(td);
	}
	PROC_UNLOCK(p);
	if (CPU_EMPTY(&cpus))
		return;

	pmc_save_cpu_binding(&pb);
	CPU_FOREACH_ISSET(cpu, &cpus) {
		if (pmc_cpu_is_active(cpu))
			pmc_select_cpu(cpu);
	}
	pmc_restore_cpu_binding(&pb);
}

/*
 * Queue each empty descriptor for reclamation after the tree walk.
 * Exec passes NULL because it still needs the descriptor for its scan.
 */
static int
pmc_detach_one_process(struct proc *p, struct pmc *pm,
    struct pmc_processhash *dead)
{
	int ri;
	struct pmc_process *pp;

	sx_assert(&pmc_sx, SX_XLOCKED);

	KASSERT(pm != NULL,
	    ("[pmc,%d] null pm pointer", __LINE__));

	ri = PMC_TO_ROWINDEX(pm);

	PMCDBG5(PRC,ATT,2, "detach-one pm=%p ri=%d proc=%p (%d, %s)",
	    pm, ri, p, p->p_pid, p->p_comm);

	/* Deferred group members are not in pp_pmcs[]. */
	if (PMC_ROW_IS_UNASSIGNED(pm)) {
		pm->pm_flags &= ~PMC_F_ATTACH_DONE;
		return (0);
	}

	if ((pp = pmc_find_process_descriptor(p, 0)) == NULL)
		return (ESRCH);

	if (pp->pp_pmcs[ri].pp_pmc != pm)
		return (EINVAL);

	/*
	 * If this is a process-virtual PMC that is still loaded on the
	 * hardware of the CPU we are running on (the common case when a
	 * process detaches a PMC from itself), take it off and drop its
	 * runcount reference now.  The reference is otherwise only
	 * dropped by the switch-out reclaim, which the scheduler stops
	 * calling once P_HWPMC is cleared below - leaking it and later
	 * wedging pmc_wait_for_pmc_idle() at release time.
	 */
	if (PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm))) {
		critical_enter();
		pmc_reclaim_pmc_from_cpu(pm, pp, curthread->td_oncpu);
		critical_exit();
	}

	pmc_unlink_target_process(pm, pp);

	/* Remove the PMC from the CPUs where 'p' still runs. */
	if (PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)))
		pmc_switch_out_running_threads(p);

	/* Issue a detach entry if a log file is configured */
	if (pm->pm_owner->po_flags & PMC_PO_OWNS_LOGFILE)
		pmclog_process_pmcdetach(pm, p->p_pid);

	/*
	 * If there are no PMCs targeting this process, we remove its
	 * descriptor from the target hash table and unset the P_HWPMC
	 * flag in the struct proc.
	 */
	KASSERT(pp->pp_refcnt >= 0 && pp->pp_refcnt <= (int) md->pmd_npmc,
	    ("[pmc,%d] Illegal refcnt %d for process struct %p",
		__LINE__, pp->pp_refcnt, pp));

	if (pp->pp_refcnt != 0 || !LIST_EMPTY(&pp->pp_pmu_groups) ||
	    !LIST_EMPTY(&pp->pp_pmu_targets))
		return (0);

	/*
	 * This detach removed the process' last PMC and we are about to
	 * clear P_HWPMC.  If the detached PMC was its last target and is
	 * still loaded on other CPUs (e.g. sibling threads of a
	 * multi-threaded target, or a target running on another CPU),
	 * drain those references first: the target is already unlinked so
	 * it cannot reload the PMC, and P_HWPMC is still set so those
	 * CPUs' switch-out reclaim still runs. Preempt CPUs that still
	 * hold the PMC so a lone target thread switches out.
	 */
	if (PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)) &&
	    LIST_EMPTY(&pm->pm_targets)) {
		/* Wait for switch-in readers before draining runcount. */
		epoch_wait(global_epoch);
		while (counter_u64_fetch(pm->pm_runcount) > 0) {
			pmc_force_switch_out(pm);
			pmc_force_context_switch();
		}
	}

	pmc_remove_process_descriptor(pp);
	if (dead != NULL)
		LIST_INSERT_HEAD(dead, pp, pp_next);

	PROC_LOCK(p);
	p->p_flag &= ~P_HWPMC;
	PROC_UNLOCK(p);

	return (0);
}

/*
 * Detach a process and optionally its descendants from a PMC.
 */
static int
pmc_detach_process(struct proc *p, struct pmc *pm,
    struct pmc_processhash *dead)
{
	struct proc *top;

	sx_assert(&pmc_sx, SX_XLOCKED);

	PMCDBG5(PRC,ATT,1, "detach pm=%p ri=%d proc=%p (%d, %s)", pm,
	    PMC_TO_ROWINDEX(pm), p, p->p_pid, p->p_comm);

	if ((pm->pm_flags & PMC_F_DESCENDANTS) == 0)
		return (pmc_detach_one_process(p, pm, dead));

	/*
	 * Traverse all children, detaching them from this PMC.  We
	 * ignore errors since we could be detaching a PMC from a
	 * partially attached proc tree.
	 */
	sx_slock(&proctree_lock);

	top = p;
	for (;;) {
		(void)pmc_detach_one_process(p, pm, dead);

		if (!LIST_EMPTY(&p->p_children)) {
			p = LIST_FIRST(&p->p_children);
		} else {
			for (;;) {
				if (p == top)
					goto done;
				if (LIST_NEXT(p, p_sibling)) {
					p = LIST_NEXT(p, p_sibling);
					break;
				}
				p = p->p_pptr;
			}
		}
	}
done:
	sx_sunlock(&proctree_lock);
	if (LIST_EMPTY(&pm->pm_targets))
		pm->pm_flags &= ~PMC_F_ATTACH_DONE;

	return (0);
}

/*
 * Handle events after an exec() for a process:
 *  - Inform log owners of the new exec() event
 *  - Release any PMCs owned by the process before the exec()
 *  - Detach PMCs from the target if required
 */
static void
pmc_process_exec(struct thread *td, struct pmckern_procexec *pk)
{
	pmu_event_t *pe;
	pmu_group_t *pg;
	struct pmc *pm;
	struct pmc_owner *po;
	struct pmc_process *pp;
	struct proc *p;
	char *fullpath, *freepath;
	u_int ri;
	bool is_using_hwpmcs;

	sx_assert(&pmc_sx, SX_XLOCKED);

	p = td->td_proc;
	pmc_getfilename(p->p_textvp, &fullpath, &freepath);

	PMC_EPOCH_ENTER();
	/* Inform owners of SS mode PMCs of the exec event. */
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0) {
			pmclog_process_procexec(po, PMC_ID_INVALID, p->p_pid,
			    pk->pm_baseaddr, pk->pm_dynaddr, fullpath);
		}
	}
	PMC_EPOCH_EXIT();

	PROC_LOCK(p);
	is_using_hwpmcs = (p->p_flag & P_HWPMC) != 0;
	PROC_UNLOCK(p);

	if (!is_using_hwpmcs) {
		if (freepath != NULL)
			free(freepath, M_TEMP);
		return;
	}

	/*
	 * PMCs are not inherited across an exec(): remove any PMCs that this
	 * process is the owner of.
	 */
	if ((po = pmc_find_owner_descriptor(p)) != NULL) {
		pmc_remove_owner(po);
		pmc_destroy_owner_descriptor(po);
	}

	/*
	 * If the process being exec'ed is not the target of any PMC, we are
	 * done.
	 */
	if ((pp = pmc_find_process_descriptor(p, 0)) == NULL) {
		if (freepath != NULL)
			free(freepath, M_TEMP);
		return;
	}

	/*
	 * Log the exec event to all monitoring owners. Skip owners who have
	 * already received the event because they had system sampling PMCs
	 * active.
	 */
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		if ((pm = pp->pp_pmcs[ri].pp_pmc) == NULL)
			continue;

		po = pm->pm_owner;
		if (po->po_sscount == 0 &&
		    (po->po_flags & PMC_PO_OWNS_LOGFILE) != 0) {
			pmclog_process_procexec(po, pm->pm_handle, p->p_pid,
			    pk->pm_baseaddr, pk->pm_dynaddr, fullpath);
		}
	}
	LIST_FOREACH(pg, &pp->pp_pmu_groups, pg_proc_next) {
		TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
			pm = pe->pe_pmc;
			if (!PMC_ROW_IS_UNASSIGNED(pm))
				continue;
			po = pm->pm_owner;
			if (po->po_sscount == 0 &&
			    (po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
				pmclog_process_procexec(po, pm->pm_handle,
				    p->p_pid, pk->pm_baseaddr, pk->pm_dynaddr,
			    fullpath);
		}
	}

	if (freepath != NULL)
		free(freepath, M_TEMP);

	PMCDBG4(PRC,EXC,1, "exec proc=%p (%d, %s) cred-changed=%d",
	    p, p->p_pid, p->p_comm, pk->pm_credentialschanged);

	if (pk->pm_credentialschanged == 0) { /* No change */
		pmu_pp_kick_after_exec(pp);
		return;
	}

	/*
	 * If the newly exec()'ed process has a different credential
	 * than before, allow it to be the target of a PMC only if
	 * the PMC's owner has sufficient privilege.
	 */
	for (;;) {
		struct pmu_group_target *pgt;

		pg = NULL;
		LIST_FOREACH(pgt, &pp->pp_pmu_targets, pgt_process_next) {
			if (pgt->pgt_group->pg_releasing)
				continue;
			if (!pmc_owner_can_follow_exec(
			    pgt->pgt_group->pg_leader->pe_pmc)) {
				pg = pgt->pgt_group;
				break;
			}
		}
		if (pg == NULL)
			break;
		if (pg->pg_pp == pp)
			pmu_group_detach_target(pg, pp);
		else
			pmu_group_detach_inherited_target(pg, pp);
	}
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		pm = pp->pp_pmcs[ri].pp_pmc;
		if (pm == NULL || pmu_event_from_pmc(pm) != NULL)
			continue;
		if (!pmc_owner_can_follow_exec(pm))
			pmc_detach_one_process(td->td_proc, pm, NULL);
	}
	pmu_pp_kick_after_exec(pp);

	KASSERT(pp->pp_refcnt >= 0 && pp->pp_refcnt <= md->pmd_npmc,
	    ("[pmc,%d] Illegal ref count %u on pp %p", __LINE__,
		pp->pp_refcnt, pp));

	/*
	 * If this process is no longer the target of any
	 * PMCs, we can remove the process entry and free
	 * up space.
	 */
	if (pp->pp_refcnt == 0 && LIST_EMPTY(&pp->pp_pmu_groups) &&
	    LIST_EMPTY(&pp->pp_pmu_targets)) {
		if (!pp->pp_pmu_unhashed)
			pmc_remove_process_descriptor(pp);
		pmc_wait_for_readers();
		pmc_destroy_process_descriptor(pp);
		PROC_LOCK(p);
		p->p_flag &= ~P_HWPMC;
		PROC_UNLOCK(p);
	}
}

/*
 * Execute optional context-switch batch operations for all classes.
 */
static void
pmc_process_csw_start_all(int cpu)
{
	struct pmc_classdep *pcd;
	u_int class;

	for (class = 0; class < md->pmd_nclass; class++) {
		pcd = &md->pmd_classdep[class];
		if (pcd->pcd_start_all != NULL)
			(void)pcd->pcd_start_all(cpu);
	}
}

static void
pmc_process_csw_stop_all(int cpu)
{
	struct pmc_classdep *pcd;
	u_int class;

	for (class = 0; class < md->pmd_nclass; class++) {
		pcd = &md->pmd_classdep[class];
		if (pcd->pcd_stop_all != NULL)
			(void)pcd->pcd_stop_all(cpu);
	}
}

/*
 * Thread context switch, IN direction.
 */
static void
pmc_process_csw_in(struct thread *td)
{

	pmc_process_csw_in_flags(td, false);
}

/* With 'reload', the thread is on the CPU: load only missing PMCs. */
static void
pmc_process_csw_in_flags(struct thread *td, bool reload)
{
	struct pmc *pm, *hwpm;
	struct pmc_classdep *pcd;
	struct pmc_cpu *pc;
	struct pmc_hw *phw __diagused;
	struct pmc_process *pp;
	struct pmc_thread *pt;
	struct proc *p;
	pmc_value_t newvalue;
	int cpu;
	u_int adjri, ri;

	p = td->td_proc;
	pt = NULL;
	epoch_enter(global_epoch);
	if ((pp = pmc_find_process_descriptor(p, PMC_FLAG_NONE)) == NULL) {
		epoch_exit(global_epoch);
		return;
	}

	KASSERT(pp->pp_proc == td->td_proc,
	    ("[pmc,%d] not my thread state", __LINE__));

	critical_enter(); /* no preemption from this point */

	cpu = PCPU_GET(cpuid); /* td->td_oncpu is invalid */

	PMCDBG5(CSW,SWI,1, "cpu=%d proc=%p (%d, %s) pp=%p", cpu, p,
	    p->p_pid, p->p_comm, pp);

	KASSERT(cpu >= 0 && cpu < pmc_cpu_max(),
	    ("[pmc,%d] weird CPU id %d", __LINE__, cpu));

	pc = pmc_pcpu[cpu];

	pmu_group_csw_in(td, pp, reload);

	for (ri = 0; ri < md->pmd_npmc; ri++) {
		pm = (struct pmc *)atomic_load_acq_ptr(
		    (uintptr_t *)&pp->pp_pmcs[ri].pp_pmc);
		if (pm == NULL)
			continue;

		KASSERT(PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)),
		    ("[pmc,%d] Target PMC in non-virtual mode (%d)",
		    __LINE__, PMC_TO_MODE(pm)));
		KASSERT(PMC_TO_ROWINDEX(pm) == ri,
		    ("[pmc,%d] Row index mismatch pmc %d != ri %d",
		    __LINE__, PMC_TO_ROWINDEX(pm), ri));

		/*
		 * Only PMCs that are marked as 'RUNNING' need
		 * be placed on hardware.
		 */
		if (pm->pm_state != PMC_STATE_RUNNING)
			continue;
		if (pm->pm_pmu != NULL && !pmu_group_csw_can_start(pm, td, cpu))
			continue;

		/*
		 * On reload, load only into an empty row.  A switch-in can
		 * load this PMC first.  A PMC detached while this thread ran
		 * stays on the row until the switch-out removes it.  The
		 * next switch-in then loads this PMC.
		 */
		pcd = pmc_ri_to_classdep(md, ri, &adjri);
		if (reload) {
			hwpm = NULL;
			(void)pcd->pcd_get_config(cpu, adjri, &hwpm);
			if (hwpm != NULL)
				continue;
		}

		KASSERT(counter_u64_fetch(pm->pm_runcount) >= 0,
		    ("[pmc,%d] pm=%p runcount %ju", __LINE__, pm,
		    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

		/* Increment the PMC runcount. */
		pmc_runcount_add(pm, 1);

		/* configure the HWPMC we are going to use. */
		(void)pcd->pcd_config_pmc(cpu, adjri, pm);

		phw = pc->pc_hwpmcs[ri];

		KASSERT(phw != NULL,
		    ("[pmc,%d] null hw pointer", __LINE__));

		KASSERT(phw->phw_pmc == pm,
		    ("[pmc,%d] hw->pmc %p != pmc %p", __LINE__,
			phw->phw_pmc, pm));

		/*
		 * Write out saved value and start the PMC.
		 *
		 * Sampling PMCs use a per-thread value, while
		 * counting mode PMCs use a per-pmc value that is
		 * inherited across descendants.
		 */
		if (PMC_TO_MODE(pm) == PMC_MODE_TS) {
			if (pt == NULL)
				pt = pmc_find_thread_descriptor(pp, td,
				    PMC_FLAG_NONE);

			KASSERT(pt != NULL,
			    ("[pmc,%d] No thread found for td=%p", __LINE__,
			    td));

			mtx_pool_lock_spin(pmc_mtxpool, pm);

			/*
			 * If we have a thread descriptor, use the per-thread
			 * counter in the descriptor. If not, we will use
			 * a per-process counter.
			 *
			 * TODO: Remove the per-process "safety net" once
			 * we have thoroughly tested that we don't hit the
			 * above assert.
			 */
			if (pt != NULL) {
				if (pt->pt_pmcs[ri].pt_pmcval > 0)
					newvalue = pt->pt_pmcs[ri].pt_pmcval;
				else
					newvalue = pm->pm_sc.pm_reloadcount;
			} else {
				/*
				 * Use the saved value calculated after the most
				 * recent time a thread using the shared counter
				 * switched out. Reset the saved count in case
				 * another thread from this process switches in
				 * before any threads switch out.
				 */
				newvalue = pp->pp_pmcs[ri].pp_pmcval;
				pp->pp_pmcs[ri].pp_pmcval =
				    pm->pm_sc.pm_reloadcount;
			}
			mtx_pool_unlock_spin(pmc_mtxpool, pm);
			KASSERT(newvalue > 0 && newvalue <=
			    pm->pm_sc.pm_reloadcount,
			    ("[pmc,%d] pmcval outside of expected range cpu=%d "
			    "ri=%d pmcval=%jx pm_reloadcount=%jx", __LINE__,
			    cpu, ri, newvalue, pm->pm_sc.pm_reloadcount));
		} else {
			KASSERT(PMC_TO_MODE(pm) == PMC_MODE_TC,
			    ("[pmc,%d] illegal mode=%d", __LINE__,
			    PMC_TO_MODE(pm)));
			mtx_pool_lock_spin(pmc_mtxpool, pm);
			newvalue = PMC_PCPU_SAVED(cpu, ri) =
			    pm->pm_gv.pm_savedvalue;
			pm->pm_pcpu_state[cpu].pps_read_delta = 0;
			mtx_pool_unlock_spin(pmc_mtxpool, pm);
		}

		PMCDBG3(CSW,SWI,1,"cpu=%d ri=%d new=%jd", cpu, ri, newvalue);

		(void)pcd->pcd_write_pmc(cpu, adjri, pm, newvalue);

		/* If a sampling mode PMC, reset stalled state. */
		if (PMC_TO_MODE(pm) == PMC_MODE_TS)
			pm->pm_pcpu_state[cpu].pps_stalled = 0;

		/* Indicate that we desire this to run. */
		pm->pm_pcpu_state[cpu].pps_cpustate = 1;

		/* Start the PMC. */
		(void)pcd->pcd_start_pmc(cpu, adjri, pm);
	}

	/*
	 * Perform any other architecture/cpu dependent thread
	 * switch-in actions.
	 */
	(void)(*md->pmd_switch_in)(pc, pp);

	/* Commit all class PMC start updates at one boundary. */
	pmc_process_csw_start_all(cpu);
	pmu_group_csw_in_complete(td, cpu);

	critical_exit();
	epoch_exit(global_epoch);
}

/*
 * Compute the change in a counter's value since it was last written.
 * The hardware counter is only pcd_width bits wide and wraps around,
 * while the value seeded into it may occupy the full 64-bit range, so
 * take the difference modulo the counter width.
 */
static pmc_value_t
pmc_delta(const struct pmc_classdep *pcd, pmc_value_t newvalue,
    pmc_value_t oldvalue)
{
	pmc_value_t delta;

	delta = newvalue - oldvalue;
	if (pcd->pcd_width < 64)
		delta &= ((pmc_value_t)1 << pcd->pcd_width) - 1;
	return (delta);
}

struct pmc_group_snapshot_context {
	pmu_group_t			*pgsc_group;
	struct pmc_op_pmcgroupread	*pgsc_snapshot;
	volatile u_int			pgsc_error;
	volatile u_int			pgsc_finalizer;
	volatile u_int			pgsc_done;
};

static void
pmc_group_snapshot_member(struct pmc_group_member *member, pmu_event_t *pe)
{
	struct pmc *pm;

	pm = pe->pe_pmc;
	member->pm_pmcid = pm->pm_handle;
	if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
		member->pm_mflags = PMC_GROUP_MEMBER_F_SAMPLES;
		member->pm_value = counter_u64_fetch(pe->pe_samples);
		return;
	}
	mtx_pool_lock_spin(pmc_mtxpool, pm);
	member->pm_value = pm->pm_gv.pm_savedvalue;
	mtx_pool_unlock_spin(pmc_mtxpool, pm);
}

static void
pmc_group_snapshot_cpu(void *arg)
{
	struct pmc_group_snapshot_context *ctx;
	struct pmc_classdep *pcd;
	struct pmc_process *pp;
	pmc_value_t newvalue, tmp;
	pmu_event_t *pe;
	pmu_group_t *pg;
	struct pmc *pm;
	int adjri, cpu, error, ri;

	ctx = arg;
	pg = ctx->pgsc_group;
	cpu = PCPU_GET(cpuid);
	critical_enter();
	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		pm = pe->pe_pmc;
		if (pm == NULL || PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)) ||
		    PMC_ROW_IS_UNASSIGNED(pm) ||
		    pm->pm_pcpu_state[cpu].pps_cpustate == 0)
			continue;
		ri = PMC_TO_ROWINDEX(pm);
		pcd = pmc_ri_to_classdep(md, ri, &adjri);
		if (pcd == NULL || pcd->pcd_read_pmc == NULL) {
			atomic_cmpset_int(&ctx->pgsc_error, 0, EOPNOTSUPP);
			continue;
		}
		mtx_pool_lock_spin(pmc_mtxpool, pm);
		error = pcd->pcd_read_pmc(cpu, adjri, pm, &newvalue);
		if (error == 0) {
			tmp = pmc_delta(pcd, newvalue,
			    PMC_PCPU_SAVED(cpu, ri));
			pm->pm_gv.pm_savedvalue += tmp;
			PMC_PCPU_SAVED(cpu, ri) = newvalue;
			if (!ctx->pgsc_group->pg_system) {
				pp = ctx->pgsc_group->pg_pp;
				if (pp != NULL && pp->pp_pmcs[ri].pp_pmc == pm) {
					pp->pp_pmcs[ri].pp_pmcval += tmp;
					pm->pm_pcpu_state[cpu].pps_read_delta += tmp;
				}
			}
		}
		mtx_pool_unlock_spin(pmc_mtxpool, pm);
		if (error != 0)
			atomic_cmpset_int(&ctx->pgsc_error, 0,
			    error > 0 ? error : EIO);
	}
	critical_exit();
}

static void
pmc_group_snapshot_finalize(void *arg)
{
	struct pmc_group_snapshot_context *ctx;
	struct pmc_op_pmcgroupread *snapshot;
	struct pmu_group_time_snapshot times;
	pmu_event_t *pe;
	pmu_group_t *pg;
	u_int i;

	ctx = arg;
	if (!atomic_cmpset_int(&ctx->pgsc_finalizer, 0, 1)) {
		while (atomic_load_acq_int(&ctx->pgsc_done) == 0)
			cpu_spinwait();
		return;
	}
	if (ctx->pgsc_error != 0)
		goto out;

	pg = ctx->pgsc_group;
	snapshot = ctx->pgsc_snapshot;
	i = 0;
	pmc_group_snapshot_member(&snapshot->pm_members[i++], pg->pg_leader);
	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		if (pe != pg->pg_leader)
			pmc_group_snapshot_member(&snapshot->pm_members[i++], pe);
	}
	KASSERT(i == pg->pg_nevents,
	    ("[pmc,%d] group %u snapshot has %u of %u members", __LINE__,
	    pg->pg_id, i, pg->pg_nevents));

	mtx_pool_lock_spin(pmc_mtxpool, pg);
	pmu_group_time_snapshot_locked(pg, &times, cpu_ticks());
	snapshot->pm_gflags = times.pgts_system ?
	    PMC_GROUP_F_TIME_WALL_NS : PMC_GROUP_F_TIME_THREAD_NS;
	snapshot->pm_enabled = times.pgts_enabled;
	snapshot->pm_running = times.pgts_running;
	snapshot->pm_enabled_wall = times.pgts_enabled_wall;
	snapshot->pm_wall = times.pgts_wall;
	mtx_pool_unlock_spin(pmc_mtxpool, pg);

out:
	atomic_store_rel_int(&ctx->pgsc_done, 1);
}

static int
pmc_group_snapshot_counts(pmu_group_t *pg,
    struct pmc_op_pmcgroupread *snapshot)
{
	struct pmc_group_snapshot_context ctx;
	struct pmc *pm;
	cpuset_t cpus;
	bool transitioning;
	int cpu;

	pm = pg->pg_leader->pe_pmc;
	critical_enter();
	for (;;) {
		CPU_ZERO(&cpus);
		transitioning = false;
		mtx_lock_spin(&pg->pg_snapshot_lock);
		pg->pg_snapshot_pending = true;
		mtx_pool_lock_spin(pmc_mtxpool, pg);
		if (!pg->pg_system) {
			for (cpu = 0; (u_int)cpu < pg->pg_ncpu; cpu++) {
				if (pg->pg_cpu_state[cpu].pgcs_transitioning) {
					transitioning = true;
					break;
				}
			}
		}
		if (!transitioning) {
			pg->pg_snapshot_active = true;
			pg->pg_snapshot_pending = false;
			if (!PMC_ROW_IS_UNASSIGNED(pm)) {
				for (cpu = 0; cpu < pmc_cpu_max(); cpu++) {
					if (!pmc_cpu_is_active(cpu))
						continue;
					if (pm->pm_pcpu_state[cpu].pps_cpustate != 0 ||
					    (!pg->pg_system &&
					    (u_int)cpu < pg->pg_ncpu &&
					    pg->pg_cpu_state[cpu].pgcs_counted))
						CPU_SET(cpu, &cpus);
				}
			}
		}
		mtx_pool_unlock_spin(pmc_mtxpool, pg);
		mtx_unlock_spin(&pg->pg_snapshot_lock);
		if (!transitioning)
			break;
		/* Context switch hooks clear pgcs_transitioning. */
		DELAY(1);
	}

	ctx.pgsc_group = pg;
	ctx.pgsc_snapshot = snapshot;
	ctx.pgsc_error = 0;
	ctx.pgsc_finalizer = 0;
	ctx.pgsc_done = 0;
	if (CPU_EMPTY(&cpus))
		pmc_group_snapshot_finalize(&ctx);
	else
		smp_rendezvous_cpus(cpus, NULL, pmc_group_snapshot_cpu,
		    pmc_group_snapshot_finalize, &ctx);

	mtx_lock_spin(&pg->pg_snapshot_lock);
	KASSERT(pg->pg_snapshot_active,
	    ("[pmc,%d] inactive group snapshot", __LINE__));
	pg->pg_snapshot_active = false;
	mtx_unlock_spin(&pg->pg_snapshot_lock);
	critical_exit();
	return (ctx.pgsc_error);
}

/*
 * Take a process-virtual PMC off the hardware of 'cpu' if it is
 * currently loaded there for process 'pp', accumulating its final
 * count and dropping its runcount reference.  This is the same reclaim
 * that context switch out and process exit perform, factored out so it
 * can also run when a target is detached while the PMC may still be
 * live: the runcount reference is decremented by the switch-out reclaim
 * only, which the scheduler gates on P_HWPMC, so a detach that clears
 * P_HWPMC without draining would leak the reference and later wedge
 * pmc_wait_for_pmc_idle().  Must be called in a critical section.
 */
static void
pmc_reclaim_pmc_from_cpu(struct pmc *pm, struct pmc_process *pp, int cpu)
{
	struct pmc_classdep *pcd;
	struct pmc *phw_pm;
	pmc_value_t newvalue, tmp;
	u_int adjri, ri;

	ri = PMC_TO_ROWINDEX(pm);
	pcd = pmc_ri_to_classdep(md, ri, &adjri);

	/* Only reclaim if this PMC is actually loaded on this CPU. */
	phw_pm = NULL;
	(void)(*pcd->pcd_get_config)(cpu, adjri, &phw_pm);
	if (phw_pm != pm)
		return;

	KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
	    ("[pmc,%d] pm=%p runcount %ju", __LINE__, pm,
	    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

	if (pm->pm_pcpu_state[cpu].pps_cpustate) {
		pm->pm_pcpu_state[cpu].pps_cpustate = 0;
		if (pm->pm_pcpu_state[cpu].pps_stalled == 0) {
			(void)pcd->pcd_stop_pmc(cpu, adjri, pm);

			if (PMC_TO_MODE(pm) == PMC_MODE_TC) {
				(void)pcd->pcd_read_pmc(cpu, adjri, pm,
				    &newvalue);
				tmp = pmc_delta(pcd, newvalue,
				    PMC_PCPU_SAVED(cpu, ri));

				mtx_pool_lock_spin(pmc_mtxpool, pm);
				pm->pm_gv.pm_savedvalue += tmp;
				pp->pp_pmcs[ri].pp_pmcval += tmp;
				pm->pm_pcpu_state[cpu].pps_read_delta = 0;
				mtx_pool_unlock_spin(pmc_mtxpool, pm);
			}
		}
	}

	(void)pcd->pcd_config_pmc(cpu, adjri, NULL);
	pmc_runcount_add(pm, -1);
}

/*
 * Thread context switch OUT.
 */
static void
pmc_process_csw_out(struct thread *td)
{
	struct pmc *pm;
	struct pmc_classdep *pcd;
	struct pmc_cpu *pc;
	struct pmc_process *pp;
	struct pmc_thread *pt = NULL;
	struct proc *p;
	pmc_value_t logvalue, newvalue, tmp;
	enum pmc_mode mode;
	int cpu;
	u_int adjri, ri;

	/*
	 * Locate our process descriptor; this may be NULL if
	 * this process is exiting and we have already removed
	 * the process from the target process table.
	 *
	 * Note that due to kernel preemption, multiple
	 * context switches may happen while the process is
	 * exiting.
	 *
	 * Note also that if the target process cannot be
	 * found we still need to deconfigure any PMCs that
	 * are currently running on hardware.
	 */
	p = td->td_proc;
	epoch_enter(global_epoch);
	pp = pmc_find_process_descriptor(p, PMC_FLAG_NONE);

	critical_enter();

	cpu = PCPU_GET(cpuid); /* td->td_oncpu is invalid */

	PMCDBG5(CSW,SWO,1, "cpu=%d proc=%p (%d, %s) pp=%p", cpu, p,
	    p->p_pid, p->p_comm, pp);

	KASSERT(cpu >= 0 && cpu < pmc_cpu_max(),
	    ("[pmc,%d weird CPU id %d", __LINE__, cpu));

	pc = pmc_pcpu[cpu];

	pmu_group_csw_out(td, cpu);

	/* Close shared class gates before any PMC stop or read. */
	pmc_process_csw_stop_all(cpu);
	/*
	 * When a PMC gets unlinked from a target PMC, it will
	 * be removed from the target's pp_pmc[] array.
	 *
	 * However, on a MP system, the target could have been
	 * executing on another CPU at the time of the unlink.
	 * So, at context switch OUT time, we need to look at
	 * the hardware to determine if a PMC is scheduled on
	 * it.
	 */
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		pcd = pmc_ri_to_classdep(md, ri, &adjri);
		pm  = NULL;
		(void)(*pcd->pcd_get_config)(cpu, adjri, &pm);

		if (pm == NULL)	/* nothing at this row index */
			continue;

		mode = PMC_TO_MODE(pm);
		if (!PMC_IS_VIRTUAL_MODE(mode))
			continue; /* not a process virtual PMC */

		KASSERT(PMC_TO_ROWINDEX(pm) == ri,
		    ("[pmc,%d] ri mismatch pmc(%d) ri(%d)",
			__LINE__, PMC_TO_ROWINDEX(pm), ri));

		/*
		 * Change desired state, and then stop if not stalled.
		 * This two-step dance should avoid race conditions where
		 * an interrupt re-enables the PMC after this code has
		 * already checked the pm_stalled flag.
		 */
		pm->pm_pcpu_state[cpu].pps_cpustate = 0;
		if (pm->pm_pcpu_state[cpu].pps_stalled == 0)
			(void)pcd->pcd_stop_pmc(cpu, adjri, pm);

		KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
		    ("[pmc,%d] pm=%p runcount %ju", __LINE__, pm,
		    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

		/*
		 * If this PMC is associated with this process,
		 * save the reading.
		 */
		if (pm->pm_state != PMC_STATE_DELETED && pp != NULL &&
		    (struct pmc *)atomic_load_acq_ptr(
		    (uintptr_t *)&pp->pp_pmcs[ri].pp_pmc) == pm) {
			KASSERT(pp->pp_refcnt > 0,
			    ("[pmc,%d] pp refcnt = %d", __LINE__,
				pp->pp_refcnt));

			(void)pcd->pcd_read_pmc(cpu, adjri, pm, &newvalue);

			if (mode == PMC_MODE_TS) {
				PMCDBG3(CSW,SWO,1,"cpu=%d ri=%d val=%jd (samp)",
				    cpu, ri, newvalue);

				if (pt == NULL)
					pt = pmc_find_thread_descriptor(pp, td,
					    PMC_FLAG_NONE);

				KASSERT(pt != NULL,
				    ("[pmc,%d] No thread found for td=%p",
				    __LINE__, td));

				mtx_pool_lock_spin(pmc_mtxpool, pm);

				/*
				 * If we have a thread descriptor, save the
				 * per-thread counter in the descriptor. If not,
				 * we will update the per-process counter.
				 *
				 * TODO: Remove the per-process "safety net"
				 * once we have thoroughly tested that we
				 * don't hit the above assert.
				 */
				if (pt != NULL) {
					pt->pt_pmcs[ri].pt_pmcval = newvalue;
				} else {
					/*
					 * For sampling process-virtual PMCs,
					 * newvalue is the number of events to
					 * be seen until the next sampling
					 * interrupt. We can just add the events
					 * left from this invocation to the
					 * counter, then adjust in case we
					 * overflow our range.
					 *
					 * (Recall that we reload the counter
					 * every time we use it.)
					 */
					pp->pp_pmcs[ri].pp_pmcval += newvalue;
					if (pp->pp_pmcs[ri].pp_pmcval >
					    pm->pm_sc.pm_reloadcount) {
						pp->pp_pmcs[ri].pp_pmcval -=
						    pm->pm_sc.pm_reloadcount;
					}
				}
				mtx_pool_unlock_spin(pmc_mtxpool, pm);
			} else {
				/*
				 * For counting process-virtual PMCs, the
				 * hardware counter's value increases
				 * monotonically modulo the counter width;
				 * pmc_delta() recovers the increment even
				 * when the counter wrapped during the run.
				 */
				tmp = pmc_delta(pcd, newvalue,
				    PMC_PCPU_SAVED(cpu, ri));

				PMCDBG3(CSW,SWO,1,"cpu=%d ri=%d tmp=%jd (count)",
				    cpu, ri, tmp);

				mtx_pool_lock_spin(pmc_mtxpool, pm);
				pm->pm_gv.pm_savedvalue += tmp;
				pp->pp_pmcs[ri].pp_pmcval += tmp;
				logvalue = tmp +
				    pm->pm_pcpu_state[cpu].pps_read_delta;
				pm->pm_pcpu_state[cpu].pps_read_delta = 0;
				mtx_pool_unlock_spin(pmc_mtxpool, pm);

				if (pm->pm_flags & PMC_F_LOG_PROCCSW)
					pmclog_process_proccsw(pm, pp, logvalue, td);
			}
		}

		/* Mark hardware as free. */
		(void)pcd->pcd_config_pmc(cpu, adjri, NULL);
		pmc_runcount_add(pm, -1);
	}

	/*
	 * Perform any other architecture/cpu dependent thread
	 * switch out functions.
	 */
	(void)(*md->pmd_switch_out)(pc, pp);
	pmu_group_csw_out_complete(td, cpu);

	critical_exit();
	epoch_exit(global_epoch);
}

/*
 * TDA_HWPMC handler.  Load PMCs started while this thread was running.
 * The scheduler may keep the thread on the CPU without calling the
 * switch hooks, so do not wait for a switch.
 *
 * The handler can sleep before it enters a critical section.  Hold
 * pmc_sx shared: a detach, an exit or an unload cannot then free the
 * process descriptor that the reload uses.
 */
void
pmc_ast_load(struct thread *td)
{

	KASSERT(td == curthread, ("[pmc,%d] td != curthread", __LINE__));
	if (!PMC_PROC_IS_USING_PMCS(td->td_proc))
		return;
	sx_slock(&pmc_sx);
	if (pmc_hook != NULL && PMC_PROC_IS_USING_PMCS(td->td_proc))
		pmc_process_csw_in_flags(td, true);
	sx_sunlock(&pmc_sx);
}

#ifdef SMP
/* Send the TDA_HWPMC AST to the running threads of 'p'. */
static void
pmc_load_running_proc(struct proc *p)
{
	struct thread *td;

	PROC_LOCK(p);
	FOREACH_THREAD_IN_PROC(p, td) {
		if (td == curthread)
			continue;
		thread_lock(td);
		if (TD_IS_RUNNING(td)) {
			ast_sched_locked(td, TDA_HWPMC);
			forward_signal(td);
		}
		thread_unlock(td);
	}
	PROC_UNLOCK(p);
}

/*
 * Load a started PMC on running target threads.  Other threads load it
 * at switch-in.  Group targets are on pg_targets.
 */
static void
pmc_load_running_threads(struct pmc *pm)
{
	struct pmu_group_target *pgt;
	struct pmc_target *ptgt;
	pmu_group_t *pg;

	sx_assert(&pmc_sx, SX_XLOCKED);
	pg = pmu_group_from_pmc(pm);
	if (pg != NULL) {
		LIST_FOREACH(pgt, &pg->pg_targets, pgt_group_next)
			pmc_load_running_proc(pgt->pgt_pp->pp_proc);
		return;
	}
	LIST_FOREACH(ptgt, &pm->pm_targets, pt_next)
		pmc_load_running_proc(ptgt->pt_process->pp_proc);
}
#endif

/*
 * A new thread for a process.
 */
static void
pmc_process_thread_add(struct thread *td)
{
	struct pmc_process *pmc;

	pmc = pmc_find_process_descriptor(td->td_proc, PMC_FLAG_NONE);
	if (pmc != NULL)
		pmc_find_thread_descriptor(pmc, td, PMC_FLAG_ALLOCATE);
}

/*
 * A thread delete for a process.
 */
static void
pmc_process_thread_delete(struct thread *td)
{
	struct pmc_process *pmc;
	struct pmc_thread *pt;

	epoch_enter(global_epoch);
	pmc = pmc_find_process_descriptor(td->td_proc, PMC_FLAG_NONE);
	if (pmc != NULL) {
		pt = pmc_find_thread_descriptor(pmc, td, PMC_FLAG_REMOVE);
		pmu_thread_residual_remove(pmc, td->td_tid);
		pmc_thread_descriptor_pool_free(pt);
	}
	epoch_exit(global_epoch);
}

/*
 * Handle a userret() call for a thread.
 */
static void
pmc_process_thread_userret(struct thread *td)
{
	sched_pin();
	pmc_capture_user_callchain(curcpu, PMC_UR, td->td_frame);
	sched_unpin();
}

/*
 * Return true if the group has an unassigned sampling event.
 */
static bool
pmc_group_needs_mapping(pmu_group_t *pg)
{
	pmu_event_t *pe;
	struct pmc *pm;

	if (pg->pg_releasing || pg->pg_owner == NULL ||
	    (pg->pg_owner->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
		return (false);

	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		pm = pe->pe_pmc;
		if (pm != NULL && PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)) &&
		    PMC_ROW_IS_UNASSIGNED(pm))
			return (true);
	}
	return (false);
}

/*
 * Log memory mappings to owners of unassigned sampling groups.
 */
#define	PMC_GROUP_MAP_OWNERS	8

static void
pmc_log_group_mapping(struct pmc_process *pp, pid_t pid, uintfptr_t start,
    uintfptr_t end, const char *path)
{
	struct pmc_owner *owners[PMC_GROUP_MAP_OWNERS];
	pmu_group_t *pg, *other;
	struct pmc_owner *po;
	u_int i, nowners;

	/* Check the list without a lock. */
	if (LIST_EMPTY(&pp->pp_pmu_groups))
		return;

	nowners = 0;
	mtx_lock_spin(&pp->pp_pmu_lock);
	LIST_FOREACH(pg, &pp->pp_pmu_groups, pg_proc_next) {
		if (!pmc_group_needs_mapping(pg))
			continue;
		po = pg->pg_owner;

		/* Skip a duplicate owner. */
		LIST_FOREACH(other, &pp->pp_pmu_groups, pg_proc_next) {
			if (other == pg)
				break;
			if (other->pg_owner == po &&
			    pmc_group_needs_mapping(other))
				break;
		}
		if (other != pg)
			continue;

		if (nowners < nitems(owners)) {
			owners[nowners++] = po;
			continue;
		}

		/* Emit mapping records under a spin lock, without wakeup. */
		if (path != NULL)
			pmclog_process_map_in_nowakeup(po, pid, start, path);
		else
			pmclog_process_map_out_nowakeup(po, pid, start,
			    end);
	}
	mtx_unlock_spin(&pp->pp_pmu_lock);

	for (i = 0; i < nowners; i++) {
		if (path != NULL)
			pmclog_process_map_in(owners[i], pid, start, path);
		else
			pmclog_process_map_out(owners[i], pid, start, end);
	}
}

/*
 * A mapping change for a process.
 */
static void
pmc_process_mmap(struct thread *td, struct pmckern_map_in *pkm)
{
	const struct pmc *pm;
	struct pmc_process *pp;
	struct pmc_owner *po;
	char *fullpath, *freepath;
	pid_t pid;
	int ri;

	MPASS(!in_epoch(global_epoch_preempt));

	freepath = fullpath = NULL;
	pmc_getfilename((struct vnode *)pkm->pm_file, &fullpath, &freepath);

	pid = td->td_proc->p_pid;

	PMC_EPOCH_ENTER();
	/* Inform owners of all system-wide sampling PMCs. */
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if (po->po_flags & PMC_PO_OWNS_LOGFILE)
			pmclog_process_map_in(po, pid, pkm->pm_address,
			    fullpath);
	}

	if ((pp = pmc_find_process_descriptor(td->td_proc, 0)) == NULL)
		goto done;

	/*
	 * Inform sampling PMC owners tracking this process.
	 */
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		pm = (struct pmc *)atomic_load_acq_ptr(
		    __DECONST(uintptr_t *, &pp->pp_pmcs[ri].pp_pmc));
		if (pm != NULL &&
		    PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
			pmclog_process_map_in(pm->pm_owner,
			    pid, pkm->pm_address, fullpath);
		}
	}

	/* Log mappings for unassigned group members. */
	pmc_log_group_mapping(pp, pid, pkm->pm_address, 0, fullpath);

done:
	if (freepath != NULL)
		free(freepath, M_TEMP);
	PMC_EPOCH_EXIT();
}

/*
 * Log an munmap request.
 */
static void
pmc_process_munmap(struct thread *td, struct pmckern_map_out *pkm)
{
	const struct pmc *pm;
	struct pmc_process *pp;
	struct pmc_owner *po;
	pid_t pid;
	int ri;

	pid = td->td_proc->p_pid;

	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if (po->po_flags & PMC_PO_OWNS_LOGFILE)
			pmclog_process_map_out(po, pid, pkm->pm_address,
			    pkm->pm_address + pkm->pm_size);
	}

	if ((pp = pmc_find_process_descriptor(td->td_proc, 0)) == NULL)
		goto done;

	for (ri = 0; ri < md->pmd_npmc; ri++) {
		pm = (struct pmc *)atomic_load_acq_ptr(
		    __DECONST(uintptr_t *, &pp->pp_pmcs[ri].pp_pmc));
		if (pm != NULL && PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
			pmclog_process_map_out(pm->pm_owner, pid,
			    pkm->pm_address, pkm->pm_address + pkm->pm_size);
		}
	}

	/* Log mappings for unassigned group members. */
	pmc_log_group_mapping(pp, pid, pkm->pm_address,
	    pkm->pm_address + pkm->pm_size, NULL);
done:
	PMC_EPOCH_EXIT();
}

/*
 * Log mapping information about the kernel.
 */
static void
pmc_log_kernel_mappings(struct pmc *pm)
{
	struct pmc_owner *po;
	struct pmckern_map_in *km, *kmbase;

	MPASS(in_epoch(global_epoch_preempt) || sx_xlocked(&pmc_sx));
	KASSERT(PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)),
	    ("[pmc,%d] non-sampling PMC (%p) desires mapping information",
		__LINE__, (void *) pm));

	po = pm->pm_owner;
	if ((po->po_flags & PMC_PO_INITIAL_MAPPINGS_DONE) != 0)
		return;

	if (PMC_TO_MODE(pm) == PMC_MODE_SS)
		pmc_process_allproc(pm);

	/*
	 * Log the current set of kernel modules.
	 */
	kmbase = linker_hwpmc_list_objects();
	for (km = kmbase; km->pm_file != NULL; km++) {
		PMCDBG2(LOG,REG,1,"%s %p", (char *)km->pm_file,
		    (void *)km->pm_address);
		pmclog_process_map_in(po, (pid_t)-1, km->pm_address,
		    km->pm_file);
	}
	free(kmbase, M_LINKER);

	po->po_flags |= PMC_PO_INITIAL_MAPPINGS_DONE;
}

/*
 * Log the mappings for a single process.
 */
static void
pmc_log_process_mappings(struct pmc_owner *po, struct proc *p)
{
	vm_map_t map;
	vm_map_entry_t entry;
	vm_object_t obj, lobj, tobj;
	vm_offset_t last_end;
	vm_offset_t start_addr;
	struct vnode *vp, *last_vp;
	struct vmspace *vm;
	char *fullpath, *freepath;
	u_int last_timestamp;

	last_vp = NULL;
	last_end = (vm_offset_t)0;
	fullpath = freepath = NULL;

	if ((vm = vmspace_acquire_ref(p)) == NULL)
		return;

	map = &vm->vm_map;
	vm_map_lock_read(map);
	VM_MAP_ENTRY_FOREACH(entry, map) {
		if (entry == NULL) {
			PMCDBG2(LOG,OPS,2, "hwpmc: vm_map entry unexpectedly "
			    "NULL! pid=%d vm_map=%p\n", p->p_pid, map);
			break;
		}

		/*
		 * We only care about executable map entries.
		 */
		if ((entry->eflags & MAP_ENTRY_IS_SUB_MAP) != 0 ||
		    (entry->protection & VM_PROT_EXECUTE) == 0 ||
		    entry->object.vm_object == NULL) {
			continue;
		}

		obj = entry->object.vm_object;
		VM_OBJECT_RLOCK(obj);

		/*
		 * Walk the backing_object list to find the base (non-shadowed)
		 * vm_object.
		 */
		for (lobj = tobj = obj; tobj != NULL;
		    tobj = tobj->backing_object) {
			if (tobj != obj)
				VM_OBJECT_RLOCK(tobj);
			if (lobj != obj)
				VM_OBJECT_RUNLOCK(lobj);
			lobj = tobj;
		}

		/*
		 * At this point lobj is the base vm_object and it is locked.
		 */
		if (lobj == NULL) {
			PMCDBG3(LOG,OPS,2,
			    "hwpmc: lobj unexpectedly NULL! pid=%d "
			    "vm_map=%p vm_obj=%p\n", p->p_pid, map, obj);
			VM_OBJECT_RUNLOCK(obj);
			continue;
		}

		vp = vm_object_vnode(lobj);
		if (vp == NULL) {
			if (lobj != obj)
				VM_OBJECT_RUNLOCK(lobj);
			VM_OBJECT_RUNLOCK(obj);
			continue;
		}

		/*
		 * Skip contiguous regions that point to the same vnode, so we
		 * don't emit redundant MAP-IN directives.
		 */
		if (entry->start == last_end && vp == last_vp) {
			last_end = entry->end;
			if (lobj != obj)
				VM_OBJECT_RUNLOCK(lobj);
			VM_OBJECT_RUNLOCK(obj);
			continue;
		}

		/*
		 * We don't want to keep the proc's vm_map or this vm_object
		 * locked while we walk the pathname, since vn_fullpath() can
		 * sleep.  However, if we drop the lock, it's possible for
		 * concurrent activity to modify the vm_map list.  To protect
		 * against this, we save the vm_map timestamp before we release
		 * the lock, and check it after we reacquire the lock below.
		 */
		start_addr = entry->start;
		last_end = entry->end;
		last_timestamp = map->timestamp;
		vm_map_unlock_read(map);

		vref(vp);
		if (lobj != obj)
			VM_OBJECT_RUNLOCK(lobj);
		VM_OBJECT_RUNLOCK(obj);

		freepath = NULL;
		pmc_getfilename(vp, &fullpath, &freepath);
		last_vp = vp;

		vrele(vp);

		vp = NULL;
		pmclog_process_map_in(po, p->p_pid, start_addr, fullpath);
		if (freepath != NULL)
			free(freepath, M_TEMP);

		vm_map_lock_read(map);

		/*
		 * If our saved timestamp doesn't match, this means
		 * that the vm_map was modified out from under us and
		 * we can't trust our current "entry" pointer.  Do a
		 * new lookup for this entry.  If there is no entry
		 * for this address range, vm_map_lookup_entry() will
		 * return the previous one, so we always want to go to
		 * the next entry on the next loop iteration.
		 *
		 * There is an edge condition here that can occur if
		 * there is no entry at or before this address.  In
		 * this situation, vm_map_lookup_entry returns
		 * &map->header, which would cause our loop to abort
		 * without processing the rest of the map.  However,
		 * in practice this will never happen for process
		 * vm_map.  This is because the executable's text
		 * segment is the first mapping in the proc's address
		 * space, and this mapping is never removed until the
		 * process exits, so there will always be a non-header
		 * entry at or before the requested address for
		 * vm_map_lookup_entry to return.
		 */
		if (map->timestamp != last_timestamp)
			vm_map_lookup_entry(map, last_end - 1, &entry);
	}

	vm_map_unlock_read(map);
	vmspace_free(vm);
	return;
}

/*
 * Log mappings for all processes in the system.
 */
static void
pmc_log_all_process_mappings(struct pmc_owner *po)
{
	struct proc *p, *top;

	sx_assert(&pmc_sx, SX_XLOCKED);

	if ((p = pfind(1)) == NULL)
		panic("[pmc,%d] Cannot find init", __LINE__);

	PROC_UNLOCK(p);

	sx_slock(&proctree_lock);

	top = p;
	for (;;) {
		pmc_log_process_mappings(po, p);
		if (!LIST_EMPTY(&p->p_children))
			p = LIST_FIRST(&p->p_children);
		else for (;;) {
			if (p == top)
				goto done;
			if (LIST_NEXT(p, p_sibling)) {
				p = LIST_NEXT(p, p_sibling);
				break;
			}
			p = p->p_pptr;
		}
	}
done:
	sx_sunlock(&proctree_lock);
}

#ifdef HWPMC_DEBUG
const char *pmc_hooknames[] = {
	/* these strings correspond to PMC_FN_* in <sys/pmckern.h> */
	"",
	"EXEC",
	"CSW-IN",
	"CSW-OUT",
	"SAMPLE",
	"UNUSED1",
	"UNUSED2",
	"MMAP",
	"MUNMAP",
	"CALLCHAIN-NMI",
	"CALLCHAIN-SOFT",
	"SOFTSAMPLING",
	"THR-CREATE",
	"THR-EXIT",
	"THR-USERRET",
	"THR-CREATE-LOG",
	"THR-EXIT-LOG",
	"PROC-CREATE-LOG"
};
#endif

/*
 * The 'hook' invoked from the kernel proper
 */
static int
pmc_hook_handler(struct thread *td, int function, void *arg)
{
	int cpu;

	PMCDBG4(MOD,PMH,1, "hook td=%p func=%d \"%s\" arg=%p", td, function,
	    pmc_hooknames[function], arg);

	switch (function) {
	case PMC_FN_PROCESS_EXEC:
		pmc_process_exec(td, (struct pmckern_procexec *)arg);
		break;

	case PMC_FN_CSW_IN:
		pmc_process_csw_in(td);
		break;

	case PMC_FN_CSW_OUT:
		pmc_process_csw_out(td);
		break;

	/*
	 * Process accumulated PC samples.
	 *
	 * This function is expected to be called by hardclock() for
	 * each CPU that has accumulated PC samples.
	 *
	 * This function is to be executed on the CPU whose samples
	 * are being processed.
	 */
	case PMC_FN_DO_SAMPLES:
		/*
		 * Clear the cpu specific bit in the CPU mask before
		 * do the rest of the processing.  If the NMI handler
		 * gets invoked after the "atomic_clear_int()" call
		 * below but before "pmc_process_samples()" gets
		 * around to processing the interrupt, then we will
		 * come back here at the next hardclock() tick (and
		 * may find nothing to do if "pmc_process_samples()"
		 * had already processed the interrupt).  We don't
		 * lose the interrupt sample.
		 */
		DPCPU_SET(pmc_sampled, 0);
		cpu = PCPU_GET(cpuid);
		pmc_process_samples(cpu, PMC_HR);
		pmc_process_samples(cpu, PMC_SR);
		pmc_process_samples(cpu, PMC_UR);
		break;

	case PMC_FN_MMAP:
		pmc_process_mmap(td, (struct pmckern_map_in *)arg);
		break;

	case PMC_FN_MUNMAP:
		MPASS(in_epoch(global_epoch_preempt) || sx_xlocked(&pmc_sx));
		pmc_process_munmap(td, (struct pmckern_map_out *)arg);
		break;

	case PMC_FN_PROC_CREATE_LOG:
		pmc_process_proccreate((struct proc *)arg);
		break;

	case PMC_FN_USER_CALLCHAIN:
		/*
		 * Record a call chain.
		 */
		KASSERT(td == curthread, ("[pmc,%d] td != curthread",
		    __LINE__));

		pmc_capture_user_callchain(PCPU_GET(cpuid), PMC_HR,
		    (struct trapframe *)arg);

		KASSERT(td->td_pinned == 1,
		    ("[pmc,%d] invalid td_pinned value", __LINE__));
		sched_unpin();  /* Can migrate safely now. */

		td->td_pflags &= ~TDP_CALLCHAIN;
		break;

	case PMC_FN_USER_CALLCHAIN_SOFT:
		/*
		 * Record a call chain.
		 */
		KASSERT(td == curthread, ("[pmc,%d] td != curthread",
		    __LINE__));

		cpu = PCPU_GET(cpuid);
		pmc_capture_user_callchain(cpu, PMC_SR,
		    (struct trapframe *) arg);

		KASSERT(td->td_pinned == 1,
		    ("[pmc,%d] invalid td_pinned value", __LINE__));

		sched_unpin();  /* Can migrate safely now. */

		td->td_pflags &= ~TDP_CALLCHAIN;
		break;

	case PMC_FN_SOFT_SAMPLING:
		/*
		 * Call soft PMC sampling intr.
		 */
		pmc_soft_intr((struct pmckern_soft *)arg);
		break;

	case PMC_FN_THR_CREATE:
		pmc_process_thread_add(td);
		pmc_process_threadcreate(td);
		break;

	case PMC_FN_THR_CREATE_LOG:
		pmc_process_threadcreate(td);
		break;

	case PMC_FN_THR_EXIT:
		KASSERT(td == curthread, ("[pmc,%d] td != curthread",
		    __LINE__));
		pmc_process_thread_delete(td);
		pmc_process_threadexit(td);
		break;
	case PMC_FN_THR_EXIT_LOG:
		pmc_process_threadexit(td);
		break;
	case PMC_FN_THR_USERRET:
		KASSERT(td == curthread, ("[pmc,%d] td != curthread",
		    __LINE__));
		pmc_process_thread_userret(td);
		break;
	default:
#ifdef HWPMC_DEBUG
		KASSERT(0, ("[pmc,%d] unknown hook %d\n", __LINE__, function));
#endif
		break;
	}

	return (0);
}

/*
 * Allocate a 'struct pmc_owner' descriptor in the owner hash table.
 */
static struct pmc_owner *
pmc_allocate_owner_descriptor(struct proc *p)
{
	struct pmc_owner *po;
	struct pmc_ownerhash *poh;
	uint32_t hindex;

	hindex = PMC_HASH_PTR(p, pmc_ownerhashmask);
	poh = &pmc_ownerhash[hindex];

	/* Allocate space for N pointers and one descriptor struct. */
	po = malloc(sizeof(struct pmc_owner), M_PMC, M_WAITOK | M_ZERO);
	po->po_owner = p;
	LIST_INSERT_HEAD(poh, po, po_next); /* insert into hash table */

	TAILQ_INIT(&po->po_logbuffers);
	LIST_INIT(&po->po_groups);
	LIST_INIT(&po->po_deferred_handles);
	mtx_init(&po->po_mtx, "pmc-owner-mtx", "pmc-per-proc", MTX_SPIN);

	PMCDBG4(OWN,ALL,1, "allocate-owner proc=%p (%d, %s) pmc-owner=%p",
	    p, p->p_pid, p->p_comm, po);

	return (po);
}

static void
pmc_destroy_owner_descriptor(struct pmc_owner *po)
{
	struct pmc_deferred_handle_pool *pdh, *tmp;

	PMCDBG4(OWN,REL,1, "destroy-owner po=%p proc=%p (%d, %s)",
	    po, po->po_owner, po->po_owner->p_pid, po->po_owner->p_comm);
	KASSERT(LIST_EMPTY(&po->po_pmcs),
	    ("[pmc,%d] destroying owner with PMCs", __LINE__));
	KASSERT(LIST_EMPTY(&po->po_groups),
	    ("[pmc,%d] destroying owner with groups", __LINE__));

	LIST_FOREACH_SAFE(pdh, &po->po_deferred_handles, pdh_next, tmp) {
		KASSERT(pdh->pdh_used == 0,
		    ("[pmc,%d] deferred handles still allocated", __LINE__));
		LIST_REMOVE(pdh, pdh_next);
		free(pdh, M_PMC);
	}
	/* Wait for active epoch readers. */
	epoch_wait_preempt(global_epoch_preempt);
	mtx_destroy(&po->po_mtx);
	free(po, M_PMC);
}

static struct pmc_deferred_handle_pool *
pmc_find_deferred_handle_pool(struct pmc_owner *po, uint32_t cpu)
{
	struct pmc_deferred_handle_pool *pdh;

	LIST_FOREACH(pdh, &po->po_deferred_handles, pdh_next) {
		if (pdh->pdh_cpu == cpu)
			return (pdh);
	}
	return (NULL);
}

static int
pmc_allocate_deferred_handle(struct pmc_owner *po, uint32_t cpu,
    enum pmc_mode mode, enum pmc_class class, pmc_id_t *pmcid)
{
	struct pmc_deferred_handle_pool *pdh;
	u_int generation, index, row;

	sx_assert(&pmc_sx, SX_XLOCKED);
	pdh = pmc_find_deferred_handle_pool(po, cpu);
	if (pdh == NULL) {
		pdh = malloc(sizeof(*pdh), M_PMC, M_WAITOK | M_ZERO);
		pdh->pdh_cpu = cpu;
		LIST_INSERT_HEAD(&po->po_deferred_handles, pdh, pdh_next);
	}
	for (index = 0; index < PMC_HANDLE_DEFERRED_SLOTS; index++) {
		if ((pdh->pdh_used & (1u << index)) != 0)
			continue;
		generation = pdh->pdh_generation[index];
		row = PMC_HANDLE_DEFERRED_ROW(index, generation);
		if (!PMC_ROW_IS_DEFERRED_HANDLE(row)) {
			/* Skip the value that matches PMC_ROW_UNASSIGNED. */
			generation = (generation + 1) &
			    PMC_HANDLE_DEFERRED_GENERATION_MASK;
			pdh->pdh_generation[index] = generation;
			row = PMC_HANDLE_DEFERRED_ROW(index, generation);
		}
		KASSERT(row >= md->pmd_npmc && PMC_ROW_IS_DEFERRED_HANDLE(row),
		    ("[pmc,%d] invalid deferred handle row %#x", __LINE__, row));
		pdh->pdh_used |= 1u << index;
		*pmcid = PMC_ID_MAKE_ID(cpu, mode, class, row);
		return (0);
	}
	return (EMFILE);
}

static void
pmc_free_deferred_handle(struct pmc_owner *po, const struct pmc *pm)
{
	struct pmc_deferred_handle_pool *pdh;
	pmc_id_t pmcid;
	u_int generation, index, row;

	sx_assert(&pmc_sx, SX_XLOCKED);
	if ((pm->pm_flags & PMC_F_GROUP_DEFER) == 0)
		return;
	pmcid = pm->pm_handle;
	row = PMC_ID_TO_ROWINDEX(pmcid);
	KASSERT(PMC_ROW_IS_DEFERRED_HANDLE(row),
	    ("[pmc,%d] invalid deferred handle %#x", __LINE__, pmcid));
	KASSERT(po != NULL,
	    ("[pmc,%d] deferred handle without owner", __LINE__));
	if (po == NULL)
		return;
	index = PMC_HANDLE_DEFERRED_INDEX(row);
	generation = PMC_HANDLE_DEFERRED_GENERATION(row);
	pdh = pmc_find_deferred_handle_pool(po, PMC_ID_TO_CPU(pmcid));
	KASSERT(pdh != NULL && (pdh->pdh_used & (1u << index)) != 0 &&
	    pdh->pdh_generation[index] == generation,
	    ("[pmc,%d] invalid deferred handle release %#x", __LINE__, pmcid));
	if (pdh == NULL || (pdh->pdh_used & (1u << index)) == 0 ||
	    pdh->pdh_generation[index] != generation)
		return;
	pdh->pdh_used &= ~(1u << index);
	pdh->pdh_generation[index] = (generation + 1) &
	    PMC_HANDLE_DEFERRED_GENERATION_MASK;
}

/*
 * Allocate a thread descriptor from the free pool.
 *
 * NOTE: This *can* return NULL.
 */
static struct pmc_thread *
pmc_thread_descriptor_pool_alloc(void)
{
	struct pmc_thread *pt;

	mtx_lock_spin(&pmc_threadfreelist_mtx);
	if ((pt = LIST_FIRST(&pmc_threadfreelist)) != NULL) {
		LIST_REMOVE(pt, pt_next);
		pmc_threadfreelist_entries--;
	}
	mtx_unlock_spin(&pmc_threadfreelist_mtx);

	return (pt);
}

/*
 * Add a thread descriptor to the free pool. We use this instead of free()
 * to maintain a cache of free entries. Additionally, we can safely call
 * this function when we cannot call free(), such as in a critical section.
 */
static void
pmc_thread_descriptor_pool_free(struct pmc_thread *pt)
{

	if (pt == NULL)
		return;

	memset(pt, 0, THREADENTRY_SIZE);
	mtx_lock_spin(&pmc_threadfreelist_mtx);
	LIST_INSERT_HEAD(&pmc_threadfreelist, pt, pt_next);
	pmc_threadfreelist_entries++;
	if (pmc_threadfreelist_entries > pmc_threadfreelist_max)
		taskqueue_enqueue(taskqueue_fast, &free_task);
	mtx_unlock_spin(&pmc_threadfreelist_mtx);
}

/*
 * An asynchronous task to manage the free list.
 */
static void
pmc_thread_descriptor_pool_free_task(void *arg __unused, int pending __unused)
{
	struct pmc_thread *pt;
	LIST_HEAD(, pmc_thread) tmplist;
	int delta;

	LIST_INIT(&tmplist);

	/* Determine what changes, if any, we need to make. */
	mtx_lock_spin(&pmc_threadfreelist_mtx);
	delta = pmc_threadfreelist_entries - pmc_threadfreelist_max;
	while (delta > 0 && (pt = LIST_FIRST(&pmc_threadfreelist)) != NULL) {
		delta--;
		pmc_threadfreelist_entries--;
		LIST_REMOVE(pt, pt_next);
		LIST_INSERT_HEAD(&tmplist, pt, pt_next);
	}
	mtx_unlock_spin(&pmc_threadfreelist_mtx);

	/* If there are entries to free, free them. */
	while (!LIST_EMPTY(&tmplist)) {
		pt = LIST_FIRST(&tmplist);
		LIST_REMOVE(pt, pt_next);
		free(pt, M_PMC);
	}
}

/*
 * Drain the thread free pool, freeing all allocations.
 */
static void
pmc_thread_descriptor_pool_drain(void)
{
	struct pmc_thread *pt, *next;

	LIST_FOREACH_SAFE(pt, &pmc_threadfreelist, pt_next, next) {
		LIST_REMOVE(pt, pt_next);
		free(pt, M_PMC);
	}
}

/*
 * find the descriptor corresponding to thread 'td', adding or removing it
 * as specified by 'mode'.
 *
 * Note that this supports additional mode flags in addition to those
 * supported by pmc_find_process_descriptor():
 * PMC_FLAG_NOWAIT: Causes the function to not wait for mallocs.
 *     This makes it safe to call while holding certain other locks.
 */
static struct pmc_thread *
pmc_find_thread_descriptor(struct pmc_process *pp, struct thread *td,
    uint32_t mode)
{
	struct pmc_thread *pt = NULL, *ptnew = NULL;
	int wait_flag;

	KASSERT(td != NULL, ("[pmc,%d] called to add NULL td", __LINE__));

	/*
	 * Pre-allocate memory in the PMC_FLAG_ALLOCATE case prior to
	 * acquiring the lock.
	 */
	if ((mode & PMC_FLAG_ALLOCATE) != 0) {
		if ((ptnew = pmc_thread_descriptor_pool_alloc()) == NULL) {
			wait_flag = M_WAITOK;
			if ((mode & PMC_FLAG_NOWAIT) != 0 ||
			    in_epoch(global_epoch_preempt))
				wait_flag = M_NOWAIT;

			ptnew = malloc(THREADENTRY_SIZE, M_PMC,
			    wait_flag | M_ZERO);
		}
	}

	mtx_lock_spin(pp->pp_tdslock);
	LIST_FOREACH(pt, &pp->pp_tds, pt_next) {
		if (pt->pt_td == td)
			break;
	}

	if ((mode & PMC_FLAG_REMOVE) != 0 && pt != NULL)
		LIST_REMOVE(pt, pt_next);

	if ((mode & PMC_FLAG_ALLOCATE) != 0 && pt == NULL && ptnew != NULL) {
		pt = ptnew;
		ptnew = NULL;
		pt->pt_td = td;
		LIST_INSERT_HEAD(&pp->pp_tds, pt, pt_next);
	}

	mtx_unlock_spin(pp->pp_tdslock);

	if (ptnew != NULL) {
		free(ptnew, M_PMC);
	}

	return (pt);
}

/*
 * Try to add thread descriptors for each thread in a process.
 */
static void
pmc_add_thread_descriptors_from_proc(struct proc *p, struct pmc_process *pp)
{
	struct pmc_thread **tdlist;
	struct thread *curtd;
	int i, tdcnt, tdlistsz;

	KASSERT(!PROC_LOCKED(p), ("[pmc,%d] proc unexpectedly locked",
	    __LINE__));
	tdcnt = 32;
restart:
	tdlistsz = roundup2(tdcnt, 32);

	tdcnt = 0;
	tdlist = malloc(sizeof(struct pmc_thread *) * tdlistsz, M_TEMP,
	    M_WAITOK);

	PROC_LOCK(p);
	FOREACH_THREAD_IN_PROC(p, curtd)
		tdcnt++;
	if (tdcnt >= tdlistsz) {
		PROC_UNLOCK(p);
		free(tdlist, M_TEMP);
		goto restart;
	}

	/*
	 * Try to add each thread to the list without sleeping. If unable,
	 * add to a queue to retry after dropping the process lock.
	 */
	tdcnt = 0;
	FOREACH_THREAD_IN_PROC(p, curtd) {
		tdlist[tdcnt] = pmc_find_thread_descriptor(pp, curtd,
		    PMC_FLAG_ALLOCATE | PMC_FLAG_NOWAIT);
		if (tdlist[tdcnt] == NULL) {
			PROC_UNLOCK(p);
			for (i = 0; i <= tdcnt; i++)
				pmc_thread_descriptor_pool_free(tdlist[i]);
			free(tdlist, M_TEMP);
			goto restart;
		}
		tdcnt++;
	}
	PROC_UNLOCK(p);
	free(tdlist, M_TEMP);
}

/*
 * Find the descriptor corresponding to process 'p', adding or removing it
 * as specified by 'mode'.
 */
struct pmc_process *
pmc_find_process_descriptor_pmu(struct proc *p, uint32_t mode)
{
	return (pmc_find_process_descriptor(p, mode));
}

static struct pmc_process *
pmc_find_process_descriptor(struct proc *p, uint32_t mode)
{
	struct pmc_process *pp, *ppnew;
	struct pmc_processhash *pph;
	uint32_t hindex;

	hindex = PMC_HASH_PTR(p, pmc_processhashmask);
	pph = &pmc_processhash[hindex];

	ppnew = NULL;

	/*
	 * Pre-allocate memory in the PMC_FLAG_ALLOCATE case since we
	 * cannot call malloc(9) once we hold a spin lock.
	 */
	if ((mode & PMC_FLAG_ALLOCATE) != 0) {
		ppnew = malloc(sizeof(struct pmc_process) + md->pmd_npmc *
		    sizeof(struct pmc_targetstate), M_PMC, M_WAITOK | M_ZERO);
		pmu_pp_init(ppnew);
	}

	mtx_lock_spin(&pmc_processhash_mtx);
	LIST_FOREACH(pp, pph, pp_next) {
		if (pp->pp_proc == p)
			break;
	}

	if ((mode & PMC_FLAG_REMOVE) != 0 && pp != NULL) {
		LIST_REMOVE(pp, pp_next);
		pp->pp_pmu_unhashed = true;
	}

	if ((mode & PMC_FLAG_ALLOCATE) != 0 && pp == NULL && ppnew != NULL) {
		ppnew->pp_proc = p;
		LIST_INIT(&ppnew->pp_tds);
		ppnew->pp_tdslock = mtx_pool_find(pmc_mtxpool, ppnew);
		LIST_INSERT_HEAD(pph, ppnew, pp_next);
		mtx_unlock_spin(&pmc_processhash_mtx);
		pp = ppnew;
		ppnew = NULL;
		pmc_test_counter_add(PMC_TEST_LIVE_TARGET_PROCESSES, 1);

		/* Add thread descriptors for this process' current threads. */
		pmc_add_thread_descriptors_from_proc(p, pp);
	} else
		mtx_unlock_spin(&pmc_processhash_mtx);

	if (ppnew != NULL) {
		mtx_destroy(&ppnew->pp_pmu_lock);
		free(ppnew, M_PMC);
	}
	return (pp);
}

/*
 * Remove a process descriptor from the process hash table.
 */
static void
pmc_remove_process_descriptor(struct pmc_process *pp)
{
	KASSERT(pp->pp_refcnt == 0,
	    ("[pmc,%d] Removing process descriptor %p with count %d",
	     __LINE__, pp, pp->pp_refcnt));

	mtx_lock_spin(&pmc_processhash_mtx);
	LIST_REMOVE(pp, pp_next);
	pp->pp_pmu_unhashed = true;
	mtx_unlock_spin(&pmc_processhash_mtx);
}

/*
 * Destroy a process descriptor.
 */
static void
pmc_destroy_process_descriptor(struct pmc_process *pp)
{
	struct pmc_thread *pmc_td;

	KASSERT(pp->pp_pmu_unhashed,
	    ("[pmc,%d] destroying hashed process descriptor", __LINE__));
	pmu_pp_destroy(pp);

	while ((pmc_td = LIST_FIRST(&pp->pp_tds)) != NULL) {
		LIST_REMOVE(pmc_td, pt_next);
		pmc_thread_descriptor_pool_free(pmc_td);
	}
	pmc_test_counter_add(PMC_TEST_LIVE_TARGET_PROCESSES, -1);
	free(pp, M_PMC);
}

static void
pmc_wait_for_readers(void)
{

	epoch_wait(global_epoch);
	epoch_wait_preempt(global_epoch_preempt);
}

/* Release also needs the wait for the PMC when the list is empty. */
static void
pmc_reclaim_processes(struct pmc_processhash *dead)
{
	struct pmc_process *pp;

	pmc_wait_for_readers();
	while ((pp = LIST_FIRST(dead)) != NULL) {
		LIST_REMOVE(pp, pp_next);
		pmc_destroy_process_descriptor(pp);
	}
}

/*
 * Find an owner descriptor corresponding to proc 'p'.
 */
static struct pmc_owner *
pmc_find_owner_descriptor(struct proc *p)
{
	struct pmc_owner *po;
	struct pmc_ownerhash *poh;
	uint32_t hindex;

	hindex = PMC_HASH_PTR(p, pmc_ownerhashmask);
	poh = &pmc_ownerhash[hindex];

	po = NULL;
	LIST_FOREACH(po, poh, po_next) {
		if (po->po_owner == p)
			break;
	}

	PMCDBG5(OWN,FND,1, "find-owner proc=%p (%d, %s) hindex=0x%x -> "
	    "pmc-owner=%p", p, p->p_pid, p->p_comm, hindex, po);

	return (po);
}

/*
 * Allocate a pmc descriptor and initialize its fields.
 */
static struct pmc *
pmc_allocate_pmc_descriptor(void)
{
	struct pmc *pmc;

	pmc = malloc(sizeof(struct pmc), M_PMC, M_WAITOK | M_ZERO);
	pmc->pm_runcount = counter_u64_alloc(M_WAITOK);
	pmc->pm_pcpu_state = malloc(pmc_cpu_max() *
	    sizeof(struct pmc_pcpu_state), M_PMC, M_WAITOK | M_ZERO);
	PMCDBG1(PMC,ALL,1, "allocate-pmc -> pmc=%p", pmc);

	return (pmc);
}

/*
 * Destroy a pmc descriptor.
 */
static void
pmc_destroy_pmc_descriptor(struct pmc *pm)
{

	KASSERT(pm->pm_state == PMC_STATE_DELETED ||
	    pm->pm_state == PMC_STATE_FREE,
	    ("[pmc,%d] destroying non-deleted PMC", __LINE__));
	KASSERT(LIST_EMPTY(&pm->pm_targets),
	    ("[pmc,%d] destroying pmc with targets", __LINE__));
	KASSERT(pm->pm_owner == NULL,
	    ("[pmc,%d] destroying pmc attached to an owner", __LINE__));
	KASSERT(counter_u64_fetch(pm->pm_runcount) == 0,
	    ("[pmc,%d] pmc has non-zero run count %ju", __LINE__,
	    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

	counter_u64_free(pm->pm_runcount);
	free(pm->pm_pcpu_state, M_PMC);
	free(pm, M_PMC);
}

static void
pmc_wait_for_pmc_idle(struct pmc *pm)
{
	struct pmc_binding pb;
	bool active_drain, visited;
	int cpu;
#ifdef INVARIANTS
	volatile int maxloop;

	maxloop = 100 * pmc_cpu_max();
#endif
	/*
	 * Wait for the PMC runcount to hit zero. Preempt CPUs that still
	 * hold a process-mode PMC so busy threads unload it.
	 */
	active_drain = PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm));
	if (active_drain)
		pmc_save_cpu_binding(&pb);

	pmclog_flush(pm->pm_owner, 1);
	while (counter_u64_fetch(pm->pm_runcount) > 0) {
		pmclog_flush(pm->pm_owner, 1);
#ifdef INVARIANTS
		maxloop--;
		KASSERT(maxloop > 0,
		    ("[pmc,%d] (ri%d, rc%ju) waiting too long for "
		     "pmc to be free", __LINE__, PMC_TO_ROWINDEX(pm),
		     (uintmax_t)counter_u64_fetch(pm->pm_runcount)));
#endif
		if (!active_drain) {
			pmc_force_context_switch();
			continue;
		}
		visited = false;
		for (cpu = 0; cpu < pmc_cpu_max(); cpu++) {
			if (!pmc_cpu_is_active(cpu) ||
			    pm->pm_pcpu_state[cpu].pps_cpustate == 0)
				continue;
			if (counter_u64_fetch(pm->pm_runcount) == 0)
				break;
			pmc_drain_pmc_cpu(pm, cpu);
			visited = true;
		}
		if (!visited && counter_u64_fetch(pm->pm_runcount) > 0) {
			pmc_force_switch_out(pm);
			pause("pmcidl", 1);
		}
	}
	if (active_drain)
		pmc_restore_cpu_binding(&pb);
}

/*
 * This function does the following things:
 *
 *  - detaches the PMC from hardware
 *  - unlinks all target threads that were attached to it
 *  - removes the PMC from its owner's list
 *  - destroys the PMC private mutex
 *
 * Once this function completes, the given pmc pointer can be freed by
 * calling pmc_destroy_pmc_descriptor().
 */
static void
pmc_release_pmc_descriptor(struct pmc *pm)
{
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc_hw *phw __diagused;
	struct pmc_owner *po;
	struct pmc_process *pp;
	struct pmc_target *ptgt, *tmp;
	enum pmc_mode mode;
	u_int adjri, ri, cpu;

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(pm, ("[pmc,%d] null pmc", __LINE__));

	/* Prepare the system group for release before we change the row. */
	pmu_sys_group_pre_release(pm);

	ri = PMC_TO_ROWINDEX(pm);
	mode = PMC_TO_MODE(pm);
	if (PMC_ROW_IS_UNASSIGNED(pm)) {
		/* Release the unassigned group member descriptor. */
		pm->pm_state = PMC_STATE_DELETED;
		pmc_free_deferred_handle(pm->pm_owner, pm);
		pm->pm_handle = PMC_ID_INVALID;
		if (pm->pm_pmu != NULL)
			pmu_group_on_release(pm);
	if (pm->pm_owner != NULL) {
		LIST_REMOVE(pm, pm_next);
		pm->pm_owner = NULL;
		}
		return;
	}
	pcd  = pmc_ri_to_classdep(md, ri, &adjri);

	PMCDBG3(PMC,REL,1, "release-pmc pmc=%p ri=%d mode=%d", pm, ri,
	    mode);

	/*
	 * First, we take the PMC off hardware.
	 */
	cpu = 0;
	if (PMC_IS_SYSTEM_MODE(mode)) {
		/*
		 * A system mode PMC runs on a specific CPU. Switch
		 * to this CPU and turn hardware off.
		 */
		pmc_save_cpu_binding(&pb);
		cpu = PMC_TO_CPU(pm);
		pmc_select_cpu(cpu);

		/* switch off non-stalled CPUs */
		pm->pm_pcpu_state[cpu].pps_cpustate = 0;
		if (pm->pm_state == PMC_STATE_RUNNING &&
			pm->pm_pcpu_state[cpu].pps_stalled == 0) {

			phw = pmc_pcpu[cpu]->pc_hwpmcs[ri];

			KASSERT(phw->phw_pmc == pm,
			    ("[pmc, %d] pmc ptr ri(%d) hw(%p) pm(%p)",
				__LINE__, ri, phw->phw_pmc, pm));
			PMCDBG2(PMC,REL,2, "stopping cpu=%d ri=%d", cpu, ri);

			critical_enter();
			(void)pcd->pcd_stop_pmc(cpu, adjri, pm);
			critical_exit();
		}

		PMCDBG2(PMC,REL,2, "decfg cpu=%d ri=%d", cpu, ri);

		critical_enter();
		(void)pcd->pcd_config_pmc(cpu, adjri, NULL);
		critical_exit();

		/* adjust the global and process count of SS mode PMCs */
		if (mode == PMC_MODE_SS && pm->pm_state == PMC_STATE_RUNNING) {
			po = pm->pm_owner;
			po->po_sscount--;
			if (po->po_sscount == 0) {
				atomic_subtract_rel_int(&pmc_ss_count, 1);
				CK_LIST_REMOVE(po, po_ssnext);
				epoch_wait_preempt(global_epoch_preempt);
			}
		}
		pm->pm_state = PMC_STATE_DELETED;

		pmc_restore_cpu_binding(&pb);

		/*
		 * We could have references to this PMC structure in the
		 * per-cpu sample queues.  Wait for the queue to drain.
		 */
		pmc_wait_for_pmc_idle(pm);

	} else if (PMC_IS_VIRTUAL_MODE(mode)) {
		/*
		 * A virtual PMC could be running on multiple CPUs at a given
		 * instant.
		 *
		 * By marking its state as DELETED, we ensure that this PMC is
		 * never further scheduled on hardware.
		 *
		 * Then we wait till all CPUs are done with this PMC.
		 */
		struct pmc_processhash dead_pps =
		    LIST_HEAD_INITIALIZER(dead_pps);

		pm->pm_state = PMC_STATE_DELETED;
		/* Wait for switch-in readers that saw PMC_STATE_RUNNING. */
		epoch_wait(global_epoch);

		/* Wait for the PMCs runcount to come to zero. */
		pmc_wait_for_pmc_idle(pm);

		/* Release PMU group state before we unlink targets. */
		if (pm->pm_pmu != NULL)
			pmu_group_on_release(pm);

		/*
		 * At this point the PMC is off all CPUs and cannot be freshly
		 * scheduled onto a CPU. Unlink all targets, unhash empty
		 * process records, then wait for unlocked readers before
		 * freeing any process record or the PMC itself.
		 */
		LIST_FOREACH_SAFE(ptgt, &pm->pm_targets, pt_next, tmp) {
			pp = ptgt->pt_process;
			pmc_unlink_target_process(pm, pp); /* frees 'ptgt' */

			PMCDBG1(PMC,REL,3, "pp->refcnt=%d", pp->pp_refcnt);

			if (pp->pp_refcnt == 0 &&
			    LIST_EMPTY(&pp->pp_pmu_groups) &&
			    LIST_EMPTY(&pp->pp_pmu_targets)) {
				pmc_remove_process_descriptor(pp);
				LIST_INSERT_HEAD(&dead_pps, pp, pp_next);
			}
		}
		pmc_reclaim_processes(&dead_pps);

		cpu = curthread->td_oncpu; /* setup cpu for pmd_release() */
	}

	/*
	 * Release any MD resources.
	 */
	(void)pcd->pcd_release_pmc(cpu, adjri, pm);

	/*
	 * Update row disposition.
	 */
	if (PMC_IS_SYSTEM_MODE(PMC_TO_MODE(pm)))
		PMC_UNMARK_ROW_STANDALONE(ri);
	else
		PMC_UNMARK_ROW_THREAD(ri);

	/* Unlink from the owner's list. */
	if (pm->pm_owner != NULL) {
		pmc_free_deferred_handle(pm->pm_owner, pm);
		pm->pm_handle = PMC_ID_INVALID;
		LIST_REMOVE(pm, pm_next);
		pm->pm_owner = NULL;
	}

	/* Destroy PMU group state for system mode. */
	if (!PMC_IS_VIRTUAL_MODE(mode) && pm->pm_pmu != NULL)
		pmu_group_on_release(pm);
}

/*
 * Register an owner and a pmc.
 */
static int
pmc_register_owner(struct proc *p, struct pmc *pmc)
{
	struct pmc_owner *po;

	sx_assert(&pmc_sx, SX_XLOCKED);

	if ((po = pmc_find_owner_descriptor(p)) == NULL) {
		if ((po = pmc_allocate_owner_descriptor(p)) == NULL)
			return (ENOMEM);
	}

	KASSERT(pmc->pm_owner == NULL,
	    ("[pmc,%d] attempting to own an initialized PMC", __LINE__));
	pmc->pm_owner = po;

	LIST_INSERT_HEAD(&po->po_pmcs, pmc, pm_next);

	PROC_LOCK(p);
	p->p_flag |= P_HWPMC;
	PROC_UNLOCK(p);

	if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
		pmclog_process_pmcallocate(pmc);

	PMCDBG2(PMC,REG,1, "register-owner pmc-owner=%p pmc=%p",
	    po, pmc);

	return (0);
}

/*
 * Return the current row disposition:
 * == 0 => FREE
 *  > 0 => PROCESS MODE
 *  < 0 => SYSTEM MODE
 */
int
pmc_getrowdisp(int ri)
{
	sx_assert(&pmc_sx, SX_XLOCKED);
	return (pmc_pmcdisp[ri]);
}

/*
 * Add or remove one mark on row 'ri' for a PMC of the given mode.
 * For drivers whose PMCs also use another row, such as AMD merge
 * events. The caller must hold pmc_sx exclusively.
 */
void
pmc_markrowdisp(int ri, enum pmc_mode mode)
{
	sx_assert(&pmc_sx, SX_XLOCKED);

	if (PMC_IS_SYSTEM_MODE(mode))
		PMC_MARK_ROW_STANDALONE(ri);
	else
		PMC_MARK_ROW_THREAD(ri);
}

void
pmc_unmarkrowdisp(int ri, enum pmc_mode mode)
{
	sx_assert(&pmc_sx, SX_XLOCKED);

	if (PMC_IS_SYSTEM_MODE(mode))
		PMC_UNMARK_ROW_STANDALONE(ri);
	else
		PMC_UNMARK_ROW_THREAD(ri);
}

/*
 * Check if a PMC at row index 'ri' can be allocated to the current
 * process.
 *
 * Allocation can fail if:
 *   - the current process is already being profiled by a PMC at index 'ri',
 *     attached to it via OP_PMCATTACH.
 *   - the current process has already allocated a PMC at index 'ri'
 *     via OP_ALLOCATE.
 */
static bool
pmc_can_allocate_rowindex(struct proc *p, unsigned int ri, int cpu)
{
	struct pmc *pm;
	struct pmc_owner *po;
	struct pmc_process *pp;
	enum pmc_mode mode;

	PMCDBG5(PMC,ALR,1, "can-allocate-rowindex proc=%p (%d, %s) ri=%d "
	    "cpu=%d", p, p->p_pid, p->p_comm, ri, cpu);

	/*
	 * We shouldn't have already allocated a process-mode PMC at
	 * row index 'ri'.
	 *
	 * We shouldn't have allocated a system-wide PMC on the same
	 * CPU and same RI.
	 */
	if ((po = pmc_find_owner_descriptor(p)) != NULL) {
		LIST_FOREACH(pm, &po->po_pmcs, pm_next) {
			if (PMC_TO_ROWINDEX(pm) == ri) {
				mode = PMC_TO_MODE(pm);
				if (PMC_IS_VIRTUAL_MODE(mode))
					return (false);
				if (PMC_IS_SYSTEM_MODE(mode) &&
				    PMC_TO_CPU(pm) == cpu)
					return (false);
			}
		}
	}

	/*
	 * We also shouldn't be the target of any PMC at this index
	 * since otherwise a PMC_ATTACH to ourselves will fail.
	 */
	if ((pp = pmc_find_process_descriptor(p, 0)) != NULL)
		if (pp->pp_pmcs[ri].pp_pmc != NULL)
			return (false);

	PMCDBG4(PMC,ALR,2, "can-allocate-rowindex proc=%p (%d, %s) ri=%d ok",
	    p, p->p_pid, p->p_comm, ri);
	return (true);
}

/*
 * Check if a given PMC at row index 'ri' can be currently used in
 * mode 'mode'.
 */
struct pmc_mdep *
hwpmc_get_mdep(void)
{
	return (md);
}

struct pmc_classdep *
hwpmc_ri_to_classdep(int ri, int *adjri)
{
	return (pmc_ri_to_classdep(md, ri, adjri));
}

bool
hwpmc_can_allocate_row(int ri, enum pmc_mode mode)
{
	return (pmc_can_allocate_row(ri, mode));
}

bool
hwpmc_can_allocate_rowindex(struct proc *p, unsigned int ri, int cpu)
{
	return (pmc_can_allocate_rowindex(p, ri, cpu));
}

void
hwpmc_mark_row_thread(int ri)
{
	PMC_MARK_ROW_THREAD(ri);
}

void
hwpmc_unmark_row_thread(int ri)
{
		PMC_UNMARK_ROW_THREAD(ri);
}

void
hwpmc_mark_row_standalone(int ri)
{
				PMC_MARK_ROW_STANDALONE(ri);
}

void
hwpmc_unmark_row_standalone(int ri)
{
	PMC_UNMARK_ROW_STANDALONE(ri);
}

bool
hwpmc_row_is_unallocated(int cpu, int ri)
{
	return (pmc_pcpu[cpu]->pc_hwpmcs[ri]->phw_pmc == NULL);
}

/*
 * Allocate a system-mode PMC on the target CPU, matching PMC_OP_PMCALLOCATE.
 */
int
hwpmc_allocate_pmc_on_cpu(int cpu, struct pmc_classdep *pcd, int adjri,
    struct pmc *pm, struct pmc_op_pmcallocate *pa)
{
	struct pmc_binding pb;
	int error;

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(curthread->td_critnest == 0,
	    ("[pmc,%d] hwpmc_allocate_pmc_on_cpu in critical section",
	    __LINE__));
	if (cpu < 0 || cpu >= pmc_cpu_max() || !pmc_cpu_is_active(cpu))
		return (ENXIO);
	pmc_save_cpu_binding(&pb);
	pmc_select_cpu(cpu);
	error = pcd->pcd_allocate_pmc(cpu, adjri, pm, pa);
	pmc_restore_cpu_binding(&pb);
	return (error);
}

#ifdef INVARIANTS
/*
 * Assert that no active CPU still holds pm configured on row ri.
 */
void
hwpmc_assert_row_not_configured(struct pmc *pm, int ri)
{
	struct pmc_hw *phw;
	struct pmc *cur;
	int cpu;

	sx_assert(&pmc_sx, SX_XLOCKED);
	if (ri < 0 || ri >= md->pmd_npmc)
		return;
	for (cpu = 0; cpu < pmc_cpu_max(); cpu++) {
		if (!pmc_cpu_is_active(cpu) || pmc_pcpu[cpu] == NULL)
			continue;
		phw = pmc_pcpu[cpu]->pc_hwpmcs[ri];
		if (phw == NULL)
			continue;
		cur = atomic_load_ptr(&phw->phw_pmc);
		KASSERT(cur != pm,
		    ("[pmc,%d] pm %p still configured on cpu %d ri %d after "
		    "drain", __LINE__, pm, cpu, ri));
	}
}
#endif

/*
 * Count the member at group start so the owner gets kernel mappings
 * even if the member does not yet have a hardware row.
 */
void
hwpmc_sscount_add(struct pmc_owner *po)
{

	sx_assert(&pmc_sx, SX_XLOCKED);
		if (po->po_logprocmaps == 0) {
			pmc_log_all_process_mappings(po);
			po->po_logprocmaps = 1;
	}
		po->po_sscount++;
		if (po->po_sscount == 1) {
			atomic_add_rel_int(&pmc_ss_count, 1);
			CK_LIST_INSERT_HEAD(&pmc_ss_owners, po, po_ssnext);
		PMCDBG1(PMC, OPS, 1, "po=%p in global list", po);
	}
}

void
hwpmc_sscount_sub(struct pmc_owner *po)
{

	sx_assert(&pmc_sx, SX_XLOCKED);
	KASSERT(po->po_sscount > 0,
	    ("[pmc,%d] po=%p sscount underflow", __LINE__, po));
	po->po_sscount--;
	if (po->po_sscount == 0) {
		atomic_subtract_rel_int(&pmc_ss_count, 1);
		CK_LIST_REMOVE(po, po_ssnext);
		epoch_wait_preempt(global_epoch_preempt);
		PMCDBG1(PMC, OPS, 2, "po=%p removed from global list", po);
	}
}

/*
 * Start the hardware counter for a system PMC on its bound CPU.
 * Publish the row before the counter starts. If configuration fails,
 * leave the counter stopped so no active row appears free.
 */
int
hwpmc_pmu_sys_start_row(int cpu, struct pmc *pm)
{
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	pmc_value_t v;
	int adjri, error, ri;
	bool sampling;

	ri = PMC_TO_ROWINDEX(pm);
	pcd = pmc_ri_to_classdep(md, ri, &adjri);
	if (pcd == NULL || !pmc_cpu_is_active(cpu))
		return (ENXIO);

	/*
	 * A sampling member resumes from the progress it had when it
	 * was evicted. A counting member restarts from zero, and
	 * builds up its delta in software.
	 */
	sampling = PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm));
	v = sampling ? pmu_event_restore_residual(pm) : 0;

	pmc_save_cpu_binding(&pb);
	pmc_select_cpu(cpu);
	critical_enter();
	/* Publish row occupancy in the hardware descriptor. */
	error = pcd->pcd_config_pmc(cpu, adjri, pm);
	if (error != 0) {
		critical_exit();
		pmc_restore_cpu_binding(&pb);
		PMCDBG3(PMC, OPS, 1,
		    "sys_start_row: config cpu=%d ri=%d err=%d", cpu, ri,
		    error);
		return (error);
	}
	(void)pcd->pcd_write_pmc(cpu, adjri, pm, v);
	mtx_pool_lock_spin(pmc_mtxpool, pm);
	PMC_PCPU_SAVED(cpu, ri) = v;
	mtx_pool_unlock_spin(pmc_mtxpool, pm);
	if (sampling)
		pm->pm_pcpu_state[cpu].pps_stalled = 0;
	pm->pm_pcpu_state[cpu].pps_cpustate = 1;
		error = pcd->pcd_start_pmc(cpu, adjri, pm);
	if (error != 0) {
		pm->pm_pcpu_state[cpu].pps_cpustate = 0;
		(void)pcd->pcd_config_pmc(cpu, adjri, NULL);
	}
	critical_exit();
	pmc_restore_cpu_binding(&pb);
	return (error);
}

/*
 * Stop the hardware counter, and add its value into pm_savedvalue.
 */
void
hwpmc_pmu_sys_stop_row(int cpu, struct pmc *pm)
{
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	pmc_value_t tmp, v;
	int adjri, ri;

	ri = PMC_TO_ROWINDEX(pm);
	pcd = pmc_ri_to_classdep(md, ri, &adjri);
	if (pcd == NULL || !pmc_cpu_is_active(cpu))
		return;

	pmc_save_cpu_binding(&pb);
	pmc_select_cpu(cpu);
	critical_enter();
	pm->pm_pcpu_state[cpu].pps_cpustate = 0;
	(void)pcd->pcd_stop_pmc(cpu, adjri, pm);
	v = 0;
	if (pcd->pcd_read_pmc(cpu, adjri, pm, &v) == 0) {
		/*
		 * A sampling counter reads back the events still to go
		 * before its next sample. The next placement resumes from
		 * there. A counting counter reads back a running total,
		 * and its delta builds up in software.
		 */
		if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)))
			pmu_event_set_residual(pm, v);
		else {
			mtx_pool_lock_spin(pmc_mtxpool, pm);
			tmp = pmc_delta(pcd, v, PMC_PCPU_SAVED(cpu, ri));
			pm->pm_gv.pm_savedvalue += tmp;
			PMC_PCPU_SAVED(cpu, ri) = v;
			mtx_pool_unlock_spin(pmc_mtxpool, pm);
		}
	}
	(void)pcd->pcd_config_pmc(cpu, adjri, NULL);
	critical_exit();
	pmc_restore_cpu_binding(&pb);
}

static bool
pmc_can_allocate_row(int ri, enum pmc_mode mode)
{
	enum pmc_disp disp;

	sx_assert(&pmc_sx, SX_XLOCKED);

	PMCDBG2(PMC,ALR,1, "can-allocate-row ri=%d mode=%d", ri, mode);

	/* A hardware row must not alias the unassigned group marker. */
	if ((u_int)ri >= PMC_ROW_UNASSIGNED)
		return (false);
	if (PMC_IS_SYSTEM_MODE(mode))
		disp = PMC_DISP_STANDALONE;
	else
		disp = PMC_DISP_THREAD;

	/*
	 * check disposition for PMC row 'ri':
	 *
	 * Expected disposition		Row-disposition		Result
	 *
	 * STANDALONE			STANDALONE or FREE	proceed
	 * STANDALONE			THREAD			fail
	 * THREAD			THREAD or FREE		proceed
	 * THREAD			STANDALONE		fail
	 */
	if (!PMC_ROW_DISP_IS_FREE(ri) &&
	    !(disp == PMC_DISP_THREAD && PMC_ROW_DISP_IS_THREAD(ri)) &&
	    !(disp == PMC_DISP_STANDALONE && PMC_ROW_DISP_IS_STANDALONE(ri)))
		return (false);

	/*
	 * All OK
	 */
	PMCDBG2(PMC,ALR,2, "can-allocate-row ri=%d mode=%d ok", ri, mode);
	return (true);
}

static bool
pmc_valid_handle_row(u_int ri)
{

	return (ri < md->pmd_npmc || ri == PMC_ROW_UNASSIGNED ||
	    (md->pmd_npmc <= PMC_HANDLE_DEFERRED_BASE &&
	    PMC_ROW_IS_DEFERRED_HANDLE(ri)));
}

/*
 * Find a PMC descriptor with user handle 'pmcid' for thread 'td'.
 */
static struct pmc *
pmc_find_pmc_descriptor_in_process(struct pmc_owner *po, pmc_id_t pmcid)
{
	struct pmc *pm;
	u_int ri __diagused;

	ri = PMC_ID_TO_ROWINDEX(pmcid);
	KASSERT(pmc_valid_handle_row(ri),
	    ("[pmc,%d] Illegal pmc index %d (max %d)", __LINE__,
	    ri, md->pmd_npmc));

	LIST_FOREACH(pm, &po->po_pmcs, pm_next) {
		if (pm->pm_handle == pmcid)
			return (pm);
	}

	return (NULL);
}

/*
 * Find the owner of a grouped PMC held by a descendant.  A target
 * can only read a group that is not attached to its owner.  As for a
 * single PMC, all other operations need a group attached to its owner.
 * This uses the target list, which stays stable across placement.
 * pp_pmcs[] does not.
 */
static struct pmc_owner *
pmc_find_group_owner_in_process(struct pmc_process *pp, pmc_id_t pmcid,
    bool read_only)
{
	pmu_event_t *pe;
	pmu_group_t *pg;
	struct pmc *pm;
	struct pmu_group_target *pgt;

	LIST_FOREACH(pgt, &pp->pp_pmu_targets, pgt_process_next) {
		pg = pgt->pgt_group;
		if (!pmu_group_follows_fork(pg))
			continue;
		TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
			pm = pe->pe_pmc;
			if (pm == NULL || pm->pm_handle != pmcid)
				continue;
			/* Handles are unique only for each owner. */
			if (!read_only &&
			    (pm->pm_flags & PMC_F_ATTACHED_TO_OWNER) == 0)
				continue;
			return (pm->pm_owner);
		}
	}
	return (NULL);
}

static int
pmc_find_pmc_access(pmc_id_t pmcid, bool read_only, struct pmc **pmc)
{
	struct pmc *pm, *opm;
	struct pmc_owner *po;
	struct pmc_process *pp;
	u_int ri;

	PMCDBG1(PMC,FND,1, "find-pmc id=%d", pmcid);
	ri = PMC_ID_TO_ROWINDEX(pmcid);
	if (!pmc_valid_handle_row(ri))
		return (EINVAL);

	if ((po = pmc_find_owner_descriptor(curthread->td_proc)) == NULL) {
		/*
		 * In case of PMC_F_DESCENDANTS child processes we will not find
		 * the current process in the owners hash list.  Find the owner
		 * process first and from there lookup the po.
		 */
		pp = pmc_find_process_descriptor(curthread->td_proc,
		    PMC_FLAG_NONE);
		if (pp == NULL)
			return (ESRCH);
		/* Reach a grouped member through the stable target model. */
		po = pmc_find_group_owner_in_process(pp, pmcid, read_only);
		if (po == NULL) {
			if (ri == PMC_ROW_UNASSIGNED || ri >= md->pmd_npmc)
				return (ESRCH);
			opm = pp->pp_pmcs[ri].pp_pmc;
			if (opm == NULL)
				return (ESRCH);
			if ((opm->pm_flags &
			    (PMC_F_ATTACHED_TO_OWNER | PMC_F_DESCENDANTS)) !=
			    (PMC_F_ATTACHED_TO_OWNER | PMC_F_DESCENDANTS))
				return (ESRCH);

			po = opm->pm_owner;
		}
	}

	if ((pm = pmc_find_pmc_descriptor_in_process(po, pmcid)) == NULL)
		return (EINVAL);

	PMCDBG2(PMC,FND,2, "find-pmc id=%d -> pmc=%p", pmcid, pm);

	*pmc = pm;
	return (0);
}

static int
pmc_find_pmc(pmc_id_t pmcid, struct pmc **pmc)
{

	return (pmc_find_pmc_access(pmcid, false, pmc));
}

/*
 * Start a PMC.
 */
static int
pmc_start(struct pmc *pm)
{
	pmu_event_t *member;
	pmu_group_t *pg;
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc_owner *po;
	struct pmc *sampling_pm;
	pmc_value_t v;
	enum pmc_mode mode;
	int adjri, error, cpu, ri;

	KASSERT(pm != NULL,
	    ("[pmc,%d] null pm", __LINE__));

	mode = PMC_TO_MODE(pm);

	po = pm->pm_owner;
	pg = pmu_group_from_pmc(pm);
	sampling_pm = NULL;
	if (pg != NULL) {
		TAILQ_FOREACH(member, &pg->pg_events, pe_sibling) {
			if ((member->pe_pmc->pm_flags & PMC_F_NEEDS_LOGFILE) &&
			    (po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
				return (EXTERROR(EINVAL,
				    "PMC group member requires a log file"));
			if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(member->pe_pmc)))
				sampling_pm = member->pe_pmc;
		}
	} else {
		if ((pm->pm_flags & PMC_F_NEEDS_LOGFILE) != 0 &&
		    (po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
			return (EXTERROR(EINVAL, "PMC requires a log file"));
		if (PMC_IS_SAMPLING_MODE(mode))
			sampling_pm = pm;
	}
	if (sampling_pm != NULL)
		pmc_log_kernel_mappings(sampling_pm);

	/* Route system group members through the PMU group layer. */
	if (!PMC_IS_VIRTUAL_MODE(mode) && pg != NULL) {
		error = pmu_sys_group_on_start(pm);
		if (error == 0)
			pm->pm_state = PMC_STATE_RUNNING;
		return (error);
	}
	if (PMC_IS_VIRTUAL_MODE(mode) && pg != NULL &&
	    LIST_EMPTY(&pg->pg_targets)) {
		error = (pm->pm_flags & PMC_F_ATTACH_DONE) != 0 ? ESRCH :
		    pmc_attach_process(po->po_owner, pm);
		if (error != 0)
			return (error);
	}

	/* Route unassigned virtual members to the PMU group layer. */
	if (PMC_ROW_IS_UNASSIGNED(pm)) {
		KASSERT(PMC_IS_VIRTUAL_MODE(mode),
		    ("[pmc,%d] start on unassigned non-virtual pmc=%p",
		    __LINE__, pm));
		error = pmu_group_on_start(pm);
		if (error == 0) {
			pm->pm_state = PMC_STATE_RUNNING;
			if (pg != NULL && pg->pg_explicit_target != NULL &&
			    pg->pg_explicit_target->pgt_pp->pp_proc == po->po_owner)
				pmc_force_context_switch();
#ifdef SMP
			pmc_load_running_threads(pm);
#endif
		}
		return (error);
	}
	ri   = PMC_TO_ROWINDEX(pm);
	pcd  = pmc_ri_to_classdep(md, ri, &adjri);

	error = 0;
	PMCDBG3(PMC,OPS,1, "start pmc=%p mode=%d ri=%d", pm, mode, ri);

	if (PMC_IS_VIRTUAL_MODE(mode)) {
		error = pmu_group_on_start(pm);
		if (error != 0)
			return (error);
		if (pg != NULL) {
			if ((pm->pm_flags & PMC_F_ATTACHED_TO_OWNER) != 0)
				pmc_force_context_switch();
#ifdef SMP
			pmc_load_running_threads(pm);
#endif
			return (0);
		}

		/*
		 * If a PMCATTACH has never been done on this PMC,
		 * attach it to its owner process.
		 */
		if (LIST_EMPTY(&pm->pm_targets)) {
			error = (pm->pm_flags & PMC_F_ATTACH_DONE) != 0 ?
			    ESRCH : pmc_attach_process(po->po_owner, pm);
		}

		/*
		 * If the PMC is attached to its owner, then force a context
		 * switch to ensure that the MD state gets set correctly.
		 */
		if (error == 0) {
			pm->pm_state = PMC_STATE_RUNNING;
			if ((pm->pm_flags & PMC_F_ATTACHED_TO_OWNER) != 0)
				pmc_force_context_switch();
#ifdef SMP
			pmc_load_running_threads(pm);
#endif
		}

		return (error);
	}

	/*
	 * A system-wide PMC.
	 *
	 * Add the owner to the global list if this is a system-wide
	 * sampling PMC.
	 */
	if (mode == PMC_MODE_SS)
		hwpmc_sscount_add(po);

	/*
	 * Move to the CPU associated with this
	 * PMC, and start the hardware.
	 */
	pmc_save_cpu_binding(&pb);
	cpu = PMC_TO_CPU(pm);
	if (!pmc_cpu_is_active(cpu)) {
		return (EXTERROR(ENXIO, "PMC CPU %ju is not active for start",
		    (uintmax_t)cpu));
	}
	pmc_select_cpu(cpu);

	/*
	 * global PMCs are configured at allocation time
	 * so write out the initial value and start the PMC.
	 */
	pm->pm_state = PMC_STATE_RUNNING;

	critical_enter();
	v = PMC_IS_SAMPLING_MODE(mode) ? pm->pm_sc.pm_reloadcount :
	    pm->pm_sc.pm_initial;
	if ((error = pcd->pcd_write_pmc(cpu, adjri, pm, v)) == 0) {
		/* If a sampling mode PMC, reset stalled state. */
		if (PMC_IS_SAMPLING_MODE(mode))
			pm->pm_pcpu_state[cpu].pps_stalled = 0;

		/* Indicate that we desire this to run. Start it. */
		pm->pm_pcpu_state[cpu].pps_cpustate = 1;
		error = pcd->pcd_start_pmc(cpu, adjri, pm);
	}
	critical_exit();

	pmc_restore_cpu_binding(&pb);
	return (error);
}

/*
 * Stop a PMC.
 */
static int
pmc_stop(struct pmc *pm)
{
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc_owner *po;
	int adjri, cpu, error, ri;

	KASSERT(pm != NULL, ("[pmc,%d] null pmc", __LINE__));

	PMCDBG3(PMC,OPS,1, "stop pmc=%p mode=%d ri=%d", pm, PMC_TO_MODE(pm),
	    PMC_TO_ROWINDEX(pm));

	pm->pm_state = PMC_STATE_STOPPED;

	/*
	 * If the PMC is a virtual mode one, changing the state to non-RUNNING
	 * is enough to ensure that the PMC never gets scheduled.
	 *
	 * If this PMC is current running on a CPU, then it will handled
	 * correctly at the time its target process is context switched out.
	 */
	if (PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm))) {
		pmu_group_on_stop(pm);
		return (0);
	}

	/* Stop system group members through the PMU group layer. */
	if (pmu_group_from_pmc(pm) != NULL) {
		pmu_sys_group_on_stop(pm);
		return (0);
	}

	/*
	 * A system-mode PMC. Move to the CPU associated with this PMC, and
	 * stop the hardware. We update the 'initial count' so that a
	 * subsequent PMCSTART will resume counting from the current hardware
	 * count.
	 */
	pmc_save_cpu_binding(&pb);

	cpu = PMC_TO_CPU(pm);
	KASSERT(cpu >= 0 && cpu < pmc_cpu_max(),
	    ("[pmc,%d] illegal cpu=%d", __LINE__, cpu));
	if (!pmc_cpu_is_active(cpu)) {
		return (EXTERROR(ENXIO, "PMC CPU %ju is not active for stop",
		    (uintmax_t)cpu));
	}
	pmc_select_cpu(cpu);

	ri = PMC_TO_ROWINDEX(pm);
	pcd = pmc_ri_to_classdep(md, ri, &adjri);

	pm->pm_pcpu_state[cpu].pps_cpustate = 0;
	critical_enter();
	if ((error = pcd->pcd_stop_pmc(cpu, adjri, pm)) == 0) {
		error = pcd->pcd_read_pmc(cpu, adjri, pm,
		    &pm->pm_sc.pm_initial);
	}
	critical_exit();

	pmc_restore_cpu_binding(&pb);

	/* Remove this owner from the global list of SS PMC owners. */
	po = pm->pm_owner;
	if (PMC_TO_MODE(pm) == PMC_MODE_SS)
		hwpmc_sscount_sub(po);

	return (error);
}

static struct pmc_classdep *
pmc_class_to_classdep(enum pmc_class class)
{
	int n;

	for (n = 0; n < md->pmd_nclass; n++) {
		if (md->pmd_classdep[n].pcd_class == class)
			return (&md->pmd_classdep[n]);
	}
	return (NULL);
}

#if defined(HWPMC_DEBUG) && defined(KTR)
static const char *pmc_op_to_name[] = {
#undef	__PMC_OP
#define	__PMC_OP(N, D)	#N ,
	__PMC_OPS()
	NULL
};
#endif

/*
 * The syscall interface
 */

#define	PMC_GET_SX_XLOCK(...) do {		\
	sx_xlock(&pmc_sx);			\
	if (pmc_hook == NULL) {			\
		sx_xunlock(&pmc_sx);		\
		return __VA_ARGS__;		\
	}					\
} while (0)

#define	PMC_DOWNGRADE_SX() do {			\
	sx_downgrade(&pmc_sx);			\
	is_sx_downgraded = true;		\
} while (0)

/*
 * Main body of PMC_OP_PMCALLOCATE.
 */
static int
pmc_do_op_pmcallocate(struct thread *td, struct pmc_op_pmcallocate *pa)
{
	struct proc *p;
	struct pmc *pmc;
	struct pmc_owner *po;
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc_hw *phw;
	enum pmc_mode mode;
	enum pmc_class class;
	uint32_t caps, flags;
	u_int cpu;
	int adjri, n;
	int error;

	class = pa->pm_class;
	caps  = pa->pm_caps;
	flags = pa->pm_flags;
	mode  = pa->pm_mode;
	cpu   = pa->pm_cpu;

	p = td->td_proc;
	/* Requested mode must exist. */
	if ((mode != PMC_MODE_SS && mode != PMC_MODE_SC &&
	     mode != PMC_MODE_TS && mode != PMC_MODE_TC))
		return (EXTERROR(EINVAL, "Invalid PMC mode %ju",
		    (uintmax_t)mode));

	/* Requested CPU must be valid. */
	if (cpu != PMC_CPU_ANY && cpu >= pmc_cpu_max())
		return (EXTERROR(EINVAL, "Invalid PMC CPU %ju",
		    (uintmax_t)cpu));

	/*
	 * Virtual PMCs should only ask for a default CPU.
	 * System mode PMCs need to specify a non-default CPU.
	 */
	if ((PMC_IS_VIRTUAL_MODE(mode) && cpu != PMC_CPU_ANY) ||
	    (PMC_IS_SYSTEM_MODE(mode) && cpu == PMC_CPU_ANY)) {
		if (PMC_IS_VIRTUAL_MODE(mode)) {
			return (EXTERROR(EINVAL,
			    "PMC mode %ju requires the default CPU",
			    (uintmax_t)mode));
		}
		return (EXTERROR(EINVAL,
		    "PMC mode %ju requires an explicit CPU",
		    (uintmax_t)mode));
	}

	/*
	 * Check that an inactive CPU is not being asked for.
	 */
	if (PMC_IS_SYSTEM_MODE(mode) && !pmc_cpu_is_active(cpu))
		return (EXTERROR(ENXIO, "PMC CPU %ju is not active",
		    (uintmax_t)cpu));

	/*
	 * Refuse an allocation for a system-wide PMC if this process has been
	 * jailed, or if this process lacks super-user credentials and the
	 * sysctl tunable 'security.bsd.unprivileged_syspmcs' is zero.
	 */
	if (PMC_IS_SYSTEM_MODE(mode)) {
		if (jailed(td->td_ucred))
			return (EPERM);
		if (!pmc_unprivileged_syspmcs) {
			error = priv_check(td, PRIV_PMC_SYSTEM);
			if (error != 0)
				return (error);
		}
	}

	/*
	 * Look for valid values for 'pm_flags'.
	 */
	if ((flags & ~(PMC_F_DESCENDANTS | PMC_F_LOG_PROCCSW |
	    PMC_F_LOG_PROCEXIT | PMC_F_CALLCHAIN | PMC_F_USERCALLCHAIN |
	    PMC_F_EV_PMU | PMC_F_GROUP_DEFER | PMC_F_GROUP_MUX)) != 0)
		return (EXTERROR(EINVAL, "Invalid PMC flags %#jx",
		    (uintmax_t)flags));

	/*
	 * PMC_F_DESCENDANTS is accepted on a deferred allocation, but it
	 * applies only to the leader, and governs the whole group. The
	 * leader is named at PMCGROUPADD, so we cannot validate the flag
	 * here; commit does that instead. A deferred counting PMC must
	 * start from zero, because its value builds up in software
	 * across placements.
	 */
	if ((flags & PMC_F_GROUP_DEFER) != 0 &&
	    !PMC_IS_SAMPLING_MODE(mode) && pa->pm_count != 0)
		return (EINVAL);

	/* PMC_F_USERCALLCHAIN is only valid with PMC_F_CALLCHAIN. */
	if ((flags & (PMC_F_CALLCHAIN | PMC_F_USERCALLCHAIN)) ==
	    PMC_F_USERCALLCHAIN)
		return (EXTERROR(EINVAL,
		    "PMC_F_USERCALLCHAIN requires PMC_F_CALLCHAIN"));

	/* PMC_F_USERCALLCHAIN is only valid for sampling mode. */
	if ((flags & PMC_F_USERCALLCHAIN) != 0 && mode != PMC_MODE_TS &&
	    mode != PMC_MODE_SS)
		return (EXTERROR(EINVAL,
		    "PMC_F_USERCALLCHAIN requires sampling mode"));

	/* Process logging options are not allowed for system PMCs. */
	if (PMC_IS_SYSTEM_MODE(mode) &&
	    (flags & (PMC_F_LOG_PROCCSW | PMC_F_LOG_PROCEXIT)) != 0)
		return (EXTERROR(EINVAL,
		    "Process logging flags are not valid for system PMCs"));

	/*
	 * All sampling mode PMCs need to be able to interrupt the CPU.
	 */
	if (PMC_IS_SAMPLING_MODE(mode))
		caps |= PMC_CAP_INTERRUPT;

	/* A valid class specifier should have been passed in. */
	pcd = pmc_class_to_classdep(class);
	if (pcd == NULL)
		return (EXTERROR(EINVAL, "Invalid PMC class %ju",
		    (uintmax_t)class));

	/* The requested PMC capabilities should be feasible. */
	if ((pcd->pcd_caps & caps) != caps)
		return (EXTERROR(EOPNOTSUPP,
		    "Requested PMC capabilities %#jx are not supported",
		    (uintmax_t)caps));

	PMCDBG4(PMC,ALL,2, "event=%d caps=0x%x mode=%d cpu=%d", pa->pm_ev,
	    caps, mode, cpu);

	pmc = pmc_allocate_pmc_descriptor();
	pmc->pm_id    = PMC_ID_MAKE_ID(cpu, pa->pm_mode, class, PMC_ID_INVALID);
	pmc->pm_event = pa->pm_ev;
	pmc->pm_state = PMC_STATE_FREE;
	pmc->pm_caps  = caps;
	pmc->pm_flags = flags;

	/* Process mode PMCs with logging enabled need log files. */
	if ((pmc->pm_flags & (PMC_F_LOG_PROCEXIT | PMC_F_LOG_PROCCSW)) != 0)
		pmc->pm_flags |= PMC_F_NEEDS_LOGFILE;

	/* All system mode sampling PMCs need a log file. */
	if (PMC_IS_SAMPLING_MODE(mode) && PMC_IS_SYSTEM_MODE(mode))
		pmc->pm_flags |= PMC_F_NEEDS_LOGFILE;

	if ((flags & PMC_F_GROUP_DEFER) != 0) {
		pmc_sched_constraint_t cons;
		u_int defcpu;

		/* Hardware rows and deferred handles share the row field. */
		if (md->pmd_npmc > PMC_HANDLE_DEFERRED_BASE)
			error = EXTERROR(EOPNOTSUPP,
			    "Too many hardware rows for deferred PMC handles");
		else if (pcd->pcd_get_sched_constraint == NULL)
			error = EXTERROR(EOPNOTSUPP,
			    "PMC class %ju does not support groups",
			    (uintmax_t)class);
		else
			error = pcd->pcd_get_sched_constraint(pmc, pa, &cons);
		if (error != 0) {
			pmc_destroy_pmc_descriptor(pmc);
			return (error);
		}
		/* Virtual PMCs use PMC_CPU_ANY. System PMCs bind to a CPU. */
		defcpu = PMC_IS_SYSTEM_MODE(mode) ? cpu : PMC_CPU_ANY;
		pmc->pm_id = PMC_ID_MAKE_ID(defcpu, mode, class,
		    PMC_ROW_UNASSIGNED);
		defcpu = PMC_TO_CPU(pmc);
		if (PMC_IS_SAMPLING_MODE(mode))
		pmc->pm_sc.pm_reloadcount = MAX(MAX(1, pmc_mincount),
		    pa->pm_count);
		else
		pmc->pm_sc.pm_initial = pa->pm_count;
		error = pmu_group_on_allocate(pmc, pa);
	if (error != 0) {
			pmc_destroy_pmc_descriptor(pmc);
			return (error);
		}
		po = pmc_find_owner_descriptor(p);
		if (po == NULL)
			po = pmc_allocate_owner_descriptor(p);
		if (po == NULL) {
			pmu_group_on_release(pmc);
			pmc_destroy_pmc_descriptor(pmc);
			return (ENOMEM);
		}
		error = pmc_allocate_deferred_handle(po, defcpu, mode, class,
		    &pmc->pm_handle);
	if (error != 0) {
			pmu_group_on_release(pmc);
			pmc_destroy_pmc_descriptor(pmc);
			return (error);
		}
	pmc->pm_state = PMC_STATE_ALLOCATED;
	pmc->pm_class = class;
	error = pmc_register_owner(p, pmc);
	if (error != 0) {
			pmc_free_deferred_handle(po, pmc);
			pmc->pm_handle = PMC_ID_INVALID;
			pmu_group_on_release(pmc);
			pmc->pm_state = PMC_STATE_DELETED;
			pmc_destroy_pmc_descriptor(pmc);
			return (error);
		}
		pa->pm_pmcid = pmc->pm_handle;
		return (0);
	}

	/* XXX set a lower bound on sampling for process counters */
	if (PMC_IS_SAMPLING_MODE(mode)) {
		/*
		 * Don't permit requested sample rate to be less than
		 * pmc_mincount.
		 */
		if (pa->pm_count < MAX(1, pmc_mincount))
			log(LOG_WARNING, "pmcallocate: passed sample "
			    "rate %ju - setting to %u\n",
			    (uintmax_t)pa->pm_count,
			    MAX(1, pmc_mincount));
		pmc->pm_sc.pm_reloadcount = MAX(MAX(1, pmc_mincount),
		    pa->pm_count);
	} else
		pmc->pm_sc.pm_initial = pa->pm_count;

	/* switch thread to CPU 'cpu' */
	pmc_save_cpu_binding(&pb);

#define	PMC_IS_SHAREABLE_PMC(cpu, n)				\
	(pmc_pcpu[(cpu)]->pc_hwpmcs[(n)]->phw_state &		\
	 PMC_PHW_FLAG_IS_SHAREABLE)
#define	PMC_IS_UNALLOCATED(cpu, n)				\
	(pmc_pcpu[(cpu)]->pc_hwpmcs[(n)]->phw_pmc == NULL)

	if (PMC_IS_SYSTEM_MODE(mode)) {
		pmc_select_cpu(cpu);
		for (n = pcd->pcd_ri; n < md->pmd_npmc; n++) {
			pcd = pmc_ri_to_classdep(md, n, &adjri);

			if (!pmc_can_allocate_row(n, mode) ||
			    !pmc_can_allocate_rowindex(p, n, cpu))
				continue;
			if (!PMC_IS_UNALLOCATED(cpu, n) &&
			    !PMC_IS_SHAREABLE_PMC(cpu, n))
				continue;

			if (pcd->pcd_allocate_pmc(cpu, adjri, pmc, pa) == 0) {
				/* Success. */
				break;
			}
		}
	} else {
		/* Process virtual mode */
		for (n = pcd->pcd_ri; n < md->pmd_npmc; n++) {
			pcd = pmc_ri_to_classdep(md, n, &adjri);

			if (!pmc_can_allocate_row(n, mode) ||
			    !pmc_can_allocate_rowindex(p, n, PMC_CPU_ANY))
				continue;

			if (pcd->pcd_allocate_pmc(td->td_oncpu, adjri, pmc,
			    pa) == 0) {
				/* Success. */
				break;
			}
		}
	}

#undef	PMC_IS_UNALLOCATED
#undef	PMC_IS_SHAREABLE_PMC

	pmc_restore_cpu_binding(&pb);

	if (n == md->pmd_npmc) {
		pmc_destroy_pmc_descriptor(pmc);
		/* Preserve a more specific error from the class allocator. */
		if ((td->td_pflags2 & TDP2_EXTERR) != 0)
			return (EINVAL);
		return (EXTERROR(EINVAL,
		    "No PMC row accepted the allocation request"));
	}

	/* Fill in the correct value in the ID field. */
	pmc->pm_id = PMC_ID_MAKE_ID(cpu, mode, class, n);
	pmc->pm_handle = pmc->pm_id;

	PMCDBG5(PMC,ALL,2, "ev=%d class=%d mode=%d n=%d -> pmcid=%x",
	    pmc->pm_event, class, mode, n, pmc->pm_id);

	/*
	 * Configure global pmc's immediately.
	 */
	if (PMC_IS_SYSTEM_MODE(PMC_TO_MODE(pmc))) {
		pmc_save_cpu_binding(&pb);
		pmc_select_cpu(cpu);

		phw = pmc_pcpu[cpu]->pc_hwpmcs[n];
		pcd = pmc_ri_to_classdep(md, n, &adjri);

		if ((phw->phw_state & PMC_PHW_FLAG_IS_ENABLED) == 0) {
			(void)pcd->pcd_release_pmc(cpu, adjri, pmc);
			pmc_destroy_pmc_descriptor(pmc);
			pmc_restore_cpu_binding(&pb);
			return (EXTERROR(EPERM,
			    "PMC row %ju on CPU %ju is not enabled",
			    (uintmax_t)n, (uintmax_t)cpu));
		}
		if ((error = pcd->pcd_config_pmc(cpu, adjri, pmc)) != 0) {
			(void)pcd->pcd_release_pmc(cpu, adjri, pmc);
			pmc_destroy_pmc_descriptor(pmc);
			pmc_restore_cpu_binding(&pb);
			return (EXTERROR(EPERM,
			    "PMC configuration failed for row %ju on CPU %ju",
			    (uintmax_t)n, (uintmax_t)cpu));
		}

		pmc_restore_cpu_binding(&pb);
	}

	pmc->pm_state = PMC_STATE_ALLOCATED;
	pmc->pm_class = class;

	/*
	 * Mark row disposition.
	 */
	if (PMC_IS_SYSTEM_MODE(mode))
		PMC_MARK_ROW_STANDALONE(n);
	else
		PMC_MARK_ROW_THREAD(n);

	/*
	 * Register this PMC with the current thread as its owner.
	 */
	error = pmc_register_owner(p, pmc);
	if (error != 0) {
		pmc_release_pmc_descriptor(pmc);
		pmc_destroy_pmc_descriptor(pmc);
		return (EXTERROR(error, "Failed to register PMC owner"));
	}

	/* Return the allocated index. */
	pa->pm_pmcid = pmc->pm_handle;
	return (0);
}

/*
 * Allow operations only through the group leader.
 */
static int
pmc_group_leader_gate(struct pmc *pm)
{
	pmu_event_t *pe;
	pmu_group_t *pg;

	pe = pmu_event_from_pmc(pm);
	pg = pe != NULL ? pe->pe_group : NULL;
	if (pg == NULL)
		return (0);
	if (pg->pg_releasing)
		return (EXTERROR(EBUSY, "PMC group release in progress"));
	if (pg->pg_committed && pg->pg_leader != pe)
		return (EXTERROR(EINVAL,
		    "Operation requires the PMC group leader"));
	return (0);
}

/*
 * Main body of PMC_OP_PMCATTACH.
 */
static int
pmc_do_op_pmcattach(struct thread *td, struct pmc_op_pmcattach a)
{
	pmu_group_t *pg;
	struct pmc *pm;
	struct proc *p;
	int error;

	sx_assert(&pmc_sx, SX_XLOCKED);

	if (a.pm_pid < 0) {
		return (EXTERROR(EINVAL, "Invalid PMC attach pid %jd",
		    (intmax_t)a.pm_pid));
	} else if (a.pm_pid == 0) {
		a.pm_pid = td->td_proc->p_pid;
	}

	error = pmc_find_pmc(a.pm_pmc, &pm);
	if (error != 0)
		return (error);

	error = pmc_group_leader_gate(pm);
	if (error != 0)
		return (error);
	pg = pmu_group_from_pmc(pm);

	if (PMC_IS_SYSTEM_MODE(PMC_TO_MODE(pm)))
		return (EXTERROR(EINVAL,
		    "Cannot attach a system-mode PMC to a process"));

	if (pm->pm_pmu != NULL) {
		if (pg == NULL || !pg->pg_committed)
			return (EINVAL);
		if (!LIST_EMPTY(&pg->pg_targets))
			return (EBUSY);
	}

	/* Attach or reattach PMCs only when allocated or stopped. */
	if (pm->pm_state == PMC_STATE_RUNNING) {
		return (EXTERROR(EBUSY,
		    "PMC must be stopped before attach"));
	} else if (pm->pm_state != PMC_STATE_ALLOCATED &&
	    pm->pm_state != PMC_STATE_STOPPED) {
		return (EXTERROR(EINVAL,
		    "PMC state %ju does not allow attach",
		    (uintmax_t)pm->pm_state));
	}

	/* lookup pid */
	if ((p = pfind(a.pm_pid)) == NULL)
		return (ESRCH);

	/*
	 * Ignore processes that are working on exiting.
	 */
	if ((p->p_flag & P_WEXIT) != 0) {
		PROC_UNLOCK(p);	/* pfind() returns a locked process */
		return (ESRCH);
	}

	/*
	 * We are allowed to attach a PMC to a process if we can debug it.
	 */
	error = p_candebug(curthread, p);

	PROC_UNLOCK(p);

	if (error == 0)
		error = pmc_attach_process(p, pm);

	return (error);
}

/*
 * Main body of PMC_OP_PMCDETACH.
 */
static int
pmc_do_op_pmcdetach(struct thread *td, struct pmc_op_pmcattach a)
{
	struct pmc_processhash dead = LIST_HEAD_INITIALIZER(dead);
	pmu_group_t *pg;
	struct pmc *pm;
	struct proc *p;
	int error;

	if (a.pm_pid < 0) {
		return (EXTERROR(EINVAL, "Invalid PMC detach pid %jd",
		    (intmax_t)a.pm_pid));
	} else if (a.pm_pid == 0)
		a.pm_pid = td->td_proc->p_pid;

	error = pmc_find_pmc(a.pm_pmc, &pm);
	if (error != 0)
		return (error);
	pg = pmu_group_from_pmc(pm);
	if (pg != NULL && pg->pg_committed)
		return (EBUSY);

	if ((p = pfind(a.pm_pid)) == NULL)
		return (ESRCH);

	/*
	 * Treat processes that are in the process of exiting as if they were
	 * not present.
	 */
	if ((p->p_flag & P_WEXIT) != 0) {
		PROC_UNLOCK(p);
		return (ESRCH);
	}

	PROC_UNLOCK(p);	/* pfind() returns a locked process */

	error = pmc_detach_process(p, pm, &dead);
	if (!LIST_EMPTY(&dead))
		pmc_reclaim_processes(&dead);

	return (error);
}

static void
pmc_release_pmu_group(pmu_group_t *pg)
{
	struct pmc *members[PMC_GROUP_MAX_MEMBERS];
	struct pmc_processhash dead = LIST_HEAD_INITIALIZER(dead);
	struct pmu_group_target *pgt;
	struct pmc_process *pp;
	struct proc *p;
	u_int i, n;

	n = pmu_group_prepare_release(pg, members, nitems(members), NULL);
	while ((pgt = LIST_FIRST(&pg->pg_targets)) != NULL) {
		pp = pgt->pgt_pp;
		p = pp->pp_proc;
		pmu_group_target_remove(pgt);
		if (pp->pp_pmu_unhashed || pp->pp_refcnt != 0 ||
		    !LIST_EMPTY(&pp->pp_pmu_groups) ||
		    !LIST_EMPTY(&pp->pp_pmu_targets))
			continue;
		pmc_remove_process_descriptor(pp);
		LIST_INSERT_HEAD(&dead, pp, pp_next);
		PROC_LOCK(p);
		p->p_flag &= ~P_HWPMC;
		PROC_UNLOCK(p);
	}
	if (n != 0 || !LIST_EMPTY(&dead))
		pmc_reclaim_processes(&dead);
	for (i = 0; i < n; i++) {
		pmc_release_pmc_descriptor(members[i]);
		pmc_destroy_pmc_descriptor(members[i]);
	}
	pmu_group_release(pg);
}

/*
 * Main body of PMC_OP_PMCRELEASE.
 */
static int
pmc_do_op_pmcrelease(pmc_id_t pmcid)
{
	pmu_group_t *pg;
	struct pmc_owner *po;
	struct pmc *pm;
	int error;

	/*
	 * Find PMC pointer for the named PMC.
	 *
	 * Use pmc_release_pmc_descriptor() to switch off the
	 * PMC, remove all its target threads, and remove the
	 * PMC from its owner's list.
	 *
	 * Remove the owner record if this is the last PMC
	 * owned.
	 *
	 * Free up space.
	 */
	error = pmc_find_pmc(pmcid, &pm);
	if (error != 0)
		return (error);

	error = pmc_group_leader_gate(pm);
	if (error != 0)
		return (error);

	po = pm->pm_owner;
	pg = pmu_group_from_pmc(pm);
	if (pg != NULL && pg->pg_committed) {
		pmc_release_pmu_group(pg);
		pmc_maybe_remove_owner(po);
		return (0);
	}
	pmc_release_pmc_descriptor(pm);
	pmc_maybe_remove_owner(po);
	pmc_destroy_pmc_descriptor(pm);

	return (error);
}

/*
 * Main body of PMC_OP_PMCRW.
 */
static int
pmc_do_op_pmcrw(const struct pmc_op_pmcrw *prw, pmc_value_t *valp)
{
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc *pm;
	u_int cpu, ri, adjri;
	int error;

	PMCDBG2(PMC,OPS,1, "rw id=%d flags=0x%x", prw->pm_pmcid, prw->pm_flags);

	if ((prw->pm_flags & ~(PMC_F_OLDVALUE | PMC_F_NEWVALUE)) != 0)
		return (EINVAL);

	/* At least one flag must be set. */
	if ((prw->pm_flags & (PMC_F_OLDVALUE | PMC_F_NEWVALUE)) == 0)
		return (EXTERROR(EINVAL,
		    "PMCRW requires PMC_F_OLDVALUE and/or PMC_F_NEWVALUE"));

	/* Locate PMC descriptor. */
	error = pmc_find_pmc_access(prw->pm_pmcid,
	    (prw->pm_flags & PMC_F_NEWVALUE) == 0, &pm);
	if (error != 0)
		return (error);

	/* Can't read a PMC that hasn't been started. */
	if (pm->pm_state != PMC_STATE_ALLOCATED &&
	    pm->pm_state != PMC_STATE_STOPPED &&
	    pm->pm_state != PMC_STATE_RUNNING)
		return (EXTERROR(EINVAL,
		    "PMC state %ju does not allow read/write",
		    (uintmax_t)pm->pm_state));

	/* Writing a new value is allowed only for 'STOPPED' PMCs. */
	if (pm->pm_state == PMC_STATE_RUNNING &&
	    (prw->pm_flags & PMC_F_NEWVALUE) != 0)
		return (EXTERROR(EBUSY,
		    "Cannot write a PMC while it is running"));

	if (PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm))) {
		/*
		 * If this PMC is attached to its owner (i.e., the process
		 * requesting this operation) and is running, then attempt to
		 * get an upto-date reading from hardware for a READ. Writes
		 * are only allowed when the PMC is stopped, so only update the
		 * saved value field.
		 *
		 * If the PMC is not running, or is not attached to its owner,
		 * read/write to the savedvalue field.
		 */

		/* Return accumulated value for unassigned virtual member. */
		if (PMC_ROW_IS_UNASSIGNED(pm)) {
			mtx_pool_lock_spin(pmc_mtxpool, pm);
		if ((prw->pm_flags & PMC_F_OLDVALUE) != 0)
				*valp = pm->pm_gv.pm_savedvalue;
			if ((prw->pm_flags & PMC_F_NEWVALUE) != 0)
			pm->pm_gv.pm_savedvalue = prw->pm_value;
			mtx_pool_unlock_spin(pmc_mtxpool, pm);
			return (0);
		}

		ri = PMC_TO_ROWINDEX(pm);
		pcd = pmc_ri_to_classdep(md, ri, &adjri);

		mtx_pool_lock_spin(pmc_mtxpool, pm);
		cpu = curthread->td_oncpu;

		if ((prw->pm_flags & PMC_F_OLDVALUE) != 0) {
			if ((pm->pm_flags & PMC_F_ATTACHED_TO_OWNER) &&
			    (pm->pm_state == PMC_STATE_RUNNING)) {
				error = (*pcd->pcd_read_pmc)(cpu, adjri, pm,
				    valp);
			} else {
				*valp = pm->pm_gv.pm_savedvalue;
			}
		}

		if ((prw->pm_flags & PMC_F_NEWVALUE) != 0)
			pm->pm_gv.pm_savedvalue = prw->pm_value;

		mtx_pool_unlock_spin(pmc_mtxpool, pm);
	} else { /* System mode PMCs */
		/* Return accumulated value for unassigned system member. */
		if (pmu_group_from_pmc(pm) != NULL &&
		    PMC_ROW_IS_UNASSIGNED(pm)) {
			mtx_pool_lock_spin(pmc_mtxpool, pm);
		if ((prw->pm_flags & PMC_F_OLDVALUE) != 0)
				*valp = pm->pm_gv.pm_savedvalue;
			if ((prw->pm_flags & PMC_F_NEWVALUE) != 0)
			pm->pm_gv.pm_savedvalue = prw->pm_value;
			mtx_pool_unlock_spin(pmc_mtxpool, pm);
			return (0);
		}

		cpu = PMC_TO_CPU(pm);
		ri  = PMC_TO_ROWINDEX(pm);
		pcd = pmc_ri_to_classdep(md, ri, &adjri);

		if (!pmc_cpu_is_active(cpu))
			return (EXTERROR(ENXIO,
			    "PMC CPU %ju is not active for read/write",
			    (uintmax_t)cpu));

		/* Move this thread to CPU 'cpu'. */
		pmc_save_cpu_binding(&pb);
		pmc_select_cpu(cpu);
		critical_enter();

		/* Save the old value. */
		if ((prw->pm_flags & PMC_F_OLDVALUE) != 0) {
			error = (*pcd->pcd_read_pmc)(cpu, adjri, pm, valp);
			if (error == 0 && pmu_group_from_pmc(pm) != NULL) {
				mtx_pool_lock_spin(pmc_mtxpool, pm);
				*valp = pm->pm_gv.pm_savedvalue + pmc_delta(pcd,
				    *valp, PMC_PCPU_SAVED(cpu, ri));
				mtx_pool_unlock_spin(pmc_mtxpool, pm);
			}
		}

		/* Write out new value. */
		if (error == 0 && (prw->pm_flags & PMC_F_NEWVALUE) != 0)
			error = (*pcd->pcd_write_pmc)(cpu, adjri, pm,
			    prw->pm_value);

		critical_exit();
		pmc_restore_cpu_binding(&pb);
		if (error != 0)
			return (error);
	}

#ifdef HWPMC_DEBUG
	if ((prw->pm_flags & PMC_F_NEWVALUE) != 0)
		PMCDBG3(PMC,OPS,2, "rw id=%d new %jx -> old %jx",
		    ri, prw->pm_value, *valp);
	else
		PMCDBG2(PMC,OPS,2, "rw id=%d -> old %jx", ri, *valp);
#endif
	return (error);
}

static int
pmc_syscall_handler(struct thread *td, void *syscall_args)
{
	struct pmc_syscall_args *c;
	void *pmclog_proc_handle;
	void *arg;
	int error, op;
	bool is_sx_downgraded;

	c = (struct pmc_syscall_args *)syscall_args;
	op = c->pmop_code;
	arg = c->pmop_data;

	/* PMC isn't set up yet */
	if (pmc_hook == NULL)
		return (EINVAL);

	if (op == PMC_OP_CONFIGURELOG) {
		/*
		 * We cannot create the logging process inside
		 * pmclog_configure_log() because there is a LOR
		 * between pmc_sx and process structure locks.
		 * Instead, pre-create the process and ignite the loop
		 * if everything is fine, otherwise direct the process
		 * to exit.
		 */
		error = pmclog_proc_create(td, &pmclog_proc_handle);
		if (error != 0)
			goto done_syscall;
	}

	PMC_GET_SX_XLOCK(ENOSYS);
	is_sx_downgraded = false;
	PMCDBG3(MOD,PMS,1, "syscall op=%d \"%s\" arg=%p", op,
	    pmc_op_to_name[op], arg);

	error = 0;
	counter_u64_add(pmc_stats.pm_syscalls, 1);

	switch (op) {


	/*
	 * Configure a log file.
	 *
	 * XXX This OP will be reworked.
	 */

	case PMC_OP_CONFIGURELOG:
	{
		struct proc *p;
		struct pmc *pm;
		struct pmc_owner *po;
		struct pmc_op_configurelog cl;

		if ((error = copyin(arg, &cl, sizeof(cl))) != 0) {
			pmclog_proc_ignite(pmclog_proc_handle, NULL);
			break;
		}

		/* No flags currently implemented */
		if (cl.pm_flags != 0) {
			pmclog_proc_ignite(pmclog_proc_handle, NULL);
			error = EINVAL;
			break;
		}

		/* mark this process as owning a log file */
		p = td->td_proc;
		if ((po = pmc_find_owner_descriptor(p)) == NULL)
			if ((po = pmc_allocate_owner_descriptor(p)) == NULL) {
				pmclog_proc_ignite(pmclog_proc_handle, NULL);
				error = ENOMEM;
				break;
			}

		/*
		 * If a valid fd was passed in, try to configure that,
		 * otherwise if 'fd' was less than zero and there was
		 * a log file configured, flush its buffers and
		 * de-configure it.
		 */
		if (cl.pm_logfd >= 0) {
			error = pmclog_configure_log(md, po, cl.pm_logfd);
			pmclog_proc_ignite(pmclog_proc_handle, error == 0 ?
			    po : NULL);
		} else if (po->po_flags & PMC_PO_OWNS_LOGFILE) {
			pmclog_proc_ignite(pmclog_proc_handle, NULL);
			error = pmclog_close(po);
			if (error == 0) {
				LIST_FOREACH(pm, &po->po_pmcs, pm_next)
				    if (pm->pm_flags & PMC_F_NEEDS_LOGFILE &&
					pm->pm_state == PMC_STATE_RUNNING)
					    pmc_stop(pm);
				error = pmclog_deconfigure_log(po);
			}
		} else {
			pmclog_proc_ignite(pmclog_proc_handle, NULL);
			error = EINVAL;
		}
	}
	break;

	/*
	 * Flush a log file.
	 */

	case PMC_OP_FLUSHLOG:
	{
		struct pmc_owner *po;

		sx_assert(&pmc_sx, SX_XLOCKED);

		if ((po = pmc_find_owner_descriptor(td->td_proc)) == NULL) {
			error = EINVAL;
			break;
		}

		error = pmclog_flush(po, 0);
	}
	break;

	/*
	 * Close a log file.
	 */

	case PMC_OP_CLOSELOG:
	{
		struct pmc_owner *po;

		sx_assert(&pmc_sx, SX_XLOCKED);

		if ((po = pmc_find_owner_descriptor(td->td_proc)) == NULL) {
			error = EINVAL;
			break;
		}

		error = pmclog_close(po);
	}
	break;

	/*
	 * Retrieve hardware configuration.
	 */

	case PMC_OP_GETCPUINFO:	/* CPU information */
	{
		struct pmc_op_getcpuinfo gci;
		struct pmc_classinfo *pci;
		struct pmc_classdep *pcd;
		int cl;

		memset(&gci, 0, sizeof(gci));
		gci.pm_cputype = md->pmd_cputype;
		gci.pm_ncpu    = pmc_cpu_max();
		gci.pm_npmc    = md->pmd_npmc;
		gci.pm_nclass  = md->pmd_nclass;
		pci = gci.pm_classes;
		pcd = md->pmd_classdep;
		for (cl = 0; cl < md->pmd_nclass; cl++, pci++, pcd++) {
			pci->pm_caps  = pcd->pcd_caps;
			pci->pm_class = pcd->pcd_class;
			pci->pm_width = pcd->pcd_width;
			pci->pm_num   = pcd->pcd_num;
		}
		error = copyout(&gci, arg, sizeof(gci));
	}
	break;

	/*
	 * Retrieve soft events list.
	 */
	case PMC_OP_GETDYNEVENTINFO:
	{
		enum pmc_class			cl;
		enum pmc_event			ev;
		struct pmc_op_getdyneventinfo	*gei;
		struct pmc_dyn_event_descr	dev;
		struct pmc_soft			*ps;
		uint32_t			nevent;

		sx_assert(&pmc_sx, SX_LOCKED);

		gei = (struct pmc_op_getdyneventinfo *) arg;

		if ((error = copyin(&gei->pm_class, &cl, sizeof(cl))) != 0)
			break;

		/* Only SOFT class is dynamic. */
		if (cl != PMC_CLASS_SOFT) {
			error = EINVAL;
			break;
		}

		nevent = 0;
		for (ev = PMC_EV_SOFT_FIRST; (int)ev <= PMC_EV_SOFT_LAST; ev++) {
			ps = pmc_soft_ev_acquire(ev);
			if (ps == NULL)
				continue;
			bcopy(&ps->ps_ev, &dev, sizeof(dev));
			pmc_soft_ev_release(ps);

			error = copyout(&dev,
			    &gei->pm_events[nevent],
			    sizeof(struct pmc_dyn_event_descr));
			if (error != 0)
				break;
			nevent++;
		}
		if (error != 0)
			break;

		error = copyout(&nevent, &gei->pm_nevent,
		    sizeof(nevent));
	}
	break;

	/*
	 * Get module statistics
	 */

	case PMC_OP_GETDRIVERSTATS:
	{
		struct pmc_op_getdriverstats gms;
#define CFETCH(a, b, field) a.field = counter_u64_fetch(b.field)
		CFETCH(gms, pmc_stats, pm_intr_ignored);
		CFETCH(gms, pmc_stats, pm_intr_processed);
		CFETCH(gms, pmc_stats, pm_intr_bufferfull);
		CFETCH(gms, pmc_stats, pm_syscalls);
		CFETCH(gms, pmc_stats, pm_syscall_errors);
		CFETCH(gms, pmc_stats, pm_buffer_requests);
		CFETCH(gms, pmc_stats, pm_buffer_requests_failed);
		CFETCH(gms, pmc_stats, pm_log_sweeps);
#undef CFETCH
		error = copyout(&gms, arg, sizeof(gms));
	}
	break;


	/*
	 * Retrieve module version number
	 */

	case PMC_OP_GETMODULEVERSION:
	{
		uint32_t cv, modv;

		/* retrieve the client's idea of the ABI version */
		if ((error = copyin(arg, &cv, sizeof(uint32_t))) != 0)
			break;
		/* don't service clients newer than our driver */
		modv = PMC_VERSION;
		if ((cv & 0xFFFF0000) > (modv & 0xFFFF0000)) {
			error = EPROGMISMATCH;
			break;
		}
		error = copyout(&modv, arg, sizeof(int));
	}
	break;


	/*
	 * Retrieve the state of all the PMCs on a given
	 * CPU.
	 */

	case PMC_OP_GETPMCINFO:
	{
		int ari;
		struct pmc *pm;
		size_t pmcinfo_size;
		uint32_t cpu, n, npmc;
		struct pmc_owner *po;
		struct pmc_binding pb;
		struct pmc_classdep *pcd;
		struct pmc_info *p, *pmcinfo;
		struct pmc_op_getpmcinfo *gpi;

		PMC_DOWNGRADE_SX();

		gpi = (struct pmc_op_getpmcinfo *) arg;

		if ((error = copyin(&gpi->pm_cpu, &cpu, sizeof(cpu))) != 0)
			break;

		if (cpu >= pmc_cpu_max()) {
			error = EINVAL;
			break;
		}

		if (!pmc_cpu_is_active(cpu)) {
			error = ENXIO;
			break;
		}

		/* switch to CPU 'cpu' */
		pmc_save_cpu_binding(&pb);
		pmc_select_cpu(cpu);

		npmc = md->pmd_npmc;

		pmcinfo_size = npmc * sizeof(struct pmc_info);
		pmcinfo = malloc(pmcinfo_size, M_PMC, M_WAITOK | M_ZERO);

		p = pmcinfo;

		for (n = 0; n < md->pmd_npmc; n++, p++) {

			pcd = pmc_ri_to_classdep(md, n, &ari);

			KASSERT(pcd != NULL,
			    ("[pmc,%d] null pcd ri=%d", __LINE__, n));

			if ((error = pcd->pcd_describe(cpu, ari, p, &pm)) != 0)
				break;

			if (PMC_ROW_DISP_IS_STANDALONE(n))
				p->pm_rowdisp = PMC_DISP_STANDALONE;
			else if (PMC_ROW_DISP_IS_THREAD(n))
				p->pm_rowdisp = PMC_DISP_THREAD;
			else
				p->pm_rowdisp = PMC_DISP_FREE;

			p->pm_ownerpid = -1;

			if (pm == NULL)	/* no PMC associated */
				continue;

			po = pm->pm_owner;

			KASSERT(po->po_owner != NULL,
			    ("[pmc,%d] pmc_owner had a null proc pointer",
				__LINE__));

			p->pm_ownerpid = po->po_owner->p_pid;
			p->pm_mode     = PMC_TO_MODE(pm);
			p->pm_event    = pm->pm_event;
			p->pm_flags    = pm->pm_flags;

			if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)))
				p->pm_reloadcount =
				    pm->pm_sc.pm_reloadcount;
		}

		pmc_restore_cpu_binding(&pb);

		/* now copy out the PMC info collected */
		if (error == 0)
			error = copyout(pmcinfo, &gpi->pm_pmcs, pmcinfo_size);

		free(pmcinfo, M_PMC);
	}
	break;


	/*
	 * Set the administrative state of a PMC.  I.e. whether
	 * the PMC is to be used or not.
	 */

	case PMC_OP_PMCADMIN:
	{
		int cpu, ri;
		enum pmc_state request;
		struct pmc_cpu *pc;
		struct pmc_hw *phw;
		struct pmc_op_pmcadmin pma;
		struct pmc_binding pb;

		sx_assert(&pmc_sx, SX_XLOCKED);

		KASSERT(td == curthread,
		    ("[pmc,%d] td != curthread", __LINE__));

		error = priv_check(td, PRIV_PMC_MANAGE);
		if (error)
			break;

		if ((error = copyin(arg, &pma, sizeof(pma))) != 0)
			break;

		cpu = pma.pm_cpu;

		if (cpu < 0 || cpu >= (int) pmc_cpu_max()) {
			error = EINVAL;
			break;
		}

		if (!pmc_cpu_is_active(cpu)) {
			error = ENXIO;
			break;
		}

		request = pma.pm_state;

		if (request != PMC_STATE_DISABLED &&
		    request != PMC_STATE_FREE) {
			error = EINVAL;
			break;
		}

		ri = pma.pm_pmc; /* pmc id == row index */
		if (ri < 0 || ri >= (int) md->pmd_npmc) {
			error = EINVAL;
			break;
		}

		/*
		 * We can't disable a PMC with a row-index allocated
		 * for process virtual PMCs.
		 */

		if (PMC_ROW_DISP_IS_THREAD(ri) &&
		    request == PMC_STATE_DISABLED) {
			error = EBUSY;
			break;
		}

		/*
		 * otherwise, this PMC on this CPU is either free or
		 * in system-wide mode.
		 */

		pmc_save_cpu_binding(&pb);
		pmc_select_cpu(cpu);

		pc  = pmc_pcpu[cpu];
		phw = pc->pc_hwpmcs[ri];

		/*
		 * XXX do we need some kind of 'forced' disable?
		 */

		if (phw->phw_pmc == NULL) {
			if (request == PMC_STATE_DISABLED &&
			    (phw->phw_state & PMC_PHW_FLAG_IS_ENABLED)) {
				phw->phw_state &= ~PMC_PHW_FLAG_IS_ENABLED;
				PMC_MARK_ROW_STANDALONE(ri);
			} else if (request == PMC_STATE_FREE &&
			    (phw->phw_state & PMC_PHW_FLAG_IS_ENABLED) == 0) {
				phw->phw_state |=  PMC_PHW_FLAG_IS_ENABLED;
				PMC_UNMARK_ROW_STANDALONE(ri);
			}
			/* other cases are a no-op */
		} else
			error = EBUSY;

		pmc_restore_cpu_binding(&pb);
	}
	break;


	/*
	 * Allocate a PMC.
	 */
	case PMC_OP_PMCALLOCATE:
	{
		struct pmc_op_pmcallocate pa;

		error = copyin(arg, &pa, sizeof(pa));
		if (error != 0)
			break;

		error = pmc_do_op_pmcallocate(td, &pa);
		if (error != 0)
			break;

		error = copyout(&pa, arg, sizeof(pa));
		/*
		 * The caller never learns the ID of an unpublished PMC; do
		 * not leave it (and the row it holds) behind.
		 */
		if (error != 0)
			(void)pmc_do_op_pmcrelease(pa.pm_pmcid);
	}
	break;

	/*
	 * Attach a PMC to a process.
	 */
	case PMC_OP_PMCATTACH:
	{
		struct pmc_op_pmcattach a;

		error = copyin(arg, &a, sizeof(a));
		if (error != 0)
			break;

		error = pmc_do_op_pmcattach(td, a);
	}
	break;

	/*
	 * Detach an attached PMC from a process.
	 */
	case PMC_OP_PMCDETACH:
	{
		struct pmc_op_pmcattach a;

		error = copyin(arg, &a, sizeof(a));
		if (error != 0)
			break;

		error = pmc_do_op_pmcdetach(td, a);
	}
	break;


	/*
	 * Retrieve the MSR number associated with the counter
	 * 'pmc_id'.  This allows processes to directly use RDPMC
	 * instructions to read their PMCs, without the overhead of a
	 * system call.
	 */

	case PMC_OP_PMCGETMSR:
	{
		int adjri, ri;
		struct pmc *pm;
		struct pmc_target *pt;
		struct pmc_op_getmsr gm;
		struct pmc_classdep *pcd;

		PMC_DOWNGRADE_SX();

		if ((error = copyin(arg, &gm, sizeof(gm))) != 0)
			break;

		if ((error = pmc_find_pmc(gm.pm_pmcid, &pm)) != 0)
			break;

		if (pm->pm_pmu != NULL) {
			error = EOPNOTSUPP;
			break;
		}

		/*
		 * The allocated PMC has to be a process virtual PMC,
		 * i.e., of type MODE_T[CS].  Global PMCs can only be
		 * read using the PMCREAD operation since they may be
		 * allocated on a different CPU than the one we could
		 * be running on at the time of the RDPMC instruction.
		 *
		 * The GETMSR operation is not allowed for PMCs that
		 * are inherited across processes.
		 */

		if (!PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)) ||
		    (pm->pm_flags & PMC_F_DESCENDANTS)) {
			error = EINVAL;
			break;
		}

		/*
		 * It only makes sense to use a RDPMC (or its
		 * equivalent instruction on non-x86 architectures) on
		 * a process that has allocated and attached a PMC to
		 * itself.  Conversely the PMC is only allowed to have
		 * one process attached to it -- its owner.
		 */

		if ((pt = LIST_FIRST(&pm->pm_targets)) == NULL ||
		    LIST_NEXT(pt, pt_next) != NULL ||
		    pt->pt_process->pp_proc != pm->pm_owner->po_owner) {
			error = EINVAL;
			break;
		}

		ri = PMC_TO_ROWINDEX(pm);
		pcd = pmc_ri_to_classdep(md, ri, &adjri);

		/* PMC class has no 'GETMSR' support */
		if (pcd->pcd_get_msr == NULL) {
			error = ENOSYS;
			break;
		}

		if ((error = (*pcd->pcd_get_msr)(adjri, &gm.pm_msr)) != 0)
			break;

		if ((error = copyout(&gm, arg, sizeof(gm))) < 0)
			break;

		/*
		 * Mark our process as using MSRs.  Update machine
		 * state using a forced context switch.
		 */

		pt->pt_process->pp_flags |= PMC_PP_ENABLE_MSR_ACCESS;
		pmc_force_context_switch();

	}
	break;

	/*
	 * Release an allocated PMC.
	 */
	case PMC_OP_PMCRELEASE:
	{
		struct pmc_op_simple sp;

		error = copyin(arg, &sp, sizeof(sp));
		if (error != 0)
			break;

		error = pmc_do_op_pmcrelease(sp.pm_pmcid);
	}
	break;

	/*
	 * Read and/or write a PMC.
	 */
	case PMC_OP_PMCRW:
	{
		struct pmc_op_pmcrw prw;
		struct pmc_op_pmcrw *pprw;
		pmc_value_t oldvalue;

		PMC_DOWNGRADE_SX();

		error = copyin(arg, &prw, sizeof(prw));
		if (error != 0)
			break;

		error = pmc_do_op_pmcrw(&prw, &oldvalue);
		if (error != 0)
			break;

		/* Return old value if requested. */
		if ((prw.pm_flags & PMC_F_OLDVALUE) != 0) {
			pprw = arg;
			error = copyout(&oldvalue, &pprw->pm_value,
			    sizeof(prw.pm_value));
		}
	}
	break;


	/*
	 * Set the sampling rate for a sampling mode PMC and the
	 * initial count for a counting mode PMC.
	 */

	case PMC_OP_PMCSETCOUNT:
	{
		pmu_group_t *pg;
		struct pmc *pm;
		struct pmc_op_pmcsetcount sc;

		if ((error = copyin(arg, &sc, sizeof(sc))) != 0)
			break;

		if ((error = pmc_find_pmc(sc.pm_pmcid, &pm)) != 0)
			break;

		pg = pmu_group_from_pmc(pm);
		if (pg != NULL && pg->pg_committed) {
			error = EBUSY;
			break;
		}

		PMC_DOWNGRADE_SX();

		if (pm->pm_state == PMC_STATE_RUNNING) {
			error = EBUSY;
			break;
		}

		if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
			/*
			 * Don't permit requested sample rate to be
			 * less than pmc_mincount.
			 */
			if (sc.pm_count < MAX(1, pmc_mincount))
				log(LOG_WARNING, "pmcsetcount: passed sample "
				    "rate %ju - setting to %u\n",
				    (uintmax_t)sc.pm_count,
				    MAX(1, pmc_mincount));
			pm->pm_sc.pm_reloadcount = MAX(MAX(1, pmc_mincount),
			    sc.pm_count);
		} else
			pm->pm_sc.pm_initial = sc.pm_count;
	}
	break;


	/*
	 * Start a PMC.
	 */

	case PMC_OP_PMCSTART:
	{
		pmu_group_t *pg;
		pmc_id_t pmcid;
		struct pmc *pm;
		struct pmc_op_simple sp;

		sx_assert(&pmc_sx, SX_XLOCKED);

		if ((error = copyin(arg, &sp, sizeof(sp))) != 0)
			break;

		pmcid = sp.pm_pmcid;

		if ((error = pmc_find_pmc(pmcid, &pm)) != 0)
			break;

		/* Compare against the user handle pm_handle. */
		KASSERT(pmcid == pm->pm_handle,
		    ("[pmc,%d] pmcid %x != handle %x", __LINE__,
			pm->pm_handle, pmcid));

		if ((error = pmc_group_leader_gate(pm)) != 0)
			break;

		/* Reject a start for an uncommitted group member. */
		pg = pmu_group_from_pmc(pm);
		if (pg != NULL && !pg->pg_committed) {
			error = EXTERROR(EINVAL,
			    "cannot start a member of an uncommitted group");
			break;
		}

		if (pg != NULL && pg->pg_committed) {
			/*
			 * A committed group's running state does not
			 * depend on row ownership.
			 */
			if (pg->pg_running)
				break;
		} else {
		if (pm->pm_state == PMC_STATE_RUNNING) /* already running */
				break;
			if (pm->pm_state != PMC_STATE_STOPPED &&
		    pm->pm_state != PMC_STATE_ALLOCATED) {
				error = EINVAL;
				break;
			}
		}

		error = pmc_start(pm);
	}
	break;


	/*
	 * Stop a PMC.
	 */

	case PMC_OP_PMCSTOP:
	{
		pmu_group_t *pg;
		pmc_id_t pmcid;
		struct pmc *pm;
		struct pmc_op_simple sp;

		if ((error = copyin(arg, &sp, sizeof(sp))) != 0)
			break;

		pmcid = sp.pm_pmcid;

		/*
		 * Mark the PMC as inactive and invoke the MD stop
		 * routines if needed.
		 */

		if ((error = pmc_find_pmc(pmcid, &pm)) != 0)
			break;

		/* Check the user handle. */
		KASSERT(pmcid == pm->pm_handle,
		    ("[pmc,%d] pmcid %x != handle %x", __LINE__,
			pm->pm_handle, pmcid));

		if ((error = pmc_group_leader_gate(pm)) != 0)
			break;

		/* An SS stop changes pmc_ss_owners: keep the xlock. */
		pg = pmu_group_from_pmc(pm);
		if ((pg == NULL || !pg->pg_committed) &&
		    PMC_TO_MODE(pm) != PMC_MODE_SS)
			PMC_DOWNGRADE_SX();

		if (pg != NULL && pg->pg_committed) {
			/*
			 * Eviction can stop every member. The group can
			 * stay logically running.
			 */
			if (!pg->pg_running)
				break;
		} else {
		if (pm->pm_state == PMC_STATE_STOPPED) /* already stopped */
				break;
			if (pm->pm_state != PMC_STATE_RUNNING) {
				error = EINVAL;
				break;
			}
		}

		error = pmc_stop(pm);
	}
	break;


	/*
	 * Write a user supplied value to the log file.
	 */

	case PMC_OP_WRITELOG:
	{
		struct pmc_op_writelog wl;
		struct pmc_owner *po;

		PMC_DOWNGRADE_SX();

		if ((error = copyin(arg, &wl, sizeof(wl))) != 0)
			break;

		if ((po = pmc_find_owner_descriptor(td->td_proc)) == NULL) {
			error = EINVAL;
			break;
		}

		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) == 0) {
			error = EINVAL;
			break;
		}

		error = pmclog_process_userlog(po, &wl);
	}
	break;

	/*
	 * Get the PMC capabilities
	 */

	case PMC_OP_PMCGROUPCREATE:
	{
		struct pmc_op_pmcgroupcreate gc;
		struct pmc_owner *po;
		pmu_group_t *pg;

		sx_assert(&pmc_sx, SX_XLOCKED);
		if ((error = copyin(arg, &gc, sizeof(gc))) != 0)
			break;
		po = pmc_find_owner_descriptor(td->td_proc);
		if (po == NULL)
			if ((po = pmc_allocate_owner_descriptor(td->td_proc)) == NULL) {
				error = ENOMEM;
				break;
			}
		error = pmu_group_create(po, &gc.pm_groupid);
		if (error != 0)
			break;
		PMCDBG2(PMC, ALL, 1, "groupcreate: pid=%d gid=%u",
		    td->td_proc->p_pid, gc.pm_groupid);
		error = copyout(&gc, arg, sizeof(gc));
	if (error != 0) {
			pg = pmu_group_lookup(po, gc.pm_groupid);
			KASSERT(pg != NULL,
			    ("[pmc,%d] created group missing", __LINE__));
			pmu_group_release(pg);
	pmc_maybe_remove_owner(po);
		}
	}
	break;

	case PMC_OP_PMCGROUPADD:
	{
		struct pmc_op_pmcgroupadd ga;
		struct pmc *pm;
		struct pmc_owner *po;
		pmu_group_t *pg;

		sx_assert(&pmc_sx, SX_XLOCKED);
		if ((error = copyin(arg, &ga, sizeof(ga))) != 0)
			break;
		if ((ga.pm_flags & ~PMC_GROUP_F_LEADER) != 0) {
			error = EINVAL;
			break;
		}
		po = pmc_find_owner_descriptor(td->td_proc);
		if (po == NULL) {
			error = EINVAL;
			break;
		}
		pg = pmu_group_lookup(po, ga.pm_groupid);
		if (pg == NULL) {
			error = EINVAL;
			break;
		}
		if ((error = pmc_find_pmc(ga.pm_pmcid, &pm)) != 0)
			break;
		if (pm->pm_owner != po) {
			error = EINVAL;
			break;
		}
		error = pmu_group_add(pg, pm,
		    (ga.pm_flags & PMC_GROUP_F_LEADER) != 0);
		PMCDBG4(PMC, ALL, 2,
		    "groupadd: gid=%u pmcid=0x%jx leader=%d err=%d",
		    ga.pm_groupid, (uintmax_t)ga.pm_pmcid,
		    (int)((ga.pm_flags & PMC_GROUP_F_LEADER) != 0), error);
	}
	break;

	case PMC_OP_PMCGROUPCOMMIT:
	{
		struct pmc_op_pmcgroupcommit gcom;
		struct pmc_owner *po;
		pmu_group_t *pg;

		sx_assert(&pmc_sx, SX_XLOCKED);
		if ((error = copyin(arg, &gcom, sizeof(gcom))) != 0)
			break;
		po = pmc_find_owner_descriptor(td->td_proc);
		if (po == NULL) {
			error = EINVAL;
			break;
		}
		pg = pmu_group_lookup(po, gcom.pm_groupid);
		if (pg == NULL) {
			error = EINVAL;
			break;
		}
		error = pmu_group_commit(pg);
		PMCDBG2(PMC, OPS, 1, "groupcommit: gid=%u err=%d",
		    gcom.pm_groupid, error);
	}
	break;

	case PMC_OP_PMCGROUPREAD:
	{
		struct pmc_op_pmcgroupread gr, *snapshot;
		struct pmc_owner *po;
		struct pmc *pm;
		pmu_event_t *pe;
		pmu_group_t *pg;
		size_t snapshot_size;
		uint32_t capacity;

		sx_assert(&pmc_sx, SX_XLOCKED);
		if ((error = copyin(arg, &gr, sizeof(gr))) != 0)
			break;
		capacity = gr.pm_nmembers;
		if (capacity > PMC_GROUP_MAX_MEMBERS) {
			error = EINVAL;
			break;
		}
		po = pmc_find_owner_descriptor(td->td_proc);
		if (po == NULL || pmc_find_pmc(gr.pm_leader, &pm) != 0 ||
		    pm->pm_owner != po) {
			error = EINVAL;
			break;
		}
		pe = pmu_event_from_pmc(pm);
		if (pe == NULL || pe->pe_group == NULL ||
		    !pe->pe_group->pg_committed ||
		    pe->pe_group->pg_leader != pe) {
			error = EXTERROR(EINVAL,
			    "PMC %#jx is not a committed group leader",
			    (uintmax_t)gr.pm_leader);
			break;
		}
		pg = pe->pe_group;
		if (pg->pg_releasing) {
			error = EBUSY;
			break;
		}
		KASSERT(pg->pg_nevents <= PMC_GROUP_MAX_MEMBERS,
		    ("[pmc,%d] group %u has %u members", __LINE__, pg->pg_id,
		    pg->pg_nevents));
		bzero(&gr, sizeof(gr));
		gr.pm_leader = pm->pm_handle;
		gr.pm_nmembers = pg->pg_nevents;
		if (capacity == 0 || capacity < pg->pg_nevents) {
			/* Report group times for a size query. */
			if (capacity == 0) {
				struct pmu_group_time_snapshot times;

				mtx_pool_lock_spin(pmc_mtxpool, pg);
				pmu_group_time_snapshot_locked(pg, &times,
				    cpu_ticks());
				mtx_pool_unlock_spin(pmc_mtxpool, pg);
				gr.pm_gflags = times.pgts_system ?
				    PMC_GROUP_F_TIME_WALL_NS :
				    PMC_GROUP_F_TIME_THREAD_NS;
				gr.pm_enabled = times.pgts_enabled;
				gr.pm_running = times.pgts_running;
				gr.pm_enabled_wall = times.pgts_enabled_wall;
				gr.pm_wall = times.pgts_wall;
			}
			error = copyout(&gr, arg, sizeof(gr));
			if (error == 0 && capacity != 0)
				error = E2BIG;
			break;
		}

		snapshot_size = sizeof(*snapshot) + pg->pg_nevents *
		    sizeof(snapshot->pm_members[0]);
		snapshot = malloc(snapshot_size, M_PMC, M_WAITOK | M_ZERO);
		snapshot->pm_leader = pm->pm_handle;
		snapshot->pm_nmembers = pg->pg_nevents;
		error = pmc_group_snapshot_counts(pg, snapshot);
		if (error != 0) {
			free(snapshot, M_PMC);
			break;
		}

		PMC_DOWNGRADE_SX();
		error = copyout(snapshot, arg, snapshot_size);
		free(snapshot, M_PMC);
	}
	break;

	case PMC_OP_GETCAPS:
	{
		struct pmc_op_caps c;
		struct pmc *pm;
		struct pmc_classdep *pcd;
		pmc_sched_constraint_t cons;
		pmu_event_t *pe;
		pmc_id_t pmcid;
		uint32_t rowcaps;
	u_int n;
		int adjri, ri;
		bool found;

		PMC_DOWNGRADE_SX();

		if ((error = copyin(arg, &c, sizeof(c))) != 0)
			break;

		pmcid = c.pm_pmcid;

		if ((error = pmc_find_pmc(pmcid, &pm)) != 0)
			break;

		/* Check the user handle. */
		KASSERT(pmcid == pm->pm_handle,
		    ("[pmc,%d] pmcid %x != handle %x", __LINE__,
			pm->pm_handle, pmcid));

		if (pm->pm_pmu != NULL) {
			pe = pmu_event_from_pmc(pm);
			pcd = pmc_class_to_classdep(pm->pm_class);
			if (pe == NULL || pcd == NULL) {
				error = EINVAL;
				break;
			}
		if (pcd->pcd_get_caps == NULL) {
			c.pm_caps = pcd->pcd_caps;
			} else {
				error = pmu_event_get_constraint(pe, &cons);
				if (error != 0)
					break;
				/* Intersect capabilities across every allowed row. */
				found = false;
				BIT_FOREACH_ISSET(PMC_ROWSET_SIZE, n,
				    &cons.pc_allowed_rows) {
					if (n >= (u_int)pcd->pcd_num)
						continue;
					if (pcd->pcd_can_assign_pmc != NULL &&
					    pcd->pcd_can_assign_pmc(n,
					    PMC_CPU_ANY, pm, &pe->pe_alloc) != 0)
						continue;
					error = pcd->pcd_get_caps(n, &rowcaps);
					if (error != 0)
						break;
					if (found)
						c.pm_caps &= rowcaps;
					else
						c.pm_caps = rowcaps;
					found = true;
				}
				if (error != 0)
					break;
				if (!found) {
					error = EINVAL;
					break;
				}
			}
		} else {
			ri = PMC_TO_ROWINDEX(pm);
			pcd = pmc_ri_to_classdep(md, ri, &adjri);
			if (pcd->pcd_get_caps == NULL)
			c.pm_caps = pcd->pcd_caps;
			else {
				error = pcd->pcd_get_caps(adjri, &c.pm_caps);
				if (error != 0)
					break;
			}
		}

		if ((error = copyout(&c, arg, sizeof(c))) < 0)
			break;
	}
	break;

	default:
		error = EINVAL;
		break;
	}

	if (is_sx_downgraded)
		sx_sunlock(&pmc_sx);
	else
		sx_xunlock(&pmc_sx);
done_syscall:
	if (error)
		counter_u64_add(pmc_stats.pm_syscall_errors, 1);

	return (error);
}

/*
 * Helper functions
 */

/*
 * Mark the thread as needing callchain capture and post an AST.  The
 * actual callchain capture will be done in a context where it is safe
 * to take page faults.
 */
static void
pmc_post_callchain_callback(void)
{
	struct thread *td;

	td = curthread;

	/*
	 * If there is multiple PMCs for the same interrupt ignore new post
	 */
	if ((td->td_pflags & TDP_CALLCHAIN) != 0)
		return;

	/*
	 * Mark this thread as needing callchain capture.
	 * `td->td_pflags' will be safe to touch because this thread
	 * was in user space when it was interrupted.
	 */
	td->td_pflags |= TDP_CALLCHAIN;

	/*
	 * Don't let this thread migrate between CPUs until callchain
	 * capture completes.
	 */
	sched_pin();

	return;
}

static void
pmc_multipart_add(struct pmc_sample *ps, int type, int length)
{
	int i;
	uint8_t *hdr;

	MPASS(ps->ps_pc != NULL);
	MPASS(ps->ps_nsamples_actual != 0);

	hdr = (uint8_t *)ps->ps_pc;

	for (i = 0; i < PMC_MULTIPART_HEADER_ENTRIES; i++) {
		if (hdr[2 * i] == PMC_CC_MULTIPART_NONE) {
			hdr[2 * i] = type;
			hdr[2 * i + 1] = length;
			ps->ps_nsamples_actual += length;
			return;
		}
	}

	KASSERT(false, ("Too many parts in the multipart header!"));
}

static void
pmc_multipart_copydata(struct pmc_sample *ps, struct pmc_multipart *mp)
{
	int i, scale;
	uint64_t *ps_pc;

	MPASS(ps->ps_pc != NULL);
	MPASS(ps->ps_nsamples_actual != 0);

	ps_pc = (uint64_t *)ps->ps_pc;

	for (i = 0; i < mp->pl_length; i++)
		ps_pc[i + 1] = mp->pl_mpdata[i];

	scale = sizeof(uint64_t) / sizeof(uintptr_t);
	pmc_multipart_add(ps, mp->pl_type, scale * mp->pl_length);
}

/*
 * Find a free slot in the per-cpu array of samples and capture the
 * current callchain there.  If a sample was successfully added, a bit
 * is set in mask 'pmc_cpumask' denoting that the DO_SAMPLES hook
 * needs to be invoked from the clock handler.
 *
 * This function is meant to be called from an NMI handler.  It cannot
 * use any of the locking primitives supplied by the OS.
 */
static int
pmc_add_sample(ring_type_t ring, struct pmc *pm, struct trapframe *tf,
    struct pmc_multipart *mp)
{
	struct pmc_sample *ps;
	struct pmc_samplebuffer *psb;
	struct thread *td;
	int error, cpu, callchaindepth;
	bool inuserspace;

	error = 0;

	/*
	 * Allocate space for a sample buffer.
	 */
	cpu = curcpu;
	/*
	 * The test group accepts one sample. After that, force the next
	 * interrupt down the buffer-full or stalled path. This holds
	 * the queue at one entry while this group's worker is paused.
	 */
	if (pmc_test_sample_worker_paused(pm)) {
		pm->pm_pcpu_state[cpu].pps_stalled = 1;
		callchaindepth = 1;
		error = ENOMEM;
		goto done;
	}
	psb = pmc_pcpu[cpu]->pc_sb[ring];
	inuserspace = TRAPF_USERMODE(tf);
	ps = PMC_PROD_SAMPLE(psb);
	if (psb->ps_considx != psb->ps_prodidx &&
		ps->ps_nsamples) {	/* in use, reader hasn't caught up */
		pm->pm_pcpu_state[cpu].pps_stalled = 1;
		counter_u64_add(pmc_stats.pm_intr_bufferfull, 1);
		PMCDBG6(SAM,INT,1,"(spc) cpu=%d pm=%p tf=%p um=%d wr=%d rd=%d",
		    cpu, pm, tf, inuserspace,
		    (int)(psb->ps_prodidx & pmc_sample_mask),
		    (int)(psb->ps_considx & pmc_sample_mask));
		callchaindepth = 1;
		error = ENOMEM;
		goto done;
	}

	/* Fill in entry. */
	PMCDBG6(SAM,INT,1,"cpu=%d pm=%p tf=%p um=%d wr=%d rd=%d", cpu, pm, tf,
	    inuserspace, (int)(psb->ps_prodidx & pmc_sample_mask),
	    (int)(psb->ps_considx & pmc_sample_mask));

	td = curthread;
	ps->ps_pmc = pm;
	ps->ps_td = td;
	ps->ps_pid = td->td_proc->p_pid;
	ps->ps_tid = td->td_tid;
	ps->ps_tsc = pmc_rdtsc();
	ps->ps_ticks = ticks;
	ps->ps_cpu = cpu;
	ps->ps_flags = inuserspace ? PMC_CC_F_USERSPACE : 0;
	ps->ps_nsamples_actual = 0;

	callchaindepth = (pm->pm_flags & PMC_F_CALLCHAIN) ?
	    pmc_callchaindepth : 1;

	MPASS(ps->ps_pc != NULL);

	if (mp != NULL) {
		/* Set multipart flag, clear header and copy data */
		ps->ps_flags |= PMC_CC_F_MULTIPART;
		ps->ps_pc[0] = 0;
		ps->ps_nsamples_actual = 1;
		pmc_multipart_copydata(ps, mp);
	}

	if (callchaindepth == 1) {
		ps->ps_pc[ps->ps_nsamples_actual] = PMC_TRAPFRAME_TO_PC(tf);
	} else {
		/*
		 * Kernel stack traversals can be done immediately, while we
		 * defer to an AST for user space traversals.
		 */
		if (!inuserspace) {
			callchaindepth = pmc_save_kernel_callchain(
			    ps->ps_pc + ps->ps_nsamples_actual,
			    callchaindepth - ps->ps_nsamples_actual, tf);
			callchaindepth += ps->ps_nsamples_actual;
		} else {
			pmc_post_callchain_callback();
			callchaindepth = PMC_USER_CALLCHAIN_PENDING;
		}
	}

	ps->ps_nsamples = callchaindepth; /* mark entry as in-use */
	if (ring == PMC_UR) {
		ps->ps_nsamples_actual = ps->ps_nsamples;
		ps->ps_nsamples = PMC_USER_CALLCHAIN_PENDING;
	}

	KASSERT(counter_u64_fetch(pm->pm_runcount) >= 0,
	    ("[pmc,%d] pm=%p runcount %ju", __LINE__, pm,
	    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

	pmc_runcount_add(pm, 1);	/* Hold on to the PMC */
	/* Increment the write pointer. */
	psb->ps_prodidx++;
	if (pm->pm_pmu != NULL) {
		counter_u64_add(pm->pm_pmu->pe_samples, 1);
		pmc_test_sample_accepted(pm, ps->ps_pid, ps->ps_tid);
	}
done:
	/* mark CPU as needing processing */
	if (callchaindepth != PMC_USER_CALLCHAIN_PENDING)
		DPCPU_SET(pmc_sampled, 1);

	return (error);
}

/*
 * Interrupt processing.
 *
 * This function may be called from an NMI handler. It cannot use any of the
 * locking primitives supplied by the OS.
 */
int
pmc_process_interrupt_mp(int ring, struct pmc *pm, struct trapframe *tf,
    struct pmc_multipart *mp)
{
	struct thread *td;

	td = curthread;
	if ((pm->pm_flags & PMC_F_USERCALLCHAIN) &&
	    (td->td_proc->p_flag & P_KPROC) == 0 && !TRAPF_USERMODE(tf)) {
		atomic_add_int(&td->td_pmcpend, 1);
		return (pmc_add_sample(PMC_UR, pm, tf, mp));
	}
	return (pmc_add_sample(ring, pm, tf, mp));
}

int
pmc_process_interrupt(int ring, struct pmc *pm, struct trapframe *tf)
{
	return (pmc_process_interrupt_mp(ring, pm, tf, NULL));
}

/*
 * Capture a user call chain. This function will be called from ast()
 * before control returns to userland and before the process gets
 * rescheduled.
 */
static void
pmc_capture_user_callchain(int cpu, int ring, struct trapframe *tf)
{
	struct pmc *pm;
	struct pmc_sample *ps;
	struct pmc_samplebuffer *psb;
	struct thread *td;
	uint64_t considx, prodidx;
	int nsamples, nrecords, pass, iter;
	int start_ticks __diagused;

	psb = pmc_pcpu[cpu]->pc_sb[ring];
	td = curthread;
	nrecords = INT_MAX;
	pass = 0;
	start_ticks = ticks;

	KASSERT(ring == PMC_UR || (td->td_pflags & TDP_CALLCHAIN) != 0,
	    ("[pmc,%d] Retrieving callchain for thread that doesn't want it",
	    __LINE__));
restart:
	if (ring == PMC_UR)
		nrecords = atomic_readandclear_32(&td->td_pmcpend);

	for (iter = 0, considx = psb->ps_considx, prodidx = psb->ps_prodidx;
	    considx < prodidx && iter < pmc_nsamples; considx++, iter++) {
		ps = PMC_CONS_SAMPLE_OFF(psb, considx);

		/*
		 * Iterate through all deferred callchain requests. Walk from
		 * the current read pointer to the current write pointer.
		 */
#ifdef INVARIANTS
		if (ps->ps_nsamples == PMC_SAMPLE_FREE) {
			continue;
		}
#endif
		if (ps->ps_td != td ||
		    ps->ps_nsamples != PMC_USER_CALLCHAIN_PENDING ||
		    ps->ps_pmc->pm_state != PMC_STATE_RUNNING)
			continue;

		KASSERT(ps->ps_cpu == cpu,
		    ("[pmc,%d] cpu mismatch ps_cpu=%d pcpu=%d", __LINE__,
		    ps->ps_cpu, PCPU_GET(cpuid)));

		pm = ps->ps_pmc;
		KASSERT(pm->pm_flags & PMC_F_CALLCHAIN,
		    ("[pmc,%d] Retrieving callchain for PMC that doesn't "
		    "want it", __LINE__));

		if (ring == PMC_UR) {
			counter_u64_add(pmc_stats.pm_merges, 1);
		}
		nsamples = ps->ps_nsamples_actual;

		/*
		 * Retrieve the callchain and mark the sample buffer
		 * as 'processable' by the timer tick sweep code.
		 */
		if (__predict_true(nsamples < pmc_callchaindepth - 1))
			nsamples += pmc_save_user_callchain(ps->ps_pc + nsamples,
			    pmc_callchaindepth - nsamples - 1, tf);

		/*
		 * We have to prevent hardclock from potentially overwriting
		 * this sample between when we read the value and when we set
		 * it.
		 */
		spinlock_enter();

		/*
		 * Verify that the sample hasn't been dropped in the meantime.
		 */
		if (ps->ps_nsamples == PMC_USER_CALLCHAIN_PENDING) {
			KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
			    ("[pmc,%d] runcount %ju", __LINE__,
			    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

			ps->ps_nsamples = nsamples;
			/*
			 * If we couldn't get a sample, simply drop the
			 * reference.
			 */
			if (nsamples == 0) {
				pmc_test_sample_dropped(pm);
				pmc_runcount_add(pm, -1);
			}
		}
		spinlock_exit();
		if (nrecords-- == 1)
			break;
	}
	if (__predict_false(ring == PMC_UR && td->td_pmcpend)) {
		if (pass == 0) {
			pass = 1;
			goto restart;
		}
		/* only collect samples for this part once */
		td->td_pmcpend = 0;
	}

#ifdef INVARIANTS
	if ((ticks - start_ticks) > hz)
		log(LOG_ERR, "%s took %d ticks\n", __func__, (ticks - start_ticks));
#endif
	/* mark CPU as needing processing */
	DPCPU_SET(pmc_sampled, 1);
}

/*
 * Process saved PC samples.
 */
static void
pmc_process_samples(int cpu, ring_type_t ring)
{
	struct pmc *pm;
	struct thread *td;
	struct pmc_owner *po;
	struct pmc_sample *ps;
	struct pmc_classdep *pcd;
	struct pmc_samplebuffer *psb;
	uint64_t delta __diagused;
	int adjri, n;
	bool emitted __pmcdbg_used;

	KASSERT(PCPU_GET(cpuid) == cpu,
	    ("[pmc,%d] not on the correct CPU pcpu=%d cpu=%d", __LINE__,
		PCPU_GET(cpuid), cpu));

	psb = pmc_pcpu[cpu]->pc_sb[ring];
	delta = psb->ps_prodidx - psb->ps_considx;
	MPASS(delta <= pmc_nsamples);
	MPASS(psb->ps_considx <= psb->ps_prodidx);
	for (n = 0; psb->ps_considx < psb->ps_prodidx; psb->ps_considx++, n++) {
		ps = PMC_CONS_SAMPLE(psb);

		if (__predict_false(ps->ps_nsamples == PMC_SAMPLE_FREE))
			continue;

		/* skip non-running samples */
		pm = ps->ps_pmc;
		emitted = false;
		if (pmc_test_sample_worker_paused(pm)) {
			DPCPU_SET(pmc_sampled, 1);
			break;
		}
		if (pm->pm_state != PMC_STATE_RUNNING &&
		    atomic_load_acq_int(&pm->pm_rotation_drain) == 0)
			goto entrydone;

		KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
		    ("[pmc,%d] pm=%p runcount %ju", __LINE__, pm,
		    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));
		KASSERT(PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)),
		    ("[pmc,%d] pmc=%p non-sampling mode=%d", __LINE__,
		    pm, PMC_TO_MODE(pm)));

		po = pm->pm_owner;

		/* Skip a pending callchain for a stopped PMC. */
		if (ps->ps_nsamples == PMC_USER_CALLCHAIN_PENDING &&
	    pm->pm_state != PMC_STATE_RUNNING)
			goto entrydone;

		/* If there is a pending AST, wait for it to complete. */
		if (ps->ps_nsamples == PMC_USER_CALLCHAIN_PENDING) {
			/*
			 * If we've been waiting more than 1 tick to
			 * collect a callchain for this record then
			 * drop it and move on.
			 */
			if (ticks - ps->ps_ticks > 1) {
				/*
				 * Track how often we hit this as it will
				 * preferentially lose user samples
				 * for long running system calls.
				 */
				counter_u64_add(pmc_stats.pm_overwrites, 1);
				goto entrydone;
			}
			/* Need a rescan at a later time. */
			DPCPU_SET(pmc_sampled, 1);
			break;
		}

		PMCDBG6(SAM,OPS,1,"cpu=%d pm=%p n=%d fl=%x wr=%d rd=%d", cpu,
		    pm, ps->ps_nsamples, ps->ps_flags,
		    (int)(psb->ps_prodidx & pmc_sample_mask),
		    (int)(psb->ps_considx & pmc_sample_mask));

		/*
		 * If this is a process-mode PMC that is attached to
		 * its owner, and if the PC is in user mode, update
		 * profiling statistics like timer-based profiling
		 * would have done.
		 *
		 * Otherwise, this is either a sampling-mode PMC that
		 * is attached to a different process than its owner,
		 * or a system-wide sampling PMC. Dispatch a log
		 * entry to the PMC's owner process.
		 */
		if (pm->pm_flags & PMC_F_ATTACHED_TO_OWNER) {
			if (ps->ps_flags & PMC_CC_F_USERSPACE) {
				td = FIRST_THREAD_IN_PROC(po->po_owner);
				addupc_intr(td, ps->ps_pc[0], 1);
				emitted = true;
			}
		} else {
			emitted = pmclog_process_callchain(pm, ps);
		}

entrydone:
		pmc_test_sample_done(pm, emitted);
		ps->ps_nsamples = 0; /* mark entry as free */
		KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
		    ("[pmc,%d] pm=%p runcount %ju", __LINE__, pm,
		    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

		pmc_runcount_add(pm, -1);
	}

	counter_u64_add(pmc_stats.pm_log_sweeps, 1);

	/* Do not re-enable stalled PMCs if we failed to process any samples */
	if (n == 0)
		return;

	/*
	 * Restart any stalled sampling PMCs on this CPU.
	 *
	 * If the NMI handler sets the pm_stalled field of a PMC after
	 * the check below, we'll end up processing the stalled PMC at
	 * the next hardclock tick.
	 */
	for (n = 0; n < md->pmd_npmc; n++) {
		pcd = pmc_ri_to_classdep(md, n, &adjri);
		KASSERT(pcd != NULL,
		    ("[pmc,%d] null pcd ri=%d", __LINE__, n));
		(void)(*pcd->pcd_get_config)(cpu, adjri, &pm);

		if (pm == NULL ||				/* !cfg'ed */
		    pm->pm_state != PMC_STATE_RUNNING ||	/* !active */
		    !PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)) ||	/* !sampling */
		    !pm->pm_pcpu_state[cpu].pps_cpustate ||	/* !desired */
		    !pm->pm_pcpu_state[cpu].pps_stalled)	/* !stalled */
			continue;

		pm->pm_pcpu_state[cpu].pps_stalled = 0;
		(void)(*pcd->pcd_start_pmc)(cpu, adjri, pm);
	}
}

/*
 * Event handlers.
 */

/*
 * Handle a process exit.
 *
 * Remove this process from all hash tables.  If this process
 * owned any PMCs, turn off those PMCs and deallocate them,
 * removing any associations with target processes.
 *
 * This function will be called by the last 'thread' of a
 * process.
 *
 * XXX This eventhandler gets called early in the exit process.
 * Consider using a 'hook' invocation from thread_exit() or equivalent
 * spot.  Another negative is that kse_exit doesn't seem to call
 * exit1() [??].
 */
static void
pmc_process_exit(void *arg __unused, struct proc *p)
{
	struct pmc *pm;
	struct pmc_owner *po;
	struct pmc_process *pp;
	struct pmc_classdep *pcd;
	pmc_value_t newvalue, tmp;
	int ri, adjri, cpu;
	bool is_using_hwpmcs;

	PROC_LOCK(p);
	is_using_hwpmcs = (p->p_flag & P_HWPMC) != 0;
	PROC_UNLOCK(p);
	pmc_test_descendants_exit_observed(p);

	/*
	 * Log a sysexit event to all SS PMC owners.
	 */
	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
			pmclog_process_sysexit(po, p->p_pid);
	}
	PMC_EPOCH_EXIT();

	PMC_GET_SX_XLOCK();
	PMCDBG3(PRC,EXT,1,"process-exit proc=%p (%d, %s)", p, p->p_pid,
	    p->p_comm);

	/*
	 * The system read is_using_hwpmcs without a lock, before
	 * pmc_sx. So a paused attach transaction can publish P_HWPMC
	 * after that snapshot. Do not trust is_using_hwpmcs. Trust the
	 * process descriptor instead. If the descriptor exists, run
	 * full cleanup. Skipping this cleanup would strand the edge.
	 */
	if (!is_using_hwpmcs &&
	    pmc_find_process_descriptor(p, PMC_FLAG_NONE) == NULL)
		goto out;

	/*
	 * Since this code is invoked by the last thread in an exiting process,
	 * we would have context switched IN at some prior point. However, with
	 * PREEMPTION, kernel mode context switches may happen any time, so we
	 * want to disable a context switch OUT till we get any PMCs targeting
	 * this process off the hardware.
	 *
	 * We also need to atomically remove this process' entry from our
	 * target process hash table, using PMC_FLAG_REMOVE.
	 */
	PMCDBG3(PRC,EXT,1, "process-exit proc=%p (%d, %s)", p, p->p_pid,
	    p->p_comm);

	critical_enter(); /* no preemption */

	cpu = curthread->td_oncpu;

	pp = pmc_find_process_descriptor(p, PMC_FLAG_REMOVE);
	if (pp == NULL) {
		critical_exit();
		goto out;
	}

	PMCDBG2(PRC,EXT,2, "process-exit proc=%p pmc-process=%p", p, pp);

	/* Run the context-switch-out steps for process exit. */
	pmu_group_csw_out(curthread, cpu);
	pmc_process_csw_stop_all(cpu);

	/*
	 * The exiting process could be the target of some PMCs which will be
	 * running on currently executing CPU.
	 *
	 * We need to turn these PMCs off like we would do at context switch
	 * OUT time.
	 */
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		/*
		 * Pick up the pmc pointer from hardware state similar to the
		 * CSW_OUT code.
		 */
		pm = NULL;
		pcd = pmc_ri_to_classdep(md, ri, &adjri);

		(void)(*pcd->pcd_get_config)(cpu, adjri, &pm);

		PMCDBG2(PRC,EXT,2, "ri=%d pm=%p", ri, pm);

		if (pm == NULL || !PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)))
			continue;

		PMCDBG4(PRC,EXT,2, "ppmcs[%d]=%p pm=%p state=%d", ri,
		    pp->pp_pmcs[ri].pp_pmc, pm, pm->pm_state);

		KASSERT(PMC_TO_ROWINDEX(pm) == ri,
		    ("[pmc,%d] ri mismatch pmc(%d) ri(%d)", __LINE__,
		    PMC_TO_ROWINDEX(pm), ri));
		KASSERT(pm == pp->pp_pmcs[ri].pp_pmc,
		    ("[pmc,%d] pm %p != pp_pmcs[%d] %p", __LINE__, pm, ri,
		    pp->pp_pmcs[ri].pp_pmc));
		KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
		    ("[pmc,%d] bad runcount ri %d rc %ju", __LINE__, ri,
		    (uintmax_t)counter_u64_fetch(pm->pm_runcount)));

		/*
		 * Change desired state, and then stop if not stalled. This
		 * two-step dance should avoid race conditions where an
		 * interrupt re-enables the PMC after this code has already
		 * checked the pm_stalled flag.
		 */
		if (pm->pm_pcpu_state[cpu].pps_cpustate) {
			pm->pm_pcpu_state[cpu].pps_cpustate = 0;
			if (!pm->pm_pcpu_state[cpu].pps_stalled) {
				(void)pcd->pcd_stop_pmc(cpu, adjri, pm);

				if (PMC_TO_MODE(pm) == PMC_MODE_TC) {
					pcd->pcd_read_pmc(cpu, adjri, pm,
					    &newvalue);
					tmp = pmc_delta(pcd, newvalue,
					    PMC_PCPU_SAVED(cpu, ri));

					mtx_pool_lock_spin(pmc_mtxpool, pm);
					pm->pm_gv.pm_savedvalue += tmp;
					pp->pp_pmcs[ri].pp_pmcval += tmp;
					mtx_pool_unlock_spin(pmc_mtxpool, pm);
				}
			}
		}

		KASSERT(counter_u64_fetch(pm->pm_runcount) > 0,
		    ("[pmc,%d] runcount is %d", __LINE__, ri));

		(void)pcd->pcd_config_pmc(cpu, adjri, NULL);
		pmc_runcount_add(pm, -1);
	}

	/*
	 * Inform the MD layer of this pseudo "context switch out".
	 */
	(void)md->pmd_switch_out(pmc_pcpu[cpu], pp);
	pmu_group_csw_out_complete(curthread, cpu);

	critical_exit(); /* ok to be pre-empted now */

	/*
	 * Unlink this process from the PMCs that are targeting it. This will
	 * send a signal to all PMC owner's whose PMCs are orphaned.
	 *
	 * Log PMC value at exit time if requested.
	 */
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		if ((pm = pp->pp_pmcs[ri].pp_pmc) != NULL) {
			if ((pm->pm_flags & PMC_F_NEEDS_LOGFILE) != 0 &&
			    PMC_IS_COUNTING_MODE(PMC_TO_MODE(pm))) {
				pmclog_process_procexit(pm, pp);
			}
			pmc_unlink_target_process(pm, pp);
		}
	}
	pmc_wait_for_readers();
	pmc_destroy_process_descriptor(pp);

out:
	/*
	 * If the process owned PMCs, free them up and free up memory.
	 */
	if ((po = pmc_find_owner_descriptor(p)) != NULL) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
			pmclog_close(po);
		pmc_remove_owner(po);
		pmc_destroy_owner_descriptor(po);
	}

	sx_xunlock(&pmc_sx);
}

/*
 * Handle a process fork.
 *
 * If the parent process 'p1' is under HWPMC monitoring, then copy
 * over any attached PMCs that have 'do_descendants' semantics.
 */
static void
pmc_process_fork(void *arg __unused, struct proc *p1, struct proc *newproc,
    int flags __unused)
{
	struct pmc *pm;
	struct pmc *missed_leaders[PMC_FORK_MISS_LOG_MAX];
	struct pmc_owner *po;
	struct pmc_process *ppnew, *ppold;
	unsigned int ri;
	u_int ninherited, nmissed;
	bool is_using_hwpmcs, do_descendants;

	ninherited = 0;
	nmissed = 0;

	PROC_LOCK(p1);
	is_using_hwpmcs = (p1->p_flag & P_HWPMC) != 0;
	PROC_UNLOCK(p1);

	/*
	 * If there are system-wide sampling PMCs active, we need to
	 * log all fork events to their owner's logs.
	 */
	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if (po->po_flags & PMC_PO_OWNS_LOGFILE) {
			pmclog_process_procfork(po, p1->p_pid, newproc->p_pid);
			pmclog_process_proccreate(po, newproc, 1);
		}
	}
	PMC_EPOCH_EXIT();

	if (!is_using_hwpmcs)
		return;

	PMC_GET_SX_XLOCK();
	PMCDBG4(PMC,FRK,1, "process-fork proc=%p (%d, %s) -> %p", p1,
	    p1->p_pid, p1->p_comm, newproc);

	/*
	 * If the parent process (curthread->td_proc) is a
	 * target of any PMCs, look for PMCs that are to be
	 * inherited, and link these into the new process
	 * descriptor.
	 */
	ppold = pmc_find_process_descriptor(curthread->td_proc, PMC_FLAG_NONE);
	if (ppold == NULL)
		goto done; /* nothing to do */

	do_descendants = false;
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		if ((pm = ppold->pp_pmcs[ri].pp_pmc) != NULL &&
		    (pm->pm_flags & PMC_F_DESCENDANTS) != 0) {
			do_descendants = true;
			break;
		}
	}
	/*
	 * Now mark the new process as being tracked by this driver.
	 */
	if (!do_descendants && !LIST_EMPTY(&ppold->pp_pmu_groups))
			do_descendants = true;
	if (!do_descendants && !LIST_EMPTY(&ppold->pp_pmu_targets))
			do_descendants = true;
	if (!do_descendants) /* nothing to do */
		goto done;

	/* Allocate a descriptor for the new process. */
	ppnew = pmc_find_process_descriptor(newproc, PMC_FLAG_ALLOCATE);
	if (ppnew == NULL)
		goto done;

	/*
	 * Run through all PMCs that were targeting the old process
	 * and which specified F_DESCENDANTS and attach them to the
	 * new process.
	 *
	 * Log the fork event to all owners of PMCs attached to this
	 * process, if not already logged.
	 */
	for (ri = 0; ri < md->pmd_npmc; ri++) {
		if ((pm = ppold->pp_pmcs[ri].pp_pmc) != NULL &&
		    (pm->pm_flags & PMC_F_DESCENDANTS) != 0 &&
		    pmu_event_from_pmc(pm) == NULL) {
			pmc_link_target_process(pm, ppnew);
			po = pm->pm_owner;
			if (po->po_sscount == 0 &&
			    (po->po_flags & PMC_PO_OWNS_LOGFILE) != 0) {
				pmclog_process_procfork(po, p1->p_pid,
				    newproc->p_pid);
			}
		}
	}

	/*
	 * Grouped members follow the fork as whole groups, so every
	 * sibling is present in the child, or none is.
	 */
	ninherited = pmu_group_inherit(ppold, ppnew, missed_leaders,
	    nitems(missed_leaders), &nmissed);
	if (ninherited > 0)
		pmc_group_log_inherit(ppnew, p1, newproc);
	if (nmissed != 0) {
		counter_u64_add(pmc_stats.pm_group_fork_attach_failures,
		    nmissed);
		pmc_group_log_inherit_miss(missed_leaders,
		    MIN(nmissed, nitems(missed_leaders)), newproc);
	}
	if (ppnew->pp_refcnt == 0 && LIST_EMPTY(&ppnew->pp_pmu_groups) &&
	    LIST_EMPTY(&ppnew->pp_pmu_targets)) {
		pmc_remove_process_descriptor(ppnew);
		pmc_wait_for_readers();
		pmc_destroy_process_descriptor(ppnew);
		goto done;
	}

	/* Publish process tracking only after inheritance succeeds. */
	PROC_LOCK(newproc);
	newproc->p_flag |= P_HWPMC;
	PROC_UNLOCK(newproc);

done:
	sx_xunlock(&pmc_sx);
}

static void
pmc_process_threadcreate(struct thread *td)
{
	struct pmc_owner *po;

	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
			pmclog_process_threadcreate(po, td, 1);
	}
	PMC_EPOCH_EXIT();
}

static void
pmc_process_threadexit(struct thread *td)
{
	struct pmc_owner *po;

	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
			pmclog_process_threadexit(po, td);
	}
	PMC_EPOCH_EXIT();
}

static void
pmc_process_proccreate(struct proc *p)
{
	struct pmc_owner *po;

	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0)
			pmclog_process_proccreate(po, p, 1 /* sync */);
	}
	PMC_EPOCH_EXIT();
}

static void
pmc_process_allproc(struct pmc *pm)
{
	struct pmc_owner *po;
	struct thread *td;
	struct proc *p;

	po = pm->pm_owner;
	if ((po->po_flags & PMC_PO_OWNS_LOGFILE) == 0)
		return;

	sx_slock(&allproc_lock);
	FOREACH_PROC_IN_SYSTEM(p) {
		pmclog_process_proccreate(po, p, 0 /* sync */);
		PROC_LOCK(p);
		FOREACH_THREAD_IN_PROC(p, td)
			pmclog_process_threadcreate(po, td, 0 /* sync */);
		PROC_UNLOCK(p);
	}
	sx_sunlock(&allproc_lock);
	pmclog_flush(po, 0);
}

static void
pmc_kld_load(void *arg __unused, linker_file_t lf)
{
	struct pmc_owner *po;

	/*
	 * Notify owners of system sampling PMCs about KLD operations.
	 */
	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if (po->po_flags & PMC_PO_OWNS_LOGFILE)
			pmclog_process_map_in(po, (pid_t) -1,
			    (uintfptr_t) lf->address, lf->pathname);
	}
	PMC_EPOCH_EXIT();

	/*
	 * TODO: Notify owners of (all) process-sampling PMCs too.
	 */
}

static void
pmc_kld_unload(void *arg __unused, const char *filename __unused,
    caddr_t address, size_t size)
{
	struct pmc_owner *po;

	PMC_EPOCH_ENTER();
	CK_LIST_FOREACH(po, &pmc_ss_owners, po_ssnext) {
		if ((po->po_flags & PMC_PO_OWNS_LOGFILE) != 0) {
			pmclog_process_map_out(po, (pid_t)-1,
			    (uintfptr_t)address, (uintfptr_t)address + size);
		}
	}
	PMC_EPOCH_EXIT();

	/*
	 * TODO: Notify owners of process-sampling PMCs.
	 */
}

/*
 * initialization
 */
static const char *
pmc_name_of_pmcclass(enum pmc_class class)
{

	switch (class) {
#undef	__PMC_CLASS
#define	__PMC_CLASS(S,V,D)						\
	case PMC_CLASS_##S:						\
		return #S;
	__PMC_CLASSES();
	default:
		return ("<unknown>");
	}
}

/*
 * Base class initializer: allocate structure and set default classes.
 */
struct pmc_mdep *
pmc_mdep_alloc(int nclasses)
{
	struct pmc_mdep *md;
	int n;

	/* SOFT + md classes */
	n = 1 + nclasses;
	md = malloc(sizeof(struct pmc_mdep) + n * sizeof(struct pmc_classdep),
	    M_PMC, M_WAITOK | M_ZERO);
	md->pmd_nclass = n;

	/* Default methods */
	md->pmd_switch_in = generic_switch_in;
	md->pmd_switch_out = generic_switch_out;

	/* Add base class. */
	pmc_soft_initialize(md);
	return (md);
}

void
pmc_mdep_free(struct pmc_mdep *md)
{
	pmc_soft_finalize(md);
	free(md, M_PMC);
}

static int
generic_switch_in(struct pmc_cpu *pc __unused, struct pmc_process *pp __unused)
{

	return (0);
}

static int
generic_switch_out(struct pmc_cpu *pc __unused, struct pmc_process *pp __unused)
{

	return (0);
}

static struct pmc_mdep *
pmc_generic_cpu_initialize(void)
{
	struct pmc_mdep *md;

	md = pmc_mdep_alloc(0);

	md->pmd_cputype = PMC_CPU_GENERIC;

	return (md);
}

static void
pmc_generic_cpu_finalize(struct pmc_mdep *md __unused)
{

}

static int
pmc_initialize(void)
{
	struct pcpu *pc;
	struct pmc_binding pb;
	struct pmc_classdep *pcd;
	struct pmc_sample *ps;
	struct pmc_samplebuffer *sb;
	int c, cpu, error, n, ri;
	u_int maxcpu, domain;

	md = NULL;
	error = 0;

	pmc_stats.pm_intr_ignored = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_intr_processed = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_intr_bufferfull = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_syscalls = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_syscall_errors = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_buffer_requests = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_buffer_requests_failed = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_log_sweeps = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_merges = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_overwrites = counter_u64_alloc(M_WAITOK);
	pmc_stats.pm_group_fork_attach_failures = counter_u64_alloc(M_WAITOK);

#ifdef HWPMC_DEBUG
	for (c = 0; c < PMC_TEST_COUNTER_COUNT; c++)
		pmc_test_counters[c] = counter_u64_alloc(M_WAITOK);
	pmc_test_fail_callchain_log.pth_request = PMC_ID_INVALID;
	pmc_test_fail_callchain_log.pth_ack = PMC_ID_INVALID;

	/* Parse debug flags first. */
	if (TUNABLE_STR_FETCH(PMC_SYSCTL_NAME_PREFIX "debugflags",
	    pmc_debugstr, sizeof(pmc_debugstr))) {
		pmc_debugflags_parse(pmc_debugstr, pmc_debugstr +
		    strlen(pmc_debugstr));
	}
#endif

	PMCDBG1(MOD,INI,0, "PMC Initialize (version %x)", PMC_VERSION);

	/* check kernel version */
	if (pmc_kernel_version != PMC_VERSION) {
		if (pmc_kernel_version == 0)
			printf("hwpmc: this kernel has not been compiled with "
			    "'options HWPMC_HOOKS'.\n");
		else
			printf("hwpmc: kernel version (0x%x) does not match "
			    "module version (0x%x).\n", pmc_kernel_version,
			    PMC_VERSION);
		return (EPROGMISMATCH);
	}

	/*
	 * check sysctl parameters
	 */
	if (pmc_hashsize <= 0) {
		printf("hwpmc: tunable \"hashsize\"=%d must be "
		    "greater than zero.\n", pmc_hashsize);
		pmc_hashsize = PMC_HASH_SIZE;
	}

	if (pmc_nsamples <= 0 || pmc_nsamples > 65535) {
		printf("hwpmc: tunable \"nsamples\"=%d out of "
		    "range.\n", pmc_nsamples);
		pmc_nsamples = PMC_NSAMPLES;
	}
	pmc_sample_mask = pmc_nsamples - 1;

	if (pmc_callchaindepth <= 0 ||
	    pmc_callchaindepth > PMC_CALLCHAIN_DEPTH_MAX) {
		printf("hwpmc: tunable \"callchaindepth\"=%d out of "
		    "range - using %d.\n", pmc_callchaindepth,
		    PMC_CALLCHAIN_DEPTH_MAX);
		pmc_callchaindepth = PMC_CALLCHAIN_DEPTH_MAX;
	}

	md = pmc_md_initialize();
	if (md == NULL) {
		/* Default to generic CPU. */
		md = pmc_generic_cpu_initialize();
		if (md == NULL)
			return (ENOSYS);
        }

	/*
	 * Refresh classes base ri. Optional classes may come in different
	 * order.
	 */
	for (ri = c = 0; c < md->pmd_nclass; c++) {
		pcd = &md->pmd_classdep[c];
		pcd->pcd_ri = ri;
		ri += pcd->pcd_num;
	}

	KASSERT(md->pmd_nclass >= 1 && md->pmd_npmc >= 1,
	    ("[pmc,%d] no classes or pmcs", __LINE__));

	/* Compute the map from row-indices to classdep pointers. */
	pmc_rowindex_to_classdep = malloc(sizeof(struct pmc_classdep *) *
	    md->pmd_npmc, M_PMC, M_WAITOK | M_ZERO);

	for (n = 0; n < md->pmd_npmc; n++)
		pmc_rowindex_to_classdep[n] = NULL;

	for (ri = c = 0; c < md->pmd_nclass; c++) {
		pcd = &md->pmd_classdep[c];
		for (n = 0; n < pcd->pcd_num; n++, ri++)
			pmc_rowindex_to_classdep[ri] = pcd;
	}

	KASSERT(ri == md->pmd_npmc,
	    ("[pmc,%d] npmc miscomputed: ri=%d, md->npmc=%d", __LINE__,
	    ri, md->pmd_npmc));

	maxcpu = pmc_cpu_max();

	/* allocate space for the per-cpu array */
	pmc_pcpu = malloc(maxcpu * sizeof(struct pmc_cpu *), M_PMC,
	    M_WAITOK | M_ZERO);

	/* per-cpu 'saved values' for managing process-mode PMCs */
	pmc_pcpu_saved = malloc(sizeof(pmc_value_t) * maxcpu * md->pmd_npmc,
	    M_PMC, M_WAITOK);

	/* Perform CPU-dependent initialization. */
	pmc_save_cpu_binding(&pb);
	error = 0;
	for (cpu = 0; error == 0 && cpu < maxcpu; cpu++) {
		if (!pmc_cpu_is_active(cpu))
			continue;
		pmc_select_cpu(cpu);
		pmc_pcpu[cpu] = malloc(sizeof(struct pmc_cpu) +
		    md->pmd_npmc * sizeof(struct pmc_hw *), M_PMC,
		    M_WAITOK | M_ZERO);
		for (n = 0; error == 0 && n < md->pmd_nclass; n++)
			if (md->pmd_classdep[n].pcd_num > 0)
				error = md->pmd_classdep[n].pcd_pcpu_init(md,
				    cpu);
	}
	pmc_restore_cpu_binding(&pb);

	if (error != 0)
		return (error);

	/* allocate space for the sample array */
	for (cpu = 0; cpu < maxcpu; cpu++) {
		if (!pmc_cpu_is_active(cpu))
			continue;
		pc = pcpu_find(cpu);
		domain = pc->pc_domain;
		sb = malloc_domainset(sizeof(struct pmc_samplebuffer) +
		    pmc_nsamples * sizeof(struct pmc_sample), M_PMC,
		    DOMAINSET_PREF(domain), M_WAITOK | M_ZERO);

		KASSERT(pmc_pcpu[cpu] != NULL,
		    ("[pmc,%d] cpu=%d Null per-cpu data", __LINE__, cpu));

		sb->ps_callchains = malloc_domainset(pmc_callchaindepth *
		    pmc_nsamples * sizeof(uintptr_t), M_PMC,
		    DOMAINSET_PREF(domain), M_WAITOK | M_ZERO);

		for (n = 0, ps = sb->ps_samples; n < pmc_nsamples; n++, ps++)
			ps->ps_pc = sb->ps_callchains +
			    (n * pmc_callchaindepth);

		pmc_pcpu[cpu]->pc_sb[PMC_HR] = sb;

		sb = malloc_domainset(sizeof(struct pmc_samplebuffer) +
		    pmc_nsamples * sizeof(struct pmc_sample), M_PMC,
		    DOMAINSET_PREF(domain), M_WAITOK | M_ZERO);

		sb->ps_callchains = malloc_domainset(pmc_callchaindepth *
		    pmc_nsamples * sizeof(uintptr_t), M_PMC,
		    DOMAINSET_PREF(domain), M_WAITOK | M_ZERO);
		for (n = 0, ps = sb->ps_samples; n < pmc_nsamples; n++, ps++)
			ps->ps_pc = sb->ps_callchains +
			    (n * pmc_callchaindepth);

		pmc_pcpu[cpu]->pc_sb[PMC_SR] = sb;

		sb = malloc_domainset(sizeof(struct pmc_samplebuffer) +
		    pmc_nsamples * sizeof(struct pmc_sample), M_PMC,
		    DOMAINSET_PREF(domain), M_WAITOK | M_ZERO);
		sb->ps_callchains = malloc_domainset(pmc_callchaindepth *
		    pmc_nsamples * sizeof(uintptr_t), M_PMC,
		    DOMAINSET_PREF(domain), M_WAITOK | M_ZERO);
		for (n = 0, ps = sb->ps_samples; n < pmc_nsamples; n++, ps++)
			ps->ps_pc = sb->ps_callchains + n * pmc_callchaindepth;

		pmc_pcpu[cpu]->pc_sb[PMC_UR] = sb;
	}

	/* allocate space for the row disposition array */
	pmc_pmcdisp = malloc(sizeof(enum pmc_mode) * md->pmd_npmc,
	    M_PMC, M_WAITOK | M_ZERO);

	/* mark all PMCs as available */
	for (n = 0; n < md->pmd_npmc; n++)
		PMC_MARK_ROW_FREE(n);

	/* allocate thread hash tables */
	pmc_ownerhash = hashinit(pmc_hashsize, M_PMC,
	    &pmc_ownerhashmask);

	pmc_processhash = hashinit(pmc_hashsize, M_PMC,
	    &pmc_processhashmask);
	mtx_init(&pmc_processhash_mtx, "pmc-process-hash", "pmc-leaf",
	    MTX_SPIN);

	CK_LIST_INIT(&pmc_ss_owners);
	pmc_ss_count = 0;

	/* allocate a pool of spin mutexes */
	pmc_mtxpool = mtx_pool_create("pmc-leaf", pmc_mtxpool_size,
	    MTX_SPIN);
	pmu_group_accounting_initialize();

	PMCDBG4(MOD,INI,1, "pmc_ownerhash=%p, mask=0x%lx "
	    "targethash=%p mask=0x%lx", pmc_ownerhash, pmc_ownerhashmask,
	    pmc_processhash, pmc_processhashmask);

	/* Initialize a spin mutex for the thread free list. */
	mtx_init(&pmc_threadfreelist_mtx, "pmc-threadfreelist", "pmc-leaf",
	    MTX_SPIN);

	/* Initialize the task to prune the thread free list. */
	TASK_INIT(&free_task, 0, pmc_thread_descriptor_pool_free_task, NULL);

	/* register process {exit,fork,exec} handlers */
	pmc_exit_tag = EVENTHANDLER_REGISTER(process_exit,
	    pmc_process_exit, NULL, EVENTHANDLER_PRI_ANY);
	pmc_fork_tag = EVENTHANDLER_REGISTER(process_fork,
	    pmc_process_fork, NULL, EVENTHANDLER_PRI_ANY);

	/* register kld event handlers */
	pmc_kld_load_tag = EVENTHANDLER_REGISTER(kld_load, pmc_kld_load,
	    NULL, EVENTHANDLER_PRI_ANY);
	pmc_kld_unload_tag = EVENTHANDLER_REGISTER(kld_unload, pmc_kld_unload,
	    NULL, EVENTHANDLER_PRI_ANY);

	/* initialize logging */
	pmclog_initialize();

	/* set hook functions */
	pmc_intr = md->pmd_intr;
	wmb();
	pmc_hook = pmc_hook_handler;

	if (error == 0) {
		printf(PMC_MODULE_NAME ":");
		for (n = 0; n < md->pmd_nclass; n++) {
			if (md->pmd_classdep[n].pcd_num == 0)
				continue;
			pcd = &md->pmd_classdep[n];
			printf(" %s/%d/%d/0x%b",
			    pmc_name_of_pmcclass(pcd->pcd_class),
			    pcd->pcd_num,
			    pcd->pcd_width,
			    pcd->pcd_caps,
			    "\20"
			    "\1INT\2USR\3SYS\4EDG\5THR"
			    "\6REA\7WRI\10INV\11QUA\12PRC"
			    "\13TAG\14CSC");
		}
		printf("\n");
	}

	return (error);
}

/* prepare to be unloaded */
static void
pmc_cleanup(void)
{
	struct pmc_binding pb;
	struct pmc *pm;
	struct pmc_owner *po, *tmp;
	struct pmc_ownerhash *ph;
	struct pmc_processhash *prh __pmcdbg_used;
	u_int maxcpu;
	int cpu, c;

	PMCDBG0(MOD,INI,0, "cleanup");

	/* The caller holds pmc_sx from the owner check through unhooking. */
	sx_assert(&pmc_sx, SX_XLOCKED);

	/* switch off sampling */
	CPU_FOREACH(cpu)
		DPCPU_ID_SET(cpu, pmc_sampled, 0);
	pmc_intr = NULL;

	if (pmc_hook == NULL) {	/* being unloaded already */
		sx_xunlock(&pmc_sx);
		return;
	}

	/* Process groups need the switch-out hook to drain CPU markers. */
	if (pmc_ownerhash != NULL) {
		for (ph = pmc_ownerhash;
		     ph <= &pmc_ownerhash[pmc_ownerhashmask]; ph++) {
			LIST_FOREACH(po, ph, po_next) {
				LIST_FOREACH(pm, &po->po_pmcs, pm_next) {
					if (PMC_IS_VIRTUAL_MODE(PMC_TO_MODE(pm)))
						pmu_group_on_stop(pm);
				}
			}
		}
	}
	pmc_hook = NULL; /* prevent new threads from entering module */
	pmc_wait_for_readers();

	/* deregister event handlers */
	EVENTHANDLER_DEREGISTER(process_fork, pmc_fork_tag);
	EVENTHANDLER_DEREGISTER(process_exit, pmc_exit_tag);
	EVENTHANDLER_DEREGISTER(kld_load, pmc_kld_load_tag);
	EVENTHANDLER_DEREGISTER(kld_unload, pmc_kld_unload_tag);

	/* send SIGBUS to all owner threads, free up allocations */
	if (pmc_ownerhash != NULL) {
		for (ph = pmc_ownerhash;
		     ph <= &pmc_ownerhash[pmc_ownerhashmask];
		     ph++) {
			LIST_FOREACH_SAFE(po, ph, po_next, tmp) {
				pmc_remove_owner(po);

				PMCDBG3(MOD,INI,2,
				    "cleanup signal proc=%p (%d, %s)",
				    po->po_owner, po->po_owner->p_pid,
				    po->po_owner->p_comm);

				PROC_LOCK(po->po_owner);
				kern_psignal(po->po_owner, SIGBUS);
				PROC_UNLOCK(po->po_owner);

				pmc_destroy_owner_descriptor(po);
			}
		}
	}

	/* reclaim allocated data structures */
	taskqueue_drain(taskqueue_fast, &free_task);
	mtx_destroy(&pmc_threadfreelist_mtx);
	pmc_thread_descriptor_pool_drain();

	pmu_group_accounting_finalize();
	if (pmc_mtxpool != NULL)
		mtx_pool_destroy(&pmc_mtxpool);

	mtx_destroy(&pmc_processhash_mtx);
	if (pmc_processhash != NULL) {
#ifdef HWPMC_DEBUG
		struct pmc_process *pp;

		PMCDBG0(MOD,INI,3, "destroy process hash");
		for (prh = pmc_processhash;
		     prh <= &pmc_processhash[pmc_processhashmask];
		     prh++)
			LIST_FOREACH(pp, prh, pp_next)
			    PMCDBG1(MOD,INI,3, "pid=%d", pp->pp_proc->p_pid);
#endif

		hashdestroy(pmc_processhash, M_PMC, pmc_processhashmask);
		pmc_processhash = NULL;
	}

	if (pmc_ownerhash != NULL) {
		PMCDBG0(MOD,INI,3, "destroy owner hash");
		hashdestroy(pmc_ownerhash, M_PMC, pmc_ownerhashmask);
		pmc_ownerhash = NULL;
	}

	KASSERT(CK_LIST_EMPTY(&pmc_ss_owners),
	    ("[pmc,%d] Global SS owner list not empty", __LINE__));
	KASSERT(pmc_ss_count == 0,
	    ("[pmc,%d] Global SS count not empty", __LINE__));

 	/* do processor and pmc-class dependent cleanup */
	maxcpu = pmc_cpu_max();

	PMCDBG0(MOD,INI,3, "md cleanup");
	if (md) {
		pmc_save_cpu_binding(&pb);
		for (cpu = 0; cpu < maxcpu; cpu++) {
			PMCDBG2(MOD,INI,1,"pmc-cleanup cpu=%d pcs=%p",
			    cpu, pmc_pcpu[cpu]);
			if (!pmc_cpu_is_active(cpu) || pmc_pcpu[cpu] == NULL)
				continue;

			pmc_select_cpu(cpu);
			for (c = 0; c < md->pmd_nclass; c++) {
				if (md->pmd_classdep[c].pcd_num > 0) {
					md->pmd_classdep[c].pcd_pcpu_fini(md,
					    cpu);
				}
			}
		}

		if (md->pmd_cputype == PMC_CPU_GENERIC)
			pmc_generic_cpu_finalize(md);
		else
			pmc_md_finalize(md);

		pmc_mdep_free(md);
		md = NULL;
		pmc_restore_cpu_binding(&pb);
	}

	/* Free per-cpu descriptors. */
	for (cpu = 0; cpu < maxcpu; cpu++) {
		if (!pmc_cpu_is_active(cpu))
			continue;
		KASSERT(pmc_pcpu[cpu]->pc_sb[PMC_HR] != NULL,
		    ("[pmc,%d] Null hw cpu sample buffer cpu=%d", __LINE__,
			cpu));
		KASSERT(pmc_pcpu[cpu]->pc_sb[PMC_SR] != NULL,
		    ("[pmc,%d] Null sw cpu sample buffer cpu=%d", __LINE__,
			cpu));
		KASSERT(pmc_pcpu[cpu]->pc_sb[PMC_UR] != NULL,
		    ("[pmc,%d] Null userret cpu sample buffer cpu=%d", __LINE__,
			cpu));
		free(pmc_pcpu[cpu]->pc_sb[PMC_HR]->ps_callchains, M_PMC);
		free(pmc_pcpu[cpu]->pc_sb[PMC_HR], M_PMC);
		free(pmc_pcpu[cpu]->pc_sb[PMC_SR]->ps_callchains, M_PMC);
		free(pmc_pcpu[cpu]->pc_sb[PMC_SR], M_PMC);
		free(pmc_pcpu[cpu]->pc_sb[PMC_UR]->ps_callchains, M_PMC);
		free(pmc_pcpu[cpu]->pc_sb[PMC_UR], M_PMC);
		free(pmc_pcpu[cpu], M_PMC);
	}

	free(pmc_pcpu, M_PMC);
	pmc_pcpu = NULL;

	free(pmc_pcpu_saved, M_PMC);
	pmc_pcpu_saved = NULL;

	if (pmc_pmcdisp != NULL) {
		free(pmc_pmcdisp, M_PMC);
		pmc_pmcdisp = NULL;
	}

	if (pmc_rowindex_to_classdep != NULL) {
		free(pmc_rowindex_to_classdep, M_PMC);
		pmc_rowindex_to_classdep = NULL;
	}

	pmclog_shutdown();
	counter_u64_free(pmc_stats.pm_intr_ignored);
	counter_u64_free(pmc_stats.pm_intr_processed);
	counter_u64_free(pmc_stats.pm_intr_bufferfull);
	counter_u64_free(pmc_stats.pm_syscalls);
	counter_u64_free(pmc_stats.pm_syscall_errors);
	counter_u64_free(pmc_stats.pm_buffer_requests);
	counter_u64_free(pmc_stats.pm_buffer_requests_failed);
	counter_u64_free(pmc_stats.pm_log_sweeps);
	counter_u64_free(pmc_stats.pm_merges);
	counter_u64_free(pmc_stats.pm_overwrites);
	counter_u64_free(pmc_stats.pm_group_fork_attach_failures);
#ifdef HWPMC_DEBUG
	for (c = 0; c < PMC_TEST_COUNTER_COUNT; c++)
		counter_u64_free(pmc_test_counters[c]);
#endif
	sx_xunlock(&pmc_sx);	/* We are done */
}

/*
 * Do not unhook sampling while owners can still hold queued samples.
 * MOD_UNLOAD runs under kld_sx.  A blocking acquisition of pmc_sx would
 * invert the sampling path's pmc_sx -> kld_sx order, so refuse on lock
 * contention.  Keep the successful try-lock through cleanup to exclude
 * new owners between checking the hash and disabling the hooks.
 */
static int
pmc_unload(void)
{
	struct pmc_ownerhash *ph;

	if (!sx_try_xlock(&pmc_sx))
		return (EXTERROR(EBUSY, "PMC state lock is busy"));
	if (pmc_ownerhash != NULL) {
		for (ph = pmc_ownerhash;
		     ph <= &pmc_ownerhash[pmc_ownerhashmask]; ph++) {
			if (!LIST_EMPTY(ph)) {
				sx_xunlock(&pmc_sx);
				return (EXTERROR(EBUSY, "PMC owners still exist"));
			}
		}
	}
	pmc_cleanup();
	return (0);
}

/*
 * The function called at load/unload.
 */
static int
load(struct module *module __unused, int cmd, void *arg __unused)
{
	int error;

	error = 0;

	switch (cmd) {
	case MOD_LOAD:
		/* initialize the subsystem */
		error = pmc_initialize();
		if (error != 0)
			break;
		PMCDBG2(MOD,INI,1, "syscall=%d maxcpu=%d", pmc_syscall_num,
		    pmc_cpu_max());
		break;
	case MOD_UNLOAD:
		error = pmc_unload();
		if (error == 0)
			PMCDBG0(MOD,INI,1, "unloaded");
		break;
	case MOD_SHUTDOWN:
		/* Shutdown cannot be vetoed by PMC owners. */
		sx_xlock(&pmc_sx);
		pmc_cleanup();
		PMCDBG0(MOD,INI,1, "unloaded");
		break;
	default:
		error = EINVAL;
		break;
	}

	return (error);
}
