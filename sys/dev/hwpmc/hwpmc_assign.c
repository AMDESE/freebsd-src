/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * This is the greedy row assigner for PMU event groups.
 *
 * Algorithm:
 * 1. Read the event constraints from the class backend.
 * 2. Sort the events by weight, lowest first.
 * 3. Assign each event to the first free allowed row.
 * 4. On assignment failure, release all assigned rows.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/pmc.h>
#include <sys/proc.h>

#include "hwpmc_pmu.h"

/*
 * Find the class descriptor for a PMC class.
 */
static struct pmc_classdep *
pmu_class_to_classdep(enum pmc_class class)
{
	struct pmc_mdep *mdep;
	struct pmc_classdep *pcd;
	u_int i;

	mdep = hwpmc_get_mdep();
	if (mdep == NULL)
		return (NULL);
	for (i = 0; i < mdep->pmd_nclass; i++) {
		pcd = &mdep->pmd_classdep[i];
		if (pcd->pcd_class == class)
			return (pcd);
	}
	return (NULL);
}

/*
 * Ask the class backend if the row assignment is possible.
 */
static int
pmu_can_assign_pmc(struct pmc_classdep *pcd, int adjri, int cpu, struct pmc *pm,
    const struct pmc_op_pmcallocate *a)
{
	if (pcd == NULL || pcd->pcd_can_assign_pmc == NULL)
		return (0);
	return (pcd->pcd_can_assign_pmc(adjri, cpu, pm, a));
}

/*
 * Get the scheduling constraints for an event from the class backend.
 */
int
pmu_event_get_constraint(pmu_event_t *pe,
    pmc_sched_constraint_t *cons)
{
	const struct pmc_op_pmcallocate *a;
	struct pmc_classdep *pcd;

	if (pe == NULL || cons == NULL)
		return (EINVAL);
	a = &pe->pe_alloc;
	pcd = pmu_class_to_classdep(a->pm_class);
	if (pcd == NULL || pcd->pcd_get_sched_constraint == NULL)
		return (EOPNOTSUPP);
	return (pcd->pcd_get_sched_constraint(pe->pe_pmc, a, cons));
}

/*
 * Assign one event to a hardware row.
 */
static int
pmu_assign_one(pmu_group_t *pg, pmu_event_t *pe, struct proc *p, int cpu,
    struct pmc_rowset *used_rows, bool dry_run,
    const struct pmc_rowset *evictable_rows)
{
	struct pmc_rowset allowed;
	struct pmu_group_target *pgt;
	struct pmc *pm;
	struct pmc_classdep *pcd;
	enum pmc_mode mode;
	int adjri, checkcpu, idcpu, last, n, row;
	bool evictable, pair, sys;

	/*
	 * Constraints use the per-class row index (adjri).
	 * The global row index is pcd->pcd_ri + adjri.
	 */
	pcd = pmu_class_to_classdep(pe->pe_alloc.pm_class);
	if (pcd == NULL)
		return (EBUSY);
	pm = pe->pe_pmc;
	mode = pe->pe_alloc.pm_mode;
	BIT_COPY(PMC_ROWSET_SIZE, &pe->pe_cons.pc_allowed_rows, &allowed);
	/* System mode binds to one CPU.  Process mode can use any CPU. */
	sys = PMC_IS_SYSTEM_MODE(mode);
	idcpu = sys ? cpu : PMC_CPU_ANY;
	pair = (pe->pe_cons.pc_flags & PMC_SC_F_PAIR) != 0;

	if ((pe->pe_cons.pc_flags & PMC_SC_F_FIXED) != 0) {
		adjri = pe->pe_cons.pc_fixed_row;
		if (adjri < 0 || adjri >= PMC_ROWSET_SIZE ||
		    !BIT_ISSET(PMC_ROWSET_SIZE, adjri, &allowed))
			return (EBUSY);
	} else {
		adjri = -1;
	}

	for (;;) {
		if (adjri < 0) {
			adjri = BIT_FFS(PMC_ROWSET_SIZE, &allowed) - 1;
			if (adjri < 0)
				return (EBUSY);
		}
		if (adjri >= pcd->pcd_num)
			goto skip;
		n = pcd->pcd_ri + adjri;
		last = pair ? n + 1 : n;
		if (n < 0 || last >= PMC_ROWSET_SIZE ||
		    (pair && adjri + 1 >= pcd->pcd_num))
			goto skip;
		checkcpu = sys ? cpu : curthread->td_oncpu;
		for (row = n; row <= last; row++) {
			if (BIT_ISSET(PMC_ROWSET_SIZE, row, used_rows))
				goto skip;
			evictable = evictable_rows != NULL &&
			    BIT_ISSET(PMC_ROWSET_SIZE, row, evictable_rows);
			/* Ignore occupancy only if the last user can leave. */
			if (p == NULL || (evictable &&
			    (sys || pmc_getrowdisp(row) == 1))) {
				if (row == last)
					checkcpu = PMC_CPU_ANY;
				continue;
			}
			if (evictable)
				continue;
			if (!hwpmc_can_allocate_row(row, mode) ||
			    (sys && !hwpmc_row_is_unallocated(cpu, row)))
				goto skip;
			if (LIST_EMPTY(&pg->pg_targets)) {
				if (!hwpmc_can_allocate_rowindex(p, row, idcpu))
					goto skip;
			} else {
				LIST_FOREACH(pgt, &pg->pg_targets,
				    pgt_group_next) {
					if (!hwpmc_can_allocate_rowindex(
					    pgt->pgt_pp->pp_proc, row, idcpu))
						goto skip;
				}
			}
		}
		if (pmu_can_assign_pmc(pcd, adjri, checkcpu, pm,
		    &pe->pe_alloc) != 0)
			goto skip;
		if (!dry_run) {
			if (sys) {
				if (hwpmc_allocate_pmc_on_cpu(cpu, pcd, adjri,
				    pm, &pe->pe_alloc) != 0)
					goto skip;
			} else if (pcd->pcd_allocate_pmc(cpu, adjri, pm,
			    &pe->pe_alloc) != 0) {
				goto skip;
			}
		}

		/* The class driver owns the partner disposition and rollback. */
		for (row = n; row <= last; row++)
			BIT_SET(PMC_ROWSET_SIZE, row, used_rows);
		if (dry_run)
			return (0);
		pm->pm_id = PMC_ID_MAKE_ID(idcpu, mode,
		    pe->pe_alloc.pm_class, n);
		/* Mark system rows STANDALONE and process rows THREAD. */
		if (sys)
			hwpmc_mark_row_standalone(n);
		else
			hwpmc_mark_row_thread(n);
		return (0);

skip:
		if ((pe->pe_cons.pc_flags & PMC_SC_F_FIXED) != 0)
			return (EBUSY);
		BIT_CLR(PMC_ROWSET_SIZE, adjri, &allowed);
		adjri = -1;
	}
}

/*
 * Release all hardware rows assigned to a group.
 */
void
pmu_unassign_group(pmu_group_t *pg, int cpu)
{
	pmu_event_t *pe;
	struct pmc *pm;
	struct pmc_classdep *pcd;
	enum pmc_mode mode;
	int adjri, n, relcpu;
	bool sys;

	if (pg == NULL)
		return;
	sys = pg->pg_system;
	if (sys && cpu < 0)
		cpu = pg->pg_cpu;

	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		pm = pe->pe_pmc;
		if (PMC_ROW_IS_UNASSIGNED(pm))
			continue;
		n = PMC_TO_ROWINDEX(pm);
		mode = PMC_TO_MODE(pm);
		pcd = hwpmc_ri_to_classdep(n, &adjri);
		if (pcd != NULL) {
			/*
			 * Schedule-out already cleared the row on every CPU.
			 * For process mode, pass the current CPU, as in
			 * pmc_release_pmc_descriptor().
			 */
			hwpmc_assert_row_not_configured(pm, n);
			relcpu = sys ? cpu : curthread->td_oncpu;
			(void)pcd->pcd_release_pmc(relcpu, adjri, pm);
		}
		pm->pm_id = PMC_ID_MAKE_ID(PMC_CPU_ANY, mode,
		    pe->pe_alloc.pm_class, PMC_ROW_UNASSIGNED);
		/* Clear the row disposition. */
		if (sys)
			hwpmc_unmark_row_standalone(n);
		else
			hwpmc_unmark_row_thread(n);
	}
	pg->pg_assigned = false;
}

/*
 * Sort events by constraint weight, lowest first.
 */
static void
pmu_sort_by_weight(pmu_group_t *pg, pmu_event_t **order, u_int n)
{
	pmu_event_t *pe, *cur;
	u_int i, j;

	i = 0;
	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		if (i >= n)
			break;
		order[i++] = pe;
	}
	for (i = 1; i < n; i++) {
		cur = order[i];
		j = i;
		while (j > 0 &&
		    order[j - 1]->pe_cons.pc_weight > cur->pe_cons.pc_weight) {
			order[j] = order[j - 1];
			j--;
		}
		order[j] = cur;
	}
}

static int
pmu_group_probe(pmu_group_t *pg, struct proc *p, int cpu,
    const struct pmc_rowset *evictable_rows)
{
	pmu_event_t *order[PMC_GROUP_MAX_MEMBERS];
	struct pmc_rowset used_rows;
	u_int i;
	int error;

	if (pg == NULL || pg->pg_nevents == 0)
		return (EINVAL);
	KASSERT(pg->pg_nevents <= PMC_GROUP_MAX_MEMBERS,
	    ("[pmu] probe: gid=%u nevents=%u", pg->pg_id, pg->pg_nevents));
	pmu_sort_by_weight(pg, order, pg->pg_nevents);
	BIT_ZERO(PMC_ROWSET_SIZE, &used_rows);
	error = 0;
	for (i = 0; i < pg->pg_nevents; i++) {
		error = pmu_assign_one(pg, order[i], p, cpu, &used_rows, true,
		    evictable_rows);
		if (error != 0)
			break;
	}
	return (error == 0 ? 0 : ENOSPC);
}

int
pmu_group_can_fit(pmu_group_t *pg)
{
	return (pmu_group_probe(pg, NULL, 0, NULL));
}

int
pmu_group_can_place(pmu_group_t *pg, struct proc *p, int cpu)
{
	if (p == NULL)
		return (EINVAL);
	return (pmu_group_probe(pg, p, cpu, NULL));
}

/*
 * Check if a group can fit once the evictable rows are free.
 */
int
pmu_group_satisfiable(pmu_group_t *pg, struct proc *p, int cpu,
    const struct pmc_rowset *evictable_rows)
{
	if (p == NULL)
		return (EINVAL);
	return (pmu_group_probe(pg, p, cpu, evictable_rows));
}

int
pmu_assign_group(pmu_group_t *pg, struct proc *p, int cpu)
{
	pmu_event_t *order[PMC_GROUP_MAX_MEMBERS];
	struct pmc_rowset used_rows;
	u_int i;
	int alloccpu, error;

	if (pg == NULL || p == NULL)
		return (EINVAL);
	if (pg->pg_assigned)
		return (0);

	/* Validate the group configuration before assignment. */
	error = pmu_validate_group(pg);
	if (error != 0)
		return (error);

	KASSERT(pg->pg_nevents <= PMC_GROUP_MAX_MEMBERS,
	    ("[pmu] assign: gid=%u nevents=%u", pg->pg_id, pg->pg_nevents));

	if (pg->pg_system) {
		if (cpu < 0)
			cpu = pg->pg_cpu;
		KASSERT(cpu >= 0,
		    ("[pmu] assign: system gid=%u invalid cpu=%d",
		    pg->pg_id, cpu));
		alloccpu = cpu;
	} else {
		/* Use the current CPU for process mode. */
		alloccpu = curthread->td_oncpu;
	}

	pmu_sort_by_weight(pg, order, pg->pg_nevents);

	BIT_ZERO(PMC_ROWSET_SIZE, &used_rows);
	error = 0;
	for (i = 0; i < pg->pg_nevents; i++) {
		error = pmu_assign_one(pg, order[i], p, alloccpu, &used_rows,
		    false, NULL);
		if (error != 0)
			break;
	}

	if (error != 0) {
		pmu_unassign_group(pg, pg->pg_system ? alloccpu : PMC_CPU_ANY);
		return (error);
	}

	pg->pg_assigned = true;
	return (0);
}

int
pmu_validate_group(pmu_group_t *pg)
{
	pmc_sched_constraint_t cons;
	pmu_event_t *pe;
	enum pmc_mode m;
	u_int nleaders;
	int lcpu, rc;
	bool sys;

	if (pg == NULL || pg->pg_leader == NULL)
		return (EINVAL);
	if (pg->pg_nevents == 0)
		return (EINVAL);
	nleaders = 0;

	/*
	 * Validate the group mode.  Siblings must stay on the leader's side
	 * of the process/system split.  Counting and sampling may mix within
	 * one side.  A system group binds to one CPU.
	 */
	sys = PMC_IS_SYSTEM_MODE(pg->pg_leader->pe_alloc.pm_mode);
	lcpu = pg->pg_leader->pe_alloc.pm_cpu;

	/*
	 * PMC_F_DESCENDANTS is leader-only.  It governs the whole group.  A
	 * system group is bound to a CPU and has no process target, so it
	 * cannot follow a fork.
	 */
	if (sys && (pg->pg_leader->pe_alloc.pm_flags & PMC_F_DESCENDANTS) !=
	    0) {
		PMCDBG1(PMC, OPS, 1,
		    "validate: gid=%u PMC_F_DESCENDANTS on a system group",
		    pg->pg_id);
		return (EINVAL);
	}

	TAILQ_FOREACH(pe, &pg->pg_events, pe_sibling) {
		m = pe->pe_alloc.pm_mode;

		if (pe->pe_is_leader) {
			nleaders++;
			if (pg->pg_leader != pe)
				return (EINVAL);
		} else if ((pe->pe_alloc.pm_flags &
		    (PMC_F_GROUP_MUX | PMC_F_DESCENDANTS)) != 0) {
			/* Both flags are leader-only. */
			return (EINVAL);
		}
		if (pe->pe_pmc == NULL)
			return (EINVAL);
		if (!PMC_ROW_IS_UNASSIGNED(pe->pe_pmc)) {
			PMCDBG2(PMC, OPS, 1,
			    "validate: gid=%u pm_id=0x%jx already assigned",
			    pg->pg_id, (uintmax_t)pe->pe_pmc->pm_id);
			return (EINVAL);
		}
		if ((pe->pe_alloc.pm_flags & PMC_F_GROUP_DEFER) == 0)
			return (EINVAL);
		if (PMC_IS_SYSTEM_MODE(m) != sys) {
			PMCDBG1(PMC, OPS, 1,
			    "validate: gid=%u mixed system/virtual siblings",
			    pg->pg_id);
			return (EINVAL);
		}
		if (sys) {
			if (pe->pe_alloc.pm_cpu != lcpu) {
				PMCDBG3(PMC, OPS, 1,
				    "validate: gid=%u system siblings span "
				    "cpus (%d != %d)", pg->pg_id,
				    pe->pe_alloc.pm_cpu, lcpu);
				return (EINVAL);
			}
		} else if (!PMC_IS_VIRTUAL_MODE(m)) {
			return (EINVAL);
		}
		rc = pmu_event_get_constraint(pe, &cons);
		if (rc != 0) {
			PMCDBG2(PMC, OPS, 1,
			    "validate: constraint err=%d class=%d",
			    rc, (int)pe->pe_alloc.pm_class);
			return (EOPNOTSUPP);
		}
		if (BIT_EMPTY(PMC_ROWSET_SIZE, &cons.pc_allowed_rows))
			return (EOPNOTSUPP);
	}
	if (nleaders != 1)
		return (EINVAL);
	return (0);
}
