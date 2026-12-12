// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#define pr_fmt(fmt) "gh_vm_mgr: " fmt

#include <linux/gunyah_rsc_mgr.h>
#include <linux/interval_tree.h>
#include <linux/mm.h>

#include <uapi/linux/gunyah.h>

#include "vm_mgr.h"

/*
 * Two pages may be covered by one memory entry only when they are physically
 * adjacent, which is what the resource manager means by a single entry.
 */
static bool pages_are_mergeable(struct page *a, struct page *b)
{
	return page_to_pfn(a) + 1 == page_to_pfn(b);
}

static bool gh_vm_mem_contains(struct gh_vm_mem *m, u64 addr, u64 size)
{
	u64 m_end = m->guest_phys_addr + (m->npages << PAGE_SHIFT);

	return addr >= m->guest_phys_addr && addr + size <= m_end;
}

static struct gh_vm_mem *__gh_vm_mem_find_by_label(struct gh_vm *ghvm, u32 label)
	__must_hold(&ghvm->mm_lock)
{
	struct gh_vm_mem *mapping;

	lockdep_assert_held(&ghvm->mm_lock);

	list_for_each_entry(mapping, &ghvm->memory_mappings, list)
		if (mapping->parcel.label == label)
			return mapping;

	return NULL;
}

/*
 * Returning a mapping only when it fully contains [addr, addr+size) rules out
 * callers silently getting a parcel that only overlaps what they asked for.
 */
static struct gh_vm_mem *__gh_vm_mem_find_by_range(struct gh_vm *ghvm, u64 addr, u64 size)
	__must_hold(&ghvm->mm_lock)
{
	struct interval_tree_node *node;

	lockdep_assert_held(&ghvm->mm_lock);

	for (node = interval_tree_iter_first(&ghvm->memory_tree, addr, addr + size - 1);
	     node; node = interval_tree_iter_next(node, addr, addr + size - 1)) {
		struct gh_vm_mem *m = container_of(node, struct gh_vm_mem, interval);

		if (gh_vm_mem_contains(m, addr, size))
			return m;
	}

	return NULL;
}

static void gh_vm_mem_reclaim_mapping(struct gh_vm *ghvm, struct gh_vm_mem *mapping)
	__must_hold(&ghvm->mm_lock)
{
	int ret = 0;

	lockdep_assert_held(&ghvm->mm_lock);

	if (mapping->parcel.mem_handle != GH_MEM_HANDLE_INVAL) {
		ret = gh_rm_mem_reclaim(ghvm->rm, &mapping->parcel);
		if (ret)
			pr_warn("Failed to reclaim memory parcel for label %d: %d\n",
				mapping->parcel.label, ret);
	}

	if (!ret) {
		unpin_user_pages(mapping->pages, mapping->npages);
		account_locked_vm(ghvm->mm, mapping->npages, false);
	}

	kvfree(mapping->pages);
	kfree(mapping->parcel.acl_entries);
	kvfree(mapping->parcel.mem_entries);

	interval_tree_remove(&mapping->interval, &ghvm->memory_tree);
	list_del(&mapping->list);
}

void gh_vm_mem_reclaim(struct gh_vm *ghvm)
{
	struct gh_vm_mem *mapping, *tmp;

	mutex_lock(&ghvm->mm_lock);

	list_for_each_entry_safe(mapping, tmp, &ghvm->memory_mappings, list) {
		gh_vm_mem_reclaim_mapping(ghvm, mapping);
		kfree(mapping);
	}

	mutex_unlock(&ghvm->mm_lock);
}

struct gh_vm_mem *gh_vm_mem_find_by_addr(struct gh_vm *ghvm, u64 guest_phys_addr, u32 size)
{
	struct gh_vm_mem *mapping;

	if (!size || overflows_type(guest_phys_addr + size, u64))
		return NULL;

	mutex_lock(&ghvm->mm_lock);
	mapping = __gh_vm_mem_find_by_range(ghvm, guest_phys_addr, size);
	mutex_unlock(&ghvm->mm_lock);

	return mapping;
}

int gh_vm_mem_alloc(struct gh_vm *ghvm, struct gh_userspace_memory_region *region, bool lend)
{
	struct gh_vm_mem *mapping;
	struct page *curr_page, *prev_page;
	struct gh_rm_mem_parcel *parcel;
	int i, j, pinned, ret = 0;
	unsigned int gup_flags;
	size_t entry_size;
	u16 vmid;

	if (!region->memory_size || !PAGE_ALIGNED(region->memory_size) ||
		!PAGE_ALIGNED(region->userspace_addr) ||
		!PAGE_ALIGNED(region->guest_phys_addr))
		return -EINVAL;

	if (overflows_type(region->guest_phys_addr + region->memory_size, u64))
		return -EOVERFLOW;

	ret = mutex_lock_interruptible(&ghvm->mm_lock);
	if (ret)
		return ret;

	mapping = __gh_vm_mem_find_by_label(ghvm, region->label);
	if (mapping) {
		ret = -EEXIST;
		goto unlock;
	}

	if (interval_tree_iter_first(&ghvm->memory_tree, region->guest_phys_addr,
				     region->guest_phys_addr + region->memory_size - 1)) {
		ret = -EEXIST;
		goto unlock;
	}

	mapping = kzalloc(sizeof(*mapping), GFP_KERNEL_ACCOUNT);
	if (!mapping) {
		ret = -ENOMEM;
		goto unlock;
	}

	mapping->guest_phys_addr = region->guest_phys_addr;
	mapping->npages = region->memory_size >> PAGE_SHIFT;
	parcel = &mapping->parcel;
	parcel->label = region->label;
	parcel->mem_handle = GH_MEM_HANDLE_INVAL; /* to be filled later by mem_share/mem_lend */
	parcel->mem_type = GH_RM_MEM_TYPE_NORMAL;

	ret = account_locked_vm(ghvm->mm, mapping->npages, true);
	if (ret) {
		dev_warn_ratelimited(ghvm->parent,
				 "Cannot lock %lu pages (%llu MiB) for label %u: %d; check RLIMIT_MEMLOCK\n",
				 mapping->npages,
				 ((u64)mapping->npages << PAGE_SHIFT) / SZ_1M,
				 region->label, ret);
		goto free_mapping;
	}

	/*
	 * Large guests can require hundreds of KiB just for the pinned-page
	 * pointer array; use vmalloc fallback rather than high-order kmalloc.
	 */
	mapping->pages = kvcalloc(mapping->npages, sizeof(*mapping->pages),
				  GFP_KERNEL_ACCOUNT);
	if (!mapping->pages) {
		ret = -ENOMEM;
		goto unlock_pages;
	}

	/*
	 * A write-capable mapping must come from the fast path pinned for
	 * write.  A read-only pin via the fast path can race with a
	 * copy-on-write break and end up pointing at the old page, so fall back
	 * to the slow path for it (same reasoning as KVM's hva_to_pfn_fast()).
	 */
	gup_flags = FOLL_LONGTERM;
	if (region->flags & GH_MEM_ALLOW_WRITE) {
		gup_flags |= FOLL_WRITE;
		pinned = pin_user_pages_fast(region->userspace_addr, mapping->npages,
					     gup_flags, mapping->pages);
	} else {
		pinned = pin_user_pages_unlocked(region->userspace_addr, mapping->npages,
						 mapping->pages, gup_flags);
	}

	if (pinned < 0) {
		ret = pinned;
		dev_warn_ratelimited(ghvm->parent,
				 "Failed to pin %lu pages (%llu MiB) at %#llx for label %u: %d\n",
				 mapping->npages,
				 ((u64)mapping->npages << PAGE_SHIFT) / SZ_1M,
				 (u64)region->userspace_addr, region->label, ret);
		goto unlock_pages;
	} else if (pinned != mapping->npages) {
		ret = -EFAULT;
		dev_warn_ratelimited(ghvm->parent,
				 "Pinned only %d of %lu pages (%llu MiB) at %#llx for label %u; large pages or fragmented memory?\n",
				 pinned, mapping->npages,
				 ((u64)mapping->npages << PAGE_SHIFT) / SZ_1M,
				 (u64)region->userspace_addr, region->label);
		goto unpin_pages;
	}

	if (lend) {
		parcel->n_acl_entries = 1;
		mapping->share_type = VM_MEM_LEND;
	} else {
		parcel->n_acl_entries = 2;
		mapping->share_type = VM_MEM_SHARE;
	}
	parcel->acl_entries = kcalloc(parcel->n_acl_entries,
				      sizeof(*parcel->acl_entries), GFP_KERNEL);
	if (!parcel->acl_entries) {
		ret = -ENOMEM;
		goto unpin_pages;
	}

	/* acl_entries[0].vmid will be this VM's vmid. We'll fill it when the
	 * VM is starting and we know the VM's vmid.
	 */
	if (region->flags & GH_MEM_ALLOW_READ)
		parcel->acl_entries[0].perms |= GH_RM_ACL_R;
	if (region->flags & GH_MEM_ALLOW_WRITE)
		parcel->acl_entries[0].perms |= GH_RM_ACL_W;
	if (region->flags & GH_MEM_ALLOW_EXEC)
		parcel->acl_entries[0].perms |= GH_RM_ACL_X;

	if (!lend) {
		ret = gh_rm_get_vmid(ghvm->rm, &vmid);
		if (ret)
			goto free_acl;

		parcel->acl_entries[1].vmid = cpu_to_le16(vmid);
		/* Host assumed to have all these permissions. Gunyah will not
		 * grant new permissions if host actually had less than RWX
		 */
		parcel->acl_entries[1].perms = GH_RM_ACL_R | GH_RM_ACL_W | GH_RM_ACL_X;
	}

	parcel->n_mem_entries = 1;
	for (i = 1; i < mapping->npages; i++) {
		if (!pages_are_mergeable(mapping->pages[i - 1], mapping->pages[i]))
			parcel->n_mem_entries++;
	}

	/*
	 * Remember it: the entry count is what the resource manager actually
	 * limits, and it is invisible from userspace otherwise. Reporting it in
	 * debugfs turns "the VM will not start" into a number that says why.
	 */
	mapping->n_mem_entries = parcel->n_mem_entries;

	parcel->mem_entries = kvcalloc(parcel->n_mem_entries,
				       sizeof(parcel->mem_entries[0]),
				       GFP_KERNEL_ACCOUNT);
	if (!parcel->mem_entries) {
		ret = -ENOMEM;
		goto free_acl;
	}

	/* reduce number of entries by combining contiguous pages into single memory entry */
	prev_page = mapping->pages[0];
	parcel->mem_entries[0].phys_addr = cpu_to_le64(page_to_phys(prev_page));
	entry_size = PAGE_SIZE;
	for (i = 1, j = 0; i < mapping->npages; i++) {
		curr_page = mapping->pages[i];
		if (pages_are_mergeable(prev_page, curr_page)) {
			entry_size += PAGE_SIZE;
		} else {
			parcel->mem_entries[j].size = cpu_to_le64(entry_size);
			j++;
			parcel->mem_entries[j].phys_addr =
				cpu_to_le64(page_to_phys(curr_page));
			entry_size = PAGE_SIZE;
		}

		prev_page = curr_page;
	}
	parcel->mem_entries[j].size = cpu_to_le64(entry_size);

	mapping->interval.start = mapping->guest_phys_addr;
	mapping->interval.last = mapping->guest_phys_addr +
				 (mapping->npages << PAGE_SHIFT) - 1;
	interval_tree_insert(&mapping->interval, &ghvm->memory_tree);
	list_add(&mapping->list, &ghvm->memory_mappings);
	mutex_unlock(&ghvm->mm_lock);
	return 0;
free_acl:
	kfree(parcel->acl_entries);
unpin_pages:
	unpin_user_pages(mapping->pages, pinned);
	kvfree(mapping->pages);
unlock_pages:
	account_locked_vm(ghvm->mm, mapping->npages, false);
free_mapping:
	kfree(mapping);
unlock:
	mutex_unlock(&ghvm->mm_lock);
	return ret;
}
