/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef _GH_VM_MGR_H
#define _GH_VM_MGR_H

#include <linux/gunyah_rsc_mgr.h>
#include <linux/gunyah_vm_mgr.h>
#include <linux/list.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/rwsem.h>
#include <linux/wait.h>

#include <uapi/linux/gunyah.h>

long gh_dev_vm_mgr_ioctl(struct gh_rm *rm, unsigned int cmd, unsigned long arg);

/* Owned by rsc_mgr, which sets it up before any VM can exist */
int gh_vm_free_wq_setup(void);
void gh_vm_free_wq_teardown(void);

enum gh_vm_mem_share_type {
	VM_MEM_SHARE,
	VM_MEM_LEND,
};

struct gh_uart;

struct gh_vm_mem {
	struct list_head list;
	/* Indexed by [guest_phys_addr, guest_phys_addr + size) for fast lookups */
	struct interval_tree_node interval;
	enum gh_vm_mem_share_type share_type;
	struct gh_rm_mem_parcel parcel;

	__u64 guest_phys_addr;
	struct page **pages;
	unsigned long npages;
	/*
	 * How many physically contiguous runs the pinned pages fell into. The
	 * resource manager holds this as memory entries and refuses the VM when
	 * there are too many, so it is the number that explains most
	 * "MEM_APPEND failed" reports.
	 */
	unsigned int n_mem_entries;
};

/*
 * A virtio guest touches a handful of notification registers constantly and
 * a long tail of queue state rarely, so a few slots capture most of it.
 */
#define GH_VM_MMIO_CACHE_SLOTS	8

struct gh_vm_mio_cache {
	struct gh_vm_io_handler *handler;
	u32 generation;
};

struct gh_vm {
	u16 vmid;
	struct gh_rm *rm;
	struct device *parent;
	enum gh_rm_vm_auth_mechanism auth;
	struct gh_vm_dtb_config dtb_config;
	struct gh_vm_firmware_config fw_config;

	struct notifier_block nb;
	bool nb_registered;
	/*
	 * Set once the last reference is dropped and the reset has been handed to
	 * the workqueue. Anything that arrives after that (an ioctl on a file
	 * still open, an MMIO handler firing on a closing vCPU) must be refused:
	 * the parcels are being reclaimed and the vmid is about to be released.
	 */
	bool releasing;
	enum gh_rm_vm_status vm_status;
	wait_queue_head_t vm_status_wait;
	struct rw_semaphore status_lock;
	struct gh_vm_exit_info exit_info;

	struct work_struct free_work;
	struct kref kref;
	struct mm_struct *mm; /* userspace tied to this vm */
	struct mutex mm_lock;
	struct list_head memory_mappings;
	/* Same members as @memory_mappings, indexed by guest physical range */
	struct rb_root_cached memory_tree;
	struct mutex fn_lock;
	struct list_head functions;
	struct mutex resources_lock;
	struct list_head resources;
	struct list_head resource_tickets;
	/* vCPUs, so their counters can be reported in one place */
	struct list_head vcpus;
	struct mutex vcpus_lock;
	struct rb_root mmio_handler_root;
	struct rw_semaphore mmio_handler_lock;
	/* Bumped on every handler add/remove so the cache below can be invalidated */
	u32 mmio_generation;
	/* Small associative cache; see gh_vm_mgr_find_io_hdlr_cached() */
	struct gh_vm_mio_cache mmio_cache[GH_VM_MMIO_CACHE_SLOTS];
	/* Rotates on every miss so the slots hold the recent working set, not two */
	u32 mmio_cache_next;
	atomic64_t mmio_cache_hits;
	atomic64_t mmio_cache_misses;

	struct dentry *debug_dir;
	/* In-kernel 16550 emulation, NULL when not enabled */
	struct gh_uart *uart;
	bool uart_in_kernel;	/* opt-in: stop crosvm from seeing the console */
};

int gh_vm_mem_alloc(struct gh_vm *ghvm, struct gh_userspace_memory_region *region, bool lend);
void gh_vm_mem_reclaim(struct gh_vm *ghvm);
struct gh_vm_mem *gh_vm_mem_find_by_addr(struct gh_vm *ghvm, u64 guest_phys_addr, u32 size);

int gh_uart_attach(struct gh_vm *ghvm, u64 base);
void gh_uart_detach(struct gh_vm *ghvm);

/*
 * A vCPU is private to gunyah_vcpu.c, but its counters are reported through
 * debugfs alongside the VM's, so the definition lives here.
 */
struct gh_vcpu {
	struct gh_vm_function_instance *f;
	struct gh_resource *rsc;
	struct mutex run_lock;
	/* Track why vcpu_run left last time around. */
	enum {
		GH_VCPU_UNKNOWN = 0,
		GH_VCPU_READY,
		GH_VCPU_MMIO_READ,
		GH_VCPU_SYSTEM_DOWN,
	} state;
	u8 mmio_read_len;
	struct gh_vcpu_run *vcpu_run;
	struct completion ready;
	struct gh_vm *ghvm;

	struct notifier_block nb;
	struct gh_vm_resource_ticket ticket;
	struct kref kref;
	struct list_head vm_list;

	/*
	 * Why this vCPU left the hypervisor, counted. A guest that looks stuck
	 * is nearly always one state dominating; without the counts that has to
	 * be inferred from a trace, one exit at a time.
	 */
	struct {
		atomic64_t run;			/* hypercalls issued */
		atomic64_t ready;
		atomic64_t powered_off;
		atomic64_t expects_wakeup;
		atomic64_t blocked;
		atomic64_t mmio_read;
		atomic64_t mmio_write;
		atomic64_t retry;
		atomic64_t unknown;
		atomic64_t error;
	} stats;
};

int gh_vm_mmio_write(struct gh_vm *ghvm, u64 addr, u32 len, u64 data);
int gh_vm_mmio_read(struct gh_vm *ghvm, u64 addr, u32 len, u64 *data);

#if IS_ENABLED(CONFIG_DEBUG_FS)
void gh_vm_debugfs_create(struct gh_vm *ghvm);
void gh_vm_debugfs_remove(struct gh_vm *ghvm);
#else
static inline void gh_vm_debugfs_create(struct gh_vm *ghvm) { }
static inline void gh_vm_debugfs_remove(struct gh_vm *ghvm) { }
#endif

#endif
