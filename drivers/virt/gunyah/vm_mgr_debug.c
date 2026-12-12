// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

// Read-only debugfs view of Gunyah VMs.  Nothing in this file changes VM state
// or talks to the resource manager; it only exposes what the driver already
// knows so a stuck or slow guest can be diagnosed without extra printk.

#define pr_fmt(fmt) "gh_vm_mgr: " fmt

#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/gunyah_rsc_mgr.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "rsc_mgr.h"
#include "vm_mgr.h"

static const char *const gh_vm_status_names[] = {
	[GH_RM_VM_STATUS_NO_STATE]	= "no-state",
	[GH_RM_VM_STATUS_INIT]		= "init",
	[GH_RM_VM_STATUS_READY]		= "ready",
	[GH_RM_VM_STATUS_RUNNING]	= "running",
	[GH_RM_VM_STATUS_PAUSED]	= "paused",
	[GH_RM_VM_STATUS_LOAD]		= "load",
	[GH_RM_VM_STATUS_AUTH]		= "auth",
	[GH_RM_VM_STATUS_INIT_FAILED]	= "init-failed",
	[GH_RM_VM_STATUS_EXITED]	= "exited",
	[GH_RM_VM_STATUS_RESETTING]	= "resetting",
	[GH_RM_VM_STATUS_RESET]		= "reset",
	[GH_RM_VM_STATUS_RESET_FAILED]	= "reset-failed",
};

static const char *gh_vm_status_name(enum gh_rm_vm_status status)
{
	if (status <= GH_RM_VM_STATUS_RESET_FAILED && gh_vm_status_names[status])
		return gh_vm_status_names[status];

	return "unknown";
}

static int gh_vm_debug_state_show(struct seq_file *s, void *unused)
{
	struct gh_vm *ghvm = s->private;

	down_read(&ghvm->status_lock);
	seq_printf(s, "vmid:     %u\n", ghvm->vmid);
	seq_printf(s, "status:   %s (%u)\n", gh_vm_status_name(ghvm->vm_status),
		   ghvm->vm_status);
	seq_printf(s, "auth:     %u\n", ghvm->auth);
	if (ghvm->vm_status == GH_RM_VM_STATUS_EXITED) {
		seq_printf(s, "exit:     type %u, %u byte(s)\n",
			   ghvm->exit_info.type, ghvm->exit_info.reason_size);
		seq_hex_dump(s,
			     "          ", DUMP_PREFIX_NONE, 16, 1,
			     ghvm->exit_info.reason, ghvm->exit_info.reason_size,
			     false);
	}
	up_read(&ghvm->status_lock);

	seq_printf(s, "dtb:      %#llx+%#llx\n", ghvm->dtb_config.guest_phys_addr,
		   ghvm->dtb_config.size);
	seq_printf(s, "firmware: %#llx+%#llx\n", ghvm->fw_config.guest_phys_addr,
		   ghvm->fw_config.size);
	seq_printf(s, "notifier: %s\n", ghvm->nb_registered ? "registered" : "off");

	return 0;
}

static int gh_vm_debug_memory_show(struct seq_file *s, void *unused)
{
	struct gh_vm *ghvm = s->private;
	struct gh_vm_mem *m;

	mutex_lock(&ghvm->mm_lock);
	seq_puts(s, "label  gpa               size        pages  entries  type   handle\n");
	list_for_each_entry(m, &ghvm->memory_mappings, list) {
		seq_printf(s, "%-6u %#016llx %#012llx %-6lu %-6u   %-6s ",
			   m->parcel.label, (u64)m->guest_phys_addr,
			   (u64)m->npages << PAGE_SHIFT, m->npages,
			   m->n_mem_entries,
			   m->share_type == VM_MEM_LEND ? "lend" : "share");
		if (m->parcel.mem_handle == GH_MEM_HANDLE_INVAL)
			seq_puts(s, "unshared\n");
		else
			seq_printf(s, "%#x\n", m->parcel.mem_handle);
	}
	mutex_unlock(&ghvm->mm_lock);

	return 0;
}

static int gh_vm_debug_resources_show(struct seq_file *s, void *unused)
{
	struct gh_vm *ghvm = s->private;
	struct gh_vm_resource_ticket *ticket;
	struct gh_resource *ghrsc;

	mutex_lock(&ghvm->resources_lock);

	seq_puts(s, "tickets:\n");
	seq_puts(s, "  type  label  owner  populated\n");
	if (list_empty(&ghvm->resource_tickets))
		seq_puts(s, "  (none)\n");
	list_for_each_entry(ticket, &ghvm->resource_tickets, vm_list)
		seq_printf(s, "  %-5u %-6u %-6s %u\n", ticket->resource_type,
			   ticket->label, ticket->owner ? "yes" : "no",
			   !list_empty(&ticket->resources));

	seq_puts(s, "unassigned resources:\n");
	seq_puts(s, "  type  label  capid               irq\n");
	if (list_empty(&ghvm->resources))
		seq_puts(s, "  (none)\n");
	list_for_each_entry(ghrsc, &ghvm->resources, list)
		seq_printf(s, "  %-5u %-6u %#018llx %d\n", ghrsc->type,
			   ghrsc->rm_label, ghrsc->capid, ghrsc->irq);

	mutex_unlock(&ghvm->resources_lock);

	return 0;
}

static int gh_vm_debug_mmio_show(struct seq_file *s, void *unused)
{
	struct gh_vm *ghvm = s->private;
	struct gh_vm_io_handler *io;
	struct rb_node *node;
	u64 hits, misses;

	down_read(&ghvm->mmio_handler_lock);
	seq_puts(s, "addr               len  datamatch  value             ops\n");
	node = rb_first(&ghvm->mmio_handler_root);
	if (!node)
		seq_puts(s, "(none)\n");
	for (; node; node = rb_next(node)) {
		io = rb_entry(node, struct gh_vm_io_handler, node);
		seq_printf(s, "%#016llx %-4u %-10s ", io->addr, io->len,
			   io->datamatch ? "yes" : "no");
		if (io->datamatch)
			seq_printf(s, "%#016llx ", io->data);
		else
			seq_puts(s, "                  ");
		seq_printf(s, "%s%s\n",
			   io->ops && io->ops->read ? "r" : "-",
			   io->ops && io->ops->write ? "w" : "-");
	}
	up_read(&ghvm->mmio_handler_lock);

	hits = (u64)atomic64_read(&ghvm->mmio_cache_hits);
	misses = (u64)atomic64_read(&ghvm->mmio_cache_misses);
	seq_printf(s, "\ncache: %llu hit(s), %llu miss(es)", hits, misses);
	if (hits + misses)
		seq_printf(s, ", %llu%% hit rate", hits * 100 / (hits + misses));
	seq_puts(s, "\n");

	return 0;
}

static int gh_vm_debug_vcpus_show(struct seq_file *s, void *unused)
{
	struct gh_vm *ghvm = s->private;
	struct gh_vcpu *vcpu;

	mutex_lock(&ghvm->vcpus_lock);
	if (list_empty(&ghvm->vcpus))
		seq_puts(s, "(no vCPUs)\n");
	list_for_each_entry(vcpu, &ghvm->vcpus, vm_list) {
		seq_printf(s, "vcpu %u\n", vcpu->ticket.label);
		seq_printf(s, "  runs           %llu\n",
			   (u64)atomic64_read(&vcpu->stats.run));
		seq_printf(s, "  ready          %llu\n",
			   (u64)atomic64_read(&vcpu->stats.ready));
		seq_printf(s, "  expect_wakeup  %llu\n",
			   (u64)atomic64_read(&vcpu->stats.expects_wakeup));
		seq_printf(s, "  powered_off    %llu\n",
			   (u64)atomic64_read(&vcpu->stats.powered_off));
		seq_printf(s, "  blocked        %llu\n",
			   (u64)atomic64_read(&vcpu->stats.blocked));
		seq_printf(s, "  mmio_read      %llu\n",
			   (u64)atomic64_read(&vcpu->stats.mmio_read));
		seq_printf(s, "  mmio_write     %llu\n",
			   (u64)atomic64_read(&vcpu->stats.mmio_write));
		seq_printf(s, "  retry          %llu\n",
			   (u64)atomic64_read(&vcpu->stats.retry));
		seq_printf(s, "  unknown        %llu\n",
			   (u64)atomic64_read(&vcpu->stats.unknown));
		seq_printf(s, "  error          %llu\n",
			   (u64)atomic64_read(&vcpu->stats.error));
	}
	mutex_unlock(&ghvm->vcpus_lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gh_vm_debug_vcpus);

DEFINE_SHOW_ATTRIBUTE(gh_vm_debug_state);
DEFINE_SHOW_ATTRIBUTE(gh_vm_debug_memory);
DEFINE_SHOW_ATTRIBUTE(gh_vm_debug_resources);
DEFINE_SHOW_ATTRIBUTE(gh_vm_debug_mmio);

static const struct {
	const char *name;
	const struct file_operations *fops;
} gh_vm_debug_files[] = {
	{ "state",     &gh_vm_debug_state_fops },
	{ "vcpus",     &gh_vm_debug_vcpus_fops },
	{ "memory",    &gh_vm_debug_memory_fops },
	{ "resources", &gh_vm_debug_resources_fops },
	{ "mmio",      &gh_vm_debug_mmio_fops },
};

static int gh_vm_debug_rm_show(struct seq_file *s, void *unused)
{
	struct gh_vm *ghvm = s->private;

	gh_rm_stats_dump(ghvm->rm, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gh_vm_debug_rm);

/*
 * Create /sys/kernel/debug/gunyah/<vmid>/ for this VM.
 */
void gh_vm_debugfs_create(struct gh_vm *ghvm)
{
	struct dentry *root;
	char name[16];
	int i;

	root = debugfs_lookup("gunyah", NULL);
	if (!root)
		root = debugfs_create_dir("gunyah", NULL);
	if (IS_ERR_OR_NULL(root))
		return;

	snprintf(name, sizeof(name), "%u", ghvm->vmid);
	ghvm->debug_dir = debugfs_create_dir(name, root);
	dput(root);
	if (IS_ERR_OR_NULL(ghvm->debug_dir)) {
		ghvm->debug_dir = NULL;
		return;
	}

	/*
	 * The RM is shared by every VM, so this file is created per-VM and
	 * disappears with the VM's directory.
	 */
	debugfs_create_file("rm", 0444, ghvm->debug_dir, ghvm,
			    &gh_vm_debug_rm_fops);

	for (i = 0; i < ARRAY_SIZE(gh_vm_debug_files); i++)
		debugfs_create_file(gh_vm_debug_files[i].name, 0444,
				    ghvm->debug_dir, ghvm,
				    gh_vm_debug_files[i].fops);
}

void gh_vm_debugfs_remove(struct gh_vm *ghvm)
{
	debugfs_remove_recursive(ghvm->debug_dir);
	ghvm->debug_dir = NULL;
}
