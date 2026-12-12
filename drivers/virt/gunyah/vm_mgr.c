// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#define pr_fmt(fmt) "gh_vm_mgr: " fmt

#include <linux/anon_inodes.h>
#include <linux/compat.h>
#include <linux/file.h>
#include <linux/gunyah_rsc_mgr.h>
#include <linux/gunyah_vm_mgr.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/xarray.h>

#include <uapi/linux/gunyah.h>

#include "vm_mgr.h"

#define CREATE_TRACE_POINTS
#include "vm_mgr_trace.h"
#undef CREATE_TRACE_POINTS

static void gh_vm_free(struct work_struct *work);

/*
 * Releasing a VM means talking to the resource manager, which can sleep and can
 * take seconds. On system_wq that work is frozen along with everything else
 * when the system suspends, so a VM being torn down at exactly the wrong moment
 * keeps its vmid and its memory until something else wakes the queue. A
 * workqueue of its own, marked WQ_MEM_RECLAIM, is what the resource manager
 * itself uses for notifications and what this path needs too.
 */
static struct workqueue_struct *gh_vm_free_wq;

int gh_vm_free_wq_setup(void)
{
	if (gh_vm_free_wq)
		return 0;
	/*
	 * WQ_UNBOUND, not per-CPU: releasing a VM is a slow, sleeping round trip to
	 * the resource manager, and which CPU happens to queue it is irrelevant. A
	 * per-CPU queue would also serialise releases behind whatever else that CPU
	 * is doing, which is the opposite of what is wanted when the system is
	 * already under memory pressure.
	 */
	gh_vm_free_wq = alloc_workqueue("gh_vm_free", WQ_MEM_RECLAIM | WQ_UNBOUND, 0);
	return gh_vm_free_wq ? 0 : -ENOMEM;
}

void gh_vm_free_wq_teardown(void)
{
	if (gh_vm_free_wq) {
		destroy_workqueue(gh_vm_free_wq);
		gh_vm_free_wq = NULL;
	}
}

static DEFINE_XARRAY(gh_vm_functions);

static void gh_vm_put_function(struct gh_vm_function *fn)
{
	module_put(fn->mod);
}

static struct gh_vm_function *gh_vm_get_function(u32 type)
{
	struct gh_vm_function *fn;

	fn = xa_load(&gh_vm_functions, type);
	if (!fn) {
		request_module("ghfunc:%d", type);

		fn = xa_load(&gh_vm_functions, type);
	}

	if (!fn || !try_module_get(fn->mod))
		fn = ERR_PTR(-ENOENT);

	return fn;
}

static void gh_vm_remove_function_instance(struct gh_vm_function_instance *inst)
	__must_hold(&inst->ghvm->fn_lock)
{
	lockdep_assert_held(&inst->ghvm->fn_lock);

	inst->fn->unbind(inst);
	list_del(&inst->vm_list);
	gh_vm_put_function(inst->fn);
	kfree(inst->argp);
	kfree(inst);
}

static void gh_vm_remove_functions(struct gh_vm *ghvm)
{
	struct gh_vm_function_instance *inst, *iiter;

	mutex_lock(&ghvm->fn_lock);
	list_for_each_entry_safe(inst, iiter, &ghvm->functions, vm_list) {
		gh_vm_remove_function_instance(inst);
	}
	mutex_unlock(&ghvm->fn_lock);
}

static long gh_vm_add_function_instance(struct gh_vm *ghvm, struct gh_fn_desc *f)
{
	struct gh_vm_function_instance *inst;
	void __user *argp;
	long r = 0;

	if (f->arg_size > GH_FN_MAX_ARG_SIZE) {
		dev_err_ratelimited(ghvm->parent, "%s: arg_size > %d\n",
					__func__, GH_FN_MAX_ARG_SIZE);
		return -EINVAL;
	}

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->arg_size = f->arg_size;
	if (inst->arg_size) {
		inst->argp = kzalloc(inst->arg_size, GFP_KERNEL);
		if (!inst->argp) {
			r = -ENOMEM;
			goto free;
		}

		argp = u64_to_user_ptr(f->arg);
		if (copy_from_user(inst->argp, argp, f->arg_size)) {
			r = -EFAULT;
			goto free_arg;
		}
	}

	inst->fn = gh_vm_get_function(f->type);
	if (IS_ERR(inst->fn)) {
		r = PTR_ERR(inst->fn);
		goto free_arg;
	}

	inst->ghvm = ghvm;
	inst->rm = ghvm->rm;

	mutex_lock(&ghvm->fn_lock);
	r = inst->fn->bind(inst);
	if (r < 0) {
		mutex_unlock(&ghvm->fn_lock);
		gh_vm_put_function(inst->fn);
		goto free_arg;
	}

	list_add(&inst->vm_list, &ghvm->functions);
	mutex_unlock(&ghvm->fn_lock);

	return r;
free_arg:
	kfree(inst->argp);
free:
	kfree(inst);
	return r;
}

static long gh_vm_rm_function_instance(struct gh_vm *ghvm, struct gh_fn_desc *f)
{
	struct gh_vm_function_instance *inst, *iter;
	void __user *user_argp;
	void *argp;
	long r;

	if (!f->arg_size)
		return -EINVAL;

	user_argp = u64_to_user_ptr(f->arg);
	argp = kzalloc(f->arg_size, GFP_KERNEL);
	if (!argp)
		return -ENOMEM;

	if (copy_from_user(argp, user_argp, f->arg_size)) {
		kfree(argp);
		return -EFAULT;
	}

	r = mutex_lock_interruptible(&ghvm->fn_lock);
	if (r) {
		kfree(argp);
		return r;
	}

	r = -ENOENT;
	list_for_each_entry_safe(inst, iter, &ghvm->functions, vm_list) {
		if (inst->fn->type == f->type && inst->fn->compare(inst, argp, f->arg_size)) {
			gh_vm_remove_function_instance(inst);
			r = 0;
			break;
		}
	}

	mutex_unlock(&ghvm->fn_lock);
	kfree(argp);
	return r;
}

int gh_vm_function_register(struct gh_vm_function *fn)
{
	if (!fn->bind || !fn->unbind)
		return -EINVAL;

	return xa_err(xa_store(&gh_vm_functions, fn->type, fn, GFP_KERNEL));
}
EXPORT_SYMBOL_GPL(gh_vm_function_register);

void gh_vm_function_unregister(struct gh_vm_function *fn)
{
	/* Expecting unregister to only come when unloading a module */
	WARN_ON(fn->mod && module_refcount(fn->mod));
	xa_erase(&gh_vm_functions, fn->type);
}
EXPORT_SYMBOL_GPL(gh_vm_function_unregister);

int gh_vm_add_resource_ticket(struct gh_vm *ghvm, struct gh_vm_resource_ticket *ticket)
{
	struct gh_vm_resource_ticket *iter;
	struct gh_resource *ghrsc, *rsc_iter;
	int ret = 0;

	mutex_lock(&ghvm->resources_lock);
	list_for_each_entry(iter, &ghvm->resource_tickets, vm_list) {
		if (iter->resource_type == ticket->resource_type && iter->label == ticket->label) {
			ret = -EEXIST;
			goto out;
		}
	}

	if (!try_module_get(ticket->owner)) {
		ret = -ENODEV;
		goto out;
	}

	list_add(&ticket->vm_list, &ghvm->resource_tickets);
	INIT_LIST_HEAD(&ticket->resources);

	list_for_each_entry_safe(ghrsc, rsc_iter, &ghvm->resources, list) {
		if (ghrsc->type == ticket->resource_type && ghrsc->rm_label == ticket->label) {
			if (ticket->populate(ticket, ghrsc))
				list_move(&ghrsc->list, &ticket->resources);
		}
	}
out:
	mutex_unlock(&ghvm->resources_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(gh_vm_add_resource_ticket);

static void __gh_vm_remove_resource_ticket(struct gh_vm *ghvm, struct gh_vm_resource_ticket *ticket)
	__must_hold(&ghvm->resources_lock)
{
	struct gh_resource *ghrsc, *iter;

	lockdep_assert_held(&ghvm->resources_lock);

	list_for_each_entry_safe(ghrsc, iter, &ticket->resources, list) {
		ticket->unpopulate(ticket, ghrsc);
		list_move(&ghrsc->list, &ghvm->resources);
	}

	module_put(ticket->owner);
	list_del(&ticket->vm_list);
}

void gh_vm_remove_resource_ticket(struct gh_vm *ghvm, struct gh_vm_resource_ticket *ticket)
{
	mutex_lock(&ghvm->resources_lock);
	__gh_vm_remove_resource_ticket(ghvm, ticket);
	mutex_unlock(&ghvm->resources_lock);
}
EXPORT_SYMBOL_GPL(gh_vm_remove_resource_ticket);

static void gh_vm_add_resource(struct gh_vm *ghvm, struct gh_resource *ghrsc)
{
	struct gh_vm_resource_ticket *ticket;

	mutex_lock(&ghvm->resources_lock);
	list_for_each_entry(ticket, &ghvm->resource_tickets, vm_list) {
		if (ghrsc->type == ticket->resource_type && ghrsc->rm_label == ticket->label) {
			if (ticket->populate(ticket, ghrsc))
				list_add(&ghrsc->list, &ticket->resources);
			else
				list_add(&ghrsc->list, &ghvm->resources);
			/* unconditonal -- we prevent multiple identical
			 * resource tickets so there will not be some other
			 * ticket elsewhere in the list if populate() failed.
			 */
			goto found;
		}
	}
	list_add(&ghrsc->list, &ghvm->resources);
found:
	mutex_unlock(&ghvm->resources_lock);
}

static void gh_vm_clean_resources(struct gh_vm *ghvm)
{
	struct gh_vm_resource_ticket *ticket, *titer;
	struct gh_resource *ghrsc, *riter;

	mutex_lock(&ghvm->resources_lock);
	if (!list_empty(&ghvm->resource_tickets)) {
		dev_warn(ghvm->parent, "Dangling resource tickets:\n");
		list_for_each_entry_safe(ticket, titer, &ghvm->resource_tickets, vm_list) {
			dev_warn(ghvm->parent, "  %pS\n", ticket->populate);
			__gh_vm_remove_resource_ticket(ghvm, ticket);
		}
	}

	list_for_each_entry_safe(ghrsc, riter, &ghvm->resources, list) {
		list_del(&ghrsc->list);
		gh_rm_free_resource(ghrsc);
	}
	mutex_unlock(&ghvm->resources_lock);
}


static int _gh_vm_io_handler_compare(const struct rb_node *node, const struct rb_node *parent)
{
	struct gh_vm_io_handler *n = container_of(node, struct gh_vm_io_handler, node);
	struct gh_vm_io_handler *p = container_of(parent, struct gh_vm_io_handler, node);

	if (n->addr < p->addr)
		return -1;
	if (n->addr > p->addr)
		return 1;
	/* A range handler and an exact handler may share the same start address */
	if (n->size < p->size)
		return -1;
	if (n->size > p->size)
		return 1;
	if ((n->len && !p->len) || (!n->len && p->len))
		return 0;
	if (n->len < p->len)
		return -1;
	if (n->len > p->len)
		return 1;
	/* one of the io handlers doesn't have datamatch and the other does.
	 * For purposes of comparison, that makes them identical since the
	 * one that doesn't have datamatch will cover the same handler that
	 * does.
	 */
	if (n->datamatch != p->datamatch)
		return 0;
	/* datamatch is meaningless without a length, comparing data here would
	 * let two such handlers covering the same range both be inserted.
	 */
	if (!n->datamatch)
		return 0;
	if (n->data < p->data)
		return -1;
	if (n->data > p->data)
		return 1;
	return 0;
}

static int gh_vm_io_handler_compare(struct rb_node *node, const struct rb_node *parent)
{
	return _gh_vm_io_handler_compare(node, parent);
}

static int gh_vm_io_handler_find(const void *key, const struct rb_node *node)
{
	const struct gh_vm_io_handler *k = key;

	return _gh_vm_io_handler_compare(&k->node, node);
}

static struct gh_vm_io_handler *gh_vm_mgr_find_io_hdlr(struct gh_vm *ghvm, u64 addr,
								u64 len, u64 data)
{
	struct gh_vm_io_handler key = {
		.addr = addr,
		.size = 0,
		.datamatch = true,
		.data = data,
	};
	struct gh_vm_io_handler *hdlr;
	struct rb_node *node;

	/* Exact match wins: a handler for this precise address and width. */
	key.len = len;
	node = rb_find(&key, &ghvm->mmio_handler_root, gh_vm_io_handler_find);
	if (node)
		return container_of(node, struct gh_vm_io_handler, node);

	/*
	 * Otherwise look for a range handler.  Tree order is by @addr, and
	 * ranges are short (a UART is 8 bytes), so walking backwards from the
	 * insertion point is enough; stop as soon as the earlier entries are
	 * all below @addr.
	 */
	for (node = rb_first(&ghvm->mmio_handler_root); node; node = rb_next(node)) {
		hdlr = container_of(node, struct gh_vm_io_handler, node);
		if (hdlr->addr > addr)
			break;
		if (hdlr->size && addr < hdlr->addr + hdlr->size)
			return hdlr;
	}

	return NULL;
}

/*
 * virtio-style devices write the same notification register over and over, so
 * cache the last two lookups.  The cache is only trusted while the generation
 * still matches: any handler add or remove bumps it, which invalidates every
 * cached pointer before it can dangle.
 */
static struct gh_vm_io_handler *gh_vm_mgr_find_io_hdlr_cached(struct gh_vm *ghvm,
							      u64 addr, u32 len, u64 data)
{
	struct gh_vm_mio_cache *slot;
	struct gh_vm_io_handler *hdlr;
	u32 i;

	for (i = 0; i < ARRAY_SIZE(ghvm->mmio_cache); i++) {
		slot = &ghvm->mmio_cache[i];
		if (slot->generation != ghvm->mmio_generation || !slot->handler)
			continue;
		hdlr = slot->handler;
		if (hdlr->size) {
			if (addr < hdlr->addr || addr >= hdlr->addr + hdlr->size)
				continue;
		} else if (hdlr->addr != addr || hdlr->len != len) {
			continue;
		}
		if (hdlr->datamatch && hdlr->data != data)
			continue;
		atomic64_inc(&ghvm->mmio_cache_hits);
		return hdlr;
	}

	hdlr = gh_vm_mgr_find_io_hdlr(ghvm, addr, len, data);
	if (hdlr) {
		/*
		 * Rotate rather than always filling the same slot: the previous
		 * version could only ever hold two entries, and once both were
		 * taken the same pair stayed resident however the working set
		 * changed.
		 */
		slot = &ghvm->mmio_cache[ghvm->mmio_cache_next];
		ghvm->mmio_cache_next = (ghvm->mmio_cache_next + 1) %
					ARRAY_SIZE(ghvm->mmio_cache);
		slot->handler = hdlr;
		slot->generation = ghvm->mmio_generation;
	}
	atomic64_inc(&ghvm->mmio_cache_misses);

	return hdlr;
}

int gh_vm_mmio_write(struct gh_vm *ghvm, u64 addr, u32 len, u64 data)
{
	struct gh_vm_io_handler *io_hdlr = NULL;
	int ret;

	down_read(&ghvm->mmio_handler_lock);
	io_hdlr = gh_vm_mgr_find_io_hdlr_cached(ghvm, addr, len, data);
	if (!io_hdlr || !io_hdlr->ops || !io_hdlr->ops->write) {
		ret = -ENODEV;
		goto out;
	}

	ret = io_hdlr->ops->write(io_hdlr, addr, len, data);

out:
	up_read(&ghvm->mmio_handler_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(gh_vm_mmio_write);

int gh_vm_mmio_read(struct gh_vm *ghvm, u64 addr, u32 len, u64 *data)
{
	struct gh_vm_io_handler *io_hdlr;
	int ret;

	down_read(&ghvm->mmio_handler_lock);
	io_hdlr = gh_vm_mgr_find_io_hdlr_cached(ghvm, addr, len, 0);
	if (!io_hdlr || !io_hdlr->ops || !io_hdlr->ops->read) {
		ret = -ENODEV;
		goto out;
	}

	ret = io_hdlr->ops->read(io_hdlr, addr, len, data);

out:
	up_read(&ghvm->mmio_handler_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(gh_vm_mmio_read);

int gh_vm_add_io_handler(struct gh_vm *ghvm, struct gh_vm_io_handler *io_hdlr)
{
	struct gh_vm_io_handler *iter;
	struct rb_node *found;

	if (io_hdlr->datamatch && (!io_hdlr->len || io_hdlr->len > sizeof(io_hdlr->data)))
		return -EINVAL;

	down_write(&ghvm->mmio_handler_lock);

	/* A range handler must not shadow an existing entry */
	if (io_hdlr->size) {
		for (found = rb_first(&ghvm->mmio_handler_root); found; found = rb_next(found)) {
			iter = container_of(found, struct gh_vm_io_handler, node);
			if (iter->addr >= io_hdlr->addr + io_hdlr->size)
				break;
			if (iter->addr + iter->size > io_hdlr->addr) {
				up_write(&ghvm->mmio_handler_lock);
				return -EEXIST;
			}
		}
	}

	found = rb_find_add(&io_hdlr->node, &ghvm->mmio_handler_root, gh_vm_io_handler_compare);
	if (!found)
		ghvm->mmio_generation++;
	up_write(&ghvm->mmio_handler_lock);

	return found ? -EEXIST : 0;
}
EXPORT_SYMBOL_GPL(gh_vm_add_io_handler);

void gh_vm_remove_io_handler(struct gh_vm *ghvm, struct gh_vm_io_handler *io_hdlr)
{
	down_write(&ghvm->mmio_handler_lock);
	rb_erase(&io_hdlr->node, &ghvm->mmio_handler_root);
	/* Any cached pointer to this handler must be dropped before it is freed */
	ghvm->mmio_generation++;
	up_write(&ghvm->mmio_handler_lock);
}
EXPORT_SYMBOL_GPL(gh_vm_remove_io_handler);

/*
 * Every VM status transition goes through here so the state machine stays
 * auditable.  The RM drives most of the transitions, but the driver owns
 * several itself (LOAD/READY/RUNNING/INIT_FAILED), and a bogus transition is
 * how waits end up hanging forever -- see the RESET_FAILED handling below.
 */
static void __gh_vm_set_status(struct gh_vm *ghvm, enum gh_rm_vm_status status)
	__must_hold(&ghvm->status_lock)
{
	int from = ghvm->vm_status;

	lockdep_assert_held_write(&ghvm->status_lock);

	/*
	 * RESET and RESET_FAILED may be re-delivered if the RM retries, and
	 * EXITED can follow a reset that raced with the VM stopping, so those
	 * repeats are harmless.  Anything else re-entering the same state means
	 * a lost transition somewhere.
	 */
	if (ghvm->vm_status == status) {
		if (status != GH_RM_VM_STATUS_RESET &&
		    status != GH_RM_VM_STATUS_RESET_FAILED &&
		    status != GH_RM_VM_STATUS_EXITED)
			WARN_ONCE(1, "gh_vm: redundant VM %u status %d\n",
				  ghvm->vmid, status);
		return;
	}

	ghvm->vm_status = status;

	/* Only log transitions that are not part of the normal life cycle */
	switch (status) {
	case GH_RM_VM_STATUS_INIT_FAILED:
	case GH_RM_VM_STATUS_EXITED:
	case GH_RM_VM_STATUS_RESET_FAILED:
		dev_dbg(ghvm->parent, "VM %u: %d -> %d\n", ghvm->vmid, from, status);
		break;
	default:
		break;
	}
}

static int gh_vm_rm_notification_status(struct gh_vm *ghvm, void *data)
{
	struct gh_rm_vm_status_payload *payload = data;

	if (le16_to_cpu(payload->vmid) != ghvm->vmid)
		return NOTIFY_OK;

	/* All other state transitions are synchronous to a corresponding RM call */
	switch (payload->vm_status) {
	case GH_RM_VM_STATUS_RESET_FAILED:
		dev_warn(ghvm->parent, "VM %u failed to reset\n", ghvm->vmid);
		fallthrough;
	case GH_RM_VM_STATUS_RESET:
		down_write(&ghvm->status_lock);
		__gh_vm_set_status(ghvm, payload->vm_status);
		up_write(&ghvm->status_lock);
		wake_up(&ghvm->vm_status_wait);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

static int gh_vm_rm_notification_exited(struct gh_vm *ghvm, void *data)
{
	struct gh_rm_vm_exited_payload *payload = data;

	if (le16_to_cpu(payload->vmid) != ghvm->vmid)
		return NOTIFY_OK;

	down_write(&ghvm->status_lock);
	__gh_vm_set_status(ghvm, GH_RM_VM_STATUS_EXITED);
	ghvm->exit_info.type = le16_to_cpu(payload->exit_type);
	ghvm->exit_info.reason_size = min_t(u32, le32_to_cpu(payload->exit_reason_size),
					    GH_VM_MAX_EXIT_REASON_SIZE);
	memcpy(&ghvm->exit_info.reason, payload->exit_reason, ghvm->exit_info.reason_size);
	up_write(&ghvm->status_lock);
	wake_up(&ghvm->vm_status_wait);

	return NOTIFY_DONE;
}

static int gh_vm_rm_notification(struct notifier_block *nb, unsigned long action, void *data)
{
	struct gh_vm *ghvm = container_of(nb, struct gh_vm, nb);

	switch (action) {
	case GH_RM_NOTIFICATION_VM_STATUS:
		return gh_vm_rm_notification_status(ghvm, data);
	case GH_RM_NOTIFICATION_VM_EXITED:
		return gh_vm_rm_notification_exited(ghvm, data);
	default:
		return NOTIFY_OK;
	}
}

static void gh_vm_stop(struct gh_vm *ghvm)
{
	bool running;
	int ret;

	/*
	 * Only check the status under the lock and drop it before issuing the
	 * RPC: the resource manager may deliver a VM_STATUS/VM_EXITED
	 * notification (whose handler wants the write lock) while we wait for
	 * the stop reply.
	 */
	down_read(&ghvm->status_lock);
	running = ghvm->vm_status == GH_RM_VM_STATUS_RUNNING;
	up_read(&ghvm->status_lock);

	if (running) {
		ret = gh_rm_vm_stop(ghvm->rm, ghvm->vmid);
		if (ret) {
			dev_warn(ghvm->parent, "Failed to stop VM: %d\n", ret);
			/* Don't block forever if RM never transitions the VM. */
			return;
		}
	}

	/*
	 * Don't insist on GH_RM_VM_STATUS_EXITED: a concurrent reset may move
	 * the VM to GH_RM_VM_STATUS_RESET instead.  Either way it is no longer
	 * running, which is all the caller needs.
	 */
	wait_event(ghvm->vm_status_wait, ghvm->vm_status != GH_RM_VM_STATUS_RUNNING);
}

static __must_check struct gh_vm *gh_vm_alloc(struct gh_rm *rm)
{
	struct gh_vm *ghvm;

	ghvm = kzalloc(sizeof(*ghvm), GFP_KERNEL);
	if (!ghvm)
		return ERR_PTR(-ENOMEM);

	ghvm->parent = gh_rm_get(rm);
	ghvm->vmid = GH_VMID_INVAL;
	ghvm->rm = rm;

	mmgrab(current->mm);
	ghvm->mm = current->mm;
	mutex_init(&ghvm->mm_lock);
	INIT_LIST_HEAD(&ghvm->memory_mappings);
	ghvm->memory_tree = RB_ROOT_CACHED;
	init_rwsem(&ghvm->status_lock);
	init_waitqueue_head(&ghvm->vm_status_wait);
	INIT_WORK(&ghvm->free_work, gh_vm_free);
	kref_init(&ghvm->kref);
	mutex_init(&ghvm->resources_lock);
	INIT_LIST_HEAD(&ghvm->resources);
	INIT_LIST_HEAD(&ghvm->resource_tickets);
	INIT_LIST_HEAD(&ghvm->vcpus);
	mutex_init(&ghvm->vcpus_lock);
	init_rwsem(&ghvm->mmio_handler_lock);
	ghvm->mmio_handler_root = RB_ROOT;
	/* Non-zero so the zeroed mmio_cache[] starts out invalid */
	ghvm->mmio_generation = 1;
	INIT_LIST_HEAD(&ghvm->functions);
	/* kzalloc() already left vm_status at GH_RM_VM_STATUS_NO_STATE */

	return ghvm;
}

static int gh_vm_start(struct gh_vm *ghvm)
{
	struct gh_vm_mem *mapping;
	struct gh_rm_hyp_resources *resources;
	struct gh_resource *ghrsc;
	u64 dtb_offset;
	u32 mem_handle;
	int ret, i, n;

	down_write(&ghvm->status_lock);
	if (ghvm->vm_status != GH_RM_VM_STATUS_NO_STATE) {
		up_write(&ghvm->status_lock);
		return 0;
	}

	ghvm->nb.notifier_call = gh_vm_rm_notification;
	ret = gh_rm_notifier_register(ghvm->rm, &ghvm->nb);
	if (ret)
		goto err;
	ghvm->nb_registered = true;

	ret = gh_rm_alloc_vmid(ghvm->rm, 0);
	if (ret < 0) {
		gh_rm_notifier_unregister(ghvm->rm, &ghvm->nb);
		ghvm->nb_registered = false;
		goto err;
	}
	ghvm->vmid = ret;
	__gh_vm_set_status(ghvm, GH_RM_VM_STATUS_LOAD);
	gh_vm_debugfs_create(ghvm);
	mutex_lock(&ghvm->mm_lock);
	list_for_each_entry(mapping, &ghvm->memory_mappings, list) {
		mapping->parcel.acl_entries[0].vmid = cpu_to_le16(ghvm->vmid);
		switch (mapping->share_type) {
		case VM_MEM_LEND:
			ret = gh_rm_mem_lend(ghvm->rm, &mapping->parcel);
			break;
		case VM_MEM_SHARE:
			ret = gh_rm_mem_share(ghvm->rm, &mapping->parcel);
			break;
		}
		if (ret) {
			dev_warn(ghvm->parent, "Failed to %s parcel %d: %d\n",
				mapping->share_type == VM_MEM_LEND ? "lend" : "share",
				mapping->parcel.label, ret);
			mutex_unlock(&ghvm->mm_lock);
			goto err;
		}
	}
	mutex_unlock(&ghvm->mm_lock);

	mapping = gh_vm_mem_find_by_addr(ghvm, ghvm->dtb_config.guest_phys_addr,
					ghvm->dtb_config.size);
	if (!mapping) {
		dev_warn(ghvm->parent, "Failed to find the memory_handle for DTB\n");
		ret = -EINVAL;
		goto err;
	}

	mem_handle = mapping->parcel.mem_handle;
	dtb_offset = ghvm->dtb_config.guest_phys_addr - mapping->guest_phys_addr;

	ret = gh_rm_vm_configure(ghvm->rm, ghvm->vmid, ghvm->auth, mem_handle,
				0, 0, dtb_offset, ghvm->dtb_config.size);
	if (ret) {
		dev_warn(ghvm->parent, "Failed to configure VM: %d\n", ret);
		goto err;
	}

	if (ghvm->auth == GH_RM_VM_AUTH_QCOM_ANDROID_PVM) {
		mapping = gh_vm_mem_find_by_addr(ghvm, ghvm->fw_config.guest_phys_addr,
						ghvm->fw_config.size);
		if (!mapping) {
			pr_warn("Failed to find the memory handle for pVM firmware\n");
			ret = -EINVAL;
			goto err;
		}
		ret = gh_rm_vm_set_firmware_mem(ghvm->rm, ghvm->vmid, &mapping->parcel,
				ghvm->fw_config.guest_phys_addr - mapping->guest_phys_addr,
				ghvm->fw_config.size);
		if (ret) {
			pr_warn("Failed to configure pVM firmware\n");
			goto err;
		}
	}

	ret = gh_rm_vm_init(ghvm->rm, ghvm->vmid);
	if (ret) {
		__gh_vm_set_status(ghvm, GH_RM_VM_STATUS_INIT_FAILED);
		dev_warn(ghvm->parent, "Failed to initialize VM: %d\n", ret);
		goto err;
	}
	__gh_vm_set_status(ghvm, GH_RM_VM_STATUS_READY);

	ret = gh_rm_get_hyp_resources(ghvm->rm, ghvm->vmid, &resources);
	if (ret) {
		dev_warn(ghvm->parent, "Failed to get hypervisor resources for VM: %d\n", ret);
		goto err;
	}

	for (i = 0, n = le32_to_cpu(resources->n_entries); i < n; i++) {
		ghrsc = gh_rm_alloc_resource(ghvm->rm, &resources->entries[i]);
		if (!ghrsc) {
			ret = -ENOMEM;
			goto err_free_resources;
		}

		gh_vm_add_resource(ghvm, ghrsc);
	}

	kfree(resources);

	ret = gh_rm_vm_start(ghvm->rm, ghvm->vmid);
	if (ret) {
		dev_warn(ghvm->parent, "Failed to start VM: %d\n", ret);
		goto err;
	}

	__gh_vm_set_status(ghvm, GH_RM_VM_STATUS_RUNNING);

	/*
	 * In-kernel 16550 emulation (gunyah_uart.c) is kept but not enabled by
	 * default: taking over 0x3f8..0x3ff stops crosvm from seeing the guest
	 * console at all, and the guest's 8250 driver then spins on LSR without
	 * ever transmitting.  Until that is understood, leave the UART to
	 * crosvm so the serial console keeps working.
	 */
	if (ghvm->uart_in_kernel && gh_uart_attach(ghvm, 0x3f8))
		dev_dbg(ghvm->parent, "in-kernel UART not attached\n");

	up_write(&ghvm->status_lock);
	return ret;
err_free_resources:
	kfree(resources);
err:
	/*
	 * Leave everything to gh_vm_free(): it calls gh_rm_vm_reset() and only
	 * then releases the vmid.  Handing the vmid back here directly does not
	 * work -- the RM still owns the VM's resources and answers
	 * GH_RM_ERROR_IRQ_INUSE, which leaks the vmid and eventually makes
	 * every later VM_START fail with GH_RM_ERROR_NORESOURCE.
	 */
	up_write(&ghvm->status_lock);
	return ret;
}

static int gh_vm_ensure_started(struct gh_vm *ghvm)
{
	int ret;

	ret = down_read_interruptible(&ghvm->status_lock);
	if (ret)
		return ret;

	/* Unlikely because VM is typically started */
	if (unlikely(ghvm->vm_status == GH_RM_VM_STATUS_NO_STATE)) {
		up_read(&ghvm->status_lock);
		ret = gh_vm_start(ghvm);
		if (ret)
			return ret;

		/* gh_vm_start() brought the state machine past NO_STATE, so
		 * checking it again cannot loop forever.  Don't recurse into
		 * gh_vm_ensure_started(), the stack is bounded here.
		 */
		ret = down_read_interruptible(&ghvm->status_lock);
		if (ret)
			return ret;
	}

	/* Unlikely because VM is typically running */
	if (unlikely(ghvm->vm_status != GH_RM_VM_STATUS_RUNNING))
		ret = -ENODEV;

	up_read(&ghvm->status_lock);
	return ret;
}

static long gh_vm_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gh_vm *ghvm = filp->private_data;
	void __user *argp = (void __user *)arg;
	long r;
	bool lend = false;

	/* The VM is being torn down; nothing may be added to it any more. */
	if (ghvm->releasing)
		return -ENODEV;

	switch (cmd) {
	case GH_VM_ANDROID_LEND_USER_MEM:
		lend = true;
		fallthrough;
	case GH_VM_SET_USER_MEM_REGION: {
		struct gh_userspace_memory_region region;

		/* only allow owner task to add memory */
		if (ghvm->mm != current->mm)
			return -EPERM;

		if (copy_from_user(&region, argp, sizeof(region)))
			return -EFAULT;

		/* All other flag bits are reserved for future use */
		if (region.flags & ~(GH_MEM_ALLOW_READ | GH_MEM_ALLOW_WRITE | GH_MEM_ALLOW_EXEC))
			return -EINVAL;

		r = gh_vm_mem_alloc(ghvm, &region, lend);
		break;
	}
	case GH_VM_SET_DTB_CONFIG: {
		struct gh_vm_dtb_config dtb_config;

		if (copy_from_user(&dtb_config, argp, sizeof(dtb_config)))
			return -EFAULT;

		if (overflows_type(dtb_config.guest_phys_addr + dtb_config.size, u64))
			return -EOVERFLOW;

		ghvm->dtb_config = dtb_config;

		r = 0;
		break;
	}
	case GH_VM_ANDROID_SET_FW_CONFIG: {
		r = -EFAULT;
		if (copy_from_user(&ghvm->fw_config, argp, sizeof(ghvm->fw_config)))
			break;

		if (overflows_type(ghvm->fw_config.guest_phys_addr + ghvm->fw_config.size, u64)) {
			r = -EOVERFLOW;
			break;
		}

		/* Only switch to pVM auth if the user hasn't selected one yet */
		if (ghvm->auth == GH_RM_VM_AUTH_NONE)
			ghvm->auth = GH_RM_VM_AUTH_QCOM_ANDROID_PVM;
		r = 0;
		break;
	}
	case GH_VM_START: {
		r = gh_vm_ensure_started(ghvm);
		break;
	}
	case GH_VM_ADD_FUNCTION: {
		struct gh_fn_desc f;

		if (copy_from_user(&f, argp, sizeof(f)))
			return -EFAULT;

		r = gh_vm_add_function_instance(ghvm, &f);
		break;
	}
	case GH_VM_REMOVE_FUNCTION: {
		struct gh_fn_desc f;

		if (copy_from_user(&f, argp, sizeof(f)))
			return -EFAULT;

		r = gh_vm_rm_function_instance(ghvm, &f);
		break;
	}
	default:
		r = -ENOTTY;
		break;
	}

	return r;
}

static void gh_vm_free(struct work_struct *work)
{
	struct gh_vm *ghvm = container_of(work, struct gh_vm, free_work);
	int ret;

	if (ghvm->vm_status == GH_RM_VM_STATUS_RUNNING)
		gh_vm_stop(ghvm);

	gh_vm_remove_functions(ghvm);
	gh_uart_detach(ghvm);
	gh_vm_clean_resources(ghvm);

	/*
	 * The status wait below must tolerate RESET_FAILED as well: without it
	 * a VM whose reset the RM rejects leaves this worker blocked forever,
	 * which in turn keeps the vmid allocated.
	 */
	if (ghvm->vm_status != GH_RM_VM_STATUS_NO_STATE &&
	    ghvm->vm_status != GH_RM_VM_STATUS_LOAD &&
	    ghvm->vm_status != GH_RM_VM_STATUS_RESET &&
	    ghvm->vm_status != GH_RM_VM_STATUS_RESET_FAILED) {
		ret = gh_rm_vm_reset(ghvm->rm, ghvm->vmid);
		if (ret)
			dev_err(ghvm->parent, "Failed to reset the vm: %d\n", ret);
		else
			wait_event(ghvm->vm_status_wait,
				   ghvm->vm_status == GH_RM_VM_STATUS_RESET ||
				   ghvm->vm_status == GH_RM_VM_STATUS_RESET_FAILED);
	}

	gh_vm_mem_reclaim(ghvm);

	if (ghvm->vm_status > GH_RM_VM_STATUS_NO_STATE) {
		if (ghvm->nb_registered)
			gh_rm_notifier_unregister(ghvm->rm, &ghvm->nb);

		ret = gh_rm_dealloc_vmid(ghvm->rm, ghvm->vmid);
		if (ret)
			dev_warn(ghvm->parent, "Failed to deallocate vmid: %d\n", ret);
	}

	gh_rm_put(ghvm->rm);
	mmdrop(ghvm->mm);
	gh_vm_debugfs_remove(ghvm);
	kfree(ghvm);
}

int __must_check gh_vm_get(struct gh_vm *ghvm)
{
	return kref_get_unless_zero(&ghvm->kref);
}
EXPORT_SYMBOL_GPL(gh_vm_get);

static void _gh_vm_put(struct kref *kref)
{
	struct gh_vm *ghvm = container_of(kref, struct gh_vm, kref);

	/* VM will be reset and make RM calls which can interruptible sleep.
	 * Defer to a work so this thread can receive signal.
	 */
	ghvm->releasing = true;
	/*
	 * Falling back to system_wq is not ideal (see above) but leaking the VM
	 * entirely is worse: the workqueue only fails to exist during teardown.
	 */
	if (!queue_work(gh_vm_free_wq, &ghvm->free_work))
		schedule_work(&ghvm->free_work);
}

void gh_vm_put(struct gh_vm *ghvm)
{
	kref_put(&ghvm->kref, _gh_vm_put);
}
EXPORT_SYMBOL_GPL(gh_vm_put);

static int gh_vm_release(struct inode *inode, struct file *filp)
{
	struct gh_vm *ghvm = filp->private_data;

	gh_vm_put(ghvm);
	return 0;
}

static const struct file_operations gh_vm_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = gh_vm_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.release = gh_vm_release,
	.llseek = noop_llseek,
};

static long gh_dev_ioctl_create_vm(struct gh_rm *rm, unsigned long arg)
{
	struct gh_vm *ghvm;
	struct file *file;
	int fd, err;

	/* arg reserved for future use. */
	if (arg)
		return -EINVAL;

	ghvm = gh_vm_alloc(rm);
	if (IS_ERR(ghvm))
		return PTR_ERR(ghvm);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		err = fd;
		goto err_destroy_vm;
	}

	file = anon_inode_getfile("gunyah-vm", &gh_vm_fops, ghvm, O_RDWR);
	if (IS_ERR(file)) {
		err = PTR_ERR(file);
		goto err_put_fd;
	}

	fd_install(fd, file);

	return fd;

err_put_fd:
	put_unused_fd(fd);
err_destroy_vm:
	gh_vm_put(ghvm);
	return err;
}

long gh_dev_vm_mgr_ioctl(struct gh_rm *rm, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case GH_CREATE_VM:
		return gh_dev_ioctl_create_vm(rm, arg);
	default:
		return -ENOTTY;
	}
}
