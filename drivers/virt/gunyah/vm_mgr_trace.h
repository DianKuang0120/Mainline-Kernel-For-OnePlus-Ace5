/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM gunyah
#define TRACE_INCLUDE_PATH ../../drivers/virt/gunyah
#define TRACE_INCLUDE_FILE vm_mgr_trace

#if !defined(_GH_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _GH_TRACE_H

#include <linux/tracepoint.h>

/**
 * gh_vcpu_run_enter - a host-scheduled vCPU is about to enter the hypervisor
 * @vmid: Gunyah VMID owning the vCPU
 * @vcpu_id: resource label of the vCPU
 */
TRACE_EVENT(gh_vcpu_run_enter,

	TP_PROTO(u16 vmid, u32 vcpu_id),

	TP_ARGS(vmid, vcpu_id),

	TP_STRUCT__entry(
		__field(u16,	vmid)
		__field(u32,	vcpu_id)
	),

	TP_fast_assign(
		__entry->vmid = vmid;
		__entry->vcpu_id = vcpu_id;
	),

	TP_printk("vmid=%u vcpu=%u", __entry->vmid, __entry->vcpu_id)
);

/**
 * gh_vcpu_run_exit - a vCPU returned from the hypervisor
 * @vmid: Gunyah VMID owning the vCPU
 * @vcpu_id: resource label of the vCPU
 * @state: &enum gh_hypercall_vcpu_run_resp state reported by Gunyah
 * @error: hypercall return value
 */
TRACE_EVENT(gh_vcpu_run_exit,

	TP_PROTO(u16 vmid, u32 vcpu_id, u64 state, int error),

	TP_ARGS(vmid, vcpu_id, state, error),

	TP_STRUCT__entry(
		__field(u16,	vmid)
		__field(u32,	vcpu_id)
		__field(u64,	state)
		__field(int,	error)
	),

	TP_fast_assign(
		__entry->vmid = vmid;
		__entry->vcpu_id = vcpu_id;
		__entry->state = state;
		__entry->error = error;
	),

	TP_printk("vmid=%u vcpu=%u state=%llu error=%d",
		  __entry->vmid, __entry->vcpu_id, __entry->state,
		  __entry->error)
);

/**
 * gh_mmio - a guest MMIO access was dispatched
 * @vmid: Gunyah VMID
 * @addr: guest physical address
 * @len: access width
 * @is_write: non-zero for a write
 * @handled: non-zero when the kernel handled it without exiting to userspace
 */
TRACE_EVENT(gh_mmio,

	TP_PROTO(u16 vmid, u64 addr, u32 len, bool is_write, bool handled),

	TP_ARGS(vmid, addr, len, is_write, handled),

	TP_STRUCT__entry(
		__field(u16,	vmid)
		__field(u64,	addr)
		__field(u32,	len)
		__field(bool,	is_write)
		__field(bool,	handled)
	),

	TP_fast_assign(
		__entry->vmid = vmid;
		__entry->addr = addr;
		__entry->len = len;
		__entry->is_write = is_write;
		__entry->handled = handled;
	),

	TP_printk("vmid=%u %s addr=%#llx len=%u handled=%d", __entry->vmid,
		  __entry->is_write ? "write" : "read", __entry->addr,
		  __entry->len, __entry->handled)
);

/**
 * gh_rm_call - an RPC to the resource manager completed
 * @message_id: RM RPC message id
 * @err: Linux error code, 0 on success
 * @elapsed_ns: time spent inside the call
 */
TRACE_EVENT(gh_rm_call,

	TP_PROTO(u32 message_id, int err, u64 elapsed_ns),

	TP_ARGS(message_id, err, elapsed_ns),

	TP_STRUCT__entry(
		__field(u32,	message_id)
		__field(int,	err)
		__field(u64,	elapsed_ns)
	),

	TP_fast_assign(
		__entry->message_id = message_id;
		__entry->err = err;
		__entry->elapsed_ns = elapsed_ns;
	),

	TP_printk("msg=%#010x err=%d took=%llu us", __entry->message_id,
		  __entry->err, __entry->elapsed_ns / 1000)
);

#endif /* _GH_TRACE_H */

/* This part must be outside protection */
#include <trace/define_trace.h>
