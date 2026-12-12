// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/of.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/gunyah.h>
#include <linux/module.h>
#include <linux/of_irq.h>
#include <linux/notifier.h>
#include <linux/workqueue.h>
#include <linux/completion.h>
#include <linux/auxiliary_bus.h>
#include <linux/gunyah_rsc_mgr.h>
#include <linux/platform_device.h>
#include <linux/miscdevice.h>
#include <linux/seq_file.h>
#include <linux/suspend.h>

#include <asm/gunyah.h>

#include "rsc_mgr.h"
#include "vm_mgr.h"
#include "vm_mgr_trace.h"

#define RM_RPC_API_VERSION_MASK		GENMASK(3, 0)
#define RM_RPC_HEADER_WORDS_MASK	GENMASK(7, 4)
#define RM_RPC_API_VERSION		FIELD_PREP(RM_RPC_API_VERSION_MASK, 1)
#define RM_RPC_HEADER_WORDS		FIELD_PREP(RM_RPC_HEADER_WORDS_MASK, \
						(sizeof(struct gh_rm_rpc_hdr) / sizeof(u32)))
#define RM_RPC_API			(RM_RPC_API_VERSION | RM_RPC_HEADER_WORDS)

#define RM_RPC_TYPE_CONTINUATION	0x0
#define RM_RPC_TYPE_REQUEST		0x1
#define RM_RPC_TYPE_REPLY		0x2
#define RM_RPC_TYPE_NOTIF		0x3
#define RM_RPC_TYPE_MASK		GENMASK(1, 0)

#define GH_RM_MAX_NUM_FRAGMENTS		62

/*
 * Upper bound on how long a single RPC may sit waiting for the resource
 * manager.  Requests are tiny (a few hundred bytes) and the RM normally
 * answers within a few milliseconds; 5 s leaves plenty of headroom while
 * still turning a lost reply into a recoverable error instead of a task
 * stuck in D state.
 */
#define GH_RM_CALL_TIMEOUT_MS		5000
#define RM_RPC_FRAGMENTS_MASK		GENMASK(7, 2)


struct gh_info_desc {
	__le16 id;
	__le16 owner;
	__le32 size;
	__le32 offset;
#define INFO_DESC_VALID		BIT(31)
	__le32 flags;
} __packed;

struct gh_rm_info {
	__le64 tx_msgq_cap;
	__le64 rx_msgq_cap;
	__le32 tx_msgq_irq;
	__le32 rx_msgq_irq;
	__le32 tx_msgq_queue_depth;
	__le32 tx_msgq_max_msg_size;
	__le32 rx_msgq_queue_depth;
	__le32 rx_msgq_max_msg_size;
} __packed;

enum gh_info_owner {
	/* clang-format off */
	GH_INFO_OWNER_INVALID	= 0,
	GH_INFO_OWNER_HYP	= 1,
	GH_INFO_OWNER_ROOTVM	= 2,
	GH_INFO_OWNER_RM	= 3,
	GH_INFO_OWNER_QCRM	= 16,
	/* clang-format on */
};

struct gh_rm_rpc_hdr {
	u8 api;
	u8 type;
	__le16 seq;
	__le32 msg_id;
} __packed;

struct gh_rm_rpc_reply_hdr {
	struct gh_rm_rpc_hdr hdr;
	__le32 err_code; /* GH_RM_ERROR_* */
} __packed;

#define GH_RM_MAX_MSG_SIZE	(GH_MSGQ_MAX_MSG_SIZE - sizeof(struct gh_rm_rpc_hdr))

/* RM Error codes */
enum gh_rm_error {
	GH_RM_ERROR_OK			= 0x0,
	GH_RM_ERROR_UNIMPLEMENTED	= 0xFFFFFFFF,
	GH_RM_ERROR_NOMEM		= 0x1,
	GH_RM_ERROR_NORESOURCE		= 0x2,
	GH_RM_ERROR_DENIED		= 0x3,
	GH_RM_ERROR_INVALID		= 0x4,
	GH_RM_ERROR_BUSY		= 0x5,
	GH_RM_ERROR_ARGUMENT_INVALID	= 0x6,
	GH_RM_ERROR_HANDLE_INVALID	= 0x7,
	GH_RM_ERROR_VALIDATE_FAILED	= 0x8,
	GH_RM_ERROR_MAP_FAILED		= 0x9,
	GH_RM_ERROR_MEM_INVALID		= 0xA,
	GH_RM_ERROR_MEM_INUSE		= 0xB,
	GH_RM_ERROR_MEM_RELEASED	= 0xC,
	GH_RM_ERROR_VMID_INVALID	= 0xD,
	GH_RM_ERROR_LOOKUP_FAILED	= 0xE,
	GH_RM_ERROR_IRQ_INVALID		= 0xF,
	GH_RM_ERROR_IRQ_INUSE		= 0x10,
	GH_RM_ERROR_IRQ_RELEASED	= 0x11,
};

/**
 * struct gh_rm_connection - Represents a complete message from resource manager
 * @payload: Combined payload of all the fragments (msg headers stripped off).
 * @size: Size of the payload received so far.
 * @msg_id: Message ID from the header.
 * @type: RM_RPC_TYPE_REPLY or RM_RPC_TYPE_NOTIF.
 * @num_fragments: total number of fragments expected to be received.
 * @fragments_received: fragments received so far.
 * @reply: Fields used for request/reply sequences
 *            - reply.ret: Linux return code, error processing the connection
 *            - reply.seq: Sequence ID for the main message.
 *            - reply.rm_error: For request/reply sequences with standard replies
 *            - reply.seq_done: Signals caller that the RM reply has been received
 * @notification: Fields used for notifiations
 *            - notification.rm: Pointer to the RM that launched the connection
 *            - notification.work: Triggered when all fragments are received
 */
struct gh_rm_connection {
	void *payload;
	size_t size;
	__le32 msg_id;
	u8 type;

	u8 num_fragments;
	u8 fragments_received;

	union {
		struct {
			int ret;
			u16 seq;
			enum gh_rm_error rm_error;
			struct completion seq_done;
		} reply;

		struct {
			struct gh_rm *rm;
			struct work_struct work;
		} notification;
	};
};

/*
 * RPC accounting.  Message IDs are 0x5X0000NN; the low byte is plenty to tell
 * the calls this driver issues apart, and keeps the table small.
 */
#define GH_RM_STATS_BUCKETS	16

struct gh_rm_stats {
	u32 message_id;
	u64 count;
	u64 errors;
	u64 total_ns;
	u64 max_ns;
	u64 last_ns;
};

/*
 * Notifications are asynchronous: they are queued from the RX callback and
 * dispatched on an ordered workqueue.  Tracking the two halves separately
 * shows whether a slow guest is waiting on the RM or on our own queue.
 */
struct gh_rm_notif_stats {
	u64 received;
	u64 dropped_malformed;
	u64 queued;
	u64 queue_failed;
	u64 dispatched;
	u64 total_ns;
	u64 max_ns;
	u64 last_ns;
};

/**
 * struct gh_rm - private data for communicating w/Gunyah resource manager
 * @dev: pointer to RM platform device
 * @tx_ghrsc: message queue resource to TX to RM
 * @rx_ghrsc: message queue resource to RX from RM
 * @msgq: mailbox instance of TX/RX resources above
 * @msgq_client: mailbox client of above msgq
 * @active_rx_connection: ongoing gh_rm_connection for which we're receiving fragments
 * @last_tx_ret: return value of last mailbox tx
 * @call_xarray: xarray to allocate & lookup sequence IDs for Request/Response flows
 * @next_seq: next ID to allocate (for xa_alloc_cyclic)
 * @cache: cache for allocating Tx messages
 * @send_lock: synchronization to allow only one request to be sent at a time
 * @notif_wq: ordered workqueue used to deliver notifications
 * @nh: notifier chain for clients interested in RM notification messages
 * @miscdev: /dev/gunyah
 * @irq_domain: Domain to translate Gunyah hwirqs to Linux irqs
 * @pm_nb: Hibernation notifier
 * @pm_registered: Whether @pm_nb is currently registered
 * @adev: auxiliary device representing the RM
 * @stats_lock: Protects @stats and @notif_stats
 * @stats: Per-message RPC accounting, indexed by message-id low bits
 * @notif_stats: Notification queue/dispatch accounting
 */
struct gh_rm {
	struct device *dev;
	struct gh_resource tx_ghrsc;
	struct gh_resource rx_ghrsc;
	struct gh_msgq msgq;
	struct mbox_client msgq_client;
	struct gh_rm_connection *active_rx_connection;
	int last_tx_ret;

	struct xarray call_xarray;
	u32 next_seq;

	struct kmem_cache *cache;
	struct mutex send_lock;
	struct workqueue_struct *notif_wq;
	struct blocking_notifier_head nh;

	struct auxiliary_device adev;
	struct miscdevice miscdev;
	struct irq_domain *irq_domain;

	struct notifier_block pm_nb;
	bool pm_registered;

	spinlock_t stats_lock;
	struct gh_rm_stats stats[GH_RM_STATS_BUCKETS];
	struct gh_rm_notif_stats notif_stats;
};

/**
 * gh_rm_error_remap() - Remap Gunyah resource manager errors into a Linux error code
 * @rm_error: "Standard" return value from Gunyah resource manager
 */
static inline int gh_rm_error_remap(enum gh_rm_error rm_error)
{
	switch (rm_error) {
	case GH_RM_ERROR_OK:
		return 0;
	case GH_RM_ERROR_UNIMPLEMENTED:
		return -EOPNOTSUPP;
	case GH_RM_ERROR_NOMEM:
		return -ENOMEM;
	case GH_RM_ERROR_NORESOURCE:
		return -ENODEV;
	case GH_RM_ERROR_DENIED:
		return -EPERM;
	case GH_RM_ERROR_BUSY:
		return -EBUSY;
	case GH_RM_ERROR_INVALID:
	case GH_RM_ERROR_ARGUMENT_INVALID:
	case GH_RM_ERROR_HANDLE_INVALID:
	case GH_RM_ERROR_VALIDATE_FAILED:
	case GH_RM_ERROR_MAP_FAILED:
	case GH_RM_ERROR_MEM_INVALID:
	case GH_RM_ERROR_MEM_INUSE:
	case GH_RM_ERROR_MEM_RELEASED:
	case GH_RM_ERROR_VMID_INVALID:
	case GH_RM_ERROR_LOOKUP_FAILED:
	case GH_RM_ERROR_IRQ_INVALID:
	case GH_RM_ERROR_IRQ_INUSE:
	case GH_RM_ERROR_IRQ_RELEASED:
		return -EINVAL;
	default:
		return -EBADMSG;
	}
}

struct gh_irq_chip_data {
	u32 gh_virq;
};

static void *info_area;

static struct irq_chip gh_rm_irq_chip = {
	.name			= "Gunyah",
	.irq_enable		= irq_chip_enable_parent,
	.irq_disable		= irq_chip_disable_parent,
	.irq_ack		= irq_chip_ack_parent,
	.irq_mask		= irq_chip_mask_parent,
	.irq_mask_ack		= irq_chip_mask_ack_parent,
	.irq_unmask		= irq_chip_unmask_parent,
	.irq_eoi		= irq_chip_eoi_parent,
	.irq_set_affinity	= irq_chip_set_affinity_parent,
	.irq_set_type		= irq_chip_set_type_parent,
	.irq_set_wake		= irq_chip_set_wake_parent,
	.irq_set_vcpu_affinity	= irq_chip_set_vcpu_affinity_parent,
	.irq_retrigger		= irq_chip_retrigger_hierarchy,
	.irq_get_irqchip_state	= irq_chip_get_parent_state,
	.irq_set_irqchip_state	= irq_chip_set_parent_state,
	.flags			= IRQCHIP_SET_TYPE_MASKED |
				  IRQCHIP_SKIP_SET_WAKE |
				  IRQCHIP_MASK_ON_SUSPEND,
};

static int gh_rm_irq_domain_alloc(struct irq_domain *d, unsigned int virq, unsigned int nr_irqs,
				 void *arg)
{
	struct gh_irq_chip_data *chip_data, *spec = arg;
	struct irq_fwspec parent_fwspec = {};
	struct gh_rm *rm = d->host_data;
	u32 gh_virq = spec->gh_virq;
	int ret;

	if (nr_irqs != 1)
		return -EINVAL;

	chip_data = kzalloc(sizeof(*chip_data), GFP_KERNEL);
	if (!chip_data)
		return -ENOMEM;

	chip_data->gh_virq = gh_virq;

	ret = irq_domain_set_hwirq_and_chip(d, virq, chip_data->gh_virq, &gh_rm_irq_chip,
						chip_data);
	if (ret)
		goto err_free_irq_data;

	parent_fwspec.fwnode = d->parent->fwnode;
	ret = arch_gh_fill_irq_fwspec_params(chip_data->gh_virq, &parent_fwspec);
	if (ret) {
		dev_err(rm->dev, "virq translation failed %u: %d\n", chip_data->gh_virq, ret);
		goto err_free_irq_data;
	}

	ret = irq_domain_alloc_irqs_parent(d, virq, nr_irqs, &parent_fwspec);
	if (ret)
		goto err_free_irq_data;

	return ret;
err_free_irq_data:
	kfree(chip_data);
	return ret;
}

static void gh_rm_irq_domain_free_single(struct irq_domain *d, unsigned int virq)
{
	struct irq_data *irq_data;

	irq_data = irq_domain_get_irq_data(d, virq);
	if (!irq_data)
		return;

	kfree(irq_data->chip_data);
	irq_data->chip_data = NULL;
}

static void gh_rm_irq_domain_free(struct irq_domain *d, unsigned int virq, unsigned int nr_irqs)
{
	unsigned int i;

	for (i = 0; i < nr_irqs; i++)
		gh_rm_irq_domain_free_single(d, virq);
}

static const struct irq_domain_ops gh_rm_irq_domain_ops = {
	.alloc		= gh_rm_irq_domain_alloc,
	.free		= gh_rm_irq_domain_free,
};

struct gh_resource *gh_rm_alloc_resource(struct gh_rm *rm, struct gh_rm_hyp_resource *hyp_resource)
{
	struct gh_resource *ghrsc;
	int ret;

	ghrsc = kzalloc(sizeof(*ghrsc), GFP_KERNEL);
	if (!ghrsc)
		return NULL;

	ghrsc->type = hyp_resource->type;
	ghrsc->capid = le64_to_cpu(hyp_resource->cap_id);
	ghrsc->irq = IRQ_NOTCONNECTED;
	ghrsc->rm_label = le32_to_cpu(hyp_resource->resource_label);
	if (hyp_resource->virq && hyp_resource->virq != GH_RM_RESOURCE_NO_VIRQ) {
		struct gh_irq_chip_data irq_data = {
			.gh_virq = le32_to_cpu(hyp_resource->virq),
		};

		ret = irq_domain_alloc_irqs(rm->irq_domain, 1, NUMA_NO_NODE, &irq_data);
		if (ret < 0) {
			dev_err(rm->dev,
				"Failed to allocate interrupt for resource %d label: %d: %d\n",
				ghrsc->type, ghrsc->rm_label, ret);
			kfree(ghrsc);
			return NULL;
		} else {
			ghrsc->irq = ret;
		}
	}

	return ghrsc;
}

void gh_rm_free_resource(struct gh_resource *ghrsc)
{
	/* irq == IRQ_NOTCONNECTED means no mapping was ever created for it */
	if (ghrsc->irq != IRQ_NOTCONNECTED)
		irq_dispose_mapping(ghrsc->irq);
	kfree(ghrsc);
}

static int gh_rm_init_connection_payload(struct gh_rm_connection *connection, void *msg,
					size_t hdr_size, size_t msg_size)
{
	size_t max_buf_size, payload_size;
	struct gh_rm_rpc_hdr *hdr = msg;

	if (msg_size < hdr_size)
		return -EINVAL;

	payload_size = msg_size - hdr_size;

	connection->num_fragments = FIELD_GET(RM_RPC_FRAGMENTS_MASK, hdr->type);
	connection->fragments_received = 0;

	/* There's not going to be any payload, no need to allocate buffer. */
	if (!payload_size && !connection->num_fragments)
		return 0;

	if (connection->num_fragments > GH_RM_MAX_NUM_FRAGMENTS)
		return -EINVAL;

	max_buf_size = payload_size + (connection->num_fragments * GH_RM_MAX_MSG_SIZE);

	/*
	 * When the message has no continuation fragments the allocation is
	 * exactly the payload size and is fully overwritten below.  If
	 * fragments follow, keep the tail zeroed because notification
	 * payloads are handed to clients without a length.
	 */
	if (connection->num_fragments)
		connection->payload = kzalloc(max_buf_size, GFP_KERNEL);
	else
		connection->payload = kmalloc(max_buf_size, GFP_KERNEL);
	if (!connection->payload)
		return -ENOMEM;

	memcpy(connection->payload, msg + hdr_size, payload_size);
	connection->size = payload_size;
	return 0;
}

static void gh_rm_abort_connection(struct gh_rm *rm)
{
	switch (rm->active_rx_connection->type) {
	case RM_RPC_TYPE_REPLY:
		rm->active_rx_connection->reply.ret = -EIO;
		complete(&rm->active_rx_connection->reply.seq_done);
		break;
	case RM_RPC_TYPE_NOTIF:
		/*
		 * gh_rm_process_notif() took a reference on the device and the
		 * notification will never be queued, so drop it here.
		 */
		put_device(rm->active_rx_connection->notification.rm->dev);
		fallthrough;
	default:
		kfree(rm->active_rx_connection->payload);
		kfree(rm->active_rx_connection);
	}

	rm->active_rx_connection = NULL;
}

/*
 * Notifications are delivered to the notifier chain as a bare pointer, so the
 * handlers cannot tell how many bytes they may read.  Validate the payload
 * against the minimum size each known message ID carries before handing it
 * out; a longer payload is accepted because firmware may append data that the
 * kernel does not consume yet.
 */
static bool gh_rm_notif_payload_valid(u32 msg_id, const void *payload, size_t size)
{
	const struct gh_rm_vm_exited_payload *exited = payload;
	u32 reason_size;

	switch (msg_id) {
	case GH_RM_NOTIFICATION_VM_STATUS:
		return size >= sizeof(struct gh_rm_vm_status_payload);
	case GH_RM_NOTIFICATION_VM_EXITED:
		if (size < sizeof(*exited))
			return false;

		reason_size = min_t(u32, le32_to_cpu(exited->exit_reason_size),
				    GH_VM_MAX_EXIT_REASON_SIZE);
		return size - sizeof(*exited) >= reason_size;
	default:
		return true;
	}
}

static void gh_rm_notif_stat_inc(struct gh_rm *rm, u64 *counter)
{
	unsigned long flags;

	spin_lock_irqsave(&rm->stats_lock, flags);
	(*counter)++;
	spin_unlock_irqrestore(&rm->stats_lock, flags);
}

static void gh_rm_notif_work(struct work_struct *work)
{
	struct gh_rm_connection *connection = container_of(work, struct gh_rm_connection,
								notification.work);
	struct gh_rm *rm = connection->notification.rm;
	u32 msg_id = le32_to_cpu(connection->msg_id);
	u64 start_ns = ktime_get_ns();
	unsigned long flags;
	u64 elapsed;

	if (gh_rm_notif_payload_valid(msg_id, connection->payload, connection->size)) {
		blocking_notifier_call_chain(&rm->nh, msg_id, connection->payload);
	} else {
		dev_warn_ratelimited(rm->dev,
				     "Dropping malformed notification 0x%08x of %zu bytes\n",
				     msg_id, connection->size);
		gh_rm_notif_stat_inc(rm, &rm->notif_stats.dropped_malformed);
	}

	elapsed = ktime_get_ns() - start_ns;
	spin_lock_irqsave(&rm->stats_lock, flags);
	rm->notif_stats.dispatched++;
	rm->notif_stats.total_ns += elapsed;
	rm->notif_stats.last_ns = elapsed;
	if (elapsed > rm->notif_stats.max_ns)
		rm->notif_stats.max_ns = elapsed;
	spin_unlock_irqrestore(&rm->stats_lock, flags);

	put_device(rm->dev);
	kfree(connection->payload);
	kfree(connection);
}

static void gh_rm_process_notif(struct gh_rm *rm, void *msg, size_t msg_size)
{
	struct gh_rm_connection *connection;
	struct gh_rm_rpc_hdr *hdr = msg;
	int ret;

	if (rm->active_rx_connection)
		gh_rm_abort_connection(rm);

	connection = kzalloc(sizeof(*connection), GFP_KERNEL);
	if (!connection)
		return;

	connection->type = RM_RPC_TYPE_NOTIF;
	connection->msg_id = hdr->msg_id;

	gh_rm_notif_stat_inc(rm, &rm->notif_stats.received);

	get_device(rm->dev);
	connection->notification.rm = rm;
	INIT_WORK(&connection->notification.work, gh_rm_notif_work);

	ret = gh_rm_init_connection_payload(connection, msg, sizeof(*hdr), msg_size);
	if (ret) {
		dev_err(rm->dev, "Failed to initialize connection for notification: %d\n", ret);
		put_device(rm->dev);
		kfree(connection);
		return;
	}

	rm->active_rx_connection = connection;
}

static void gh_rm_process_reply(struct gh_rm *rm, void *msg, size_t msg_size)
{
	struct gh_rm_rpc_reply_hdr *reply_hdr = msg;
	struct gh_rm_connection *connection;
	u16 seq_id;

	seq_id = le16_to_cpu(reply_hdr->hdr.seq);
	connection = xa_load(&rm->call_xarray, seq_id);

	if (!connection || connection->msg_id != reply_hdr->hdr.msg_id)
		return;

	if (rm->active_rx_connection)
		gh_rm_abort_connection(rm);

	if (gh_rm_init_connection_payload(connection, msg, sizeof(*reply_hdr), msg_size)) {
		dev_err(rm->dev, "Failed to alloc connection buffer for sequence %d\n", seq_id);
		/* Send connection complete and error the client. */
		connection->reply.ret = -ENOMEM;
		complete(&connection->reply.seq_done);
		return;
	}

	connection->reply.rm_error = le32_to_cpu(reply_hdr->err_code);
	rm->active_rx_connection = connection;
}

static void gh_rm_process_cont(struct gh_rm *rm, struct gh_rm_connection *connection,
				void *msg, size_t msg_size)
{
	struct gh_rm_rpc_hdr *hdr = msg;
	size_t payload_size = msg_size - sizeof(*hdr);

	if (!rm->active_rx_connection)
		return;

	/*
	 * hdr->fragments and hdr->msg_id preserves the value from first reply
	 * or notif message. To detect mishandling, check it's still intact.
	 */
	if (connection->msg_id != hdr->msg_id ||
		connection->num_fragments != FIELD_GET(RM_RPC_FRAGMENTS_MASK, hdr->type)) {
		gh_rm_abort_connection(rm);
		return;
	}

	memcpy(connection->payload + connection->size, msg + sizeof(*hdr), payload_size);
	connection->size += payload_size;
	connection->fragments_received++;
}

static void gh_rm_try_complete_connection(struct gh_rm *rm)
{
	struct gh_rm_connection *connection = rm->active_rx_connection;

	if (!connection || connection->fragments_received != connection->num_fragments)
		return;

	switch (connection->type) {
	case RM_RPC_TYPE_REPLY:
		complete(&connection->reply.seq_done);
		break;
	case RM_RPC_TYPE_NOTIF:
		/*
		 * Use a single ordered workqueue so notifications are handled
		 * in the order the resource manager sent them.  Running them on
		 * the system workqueue could let a later notification (e.g. a
		 * VM_EXITED) overtake an earlier one (e.g. VM_STATUS).
		 */
		if (!queue_work(rm->notif_wq, &connection->notification.work)) {
			gh_rm_notif_stat_inc(rm, &rm->notif_stats.queue_failed);
			put_device(rm->dev);
			kfree(connection->payload);
			kfree(connection);
		} else {
			gh_rm_notif_stat_inc(rm, &rm->notif_stats.queued);
		}
		break;
	default:
		dev_err_ratelimited(rm->dev, "Invalid message type (%u) received\n",
					connection->type);
		gh_rm_abort_connection(rm);
		break;
	}

	rm->active_rx_connection = NULL;
}

static void gh_rm_msgq_rx_data(struct mbox_client *cl, void *mssg)
{
	struct gh_rm *rm = container_of(cl, struct gh_rm, msgq_client);
	struct gh_msgq_rx_data *rx_data = mssg;
	size_t msg_size = rx_data->length;
	void *msg = rx_data->data;
	struct gh_rm_rpc_hdr *hdr;

	if (msg_size < sizeof(*hdr) || msg_size > GH_MSGQ_MAX_MSG_SIZE)
		return;

	hdr = msg;
	if (hdr->api != RM_RPC_API) {
		dev_err(rm->dev, "Unknown RM RPC API version: %x\n", hdr->api);
		return;
	}

	switch (FIELD_GET(RM_RPC_TYPE_MASK, hdr->type)) {
	case RM_RPC_TYPE_NOTIF:
		gh_rm_process_notif(rm, msg, msg_size);
		break;
	case RM_RPC_TYPE_REPLY:
		gh_rm_process_reply(rm, msg, msg_size);
		break;
	case RM_RPC_TYPE_CONTINUATION:
		gh_rm_process_cont(rm, rm->active_rx_connection, msg, msg_size);
		break;
	default:
		dev_err(rm->dev, "Invalid message type (%lu) received\n",
			FIELD_GET(RM_RPC_TYPE_MASK, hdr->type));
		return;
	}

	gh_rm_try_complete_connection(rm);
}

static void gh_rm_msgq_tx_done(struct mbox_client *cl, void *mssg, int r)
{
	struct gh_rm *rm = container_of(cl, struct gh_rm, msgq_client);

	kmem_cache_free(rm->cache, mssg);
	rm->last_tx_ret = r;
}

static int gh_rm_send_request(struct gh_rm *rm, u32 message_id,
			      const void *req_buf, size_t req_buf_size,
			      struct gh_rm_connection *connection)
{
	size_t buf_size_remaining = req_buf_size;
	const void *req_buf_curr = req_buf;
	struct gh_msgq_tx_data *msg;
	struct gh_rm_rpc_hdr *hdr, hdr_template;
	u32 cont_fragments = 0;
	size_t payload_size;
	void *payload;
	int ret;

	if (req_buf_size > GH_RM_MAX_NUM_FRAGMENTS * GH_RM_MAX_MSG_SIZE) {
		dev_warn(rm->dev, "Limit (%lu bytes) exceeded for the maximum message size: %lu\n",
			GH_RM_MAX_NUM_FRAGMENTS * GH_RM_MAX_MSG_SIZE, req_buf_size);
		return -E2BIG;
	}

	if (req_buf_size)
		cont_fragments = (req_buf_size - 1) / GH_RM_MAX_MSG_SIZE;

	hdr_template.api = RM_RPC_API;
	hdr_template.type = FIELD_PREP(RM_RPC_TYPE_MASK, RM_RPC_TYPE_REQUEST) |
				FIELD_PREP(RM_RPC_FRAGMENTS_MASK, cont_fragments);
	hdr_template.seq = cpu_to_le16(connection->reply.seq);
	hdr_template.msg_id = cpu_to_le32(message_id);

	do {
		/* Header and payload are fully initialized below. */
		msg = kmem_cache_alloc(rm->cache, GFP_KERNEL);
		if (!msg) {
			ret = -ENOMEM;
			goto out;
		}

		/* Fill header */
		hdr = (struct gh_rm_rpc_hdr *)&msg->data[0];
		*hdr = hdr_template;

		/* Copy payload */
		payload = &msg->data[0] + sizeof(*hdr);
		payload_size = min(buf_size_remaining, GH_RM_MAX_MSG_SIZE);
		memcpy(payload, req_buf_curr, payload_size);
		req_buf_curr += payload_size;
		buf_size_remaining -= payload_size;

		/* Force the last fragment to immediately alert the receiver */
		msg->push = !buf_size_remaining;
		msg->length = sizeof(*hdr) + payload_size;

		ret = mbox_send_message(gh_msgq_chan(&rm->msgq), msg);
		if (ret < 0) {
			kmem_cache_free(rm->cache, msg);
			break;
		}

		if (rm->last_tx_ret) {
			ret = rm->last_tx_ret;
			break;
		}

		hdr_template.type = FIELD_PREP(RM_RPC_TYPE_MASK, RM_RPC_TYPE_CONTINUATION) |
					FIELD_PREP(RM_RPC_FRAGMENTS_MASK, cont_fragments);
	} while (buf_size_remaining);

out:
	return ret < 0 ? ret : 0;
}

/**
 * gh_rm_call: Achieve request-response type communication with RPC
 * @_rm: Pointer to Gunyah resource manager internal data
 * @message_id: The RM RPC message-id
 * @req_buf: Request buffer that contains the payload
 * @req_buf_size: Total size of the payload
 * @resp_buf: Pointer to a response buffer
 * @resp_buf_size: Size of the response buffer
 *
 * Make a request to the Resource Manager and wait for reply back. For a successful
 * response, the function returns the payload. The size of the payload is set in
 * resp_buf_size. The resp_buf must be freed by the caller when 0 is returned
 * and resp_buf_size != 0.
 *
 * req_buf should be not NULL for req_buf_size >0. If req_buf_size == 0,
 * req_buf *can* be NULL and no additional payload is sent.
 *
 * Context: Process context. Will sleep waiting for reply.
 * Return: 0 on success. <0 if error.
 */
static void gh_rm_stats_account(struct gh_rm *rm, u32 message_id, u64 elapsed_ns,
				int ret){
	struct gh_rm_stats *bucket = &rm->stats[message_id & (GH_RM_STATS_BUCKETS - 1)];
	unsigned long flags;

	spin_lock_irqsave(&rm->stats_lock, flags);
	/* A bucket is only ever reused by a message with the same low bits. */
	if (!bucket->count)
		bucket->message_id = message_id;
	bucket->count++;
	if (ret)
		bucket->errors++;
	bucket->total_ns += elapsed_ns;
	bucket->last_ns = elapsed_ns;
	if (elapsed_ns > bucket->max_ns)
		bucket->max_ns = elapsed_ns;
	spin_unlock_irqrestore(&rm->stats_lock, flags);
}

int gh_rm_call(void *_rm, u32 message_id, const void *req_buf, size_t req_buf_size,
		void **resp_buf, size_t *resp_buf_size)
{
	struct gh_rm *rm = _rm;
	struct gh_rm_connection *connection;
	u64 start_ns, elapsed_ns;
	u32 seq_id;
	int ret;

	/* message_id 0 is reserved. req_buf_size implies req_buf is not NULL */
	if (!rm || !message_id || (!req_buf && req_buf_size))
		return -EINVAL;


	connection = kzalloc(sizeof(*connection), GFP_KERNEL);
	if (!connection)
		return -ENOMEM;

	connection->type = RM_RPC_TYPE_REPLY;
	connection->msg_id = cpu_to_le32(message_id);

	init_completion(&connection->reply.seq_done);

	/* Allocate a new seq number for this connection */
	ret = xa_alloc_cyclic(&rm->call_xarray, &seq_id, connection, xa_limit_16b, &rm->next_seq,
				GFP_KERNEL);
	if (ret < 0)
		goto free;
	connection->reply.seq = lower_16_bits(seq_id);

	/* Send the request to the Resource Manager */
	mutex_lock(&rm->send_lock);
	start_ns = ktime_get_ns();
	ret = gh_rm_send_request(rm, message_id, req_buf, req_buf_size, connection);
	if (ret < 0)
		goto out;

	/*
	 * Wait for response.  This used to be an unconditional
	 * wait_for_completion(): if the RM never answers (or the reply is lost
	 * because a later fragment got misrouted) the calling task blocks in D
	 * state forever, and because every caller holds rm->send_lock no other
	 * RPC can make progress either.  Userspace then cannot even kill the
	 * crosvm process.  Bound the wait instead; callers already handle an
	 * error return by rolling back.
	 */
	if (!wait_for_completion_timeout(&connection->reply.seq_done,
					 msecs_to_jiffies(GH_RM_CALL_TIMEOUT_MS))) {
		dev_warn(rm->dev, "RM did not reply to message %08x within %u ms\n",
			 message_id, GH_RM_CALL_TIMEOUT_MS);
		/*
		 * The connection may still be the one RM is filling fragments
		 * into; drop it so a late reply does not write into memory we
		 * are about to free.
		 */
		if (rm->active_rx_connection == connection)
			gh_rm_abort_connection(rm);
		ret = -ETIMEDOUT;
		kfree(connection->payload);
		goto out;
	}

	/* Check for internal (kernel) error waiting for the response */
	if (connection->reply.ret) {
		ret = connection->reply.ret;
		kfree(connection->payload);
		goto out;
	}

	/* Got a response, did resource manager give us an error? */
	if (connection->reply.rm_error != GH_RM_ERROR_OK) {
		dev_warn(rm->dev, "RM rejected message %08x. Error: %d\n", message_id,
			connection->reply.rm_error);
		ret = gh_rm_error_remap(connection->reply.rm_error);
		kfree(connection->payload);
		goto out;
	}

	/* Everything looks good, return the payload */
	if (resp_buf_size)
		*resp_buf_size = connection->size;
	if (connection->size && resp_buf)
		*resp_buf = connection->payload;
	else {
		/* kfree in case RM sent us multiple fragments but never any data in
		 * those fragments. We would've allocated memory for it, but connection->size == 0
		 */
		kfree(connection->payload);
	}

out:
	mutex_unlock(&rm->send_lock);
	xa_erase(&rm->call_xarray, connection->reply.seq);
	elapsed_ns = ktime_get_ns() - start_ns;
	gh_rm_stats_account(rm, message_id, elapsed_ns, ret);
	trace_gh_rm_call(message_id, ret, elapsed_ns);
free:
	kfree(connection);
	return ret;
}
EXPORT_SYMBOL_GPL(gh_rm_call);

#if IS_ENABLED(CONFIG_DEBUG_FS)
void gh_rm_stats_dump(struct gh_rm *rm, struct seq_file *s)
{
	struct gh_rm_notif_stats notif;
	unsigned long flags;
	int i;

	seq_puts(s, "RPC (synchronous request/reply):\n");
	seq_puts(s, "  message     count  errors  avg_us  max_us  last_us\n");
	spin_lock_irqsave(&rm->stats_lock, flags);
	for (i = 0; i < GH_RM_STATS_BUCKETS; i++) {
		const struct gh_rm_stats *b = &rm->stats[i];
		u64 avg_us;

		if (!b->count)
			continue;

		avg_us = div_u64(b->total_ns, b->count) / NSEC_PER_USEC;
		seq_printf(s, "  %#010x %6llu %7llu %7llu %7llu %7llu\n",
			   b->message_id, b->count, b->errors, avg_us,
			   div_u64(b->max_ns, NSEC_PER_USEC),
			   div_u64(b->last_ns, NSEC_PER_USEC));
	}
	notif = rm->notif_stats;
	spin_unlock_irqrestore(&rm->stats_lock, flags);

	seq_puts(s, "\nNotifications (asynchronous, ordered workqueue):\n");
	seq_printf(s, "  received:          %llu\n", notif.received);
	seq_printf(s, "  queued:            %llu\n", notif.queued);
	seq_printf(s, "  queue failures:    %llu\n", notif.queue_failed);
	seq_printf(s, "  dispatched:        %llu\n", notif.dispatched);
	seq_printf(s, "  malformed dropped: %llu\n", notif.dropped_malformed);
	if (notif.dispatched) {
		seq_printf(s, "  dispatch avg/max:  %llu/%llu us\n",
			   div_u64(notif.total_ns, notif.dispatched) / NSEC_PER_USEC,
			   div_u64(notif.max_ns, NSEC_PER_USEC));
		seq_printf(s, "  dispatch last:     %llu us\n",
			   div_u64(notif.last_ns, NSEC_PER_USEC));
	}
	if (notif.received != notif.dispatched + notif.dropped_malformed)
		seq_printf(s, "  in flight:         %llu\n",
			   notif.received - notif.dispatched - notif.dropped_malformed);
}
#endif


int gh_rm_notifier_register(void *_rm, struct notifier_block *nb)
{
	struct gh_rm *rm = _rm;

	return blocking_notifier_chain_register(&rm->nh, nb);
}
EXPORT_SYMBOL_GPL(gh_rm_notifier_register);

int gh_rm_notifier_unregister(void *_rm, struct notifier_block *nb)
{
	struct gh_rm *rm = _rm;

	return blocking_notifier_chain_unregister(&rm->nh, nb);
}
EXPORT_SYMBOL_GPL(gh_rm_notifier_unregister);

struct device *gh_rm_get(struct gh_rm *rm)
{
	return get_device(rm->miscdev.this_device);
}
EXPORT_SYMBOL_GPL(gh_rm_get);

void gh_rm_put(struct gh_rm *rm)
{
	put_device(rm->miscdev.this_device);
}
EXPORT_SYMBOL_GPL(gh_rm_put);

static long gh_dev_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct miscdevice *miscdev = filp->private_data;
	struct gh_rm *rm = container_of(miscdev, struct gh_rm, miscdev);

	return gh_dev_vm_mgr_ioctl(rm, cmd, arg);
}

static const struct file_operations gh_dev_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= gh_dev_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.llseek		= noop_llseek,
};

static void gh_adev_release(struct device *dev)
{
	/* no-op */
}

static int gh_adev_init(struct gh_rm *rm, const char *name)
{
	struct auxiliary_device *adev = &rm->adev;
	int ret = 0;

	adev->name = name;
	adev->dev.parent = rm->dev;
	adev->dev.release = gh_adev_release;
	ret = auxiliary_device_init(adev);
	if (ret)
		return ret;

	ret = auxiliary_device_add(adev);
	if (ret) {
		auxiliary_device_uninit(adev);
		return ret;
	}

	return ret;
}

static int gh_msgq_platform_probe_direction(struct platform_device *pdev, bool tx,
					    struct gh_resource *ghrsc)
{
	struct device_node *node = pdev->dev.of_node;
	int ret;
	int idx = tx ? 0 : 1;

	ghrsc->type = tx ? GH_RESOURCE_TYPE_MSGQ_TX : GH_RESOURCE_TYPE_MSGQ_RX;

	ghrsc->irq = platform_get_irq(pdev, idx);
	if (ghrsc->irq < 0) {
		dev_err(&pdev->dev, "Failed to get irq%d: %d\n", idx, ghrsc->irq);
		return ghrsc->irq;
	}

	ret = of_property_read_u64_index(node, "reg", idx, &ghrsc->capid);
	if (ret) {
		dev_err(&pdev->dev, "Failed to get capid%d: %d\n", idx, ret);
		return ret;
	}

	return 0;
}

static int gh_identify(void)
{
	struct gh_hypercall_hyp_identify_resp gh_api;

	if (!arch_is_gh_guest())
		return -ENODEV;

	gh_hypercall_hyp_identify(&gh_api);

	pr_info("Running under Gunyah hypervisor %llx/v%u\n",
		FIELD_GET(GH_API_INFO_VARIANT_MASK, gh_api.api_info),
		gh_api_version(&gh_api));

	/* We might move this out to individual drivers if there's ever an API version bump */
	if (gh_api_version(&gh_api) != GH_API_V1) {
		pr_info("Unsupported Gunyah version: %u\n", gh_api_version(&gh_api));
		return -ENODEV;
	}

	return 0;
}

static void *gh_rm_get_info(enum gh_info_owner owner, u16 id, size_t *size)
{
	struct gh_info_desc *desc = info_area;
	__le16 le_owner = cpu_to_le16(owner);
	__le16 le_id = cpu_to_le16(id);

	if (!desc)
		return ERR_PTR(-ENOENT);
	for (desc = info_area; le32_to_cpu(desc->offset); desc++) {
		if (!(le32_to_cpu(desc->flags) & INFO_DESC_VALID))
			continue;

		/* No speculative reads to owner and id unless the descriptor is valid */
		mb();

		if (le_owner == desc->owner && le_id == desc->id) {
			if (size)
				*size = le32_to_cpu(desc->size);
			return info_area + le32_to_cpu(desc->offset);
		}
	}
	return ERR_PTR(-ENOENT);
}

static int gh_rm_hibernation_restore(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct gh_rm *rm;
	struct gh_rm_info *info;
	size_t info_size;
	unsigned long info_ipa;
	struct gh_irq_chip_data irq_data;
	int ret;

	rm = container_of(nb, struct gh_rm, pm_nb);

	switch (action) {
	case PM_HIBERNATION_PREPARE:
		/* Cleanup stale data from pre-hibernation */
		gh_msgq_remove(&rm->msgq);
		irq_dispose_mapping(rm->tx_ghrsc.irq);
		irq_dispose_mapping(rm->rx_ghrsc.irq);
		break;
	case PM_POST_HIBERNATION:
		/* Fetch the latest RM info from addrspace info area */
		ret = gh_hypercall_addrspace_find_info_area(&info_ipa, &info_size);
		if (gh_error_remap(ret)) {
			dev_info(rm->dev, "Failed to find addrspace info area\n");
			return NOTIFY_BAD;
		}

		info_area = memremap(info_ipa, info_size, MEMREMAP_WB);
		if (!info_area) {
			dev_err(rm->dev, "Failed to map addrspace info area\n");
			return NOTIFY_BAD;
		}

		info = gh_rm_get_info(GH_INFO_OWNER_RM, 0, &info_size);
		if (IS_ERR_OR_NULL(info) || info_size != sizeof(*info))
			goto err;

		/* Reinitialize with the fresh RM information */
		rm->tx_ghrsc.type = GH_RESOURCE_TYPE_MSGQ_TX;
		rm->tx_ghrsc.capid = le64_to_cpu(info->tx_msgq_cap);
		irq_data.gh_virq = le32_to_cpu(info->tx_msgq_irq);
		ret = irq_domain_alloc_irqs(rm->irq_domain, 1, NUMA_NO_NODE, &irq_data);
		if (ret <= 0)
			goto err;
		rm->tx_ghrsc.irq = ret;

		rm->rx_ghrsc.type = GH_RESOURCE_TYPE_MSGQ_RX;
		rm->rx_ghrsc.capid = le64_to_cpu(info->rx_msgq_cap);
		irq_data.gh_virq = le32_to_cpu(info->rx_msgq_irq);
		ret = irq_domain_alloc_irqs(rm->irq_domain, 1, NUMA_NO_NODE, &irq_data);
		if (ret <= 0)
			goto err;
		rm->rx_ghrsc.irq = ret;

		ret = gh_msgq_init(rm->dev, &rm->msgq, &rm->msgq_client,
				   &rm->tx_ghrsc, &rm->rx_ghrsc);
		if (ret)
			goto err;

		memunmap(info_area);
		info_area = NULL;
		break;
	default:
		return NOTIFY_DONE;
	}

	return NOTIFY_OK;

err:
	memunmap(info_area);
	info_area = NULL;
	return NOTIFY_BAD;
}

static int gh_rm_drv_probe(struct platform_device *pdev)
{
	struct irq_domain *parent_irq_domain;
	struct device_node *parent_irq_node;
	struct gh_msgq_tx_data *msg;
	struct gh_rm *rm;
	unsigned long info_ipa;
	size_t info_size;
	int ret;

	ret = gh_identify();
	if (ret)
		return ret;

	rm = devm_kzalloc(&pdev->dev, sizeof(*rm), GFP_KERNEL);
	if (!rm)
		return -ENOMEM;

	platform_set_drvdata(pdev, rm);
	rm->dev = &pdev->dev;

	mutex_init(&rm->send_lock);
	spin_lock_init(&rm->stats_lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&rm->nh);
	xa_init_flags(&rm->call_xarray, XA_FLAGS_ALLOC);
	rm->cache = kmem_cache_create("gh_rm", struct_size(msg, data, GH_MSGQ_MAX_MSG_SIZE), 0,
		SLAB_HWCACHE_ALIGN, NULL);
	if (!rm->cache)
		return -ENOMEM;

	/*
	 * Notifications are serialized through their own ordered workqueue so
	 * that they are processed in the order the RM sent them.
	 */
	rm->notif_wq = alloc_ordered_workqueue("gh_rm_notif", WQ_MEM_RECLAIM);
	if (!rm->notif_wq) {
		ret = -ENOMEM;
		goto err_cache;
	}

	/*
	 * The VM release path queues work that talks to this same resource
	 * manager. Set its workqueue up here so it exists before any VM can be
	 * created, and tear it down after the last one is gone.
	 */
	ret = gh_vm_free_wq_setup();
	if (ret)
		goto err_wq;

	ret = gh_msgq_platform_probe_direction(pdev, true, &rm->tx_ghrsc);
	if (ret)
		goto err_wq;

	ret = gh_msgq_platform_probe_direction(pdev, false, &rm->rx_ghrsc);
	if (ret)
		goto err_wq;

	rm->msgq_client.dev = &pdev->dev;
	rm->msgq_client.tx_block = true;
	rm->msgq_client.rx_callback = gh_rm_msgq_rx_data;
	rm->msgq_client.tx_done = gh_rm_msgq_tx_done;

	ret = gh_msgq_init(&pdev->dev, &rm->msgq, &rm->msgq_client, &rm->tx_ghrsc, &rm->rx_ghrsc);
	if (ret)
		goto err_wq;

	parent_irq_node = of_irq_find_parent(pdev->dev.of_node);
	if (!parent_irq_node) {
		dev_err(&pdev->dev, "Failed to find interrupt parent of resource manager\n");
		ret = -ENODEV;
		goto err_msgq;
	}

	parent_irq_domain = irq_find_host(parent_irq_node);
	if (!parent_irq_domain) {
		dev_err(&pdev->dev, "Failed to find interrupt parent domain of resource manager\n");
		ret = -ENODEV;
		goto err_msgq;
	}

	rm->irq_domain = irq_domain_create_hierarchy(parent_irq_domain, 0, 0,
							of_fwnode_handle(pdev->dev.of_node),
							&gh_rm_irq_domain_ops, NULL);
	if (!rm->irq_domain) {
		dev_err(&pdev->dev, "Failed to add irq domain\n");
		ret = -ENODEV;
		goto err_msgq;
	}
	rm->irq_domain->host_data = rm;

	rm->miscdev.parent = &pdev->dev;
	rm->miscdev.name = "gunyah";
	rm->miscdev.minor = MISC_DYNAMIC_MINOR;
	rm->miscdev.fops = &gh_dev_fops;

	ret = misc_register(&rm->miscdev);
	if (ret)
		goto err_irq_domain;

	ret = gh_adev_init(rm, "gh_rm_core");
	if (ret) {
		dev_err(&pdev->dev, "Failed to add gh_rm_core device\n");
		goto err_misc_device;
	}

	/*
	 * Register the hibernation notifier last: at this point every piece of
	 * state it may touch (msgq, irq domain, cache) has been initialized,
	 * so a failure anywhere above cannot leave a notifier pointing at a
	 * partially set up RM.
	 */
	ret = gh_hypercall_addrspace_find_info_area(&info_ipa, &info_size);
	if (!gh_error_remap(ret)) {
		/* Addrspace info area is supported by Gunyah Hypervisor */
		rm->pm_nb.notifier_call = gh_rm_hibernation_restore;
		ret = register_pm_notifier(&rm->pm_nb);
		if (ret)
			dev_err(&pdev->dev, "Failed to register pm notifier\n");
		else
			rm->pm_registered = true;
	} else {
		dev_info(rm->dev, "Addrspace info area is not supported\n");
	}

	return 0;

err_misc_device:
	misc_deregister(&rm->miscdev);
err_irq_domain:
	irq_domain_remove(rm->irq_domain);
err_msgq:
	gh_msgq_remove(&rm->msgq);
err_wq:
	gh_vm_free_wq_teardown();
	destroy_workqueue(rm->notif_wq);
err_cache:
	kmem_cache_destroy(rm->cache);
	return ret;
}

static void gh_rm_drv_remove(struct platform_device *pdev)
{
	struct gh_rm *rm = platform_get_drvdata(pdev);

	if (rm->pm_registered)
		unregister_pm_notifier(&rm->pm_nb);
	auxiliary_device_delete(&rm->adev);
	auxiliary_device_uninit(&rm->adev);
	misc_deregister(&rm->miscdev);
	irq_domain_remove(rm->irq_domain);
	gh_msgq_remove(&rm->msgq);
	gh_vm_free_wq_teardown();
	destroy_workqueue(rm->notif_wq);
	kmem_cache_destroy(rm->cache);
}

static const struct of_device_id gh_rm_of_match[] = {
	{ .compatible = "gunyah-resource-manager" },
	{}
};
MODULE_DEVICE_TABLE(of, gh_rm_of_match);

static struct platform_driver gh_rm_driver = {
	.probe = gh_rm_drv_probe,
	.remove = gh_rm_drv_remove,
	.driver = {
		.name = "gh_rsc_mgr",
		.of_match_table = gh_rm_of_match,
	},
};
module_platform_driver(gh_rm_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Gunyah Resource Manager Driver");
