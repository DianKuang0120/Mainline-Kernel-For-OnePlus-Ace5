// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

/*
 * In-kernel emulation of a 16550 UART for Gunyah guests.
 *
 * Guests normally reach the console through a virtio-console or a userspace
 * UART emulation.  With `--serial type=stdout` crosvm traps every access to
 * 0x3f8..0x3ff and exits to userspace: a booting Ubuntu logs roughly 7500
 * writes to THR and 7400 reads of LSR, i.e. ~15k VM exits for one boot.
 *
 * This handler answers those accesses inside the kernel instead.  It is
 * deliberately small: it models transmit only (the guest never sends us
 * input), so RBR always reads 0 and the receive-status bits stay clear.  LSR
 * always reports "transmit holding register empty", which is what makes the
 * guest's polling loop converge after a single read.
 */

#define pr_fmt(fmt) "gh_uart: " fmt

#include <linux/gunyah.h>
#include <linux/gunyah_vm_mgr.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/serial_reg.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "vm_mgr.h"

/* Offsets from the base of a PC-compatible 16550 */
/* Register offsets come from <linux/serial_reg.h>: UART_*_... */
#define GH_UART_SIZE	8

/* LSR reported while transmitting: both holding and shift register empty */
#define GH_UART_LSR_READY	(UART_LSR_THRE | UART_LSR_TEMT)

struct gh_uart {
	struct gh_vm_io_handler io;
	u8 ier;
	u8 lcr;		/* DLAB bit selects divisor latch access */
	u8 mcr;
	u8 scr;
	u8 fcr;
	spinlock_t lock;
	/* Coalesce transmit bytes so a boot log costs one printk, not 7k */
	char buf[256];
	size_t len;
};

static void gh_uart_flush_locked(struct gh_uart *u)
{
	if (!u->len)
		return;
	pr_info("%.*s", (int)u->len, u->buf);
	u->len = 0;
}

static int gh_uart_read(struct gh_vm_io_handler *io, u64 addr, u32 len, u64 *data)
{
	struct gh_uart *u = container_of(io, struct gh_uart, io);
	const u64 off = addr - io->addr;
	unsigned long flags;
	u64 val = 0;

	spin_lock_irqsave(&u->lock, flags);

	if (u->lcr & BIT(7)) {
		/* DLAB set: divisor latch; the guest only ever computes baud */
		val = off == 0 ? 1 : 0;
		goto out;
	}

	switch (off) {
	case UART_RX:
		/* Transmit-only: no input is ever queued */
		val = 0;
		break;
	case UART_IIR:
		val = UART_IIR_NO_INT | (u->fcr ? UART_IIR_FIFO_ENABLED : 0);
		break;
	case UART_LSR:
		val = GH_UART_LSR_READY;
		break;
	case UART_MSR:
		/* CTS | DSR | DCD, so a modem-status poll never blocks */
		val = BIT(4) | BIT(5) | BIT(7);
		break;
	case UART_SCR:
		val = u->scr;
		break;
	default:
		/* IER/LCR/MCR are write-only registers on real hardware */
		val = 0;
		break;
	}

out:
	spin_unlock_irqrestore(&u->lock, flags);
	*data = val;
	return 0;
}

static int gh_uart_write(struct gh_vm_io_handler *io, u64 addr, u32 len, u64 data)
{
	struct gh_uart *u = container_of(io, struct gh_uart, io);
	const u64 off = addr - io->addr;
	unsigned long flags;

	spin_lock_irqsave(&u->lock, flags);

	if (u->lcr & BIT(7)) {
		/* Divisor latch write; we ignore the programmed baud rate */
		spin_unlock_irqrestore(&u->lock, flags);
		return 0;
	}

	switch (off) {
	case UART_TX:
		if (u->len == sizeof(u->buf))
			gh_uart_flush_locked(u);
		u->buf[u->len++] = data & 0xff;
		break;
	case UART_IER:
		u->ier = data & 0x0f;
		break;
	case UART_FCR:
		u->fcr = data & 0xff;
		break;
	case UART_LCR:
		u->lcr = data & 0xff;
		break;
	case UART_MCR:
		u->mcr = data & 0xff;
		break;
	case UART_SCR:
		u->scr = data & 0xff;
		break;
	default:
		break;
	}

	spin_unlock_irqrestore(&u->lock, flags);
	return 0;
}

static struct gh_vm_io_handler_ops gh_uart_ops = {
	.read = gh_uart_read,
	.write = gh_uart_write,
};

int gh_uart_attach(struct gh_vm *ghvm, u64 base)
{
	struct gh_uart *u;
	int ret;

	if (ghvm->uart)
		return -EEXIST;

	u = kzalloc(sizeof(*u), GFP_KERNEL);
	if (!u)
		return -ENOMEM;

	spin_lock_init(&u->lock);
	u->io.addr = base;
	u->io.size = GH_UART_SIZE;
	u->io.ops = &gh_uart_ops;

	ret = gh_vm_add_io_handler(ghvm, &u->io);
	if (ret) {
		kfree(u);
		return ret;
	}

	ghvm->uart = u;
	pr_info("emulating 16550 at %#llx-%#llx in-kernel\n",
		base, base + GH_UART_SIZE - 1);
	return 0;
}

void gh_uart_detach(struct gh_vm *ghvm)
{
	struct gh_uart *u = ghvm->uart;

	if (!u)
		return;

	ghvm->uart = NULL;
	gh_vm_remove_io_handler(ghvm, &u->io);

	/* Flush whatever is still buffered before the device goes away */
	spin_lock_irq(&u->lock);
	gh_uart_flush_locked(u);
	spin_unlock_irq(&u->lock);
	kfree(u);
}
