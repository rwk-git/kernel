/* SPDX-License-Identifier: GPL-2.0 */
/*
 * sudma: ubcore provider for the QEMU "ub-sudma" software UDMA device.
 *
 * Copyright (c) 2026 Rick Wertenbroek
 */

#ifndef SUDMA_H
#define SUDMA_H

#include <linux/idr.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/spinlock.h>
#include <ub/urma/ubcore_types.h>
#include <ub/urma/ubcore_api.h>
#include <ub/urma/ubcore_uapi.h>
#include <ub/urma/ubcore_opcode.h>

#include "sudma_abi.h"

#define SUDMA_DRV_NAME		"sudma"
#define SUDMA_EQ_LOG		10
#define SUDMA_MAX_DEPTH		(1u << 15)
/* jetty, jfs and jfr ids below this are reserved for well-known jetties */
#define SUDMA_ID_MIN		64

/* A ring in the kernel (kva) or in user memory (umem) */
struct sudma_ring {
	void *kva;
	dma_addr_t kdma;
	size_t size;
	struct ubcore_umem *umem;
	u8 log_depth;
	u8 entry_shift;
};

enum sudma_sq_owner {
	SUDMA_OWNER_JFS,
	SUDMA_OWNER_JETTY,
};

/* A device send queue, used by a jfs or a jetty */
struct sudma_sq {
	u32 qid;
	u32 id;			/* jfs or jetty id */
	enum sudma_sq_owner owner;
	struct sudma_ring ring;
	spinlock_t lock;	/* kernel post */
	u32 pi;
	u32 max_sge;
	u32 max_inline;
};

struct sudma_ucontext {
	struct ubcore_ucontext base;
};

struct sudma_token_id {
	struct ubcore_token_id base;
};

struct sudma_jfc {
	struct ubcore_jfc base;
	u32 qid;
	struct sudma_ring ring;
	spinlock_t lock;	/* kernel poll */
	u32 ci;
};

struct sudma_jfs {
	struct ubcore_jfs base;
	struct sudma_sq sq;
};

struct sudma_jfr {
	struct ubcore_jfr base;
	u32 qid;		/* device rq */
	struct sudma_ring ring;
	spinlock_t lock;	/* kernel post */
	u32 pi;
	u32 max_sge;
};

struct sudma_jetty {
	struct ubcore_jetty base;
	struct sudma_sq sq;
	struct sudma_jfr *jfr;
};

/* A registered (local) or imported (remote) segment */
struct sudma_seg {
	struct ubcore_target_seg base;
	bool imported;
	u32 token_value;
	struct ubcore_umem *umem;	/* user memory */
	struct page **kpages;		/* kernel memory */
	dma_addr_t *kdma;
	u32 nr_kpages;
};

struct sudma_dev {
	struct ubcore_device ub_dev;
	struct pci_dev *pdev;
	void __iomem *regs;
	void __iomem *db;
	resource_size_t db_phys;
	int irq;

	u32 max_jfc, max_sq, max_rq, max_seg, max_sge, max_msg;
	u32 max_target, max_inline;
	u8 eid[16];

	struct mutex cmd_lock;
	struct sudma_cmd *cmd;
	dma_addr_t cmd_dma;

	struct sudma_eqe *eq;
	dma_addr_t eq_dma;
	u32 eq_ci;

	struct ida jfc_ida, sq_ida, rq_ida, id_ida, token_ida;

	/* lookup by device id, for events and mmap; under @lock */
	spinlock_t lock;
	struct sudma_jfc **jfc_tbl;
	struct sudma_sq **sq_tbl;
	struct sudma_jfr **rq_tbl;
	struct ubcore_ucontext **sq_uctx, **rq_uctx, **jfc_uctx;
};

static inline struct sudma_dev *to_sdev(struct ubcore_device *d)
{
	return container_of(d, struct sudma_dev, ub_dev);
}

/* sudma_main.c */
int sudma_cmd(struct sudma_dev *sdev, struct sudma_cmd *c);
int sudma_ring_cmd(struct sudma_dev *sdev, u32 opcode, u32 id,
		   struct sudma_ring *r, u64 a0, u64 a1);
void sudma_db(struct sudma_dev *sdev, u32 page, u32 val);
int sudma_seg_cmd(struct sudma_dev *sdev, u32 token_id, u64 va, u64 len,
		  u32 token, u32 access, struct ubcore_umem *umem,
		  dma_addr_t *kpages, u32 nr_kpages);
int sudma_query_device_attr(struct ubcore_device *dev,
			    struct ubcore_device_attr *attr);
int sudma_query_device_status(struct ubcore_device *dev,
			      struct ubcore_device_status *status);
int sudma_config_device(struct ubcore_device *dev,
			struct ubcore_device_cfg *cfg);

/* sudma_verbs.c */
extern struct ubcore_ops sudma_ops;

/* sudma_dp.c */
int sudma_post_jfs_wr(struct ubcore_jfs *jfs, struct ubcore_jfs_wr *wr,
		      struct ubcore_jfs_wr **bad_wr);
int sudma_post_jetty_send_wr(struct ubcore_jetty *jetty,
			     struct ubcore_jfs_wr *wr,
			     struct ubcore_jfs_wr **bad_wr);
int sudma_post_jfr_wr(struct ubcore_jfr *jfr, struct ubcore_jfr_wr *wr,
		      struct ubcore_jfr_wr **bad_wr);
int sudma_post_jetty_recv_wr(struct ubcore_jetty *jetty,
			     struct ubcore_jfr_wr *wr,
			     struct ubcore_jfr_wr **bad_wr);
int sudma_poll_jfc(struct ubcore_jfc *jfc, int cr_cnt, struct ubcore_cr *cr);
int sudma_rearm_jfc(struct ubcore_jfc *jfc, bool solicited_only);

#endif /* SUDMA_H */
