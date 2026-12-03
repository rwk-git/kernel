// SPDX-License-Identifier: GPL-2.0
/*
 * sudma: ubcore provider for the QEMU "ub-sudma" software UDMA device.
 *
 * PCI probe, device commands, the event queue and ubcore registration.
 * The device interface is in sudma_abi.h (a copy of QEMU's
 * include/hw/ub/sudma_abi.h).
 *
 * Copyright (c) 2026 Rick Wertenbroek
 */

#define pr_fmt(fmt) "sudma: " fmt

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include "sudma.h"

static DEFINE_IDA(sudma_dev_ida);

int sudma_cmd(struct sudma_dev *sdev, struct sudma_cmd *c)
{
	u32 status;

	mutex_lock(&sdev->cmd_lock);
	memcpy(sdev->cmd, c, sizeof(*c));
	sdev->cmd->status = 0;
	writel(lower_32_bits(sdev->cmd_dma),
	       sdev->regs + SUDMA_REG_CMD_ADDR_LO);
	writel(upper_32_bits(sdev->cmd_dma),
	       sdev->regs + SUDMA_REG_CMD_ADDR_HI);
	writel(1, sdev->regs + SUDMA_REG_CMD_DOORBELL);
	status = readl(sdev->regs + SUDMA_REG_CMD_STATUS);
	mutex_unlock(&sdev->cmd_lock);
	if (status)
		dev_dbg(&sdev->pdev->dev, "command %u id %u failed: %u\n",
			c->opcode, c->id, status);
	return -(int)status;
}

/*
 * Build the page list of @r (or of the user memory @umem/@kdma pages) in a
 * DMA buffer and run a command that takes it.
 */
static int sudma_pages_cmd(struct sudma_dev *sdev, struct sudma_cmd *c,
			   struct ubcore_umem *umem, dma_addr_t kdma,
			   size_t size, dma_addr_t *kpages, u32 nr_kpages)
{
	struct device *dev = &sdev->pdev->dev;
	struct scatterlist *sg;
	dma_addr_t list_dma;
	u32 nr = 0, cap;
	__le64 *list;
	int i, ret;

	if (umem)
		cap = DIV_ROUND_UP(umem->length + (umem->va & ~PAGE_MASK),
				   SUDMA_PAGE_SIZE) + 1;
	else if (kpages)
		cap = nr_kpages * (PAGE_SIZE / SUDMA_PAGE_SIZE);
	else
		cap = DIV_ROUND_UP(size, SUDMA_PAGE_SIZE);
	list = dma_alloc_coherent(dev, cap * sizeof(*list), &list_dma,
				  GFP_KERNEL);
	if (!list)
		return -ENOMEM;

	if (umem) {
		for_each_sg(umem->sg_head.sgl, sg, umem->nmap, i) {
			dma_addr_t a = sg_dma_address(sg);
			unsigned int len = sg_dma_len(sg);
			unsigned int off;

			for (off = 0; off < len && nr < cap;
			     off += SUDMA_PAGE_SIZE)
				list[nr++] = cpu_to_le64(a + off);
		}
	} else if (kpages) {
		for (i = 0; i < nr_kpages; i++) {
			unsigned int off;

			for (off = 0; off < PAGE_SIZE; off += SUDMA_PAGE_SIZE)
				list[nr++] = cpu_to_le64(kpages[i] + off);
		}
	} else {
		for (; nr < cap; nr++)
			list[nr] = cpu_to_le64(kdma + (u64)nr * SUDMA_PAGE_SIZE);
	}
	c->q.pages = list_dma;
	c->q.nr_pages = nr;
	ret = sudma_cmd(sdev, c);
	dma_free_coherent(dev, cap * sizeof(*list), list, list_dma);
	return ret;
}

int sudma_ring_cmd(struct sudma_dev *sdev, u32 opcode, u32 id,
		   struct sudma_ring *r, u64 a0, u64 a1)
{
	struct sudma_cmd c = {
		.opcode = opcode,
		.id = id,
		.q = {
			.log_depth = r->log_depth,
			.entry_shift = r->entry_shift,
		},
		.a0 = a0,
		.a1 = a1,
	};

	return sudma_pages_cmd(sdev, &c, r->umem, r->kdma, r->size, NULL, 0);
}

int sudma_seg_cmd(struct sudma_dev *sdev, u32 token_id, u64 va, u64 len,
		  u32 token, u32 access, struct ubcore_umem *umem,
		  dma_addr_t *kpages, u32 nr_kpages)
{
	struct sudma_cmd c = {
		.opcode = SUDMA_CMD_REG_SEG,
		.id = token_id,
		.a0 = va,
		.a1 = len,
		.a2 = token,
		.a3 = access,
	};

	return sudma_pages_cmd(sdev, &c, umem, 0, 0, kpages, nr_kpages);
}

void sudma_db(struct sudma_dev *sdev, u32 page, u32 val)
{
	writel(val, sdev->db + (size_t)page * SUDMA_DB_PAGE_SIZE);
}

/* ---- events ---- */

static void sudma_sq_error(struct sudma_dev *sdev, u32 qid)
{
	struct ubcore_event ev = { .ub_dev = &sdev->ub_dev };
	struct sudma_sq *sq;
	ubcore_event_callback_t cb = NULL;

	spin_lock(&sdev->lock);
	sq = qid < sdev->max_sq ? sdev->sq_tbl[qid] : NULL;
	if (sq && sq->owner == SUDMA_OWNER_JETTY) {
		struct sudma_jetty *j = container_of(sq, struct sudma_jetty, sq);

		ev.event_type = UBCORE_EVENT_JETTY_ERR;
		ev.element.jetty = &j->base;
		cb = j->base.jfae_handler;
	} else if (sq) {
		struct sudma_jfs *j = container_of(sq, struct sudma_jfs, sq);

		ev.event_type = UBCORE_EVENT_JFS_ERR;
		ev.element.jfs = &j->base;
		cb = j->base.jfae_handler;
	}
	spin_unlock(&sdev->lock);
	if (cb)
		cb(&ev, ev.element.jfs ? ev.element.jfs->uctx : NULL);
}

static irqreturn_t sudma_eq_thread(int irq, void *data)
{
	struct sudma_dev *sdev = data;
	u32 mask = (1u << SUDMA_EQ_LOG) - 1;

	for (;;) {
		struct sudma_eqe *e = &sdev->eq[sdev->eq_ci & mask];
		u32 phase = ((sdev->eq_ci >> SUDMA_EQ_LOG) & 1) ^ 1;
		u32 type, id;

		if ((le32_to_cpu(READ_ONCE(e->phase)) & 1) != phase)
			break;
		dma_rmb();
		type = le32_to_cpu(e->type);
		id = le32_to_cpu(e->id);
		sdev->eq_ci++;

		if (type == SUDMA_EQE_COMP) {
			struct sudma_jfc *jfc;

			spin_lock(&sdev->lock);
			jfc = id < sdev->max_jfc ? sdev->jfc_tbl[id] : NULL;
			if (jfc && jfc->base.jfce_handler)
				jfc->base.jfce_handler(&jfc->base);
			spin_unlock(&sdev->lock);
		} else if (type == SUDMA_EQE_SQ_ERR) {
			sudma_sq_error(sdev, id);
		}
	}
	writel(sdev->eq_ci, sdev->regs + SUDMA_REG_EQ_CI);
	return IRQ_HANDLED;
}

/* ---- device attributes ---- */

int sudma_query_device_attr(struct ubcore_device *dev,
				   struct ubcore_device_attr *attr)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct ubcore_device_cap *cap = &attr->dev_cap;

	memset(attr, 0, sizeof(*attr));
	memcpy(attr->guid.raw, sdev->eid, sizeof(attr->guid.raw));
	cap->max_jfc = sdev->max_jfc;
	cap->max_jfs = sdev->max_sq;
	cap->max_jfr = sdev->max_rq;
	cap->max_jetty = sdev->max_sq;
	cap->max_jfc_depth = SUDMA_MAX_DEPTH;
	cap->max_jfs_depth = SUDMA_MAX_DEPTH;
	cap->max_jfr_depth = SUDMA_MAX_DEPTH;
	cap->max_jfs_inline_size = sdev->max_inline;
	cap->max_jfs_sge = sdev->max_sge;
	cap->max_jfs_rsge = 1;
	cap->max_jfr_sge = sdev->max_sge;
	cap->max_msg_size = sdev->max_msg;
	cap->max_read_size = sdev->max_msg;
	cap->max_write_size = sdev->max_msg;
	cap->trans_mode = UBCORE_TP_RM | UBCORE_TP_RC | UBCORE_TP_UM;
	cap->ceq_cnt = 1;
	cap->max_eid_cnt = 1;
	cap->max_upi_cnt = 1;
	cap->max_netaddr_cnt = 1;
	cap->page_size_cap = PAGE_SIZE;
	cap->rm_tp_cap.bs.ctp = 1;
	cap->rm_tp_cap.bs.utp = 1;
	cap->rc_tp_cap.bs.ctp = 1;
	cap->rc_tp_cap.bs.utp = 1;
	cap->um_tp_cap.bs.ctp = 1;
	cap->um_tp_cap.bs.utp = 1;
	attr->port_cnt = 1;
	attr->port_attr[0].max_mtu = UBCORE_MTU_4096;
	return 0;
}

int sudma_query_device_status(struct ubcore_device *dev,
				     struct ubcore_device_status *status)
{
	status->port_status[0].state = UBCORE_PORT_ACTIVE;
	status->port_status[0].active_mtu = UBCORE_MTU_4096;
	return 0;
}

int sudma_config_device(struct ubcore_device *dev,
			       struct ubcore_device_cfg *cfg)
{
	return 0;
}

/* ---- PCI ---- */

static int sudma_alloc_tables(struct sudma_dev *sdev)
{
	sdev->jfc_tbl = kcalloc(sdev->max_jfc, sizeof(void *), GFP_KERNEL);
	sdev->jfc_uctx = kcalloc(sdev->max_jfc, sizeof(void *), GFP_KERNEL);
	sdev->sq_tbl = kcalloc(sdev->max_sq, sizeof(void *), GFP_KERNEL);
	sdev->sq_uctx = kcalloc(sdev->max_sq, sizeof(void *), GFP_KERNEL);
	sdev->rq_tbl = kcalloc(sdev->max_rq, sizeof(void *), GFP_KERNEL);
	sdev->rq_uctx = kcalloc(sdev->max_rq, sizeof(void *), GFP_KERNEL);
	if (!sdev->jfc_tbl || !sdev->jfc_uctx || !sdev->sq_tbl ||
	    !sdev->sq_uctx || !sdev->rq_tbl || !sdev->rq_uctx)
		return -ENOMEM;
	return 0;
}

static void sudma_free_tables(struct sudma_dev *sdev)
{
	kfree(sdev->jfc_tbl);
	kfree(sdev->jfc_uctx);
	kfree(sdev->sq_tbl);
	kfree(sdev->sq_uctx);
	kfree(sdev->rq_tbl);
	kfree(sdev->rq_uctx);
}

static void sudma_add_eid(struct sudma_dev *sdev)
{
	struct ubcore_eid_info info = { .eid_index = 0 };
	struct ubcore_mgmt_event ev = {
		.ub_dev = &sdev->ub_dev,
		.element.eid_info = &info,
		.event_type = UBCORE_MGMT_EVENT_EID_ADD,
	};

	memcpy(info.eid.raw, sdev->eid, sizeof(info.eid.raw));
	ubcore_dispatch_mgmt_event(&ev);
}

static int sudma_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct sudma_dev *sdev;
	int ret, i, nr;

	sdev = kzalloc(sizeof(*sdev), GFP_KERNEL);
	if (!sdev)
		return -ENOMEM;
	sdev->pdev = pdev;
	pci_set_drvdata(pdev, sdev);
	mutex_init(&sdev->cmd_lock);
	spin_lock_init(&sdev->lock);
	ida_init(&sdev->jfc_ida);
	ida_init(&sdev->sq_ida);
	ida_init(&sdev->rq_ida);
	ida_init(&sdev->id_ida);
	ida_init(&sdev->token_ida);

	ret = pcim_enable_device(pdev);
	if (ret)
		goto err_free;
	pci_set_master(pdev);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		goto err_free;
	ret = pcim_iomap_regions(pdev, BIT(SUDMA_BAR_REGS) | BIT(SUDMA_BAR_DB),
				 SUDMA_DRV_NAME);
	if (ret)
		goto err_free;
	sdev->regs = pcim_iomap_table(pdev)[SUDMA_BAR_REGS];
	sdev->db = pcim_iomap_table(pdev)[SUDMA_BAR_DB];
	sdev->db_phys = pci_resource_start(pdev, SUDMA_BAR_DB);

	if (readl(sdev->regs + SUDMA_REG_ID) != SUDMA_ID ||
	    readl(sdev->regs + SUDMA_REG_ABI_VERSION) != SUDMA_ABI_VERSION) {
		dev_err(dev, "unsupported device or ABI version %u\n",
			readl(sdev->regs + SUDMA_REG_ABI_VERSION));
		ret = -ENODEV;
		goto err_free;
	}
	sdev->max_jfc = readl(sdev->regs + SUDMA_REG_MAX_JFC);
	sdev->max_sq = readl(sdev->regs + SUDMA_REG_MAX_SQ);
	sdev->max_rq = readl(sdev->regs + SUDMA_REG_MAX_RQ);
	sdev->max_seg = readl(sdev->regs + SUDMA_REG_MAX_SEG);
	sdev->max_sge = readl(sdev->regs + SUDMA_REG_MAX_SGE);
	sdev->max_msg = readl(sdev->regs + SUDMA_REG_MAX_MSG);
	sdev->max_target = readl(sdev->regs + SUDMA_REG_MAX_TARGET);
	sdev->max_inline = readl(sdev->regs + SUDMA_REG_MAX_INLINE);
	for (i = 0; i < 4; i++) {
		u32 w = readl(sdev->regs + SUDMA_REG_EID0 + 4 * i);

		memcpy(&sdev->eid[4 * i], &w, 4);
	}
	ret = sudma_alloc_tables(sdev);
	if (ret)
		goto err_tables;

	sdev->cmd = dma_alloc_coherent(dev, sizeof(*sdev->cmd), &sdev->cmd_dma,
				       GFP_KERNEL);
	sdev->eq = dma_alloc_coherent(dev, sizeof(*sdev->eq) << SUDMA_EQ_LOG,
				      &sdev->eq_dma, GFP_KERNEL);
	if (!sdev->cmd || !sdev->eq) {
		ret = -ENOMEM;
		goto err_dma;
	}
	writel(lower_32_bits(sdev->eq_dma), sdev->regs + SUDMA_REG_EQ_ADDR_LO);
	writel(upper_32_bits(sdev->eq_dma), sdev->regs + SUDMA_REG_EQ_ADDR_HI);
	writel(SUDMA_EQ_LOG, sdev->regs + SUDMA_REG_EQ_SIZE);

	nr = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSIX);
	if (nr < 1) {
		ret = nr < 0 ? nr : -ENOSPC;
		goto err_dma;
	}
	sdev->irq = pci_irq_vector(pdev, 0);
	ret = request_threaded_irq(sdev->irq, NULL, sudma_eq_thread,
				   IRQF_ONESHOT, SUDMA_DRV_NAME, sdev);
	if (ret)
		goto err_irq;

	nr = ida_alloc(&sudma_dev_ida, GFP_KERNEL);
	if (nr < 0) {
		ret = nr;
		goto err_req_irq;
	}
	snprintf(sdev->ub_dev.dev_name, UBCORE_MAX_DEV_NAME, "sudma%d", nr);
	sdev->ub_dev.transport_type = UBCORE_TRANSPORT_UB;
	sdev->ub_dev.ops = &sudma_ops;
	sdev->ub_dev.dev.parent = dev;
	sdev->ub_dev.dma_dev = dev;
	ret = ubcore_register_device(&sdev->ub_dev);
	if (ret) {
		dev_err(dev, "ubcore_register_device failed: %d\n", ret);
		goto err_ida;
	}
	sudma_add_eid(sdev);
	dev_info(dev, "%s: EID %pI6c, %u sq, %u rq, %u jfc\n",
		 sdev->ub_dev.dev_name, sdev->eid, sdev->max_sq, sdev->max_rq,
		 sdev->max_jfc);
	return 0;

err_ida:
	ida_free(&sudma_dev_ida, nr);
err_req_irq:
	free_irq(sdev->irq, sdev);
err_irq:
	pci_free_irq_vectors(pdev);
err_dma:
	writel(0, sdev->regs + SUDMA_REG_EQ_SIZE);
	if (sdev->eq)
		dma_free_coherent(dev, sizeof(*sdev->eq) << SUDMA_EQ_LOG,
				  sdev->eq, sdev->eq_dma);
	if (sdev->cmd)
		dma_free_coherent(dev, sizeof(*sdev->cmd), sdev->cmd,
				  sdev->cmd_dma);
err_tables:
	sudma_free_tables(sdev);
err_free:
	kfree(sdev);
	return ret;
}

static void sudma_remove(struct pci_dev *pdev)
{
	struct sudma_dev *sdev = pci_get_drvdata(pdev);
	struct device *dev = &pdev->dev;
	int nr;

	/* unregistering drops the EID table too */
	ubcore_unregister_device(&sdev->ub_dev);
	if (sscanf(sdev->ub_dev.dev_name, "sudma%d", &nr) == 1)
		ida_free(&sudma_dev_ida, nr);
	writel(0, sdev->regs + SUDMA_REG_EQ_SIZE);
	free_irq(sdev->irq, sdev);
	pci_free_irq_vectors(pdev);
	dma_free_coherent(dev, sizeof(*sdev->eq) << SUDMA_EQ_LOG, sdev->eq,
			  sdev->eq_dma);
	dma_free_coherent(dev, sizeof(*sdev->cmd), sdev->cmd, sdev->cmd_dma);
	sudma_free_tables(sdev);
	ida_destroy(&sdev->jfc_ida);
	ida_destroy(&sdev->sq_ida);
	ida_destroy(&sdev->rq_ida);
	ida_destroy(&sdev->id_ida);
	ida_destroy(&sdev->token_ida);
	kfree(sdev);
}

static const struct pci_device_id sudma_pci_ids[] = {
	{ PCI_DEVICE(SUDMA_PCI_VENDOR_ID, SUDMA_PCI_DEVICE_ID) },
	{ }
};
MODULE_DEVICE_TABLE(pci, sudma_pci_ids);

static struct pci_driver sudma_pci_driver = {
	.name = SUDMA_DRV_NAME,
	.id_table = sudma_pci_ids,
	.probe = sudma_probe,
	.remove = sudma_remove,
};

module_pci_driver(sudma_pci_driver);

MODULE_DESCRIPTION("ubcore provider for the QEMU software UDMA device");
MODULE_AUTHOR("Rick Wertenbroek");
MODULE_LICENSE("GPL");
