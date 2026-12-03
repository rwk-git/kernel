// SPDX-License-Identifier: GPL-2.0
/*
 * sudma: ubcore operations (control path).
 *
 * Copyright (c) 2026 Rick Wertenbroek
 */

#define pr_fmt(fmt) "sudma: " fmt

#include <linux/dma-mapping.h>
#include <linux/jhash.h>
#include <linux/log2.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "sudma.h"

/* ---- helpers ---- */

static struct ubcore_ucontext *sudma_uctx(struct ubcore_udata *udata)
{
	return udata ? udata->uctx : NULL;
}

static bool sudma_is_user(struct ubcore_udata *udata)
{
	return udata && udata->uctx && udata->udrv_data;
}

static int sudma_udata_in(struct ubcore_udata *udata, void *buf, size_t len)
{
	struct ubcore_udrv_priv *p = udata->udrv_data;

	if (!p->in_addr || p->in_len < len)
		return -EINVAL;
	if (copy_from_user(buf, u64_to_user_ptr(p->in_addr), len))
		return -EFAULT;
	return 0;
}

static int sudma_udata_out(struct ubcore_udata *udata, const void *buf,
			   size_t len)
{
	struct ubcore_udrv_priv *p = udata->udrv_data;

	if (!p->out_addr || p->out_len < len)
		return -EINVAL;
	if (copy_to_user(u64_to_user_ptr(p->out_addr), buf, len))
		return -EFAULT;
	return 0;
}

/* Depth of a queue for @want entries: a power of two, at least 2 */
static int sudma_log_depth(u32 want)
{
	if (want > SUDMA_MAX_DEPTH)
		return -EINVAL;
	return order_base_2(max_t(u32, want, 2));
}

/*
 * Set up the memory of a ring: the user's (from @req) or a kernel
 * allocation of 2^(@log_depth + @shift) bytes.
 */
static int sudma_ring_init(struct sudma_dev *sdev, struct sudma_ring *r,
			   struct ubcore_udata *udata,
			   const struct sudma_queue_req *req, int log_depth,
			   u8 shift)
{
	union ubcore_umem_flag flag = { .bs.writable = 1 };

	memset(r, 0, sizeof(*r));
	if (req) {
		if (req->log_depth < log_depth || req->log_depth > 16 ||
		    req->entry_shift < shift || req->entry_shift > 12 ||
		    (req->ring_va & (SUDMA_PAGE_SIZE - 1)) ||
		    req->ring_len < (1ULL << (req->log_depth +
					      req->entry_shift)))
			return -EINVAL;
		r->log_depth = req->log_depth;
		r->entry_shift = req->entry_shift;
		r->umem = ubcore_umem_get(&sdev->ub_dev, req->ring_va,
					  req->ring_len, flag);
		if (IS_ERR_OR_NULL(r->umem)) {
			int ret = r->umem ? PTR_ERR(r->umem) : -ENOMEM;

			r->umem = NULL;
			return ret;
		}
		return 0;
	}
	r->log_depth = log_depth;
	r->entry_shift = shift;
	r->size = max_t(size_t, PAGE_SIZE, 1UL << (log_depth + shift));
	r->kva = dma_alloc_coherent(&sdev->pdev->dev, r->size, &r->kdma,
				    GFP_KERNEL);
	return r->kva ? 0 : -ENOMEM;
}

static void sudma_ring_fini(struct sudma_dev *sdev, struct sudma_ring *r)
{
	if (r->umem)
		ubcore_umem_release(r->umem);
	if (r->kva)
		dma_free_coherent(&sdev->pdev->dev, r->size, r->kva, r->kdma);
	memset(r, 0, sizeof(*r));
}

/* An id for a jfs, jfr or jetty: @want if non-zero, else any. */
static int sudma_alloc_id(struct sudma_dev *sdev, u32 want)
{
	if (want)
		return ida_alloc_range(&sdev->id_ida, want, want, GFP_KERNEL);
	return ida_alloc_range(&sdev->id_ida, SUDMA_ID_MIN,
			       sdev->max_target - 1, GFP_KERNEL);
}

static int sudma_target_cmd(struct sudma_dev *sdev, bool set, u32 id,
			    u32 rq, u32 token)
{
	struct sudma_cmd c = {
		.opcode = set ? SUDMA_CMD_SET_TARGET : SUDMA_CMD_CLEAR_TARGET,
		.id = id,
		.a0 = rq,
		.a1 = token,
	};

	return sudma_cmd(sdev, &c);
}

static int sudma_simple_cmd(struct sudma_dev *sdev, u32 opcode, u32 id,
			    u64 a0)
{
	struct sudma_cmd c = { .opcode = opcode, .id = id, .a0 = a0 };

	return sudma_cmd(sdev, &c);
}

static u32 sudma_sq_shift(u32 max_sge, u32 max_inline)
{
	u32 need = sizeof(struct sudma_wqe) +
		   max(max_sge * (u32)sizeof(struct sudma_sge), max_inline);

	return clamp_t(u32, order_base_2(need), 7, 12);
}

static u32 sudma_rq_shift(u32 max_sge)
{
	u32 need = sizeof(struct sudma_rqe) +
		   max_sge * (u32)sizeof(struct sudma_sge);

	return clamp_t(u32, order_base_2(need), 5, 12);
}

/* ---- user context and mmap ---- */

static struct ubcore_ucontext *
sudma_alloc_ucontext(struct ubcore_device *dev, uint32_t eid_index,
		     struct ubcore_udrv_priv *udrv_data)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct sudma_ctx_resp resp = {
		.abi_version = SUDMA_ABI_VERSION,
		.max_sge = sdev->max_sge,
		.max_inline = sdev->max_inline,
		.max_msg = sdev->max_msg,
	};
	struct sudma_ucontext *uctx;

	uctx = kzalloc(sizeof(*uctx), GFP_KERNEL);
	if (!uctx)
		return ERR_PTR(-ENOMEM);
	memcpy(resp.eid, sdev->eid, sizeof(resp.eid));
	if (udrv_data && udrv_data->out_addr &&
	    udrv_data->out_len >= sizeof(resp) &&
	    copy_to_user(u64_to_user_ptr(udrv_data->out_addr), &resp,
			 sizeof(resp))) {
		kfree(uctx);
		return ERR_PTR(-EFAULT);
	}
	return &uctx->base;
}

static int sudma_free_ucontext(struct ubcore_ucontext *uctx)
{
	kfree(container_of(uctx, struct sudma_ucontext, base));
	return 0;
}

/*
 * Providing this op makes uburma skip its module reference counting,
 * which in 26.09 takes a reference only for providers without an owner
 * but drops one for providers with an owner (uburma_open() and
 * uburma_release_file()), underflowing on every close. The doorbell
 * mappings need no teardown: they stay valid while the device exists.
 */
static void sudma_disassociate_ucontext(struct ubcore_ucontext *uctx)
{
}

static int sudma_mmap(struct ubcore_ucontext *uctx, struct vm_area_struct *vma)
{
	struct sudma_dev *sdev = to_sdev(uctx->ub_dev);
	u32 type = vma->vm_pgoff >> 20;
	u32 id = vma->vm_pgoff & ((1u << 20) - 1);
	struct ubcore_ucontext *owner = NULL;
	u32 page;

	if (vma->vm_end - vma->vm_start != PAGE_SIZE ||
	    PAGE_SIZE != SUDMA_DB_PAGE_SIZE)
		return -EINVAL;
	spin_lock(&sdev->lock);
	switch (type) {
	case SUDMA_MMAP_SQ:
		if (id < sdev->max_sq)
			owner = sdev->sq_uctx[id];
		page = SUDMA_DB_SQ_BASE + id;
		break;
	case SUDMA_MMAP_RQ:
		if (id < sdev->max_rq)
			owner = sdev->rq_uctx[id];
		page = SUDMA_DB_RQ_BASE(sdev->max_sq) + id;
		break;
	case SUDMA_MMAP_JFC:
		if (id < sdev->max_jfc)
			owner = sdev->jfc_uctx[id];
		page = SUDMA_DB_JFC_BASE(sdev->max_sq, sdev->max_rq) + id;
		break;
	default:
		break;
	}
	spin_unlock(&sdev->lock);
	if (!owner || owner != uctx)
		return -EACCES;

	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	vm_flags_set(vma, VM_IO | VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP);
	return io_remap_pfn_range(vma, vma->vm_start,
				  (sdev->db_phys >> PAGE_SHIFT) + page,
				  PAGE_SIZE, vma->vm_page_prot);
}

/* ---- token ids and segments ---- */

static struct ubcore_token_id *
sudma_alloc_token_id(struct ubcore_device *dev, union ubcore_token_id_flag flag,
		     struct ubcore_udata *udata)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct sudma_token_id *tid;
	int id;

	tid = kzalloc(sizeof(*tid), GFP_KERNEL);
	if (!tid)
		return ERR_PTR(-ENOMEM);
	id = ida_alloc_range(&sdev->token_ida, 1, sdev->max_seg - 1,
			     GFP_KERNEL);
	if (id < 0) {
		kfree(tid);
		return ERR_PTR(id);
	}
	tid->base.token_id = id;
	return &tid->base;
}

static int sudma_free_token_id(struct ubcore_token_id *token_id)
{
	struct sudma_dev *sdev = to_sdev(token_id->ub_dev);

	ida_free(&sdev->token_ida, token_id->token_id);
	kfree(container_of(token_id, struct sudma_token_id, base));
	return 0;
}

static void sudma_seg_unpin(struct sudma_dev *sdev, struct sudma_seg *seg)
{
	u32 i;

	if (seg->umem)
		ubcore_umem_release(seg->umem);
	seg->umem = NULL;
	for (i = 0; i < seg->nr_kpages; i++)
		dma_unmap_page(&sdev->pdev->dev, seg->kdma[i], PAGE_SIZE,
			       DMA_BIDIRECTIONAL);
	kfree(seg->kpages);
	kfree(seg->kdma);
	seg->kpages = NULL;
	seg->kdma = NULL;
	seg->nr_kpages = 0;
}

/* Map the kernel memory [@va, @va + @len) page by page. */
static int sudma_seg_pin_kernel(struct sudma_dev *sdev, struct sudma_seg *seg,
				u64 va, u64 len)
{
	u64 start = va & PAGE_MASK;
	u32 n = DIV_ROUND_UP(va + len - start, PAGE_SIZE), i;

	seg->kpages = kcalloc(n, sizeof(*seg->kpages), GFP_KERNEL);
	seg->kdma = kcalloc(n, sizeof(*seg->kdma), GFP_KERNEL);
	if (!seg->kpages || !seg->kdma)
		return -ENOMEM;
	for (i = 0; i < n; i++) {
		void *p = (void *)(uintptr_t)(start + (u64)i * PAGE_SIZE);

		if (is_vmalloc_addr(p))
			seg->kpages[i] = vmalloc_to_page(p);
		else if (virt_addr_valid(p))
			seg->kpages[i] = virt_to_page(p);
		if (!seg->kpages[i])
			return -EINVAL;
		seg->kdma[i] = dma_map_page(&sdev->pdev->dev, seg->kpages[i], 0,
					    PAGE_SIZE, DMA_BIDIRECTIONAL);
		if (dma_mapping_error(&sdev->pdev->dev, seg->kdma[i]))
			return -ENOMEM;
		seg->nr_kpages = i + 1;
	}
	return 0;
}

/*
 * Page frame of user address @addr in a VM_PFNMAP mapping, which
 * get_user_pages() refuses: OBMM shared memory (/dev/obmm_shmdev) is
 * mapped that way, possibly with 2 MiB entries that follow_pte() does not
 * handle. Called with the mmap lock held.
 */
static int sudma_pfnmap_pfn(struct mm_struct *mm, unsigned long addr,
			    unsigned long *pfn)
{
	spinlock_t *ptl;
	pte_t *ptep;
	pgd_t *pgd;
	p4d_t *p4d;
	pud_t *pud;
	pmd_t *pmd, pmdv;

	pgd = pgd_offset(mm, addr);
	if (pgd_none(*pgd) || pgd_bad(*pgd))
		return -EFAULT;
	p4d = p4d_offset(pgd, addr);
	if (p4d_none(*p4d) || p4d_bad(*p4d))
		return -EFAULT;
	pud = pud_offset(p4d, addr);
	if (pud_none(*pud))
		return -EFAULT;
	if (pud_leaf(*pud)) {
		*pfn = pud_pfn(*pud) + ((addr & ~PUD_MASK) >> PAGE_SHIFT);
		return 0;
	}
	pmd = pmd_offset(pud, addr);
	pmdv = READ_ONCE(*pmd);
	if (pmd_none(pmdv))
		return -EFAULT;
	if (pmd_leaf(pmdv)) {
		*pfn = pmd_pfn(pmdv) + ((addr & ~PMD_MASK) >> PAGE_SHIFT);
		return 0;
	}
	if (follow_pte(mm, addr, &ptep, &ptl))
		return -EFAULT;
	*pfn = pte_pfn(ptep_get(ptep));
	pte_unmap_unlock(ptep, ptl);
	return 0;
}

/*
 * Map user memory that get_user_pages() refuses because it is VM_PFNMAP
 * (OBMM shared memory). The pages are not pinned: the application must
 * unregister the segment before unmapping the memory. Memory of other
 * nodes (imported UB-MEM windows, not RAM here) is refused.
 */
static int sudma_seg_pin_pfnmap(struct sudma_dev *sdev, struct sudma_seg *seg,
				u64 va, u64 len)
{
	struct mm_struct *mm = current->mm;
	u64 start = va & PAGE_MASK;
	u32 n = DIV_ROUND_UP(va + len - start, PAGE_SIZE), i;
	int ret = 0;

	seg->kpages = kcalloc(n, sizeof(*seg->kpages), GFP_KERNEL);
	seg->kdma = kcalloc(n, sizeof(*seg->kdma), GFP_KERNEL);
	if (!seg->kpages || !seg->kdma)
		return -ENOMEM;

	mmap_read_lock(mm);
	for (i = 0; i < n; i++) {
		unsigned long addr = start + (u64)i * PAGE_SIZE;
		struct vm_area_struct *vma = vma_lookup(mm, addr);
		unsigned long pfn;

		if (!vma || !(vma->vm_flags & VM_PFNMAP)) {
			ret = -EFAULT;
			break;
		}
		if (sudma_pfnmap_pfn(mm, addr, &pfn)) {
			/* not populated yet: fault it in, then look again */
			if (fixup_user_fault(mm, addr, FAULT_FLAG_WRITE, NULL) ||
			    sudma_pfnmap_pfn(mm, addr, &pfn)) {
				ret = -EFAULT;
				break;
			}
		}
		if (!pfn_valid(pfn)) {
			ret = -EOPNOTSUPP;
			break;
		}
		seg->kpages[i] = pfn_to_page(pfn);
		seg->kdma[i] = dma_map_page(&sdev->pdev->dev, seg->kpages[i], 0,
					    PAGE_SIZE, DMA_BIDIRECTIONAL);
		if (dma_mapping_error(&sdev->pdev->dev, seg->kdma[i])) {
			ret = -ENOMEM;
			break;
		}
		seg->nr_kpages = i + 1;
	}
	mmap_read_unlock(mm);
	return ret;
}

static struct ubcore_target_seg *
sudma_register_seg(struct ubcore_device *dev, struct ubcore_seg_cfg *cfg,
		   struct ubcore_udata *udata)
{
	struct sudma_dev *sdev = to_sdev(dev);
	union ubcore_umem_flag flag = { .bs.writable = 1 };
	u32 access = SUDMA_SEG_LOCAL_WRITE, token = 0;
	struct sudma_seg *seg;
	int ret;

	if (!cfg->token_id || !cfg->len)
		return ERR_PTR(-EINVAL);
	seg = kzalloc(sizeof(*seg), GFP_KERNEL);
	if (!seg)
		return ERR_PTR(-ENOMEM);

	if (!(cfg->flag.bs.access & UBCORE_ACCESS_LOCAL_ONLY)) {
		if (cfg->flag.bs.access & UBCORE_ACCESS_READ)
			access |= SUDMA_SEG_REMOTE_READ;
		if (cfg->flag.bs.access & UBCORE_ACCESS_WRITE)
			access |= SUDMA_SEG_REMOTE_WRITE;
	}
	if (cfg->flag.bs.token_policy != UBCORE_TOKEN_NONE)
		token = cfg->token_value.token;

	if (sudma_is_user(udata)) {
		seg->umem = ubcore_umem_get(dev, cfg->va, cfg->len, flag);
		if (IS_ERR_OR_NULL(seg->umem)) {
			seg->umem = NULL;
			ret = sudma_seg_pin_pfnmap(sdev, seg, cfg->va, cfg->len);
			if (ret)
				goto err;
		}
	} else {
		ret = sudma_seg_pin_kernel(sdev, seg, cfg->va, cfg->len);
		if (ret)
			goto err;
	}
	ret = sudma_seg_cmd(sdev, cfg->token_id->token_id, cfg->va, cfg->len,
			    token, access, seg->umem, seg->kdma,
			    seg->nr_kpages);
	if (ret)
		goto err;

	seg->token_value = token;
	memcpy(seg->base.seg.ubva.eid.raw, sdev->eid, sizeof(sdev->eid));
	seg->base.seg.ubva.va = cfg->va;
	seg->base.seg.len = cfg->len;
	seg->base.seg.attr.value = cfg->flag.value;
	seg->base.seg.token_id = cfg->token_id->token_id;
	seg->base.token_id = cfg->token_id;
	return &seg->base;
err:
	sudma_seg_unpin(sdev, seg);
	kfree(seg);
	return ERR_PTR(ret);
}

static int sudma_unregister_seg(struct ubcore_target_seg *tseg)
{
	struct sudma_seg *seg = container_of(tseg, struct sudma_seg, base);
	struct sudma_dev *sdev = to_sdev(tseg->ub_dev);

	sudma_simple_cmd(sdev, SUDMA_CMD_UNREG_SEG, tseg->seg.token_id, 0);
	sudma_seg_unpin(sdev, seg);
	kfree(seg);
	return 0;
}

static struct ubcore_target_seg *
sudma_import_seg(struct ubcore_device *dev, struct ubcore_target_seg_cfg *cfg,
		 struct ubcore_udata *udata)
{
	struct sudma_seg *seg = kzalloc(sizeof(*seg), GFP_KERNEL);

	if (!seg)
		return ERR_PTR(-ENOMEM);
	seg->imported = true;
	seg->base.seg = cfg->seg;
	seg->base.mva = cfg->mva;
	seg->token_value = cfg->token_value.token;
	return &seg->base;
}

static int sudma_unimport_seg(struct ubcore_target_seg *tseg)
{
	kfree(container_of(tseg, struct sudma_seg, base));
	return 0;
}

/* ---- jfc ---- */

static struct ubcore_jfc *sudma_create_jfc(struct ubcore_device *dev,
					   struct ubcore_jfc_cfg *cfg,
					   struct ubcore_udata *udata)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct sudma_queue_req req, *reqp = NULL;
	struct sudma_queue_resp resp = { 0 };
	struct sudma_jfc *jfc;
	int log, ret, qid;

	log = sudma_log_depth(cfg->depth);
	if (log < 0)
		return ERR_PTR(log);
	if (sudma_is_user(udata)) {
		ret = sudma_udata_in(udata, &req, sizeof(req));
		if (ret)
			return ERR_PTR(ret);
		reqp = &req;
	}
	jfc = kzalloc(sizeof(*jfc), GFP_KERNEL);
	if (!jfc)
		return ERR_PTR(-ENOMEM);
	spin_lock_init(&jfc->lock);
	qid = ida_alloc_max(&sdev->jfc_ida, sdev->max_jfc - 1, GFP_KERNEL);
	if (qid < 0) {
		ret = qid;
		goto err_free;
	}
	jfc->qid = qid;
	ret = sudma_ring_init(sdev, &jfc->ring, udata, reqp, log, 6);
	if (ret)
		goto err_ida;
	ret = sudma_ring_cmd(sdev, SUDMA_CMD_CREATE_JFC, qid, &jfc->ring, 0, 0);
	if (ret)
		goto err_ring;

	jfc->base.id = qid;
	jfc->base.jfc_cfg = *cfg;
	jfc->base.jfc_cfg.depth = 1u << jfc->ring.log_depth;
	spin_lock(&sdev->lock);
	sdev->jfc_tbl[qid] = jfc;
	sdev->jfc_uctx[qid] = sudma_uctx(udata);
	spin_unlock(&sdev->lock);

	if (reqp) {
		resp.qid = qid;
		resp.db_pgoff = SUDMA_MMAP_PGOFF(SUDMA_MMAP_JFC, qid);
		ret = sudma_udata_out(udata, &resp, sizeof(resp));
		if (ret)
			goto err_tbl;
	}
	return &jfc->base;

err_tbl:
	spin_lock(&sdev->lock);
	sdev->jfc_tbl[qid] = NULL;
	sdev->jfc_uctx[qid] = NULL;
	spin_unlock(&sdev->lock);
	sudma_simple_cmd(sdev, SUDMA_CMD_DESTROY_JFC, qid, 0);
err_ring:
	sudma_ring_fini(sdev, &jfc->ring);
err_ida:
	ida_free(&sdev->jfc_ida, qid);
err_free:
	kfree(jfc);
	return ERR_PTR(ret);
}

static int sudma_modify_jfc(struct ubcore_jfc *jfc, struct ubcore_jfc_attr *attr,
			    struct ubcore_udata *udata)
{
	return 0;
}

static int sudma_destroy_jfc(struct ubcore_jfc *ujfc)
{
	struct sudma_jfc *jfc = container_of(ujfc, struct sudma_jfc, base);
	struct sudma_dev *sdev = to_sdev(ujfc->ub_dev);
	int ret;

	ret = sudma_simple_cmd(sdev, SUDMA_CMD_DESTROY_JFC, jfc->qid, 0);
	if (ret)
		return ret;
	spin_lock(&sdev->lock);
	sdev->jfc_tbl[jfc->qid] = NULL;
	sdev->jfc_uctx[jfc->qid] = NULL;
	spin_unlock(&sdev->lock);
	sudma_ring_fini(sdev, &jfc->ring);
	ida_free(&sdev->jfc_ida, jfc->qid);
	kfree(jfc);
	return 0;
}

/* ---- send queues (jfs, jetty) ---- */

static int sudma_sq_init(struct sudma_dev *sdev, struct sudma_sq *sq,
			 enum sudma_sq_owner owner, u32 want_id, u32 depth,
			 u32 max_sge, u32 max_inline, struct ubcore_jfc *jfc,
			 struct ubcore_udata *udata)
{
	struct sudma_queue_req req, *reqp = NULL;
	struct sudma_queue_resp resp = { 0 };
	int log, ret, qid, id;

	if (!jfc || max_sge > sdev->max_sge || max_inline > sdev->max_inline)
		return -EINVAL;
	log = sudma_log_depth(depth);
	if (log < 0)
		return log;
	if (sudma_is_user(udata)) {
		ret = sudma_udata_in(udata, &req, sizeof(req));
		if (ret)
			return ret;
		reqp = &req;
	}
	spin_lock_init(&sq->lock);
	sq->owner = owner;
	sq->max_sge = max(max_sge, 1u);
	sq->max_inline = max_inline;
	qid = ida_alloc_max(&sdev->sq_ida, sdev->max_sq - 1, GFP_KERNEL);
	if (qid < 0)
		return qid;
	id = sudma_alloc_id(sdev, want_id);
	if (id < 0) {
		ret = id;
		goto err_qid;
	}
	sq->qid = qid;
	sq->id = id;
	ret = sudma_ring_init(sdev, &sq->ring, udata, reqp, log,
			      sudma_sq_shift(sq->max_sge, max_inline));
	if (ret)
		goto err_id;
	ret = sudma_ring_cmd(sdev, SUDMA_CMD_CREATE_SQ, qid, &sq->ring,
			     container_of(jfc, struct sudma_jfc, base)->qid, id);
	if (ret)
		goto err_ring;
	spin_lock(&sdev->lock);
	sdev->sq_tbl[qid] = sq;
	sdev->sq_uctx[qid] = sudma_uctx(udata);
	spin_unlock(&sdev->lock);

	if (reqp) {
		resp.qid = qid;
		resp.id = id;
		resp.db_pgoff = SUDMA_MMAP_PGOFF(SUDMA_MMAP_SQ, qid);
		ret = sudma_udata_out(udata, &resp, sizeof(resp));
		if (ret)
			goto err_tbl;
	}
	return 0;

err_tbl:
	spin_lock(&sdev->lock);
	sdev->sq_tbl[qid] = NULL;
	sdev->sq_uctx[qid] = NULL;
	spin_unlock(&sdev->lock);
	sudma_simple_cmd(sdev, SUDMA_CMD_DESTROY_SQ, qid, 0);
err_ring:
	sudma_ring_fini(sdev, &sq->ring);
err_id:
	ida_free(&sdev->id_ida, id);
err_qid:
	ida_free(&sdev->sq_ida, qid);
	return ret;
}

static void sudma_sq_fini(struct sudma_dev *sdev, struct sudma_sq *sq)
{
	sudma_simple_cmd(sdev, SUDMA_CMD_DESTROY_SQ, sq->qid, 0);
	spin_lock(&sdev->lock);
	sdev->sq_tbl[sq->qid] = NULL;
	sdev->sq_uctx[sq->qid] = NULL;
	spin_unlock(&sdev->lock);
	sudma_ring_fini(sdev, &sq->ring);
	ida_free(&sdev->id_ida, sq->id);
	ida_free(&sdev->sq_ida, sq->qid);
}

static int sudma_sq_state(struct sudma_dev *sdev, struct sudma_sq *sq,
			  enum ubcore_jetty_state state)
{
	u64 s;

	switch (state) {
	case UBCORE_JETTY_STATE_READY:
	case UBCORE_JETTY_STATE_RESET:
		s = SUDMA_QSTATE_READY;
		break;
	case UBCORE_JETTY_STATE_ERROR:
		s = SUDMA_QSTATE_ERROR;
		break;
	default:
		return 0;
	}
	return sudma_simple_cmd(sdev, SUDMA_CMD_MODIFY_SQ, sq->qid, s);
}

static struct ubcore_jfs *sudma_create_jfs(struct ubcore_device *dev,
					   struct ubcore_jfs_cfg *cfg,
					   struct ubcore_udata *udata)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct sudma_jfs *jfs;
	int ret;

	jfs = kzalloc(sizeof(*jfs), GFP_KERNEL);
	if (!jfs)
		return ERR_PTR(-ENOMEM);
	ret = sudma_sq_init(sdev, &jfs->sq, SUDMA_OWNER_JFS, 0, cfg->depth,
			    cfg->max_sge, cfg->max_inline_data, cfg->jfc,
			    udata);
	if (ret) {
		kfree(jfs);
		return ERR_PTR(ret);
	}
	jfs->base.jfs_id.id = jfs->sq.id;
	jfs->base.jfs_cfg = *cfg;
	jfs->base.jfs_cfg.depth = 1u << jfs->sq.ring.log_depth;
	jfs->base.jfs_cfg.max_sge = jfs->sq.max_sge;
	jfs->base.jfs_cfg.max_rsge = max_t(u8, cfg->max_rsge, 1);
	jfs->base.jfs_cfg.max_inline_data = jfs->sq.max_inline;
	return &jfs->base;
}

static int sudma_modify_jfs(struct ubcore_jfs *ujfs, struct ubcore_jfs_attr *attr,
			    struct ubcore_udata *udata)
{
	struct sudma_jfs *jfs = container_of(ujfs, struct sudma_jfs, base);

	if (!(attr->mask & UBCORE_JFS_STATE))
		return 0;
	return sudma_sq_state(to_sdev(ujfs->ub_dev), &jfs->sq, attr->state);
}

static int sudma_query_jfs(struct ubcore_jfs *jfs, struct ubcore_jfs_cfg *cfg,
			   struct ubcore_jfs_attr *attr)
{
	*cfg = jfs->jfs_cfg;
	attr->state = UBCORE_JETTY_STATE_READY;
	return 0;
}

static int sudma_flush_jfs(struct ubcore_jfs *jfs, int cr_cnt,
			   struct ubcore_cr *cr)
{
	return 0;
}

static int sudma_destroy_jfs(struct ubcore_jfs *ujfs)
{
	struct sudma_jfs *jfs = container_of(ujfs, struct sudma_jfs, base);

	sudma_sq_fini(to_sdev(ujfs->ub_dev), &jfs->sq);
	kfree(jfs);
	return 0;
}

/* ---- jfr ---- */

static struct ubcore_jfr *sudma_create_jfr(struct ubcore_device *dev,
					   struct ubcore_jfr_cfg *cfg,
					   struct ubcore_udata *udata)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct sudma_queue_req req, *reqp = NULL;
	struct sudma_queue_resp resp = { 0 };
	struct sudma_jfr *jfr;
	int log, ret, qid, id;
	u32 token = 0;

	if (!cfg->jfc || cfg->max_sge > sdev->max_sge)
		return ERR_PTR(-EINVAL);
	log = sudma_log_depth(cfg->depth);
	if (log < 0)
		return ERR_PTR(log);
	if (sudma_is_user(udata)) {
		ret = sudma_udata_in(udata, &req, sizeof(req));
		if (ret)
			return ERR_PTR(ret);
		reqp = &req;
	}
	jfr = kzalloc(sizeof(*jfr), GFP_KERNEL);
	if (!jfr)
		return ERR_PTR(-ENOMEM);
	spin_lock_init(&jfr->lock);
	jfr->max_sge = max_t(u32, cfg->max_sge, 1);
	qid = ida_alloc_max(&sdev->rq_ida, sdev->max_rq - 1, GFP_KERNEL);
	if (qid < 0) {
		ret = qid;
		goto err_free;
	}
	id = sudma_alloc_id(sdev, cfg->id);
	if (id < 0) {
		ret = id;
		goto err_qid;
	}
	jfr->qid = qid;
	ret = sudma_ring_init(sdev, &jfr->ring, udata, reqp, log,
			      sudma_rq_shift(jfr->max_sge));
	if (ret)
		goto err_id;
	ret = sudma_ring_cmd(sdev, SUDMA_CMD_CREATE_RQ, qid, &jfr->ring,
			     container_of(cfg->jfc, struct sudma_jfc, base)->qid,
			     0);
	if (ret)
		goto err_ring;
	if (cfg->flag.bs.token_policy != UBCORE_TOKEN_NONE)
		token = cfg->token_value.token;
	ret = sudma_target_cmd(sdev, true, id, qid, token);
	if (ret)
		goto err_rq;

	jfr->base.jfr_id.id = id;
	jfr->base.jfr_cfg = *cfg;
	jfr->base.jfr_cfg.id = id;
	jfr->base.jfr_cfg.depth = 1u << jfr->ring.log_depth;
	jfr->base.jfr_cfg.max_sge = jfr->max_sge;
	spin_lock(&sdev->lock);
	sdev->rq_tbl[qid] = jfr;
	sdev->rq_uctx[qid] = sudma_uctx(udata);
	spin_unlock(&sdev->lock);

	if (reqp) {
		resp.qid = qid;
		resp.id = id;
		resp.db_pgoff = SUDMA_MMAP_PGOFF(SUDMA_MMAP_RQ, qid);
		ret = sudma_udata_out(udata, &resp, sizeof(resp));
		if (ret)
			goto err_tbl;
	}
	return &jfr->base;

err_tbl:
	spin_lock(&sdev->lock);
	sdev->rq_tbl[qid] = NULL;
	sdev->rq_uctx[qid] = NULL;
	spin_unlock(&sdev->lock);
	sudma_target_cmd(sdev, false, id, 0, 0);
err_rq:
	sudma_simple_cmd(sdev, SUDMA_CMD_DESTROY_RQ, qid, 0);
err_ring:
	sudma_ring_fini(sdev, &jfr->ring);
err_id:
	ida_free(&sdev->id_ida, id);
err_qid:
	ida_free(&sdev->rq_ida, qid);
err_free:
	kfree(jfr);
	return ERR_PTR(ret);
}

static int sudma_modify_jfr(struct ubcore_jfr *ujfr, struct ubcore_jfr_attr *attr,
			    struct ubcore_udata *udata)
{
	struct sudma_jfr *jfr = container_of(ujfr, struct sudma_jfr, base);
	u64 s;

	if (!(attr->mask & UBCORE_JFR_STATE))
		return 0;
	s = attr->state == UBCORE_JFR_STATE_ERROR ? SUDMA_QSTATE_ERROR :
						    SUDMA_QSTATE_READY;
	return sudma_simple_cmd(to_sdev(ujfr->ub_dev), SUDMA_CMD_MODIFY_RQ,
				jfr->qid, s);
}

static int sudma_query_jfr(struct ubcore_jfr *jfr, struct ubcore_jfr_cfg *cfg,
			   struct ubcore_jfr_attr *attr)
{
	*cfg = jfr->jfr_cfg;
	attr->state = UBCORE_JFR_STATE_READY;
	return 0;
}

static int sudma_destroy_jfr(struct ubcore_jfr *ujfr)
{
	struct sudma_jfr *jfr = container_of(ujfr, struct sudma_jfr, base);
	struct sudma_dev *sdev = to_sdev(ujfr->ub_dev);

	sudma_target_cmd(sdev, false, ujfr->jfr_id.id, 0, 0);
	sudma_simple_cmd(sdev, SUDMA_CMD_DESTROY_RQ, jfr->qid, 0);
	spin_lock(&sdev->lock);
	sdev->rq_tbl[jfr->qid] = NULL;
	sdev->rq_uctx[jfr->qid] = NULL;
	spin_unlock(&sdev->lock);
	sudma_ring_fini(sdev, &jfr->ring);
	ida_free(&sdev->id_ida, ujfr->jfr_id.id);
	ida_free(&sdev->rq_ida, jfr->qid);
	kfree(jfr);
	return 0;
}

/* ---- jetty ---- */

static struct ubcore_jetty *sudma_create_jetty(struct ubcore_device *dev,
					       struct ubcore_jetty_cfg *cfg,
					       struct ubcore_udata *udata)
{
	struct sudma_dev *sdev = to_sdev(dev);
	struct sudma_jetty *jetty;
	struct sudma_jfr *jfr;
	int ret;

	if (!cfg->jfr || !cfg->send_jfc)
		return ERR_PTR(-EINVAL);
	jfr = container_of(cfg->jfr, struct sudma_jfr, base);
	jetty = kzalloc(sizeof(*jetty), GFP_KERNEL);
	if (!jetty)
		return ERR_PTR(-ENOMEM);
	ret = sudma_sq_init(sdev, &jetty->sq, SUDMA_OWNER_JETTY, cfg->id,
			    cfg->jfs_depth, cfg->max_send_sge,
			    cfg->max_inline_data, cfg->send_jfc, udata);
	if (ret)
		goto err_free;
	/* senders address the jetty; receives land in its (shared) jfr */
	ret = sudma_target_cmd(sdev, true, jetty->sq.id, jfr->qid,
			       jfr->base.jfr_cfg.flag.bs.token_policy !=
			       UBCORE_TOKEN_NONE ?
			       jfr->base.jfr_cfg.token_value.token : 0);
	if (ret)
		goto err_sq;
	jetty->jfr = jfr;
	jetty->base.jetty_id.id = jetty->sq.id;
	jetty->base.jetty_cfg = *cfg;
	jetty->base.jetty_cfg.id = jetty->sq.id;
	jetty->base.jetty_cfg.jfs_depth = 1u << jetty->sq.ring.log_depth;
	jetty->base.jetty_cfg.max_send_sge = jetty->sq.max_sge;
	jetty->base.jetty_cfg.max_send_rsge = max_t(u8, cfg->max_send_rsge, 1);
	jetty->base.jetty_cfg.max_inline_data = jetty->sq.max_inline;
	return &jetty->base;

err_sq:
	sudma_sq_fini(sdev, &jetty->sq);
err_free:
	kfree(jetty);
	return ERR_PTR(ret);
}

static int sudma_modify_jetty(struct ubcore_jetty *ujetty,
			      struct ubcore_jetty_attr *attr,
			      struct ubcore_udata *udata)
{
	struct sudma_jetty *jetty = container_of(ujetty, struct sudma_jetty,
						 base);

	if (!(attr->mask & UBCORE_JETTY_STATE))
		return 0;
	return sudma_sq_state(to_sdev(ujetty->ub_dev), &jetty->sq, attr->state);
}

static int sudma_query_jetty(struct ubcore_jetty *jetty,
			     struct ubcore_jetty_cfg *cfg,
			     struct ubcore_jetty_attr *attr)
{
	*cfg = jetty->jetty_cfg;
	attr->state = UBCORE_JETTY_STATE_READY;
	return 0;
}

static int sudma_flush_jetty(struct ubcore_jetty *jetty, int cr_cnt,
			     struct ubcore_cr *cr)
{
	return 0;
}

static int sudma_destroy_jetty(struct ubcore_jetty *ujetty)
{
	struct sudma_jetty *jetty = container_of(ujetty, struct sudma_jetty,
						 base);
	struct sudma_dev *sdev = to_sdev(ujetty->ub_dev);

	sudma_target_cmd(sdev, false, jetty->sq.id, 0, 0);
	sudma_sq_fini(sdev, &jetty->sq);
	kfree(jetty);
	return 0;
}

/* ---- import, bind and transport paths ---- */

/*
 * Nothing to set up: work requests carry the target EID, id and token,
 * which ubcore keeps in the tjetty.
 */
static struct ubcore_tjetty *
sudma_import_ex(struct ubcore_device *dev, struct ubcore_tjetty_cfg *cfg,
		struct ubcore_active_tp_cfg *active_tp_cfg,
		struct ubcore_udata *udata)
{
	struct ubcore_tjetty *tjetty = kzalloc(sizeof(*tjetty), GFP_KERNEL);

	return tjetty ? tjetty : ERR_PTR(-ENOMEM);
}

static int sudma_unimport(struct ubcore_tjetty *tjetty)
{
	kfree(tjetty);
	return 0;
}

static int sudma_bind_jetty_ex(struct ubcore_jetty *jetty,
			       struct ubcore_tjetty *tjetty,
			       struct ubcore_active_tp_cfg *active_tp_cfg,
			       struct ubcore_udata *udata)
{
	return 0;
}

static int sudma_unbind_jetty(struct ubcore_jetty *jetty)
{
	return 0;
}

/*
 * One transport path per (peer EID, transport mode). Delivery is reliable
 * and in order, so a path is just a handle.
 */
static int sudma_get_tp_list(struct ubcore_device *dev,
			     struct ubcore_get_tp_cfg *cfg, uint32_t *tp_cnt,
			     struct ubcore_tp_info *tp_list,
			     struct ubcore_udata *udata)
{
	union ubcore_tp_handle h = { 0 };
	u32 key;

	if (!tp_cnt || *tp_cnt < 1 || !tp_list)
		return -EINVAL;
	key = jhash(cfg->peer_eid.raw, sizeof(cfg->peer_eid.raw),
		    cfg->trans_mode);
	h.bs.tpid = (key & 0xffffff) | 1;
	h.bs.tpn_start = h.bs.tpid;
	h.bs.tp_cnt = 1;
	h.bs.ctp = cfg->flag.bs.ctp;
	h.bs.rtp = cfg->flag.bs.rtp;
	h.bs.utp = cfg->flag.bs.utp;
	tp_list[0].tp_handle = h;
	*tp_cnt = 1;
	return 0;
}

static int sudma_active_tp(struct ubcore_device *dev,
			   struct ubcore_active_tp_cfg *active_cfg)
{
	return 0;
}

static int sudma_deactive_tp(struct ubcore_device *dev,
			     union ubcore_tp_handle tp_handle,
			     struct ubcore_udata *udata)
{
	return 0;
}

struct ubcore_ops sudma_ops = {
	.owner = THIS_MODULE,
	.driver_name = SUDMA_DRV_NAME,
	.abi_version = SUDMA_ABI_VERSION,
	.query_device_attr = sudma_query_device_attr,
	.query_device_status = sudma_query_device_status,
	.config_device = sudma_config_device,
	.alloc_ucontext = sudma_alloc_ucontext,
	.free_ucontext = sudma_free_ucontext,
	.mmap = sudma_mmap,
	.disassociate_ucontext = sudma_disassociate_ucontext,
	.alloc_token_id = sudma_alloc_token_id,
	.free_token_id = sudma_free_token_id,
	.register_seg = sudma_register_seg,
	.unregister_seg = sudma_unregister_seg,
	.import_seg = sudma_import_seg,
	.unimport_seg = sudma_unimport_seg,
	.create_jfc = sudma_create_jfc,
	.modify_jfc = sudma_modify_jfc,
	.destroy_jfc = sudma_destroy_jfc,
	.rearm_jfc = sudma_rearm_jfc,
	.create_jfs = sudma_create_jfs,
	.modify_jfs = sudma_modify_jfs,
	.query_jfs = sudma_query_jfs,
	.flush_jfs = sudma_flush_jfs,
	.destroy_jfs = sudma_destroy_jfs,
	.create_jfr = sudma_create_jfr,
	.modify_jfr = sudma_modify_jfr,
	.query_jfr = sudma_query_jfr,
	.destroy_jfr = sudma_destroy_jfr,
	.import_jfr_ex = sudma_import_ex,
	.unimport_jfr = sudma_unimport,
	.create_jetty = sudma_create_jetty,
	.modify_jetty = sudma_modify_jetty,
	.query_jetty = sudma_query_jetty,
	.flush_jetty = sudma_flush_jetty,
	.destroy_jetty = sudma_destroy_jetty,
	.import_jetty_ex = sudma_import_ex,
	.unimport_jetty = sudma_unimport,
	.bind_jetty_ex = sudma_bind_jetty_ex,
	.unbind_jetty = sudma_unbind_jetty,
	.get_tp_list = sudma_get_tp_list,
	.active_tp = sudma_active_tp,
	.deactive_tp = sudma_deactive_tp,
	.post_jfs_wr = sudma_post_jfs_wr,
	.post_jfr_wr = sudma_post_jfr_wr,
	.post_jetty_send_wr = sudma_post_jetty_send_wr,
	.post_jetty_recv_wr = sudma_post_jetty_recv_wr,
	.poll_jfc = sudma_poll_jfc,
};
