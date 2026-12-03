// SPDX-License-Identifier: GPL-2.0
/*
 * sudma: data path for kernel users (post, poll, rearm).
 *
 * User space has the same data path in liburma_sudma: both write the ring
 * formats of sudma_abi.h and ring the doorbells.
 *
 * Copyright (c) 2026 Rick Wertenbroek
 */

#include <linux/io.h>
#include <linux/string.h>

#include "sudma.h"

static void *sudma_entry(struct sudma_ring *r, u32 idx)
{
	return r->kva + ((size_t)(idx & ((1u << r->log_depth) - 1)) <<
			 r->entry_shift);
}

static int sudma_wr_opcode(enum ubcore_opcode op, u8 *out)
{
	switch (op) {
	case UBCORE_OPC_SEND:
		*out = SUDMA_OP_SEND;
		return 0;
	case UBCORE_OPC_SEND_IMM:
		*out = SUDMA_OP_SEND_IMM;
		return 0;
	case UBCORE_OPC_WRITE:
		*out = SUDMA_OP_WRITE;
		return 0;
	case UBCORE_OPC_WRITE_IMM:
		*out = SUDMA_OP_WRITE_IMM;
		return 0;
	case UBCORE_OPC_READ:
		*out = SUDMA_OP_READ;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static u32 sudma_sge_token_id(struct ubcore_sge *sge)
{
	return sge->tseg ? sge->tseg->seg.token_id : 0;
}

/* Local SGEs (or inline data) of @wr into the entry after @w */
static int sudma_fill_local(struct sudma_sq *sq, struct sudma_wqe *w,
			    struct ubcore_sg *sg, bool inl)
{
	struct sudma_sge *out = (struct sudma_sge *)(w + 1);
	u32 i, len = 0;

	if (inl) {
		u8 *p = (u8 *)(w + 1);

		for (i = 0; i < sg->num_sge; i++) {
			if (len + sg->sge[i].len > sq->max_inline)
				return -EINVAL;
			memcpy(p + len, (void *)(uintptr_t)sg->sge[i].addr,
			       sg->sge[i].len);
			len += sg->sge[i].len;
		}
		w->len = cpu_to_le32(len);
		return 0;
	}
	if (sg->num_sge > sq->max_sge)
		return -EINVAL;
	for (i = 0; i < sg->num_sge; i++) {
		out[i].va = cpu_to_le64(sg->sge[i].addr);
		out[i].len = cpu_to_le32(sg->sge[i].len);
		out[i].token_id = cpu_to_le32(sudma_sge_token_id(&sg->sge[i]));
	}
	w->num_sge = sg->num_sge;
	return 0;
}

static int sudma_build_wqe(struct sudma_sq *sq, struct ubcore_jfs_wr *wr,
			   struct ubcore_tjetty *def_tjetty,
			   struct sudma_wqe *w)
{
	struct ubcore_tjetty *tj = wr->tjetty ? wr->tjetty : def_tjetty;
	bool inl = wr->flag.bs.inline_flag;
	struct ubcore_sge *rsge;
	struct sudma_seg *rseg;
	int ret;

	memset(w, 0, 1u << sq->ring.entry_shift);
	ret = sudma_wr_opcode(wr->opcode, &w->opcode);
	if (ret)
		return ret;
	if (wr->flag.bs.complete_enable)
		w->flags |= SUDMA_WQE_SIGNALED;
	if (wr->flag.bs.solicited_enable)
		w->flags |= SUDMA_WQE_SOLICITED;
	if (wr->flag.bs.fence)
		w->flags |= SUDMA_WQE_FENCE;
	if (inl)
		w->flags |= SUDMA_WQE_INLINE;
	w->user_ctx = cpu_to_le64(wr->user_ctx);

	switch (w->opcode) {
	case SUDMA_OP_SEND:
	case SUDMA_OP_SEND_IMM:
		if (!tj)
			return -EINVAL;
		memcpy(w->dst_eid, tj->cfg.id.eid.raw, sizeof(w->dst_eid));
		w->dst_id = cpu_to_le32(tj->cfg.id.id);
		w->dst_token = cpu_to_le32(tj->cfg.token_value.token);
		w->imm = cpu_to_le64(wr->send.imm_data);
		return sudma_fill_local(sq, w, &wr->send.src, inl);
	case SUDMA_OP_WRITE:
	case SUDMA_OP_WRITE_IMM:
		/* src: local, dst: remote */
		if (wr->rw.dst.num_sge != 1)
			return -EINVAL;
		rsge = &wr->rw.dst.sge[0];
		ret = sudma_fill_local(sq, w, &wr->rw.src, inl);
		w->imm = cpu_to_le64(wr->rw.notify_data);
		if (tj) {
			w->dst_id = cpu_to_le32(tj->cfg.id.id);
			w->dst_token = cpu_to_le32(tj->cfg.token_value.token);
		}
		break;
	case SUDMA_OP_READ:
		/* src: remote, dst: local */
		if (inl || wr->rw.src.num_sge != 1)
			return -EINVAL;
		rsge = &wr->rw.src.sge[0];
		ret = sudma_fill_local(sq, w, &wr->rw.dst, false);
		break;
	default:
		return -EOPNOTSUPP;
	}
	if (ret)
		return ret;
	if (!rsge->tseg)
		return -EINVAL;
	rseg = container_of(rsge->tseg, struct sudma_seg, base);
	memcpy(w->dst_eid, rsge->tseg->seg.ubva.eid.raw, sizeof(w->dst_eid));
	w->rva = cpu_to_le64(rsge->addr);
	w->rtoken_id = cpu_to_le32(rsge->tseg->seg.token_id);
	w->rtoken = cpu_to_le32(rseg->token_value);
	w->len = cpu_to_le32(inl ? le32_to_cpu(w->len) : rsge->len);
	return 0;
}

static int sudma_post_sq(struct sudma_dev *sdev, struct sudma_sq *sq,
			 struct ubcore_tjetty *def_tjetty,
			 struct ubcore_jfs_wr *wr, struct ubcore_jfs_wr **bad_wr)
{
	unsigned long flags;
	int ret = 0;

	if (!sq->ring.kva)
		return -EINVAL;
	spin_lock_irqsave(&sq->lock, flags);
	for (; wr; wr = wr->next) {
		ret = sudma_build_wqe(sq, wr, def_tjetty,
				      sudma_entry(&sq->ring, sq->pi));
		if (ret) {
			*bad_wr = wr;
			break;
		}
		sq->pi++;
	}
	/* entries before the producer index */
	dma_wmb();
	sudma_db(sdev, SUDMA_DB_SQ_BASE + sq->qid, sq->pi);
	spin_unlock_irqrestore(&sq->lock, flags);
	return ret;
}

int sudma_post_jfs_wr(struct ubcore_jfs *jfs, struct ubcore_jfs_wr *wr,
		      struct ubcore_jfs_wr **bad_wr)
{
	struct sudma_jfs *j = container_of(jfs, struct sudma_jfs, base);

	return sudma_post_sq(to_sdev(jfs->ub_dev), &j->sq, NULL, wr, bad_wr);
}

int sudma_post_jetty_send_wr(struct ubcore_jetty *jetty,
			     struct ubcore_jfs_wr *wr,
			     struct ubcore_jfs_wr **bad_wr)
{
	struct sudma_jetty *j = container_of(jetty, struct sudma_jetty, base);

	return sudma_post_sq(to_sdev(jetty->ub_dev), &j->sq,
			     jetty->remote_jetty, wr, bad_wr);
}

int sudma_post_jfr_wr(struct ubcore_jfr *ujfr, struct ubcore_jfr_wr *wr,
		      struct ubcore_jfr_wr **bad_wr)
{
	struct sudma_jfr *jfr = container_of(ujfr, struct sudma_jfr, base);
	struct sudma_dev *sdev = to_sdev(ujfr->ub_dev);
	unsigned long flags;
	int ret = 0;
	u32 i;

	if (!jfr->ring.kva)
		return -EINVAL;
	spin_lock_irqsave(&jfr->lock, flags);
	for (; wr; wr = wr->next) {
		struct sudma_rqe *e = sudma_entry(&jfr->ring, jfr->pi);
		struct sudma_sge *sge = (struct sudma_sge *)(e + 1);

		if (wr->src.num_sge > jfr->max_sge) {
			*bad_wr = wr;
			ret = -EINVAL;
			break;
		}
		memset(e, 0, 1u << jfr->ring.entry_shift);
		e->user_ctx = cpu_to_le64(wr->user_ctx);
		e->num_sge = wr->src.num_sge;
		for (i = 0; i < wr->src.num_sge; i++) {
			sge[i].va = cpu_to_le64(wr->src.sge[i].addr);
			sge[i].len = cpu_to_le32(wr->src.sge[i].len);
			sge[i].token_id =
				cpu_to_le32(sudma_sge_token_id(&wr->src.sge[i]));
		}
		jfr->pi++;
	}
	dma_wmb();
	sudma_db(sdev, SUDMA_DB_RQ_BASE(sdev->max_sq) + jfr->qid, jfr->pi);
	spin_unlock_irqrestore(&jfr->lock, flags);
	return ret;
}

int sudma_post_jetty_recv_wr(struct ubcore_jetty *jetty,
			     struct ubcore_jfr_wr *wr,
			     struct ubcore_jfr_wr **bad_wr)
{
	struct sudma_jetty *j = container_of(jetty, struct sudma_jetty, base);

	return sudma_post_jfr_wr(&j->jfr->base, wr, bad_wr);
}

static enum ubcore_cr_status sudma_cr_status(u8 status)
{
	switch (status) {
	case SUDMA_CQE_OK:
		return UBCORE_CR_SUCCESS;
	case SUDMA_CQE_LOC_LEN_ERR:
		return UBCORE_CR_LOC_LEN_ERR;
	case SUDMA_CQE_LOC_ACCESS_ERR:
		return UBCORE_CR_LOC_ACCESS_ERR;
	case SUDMA_CQE_REM_ACCESS_ERR:
		return UBCORE_CR_REM_ACCESS_ABORT_ERR;
	case SUDMA_CQE_RNR:
		return UBCORE_CR_RNR_RETRY_CNT_EXC_ERR;
	case SUDMA_CQE_FLUSH:
		return UBCORE_CR_FLUSH_ERR;
	case SUDMA_CQE_TRANSPORT_ERR:
		return UBCORE_CR_ACK_TIMEOUT_ERR;
	case SUDMA_CQE_LOC_OP_ERR:
		return UBCORE_CR_LOC_OPERATION_ERR;
	default:
		return UBCORE_CR_REM_OPERATION_ERR;
	}
}

int sudma_poll_jfc(struct ubcore_jfc *ujfc, int cr_cnt, struct ubcore_cr *cr)
{
	struct sudma_jfc *jfc = container_of(ujfc, struct sudma_jfc, base);
	struct sudma_dev *sdev = to_sdev(ujfc->ub_dev);
	unsigned long flags;
	int n = 0;

	if (!jfc->ring.kva)
		return -EINVAL;
	spin_lock_irqsave(&jfc->lock, flags);
	while (n < cr_cnt) {
		struct sudma_cqe *e = sudma_entry(&jfc->ring, jfc->ci);
		u8 phase = ((jfc->ci >> jfc->ring.log_depth) & 1) ^ 1;
		struct ubcore_cr *c = &cr[n];

		if ((READ_ONCE(e->phase) & 1) != phase)
			break;
		dma_rmb();
		memset(c, 0, sizeof(*c));
		c->status = sudma_cr_status(e->status);
		c->user_ctx = le64_to_cpu(e->user_ctx);
		c->completion_len = le32_to_cpu(e->byte_len);
		c->local_id = le32_to_cpu(e->local_id);
		if (e->flags & SUDMA_CQE_F_RECV) {
			c->flag.bs.s_r = 1;
			if (e->opcode == SUDMA_OP_WRITE_IMM)
				c->opcode = UBCORE_CR_OPC_WRITE_WITH_IMM;
			else if (e->flags & SUDMA_CQE_F_IMM)
				c->opcode = UBCORE_CR_OPC_SEND_WITH_IMM;
			else
				c->opcode = UBCORE_CR_OPC_SEND;
			c->imm_data = le64_to_cpu(e->imm);
			c->remote_id.id = le32_to_cpu(e->src_id);
			memcpy(c->remote_id.eid.raw, e->src_eid,
			       sizeof(c->remote_id.eid.raw));
		}
		jfc->ci++;
		n++;
	}
	if (n)
		sudma_db(sdev, SUDMA_DB_JFC_BASE(sdev->max_sq, sdev->max_rq) +
			 jfc->qid, jfc->ci & SUDMA_DB_JFC_CI_MASK);
	spin_unlock_irqrestore(&jfc->lock, flags);
	return n;
}

int sudma_rearm_jfc(struct ubcore_jfc *ujfc, bool solicited_only)
{
	struct sudma_jfc *jfc = container_of(ujfc, struct sudma_jfc, base);
	struct sudma_dev *sdev = to_sdev(ujfc->ub_dev);

	sudma_db(sdev, SUDMA_DB_JFC_BASE(sdev->max_sq, sdev->max_rq) + jfc->qid,
		 (jfc->ci & SUDMA_DB_JFC_CI_MASK) | SUDMA_DB_JFC_ARM);
	return 0;
}
