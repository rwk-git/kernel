// SPDX-License-Identifier: GPL-2.0
/*
 * sudma_ktest: kernel URMA test for the sudma provider.
 *
 * role=server: create a jetty (id @jetty_id, token @token) and a segment
 *   of @len bytes (token @token), post receives and log the details
 *   needed by a client. On unload, check the received messages.
 * role=client: import the server's jetty and segment (@peer_eid,
 *   @seg_token_id, @seg_va) and run SEND, WRITE and READ against them,
 *   checking the data.
 * role=loop: both in one module, against this node's own EID.
 *
 * Results are logged as "sudma_ktest: PASS ..." or "FAIL ...".
 *
 * Copyright (c) 2026 Rick Wertenbroek
 */

#define pr_fmt(fmt) "sudma_ktest: " fmt

#include <linux/delay.h>
#include <linux/inet.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <ub/urma/ubcore_types.h>
#include <ub/urma/ubcore_api.h>
#include <ub/urma/ubcore_uapi.h>
#include <ub/urma/ubcore_opcode.h>

static char *role = "loop";
module_param(role, charp, 0444);
static char *device = "sudma0";
module_param(device, charp, 0444);
static char *peer_eid = "";
module_param(peer_eid, charp, 0444);
static uint jetty_id = 100;
module_param(jetty_id, uint, 0444);
static uint token = 0x5a5a;
module_param(token, uint, 0444);
static uint seg_token_id;
module_param(seg_token_id, uint, 0444);
static ulong seg_va;
module_param(seg_va, ulong, 0444);
static uint len = 64 * 1024;
module_param(len, uint, 0444);
static uint msgs = 8;
module_param(msgs, uint, 0444);

#define MSG_SIZE	4096
/* receives land at the start of the buffer, WRITE/READ use the rest */
#define RECV_AREA	(MSG_SIZE * msgs)

struct side {
	struct ubcore_device *dev;
	struct ubcore_jfc *jfc;
	struct ubcore_jfr *jfr;
	struct ubcore_jetty *jetty;
	struct ubcore_token_id *tid;
	struct ubcore_target_seg *seg;
	u8 *buf;
};

static struct ubcore_device *g_dev;
static struct side srv, cli;
static bool srv_up;

static int ktest_add(struct ubcore_device *dev)
{
	if (!g_dev && !strcmp(dev->dev_name, device))
		g_dev = dev;
	return 0;
}

static void ktest_remove(struct ubcore_device *dev, void *ctx)
{
}

static struct ubcore_client ktest_client = {
	.client_name = "sudma_ktest",
	.add = ktest_add,
	.remove = ktest_remove,
};

static u8 pattern(u32 i, u32 salt)
{
	return (u8)(i * 13 + salt * 7 + 1);
}

static int side_setup(struct side *s, u32 id)
{
	struct ubcore_jfc_cfg jfc_cfg = { .depth = 64 };
	struct ubcore_jfr_cfg jfr_cfg = {
		.depth = 32,
		.max_sge = 1,
		.trans_mode = UBCORE_TP_RM,
		.token_value = { token },
	};
	struct ubcore_jetty_cfg jetty_cfg = {
		.id = id,
		.jfs_depth = 32,
		.trans_mode = UBCORE_TP_RM,
		.max_send_sge = 1,
		.max_send_rsge = 1,
		.max_inline_data = 128,
	};
	union ubcore_token_id_flag tflag = { 0 };
	struct ubcore_seg_cfg seg_cfg = { 0 };

	s->dev = g_dev;
	s->jfc = ubcore_create_jfc(g_dev, &jfc_cfg, NULL, NULL, NULL);
	if (IS_ERR_OR_NULL(s->jfc))
		return -EIO;
	jfr_cfg.flag.bs.token_policy = UBCORE_TOKEN_PLAIN_TEXT;
	jfr_cfg.jfc = s->jfc;
	s->jfr = ubcore_create_jfr(g_dev, &jfr_cfg, NULL, NULL);
	if (IS_ERR_OR_NULL(s->jfr))
		return -EIO;
	jetty_cfg.flag.bs.share_jfr = 1;
	jetty_cfg.send_jfc = s->jfc;
	jetty_cfg.recv_jfc = s->jfc;
	jetty_cfg.jfr = s->jfr;
	s->jetty = ubcore_create_jetty(g_dev, &jetty_cfg, NULL, NULL);
	if (IS_ERR_OR_NULL(s->jetty))
		return -EIO;

	s->buf = vzalloc(RECV_AREA + len);
	if (!s->buf)
		return -ENOMEM;
	s->tid = ubcore_alloc_token_id(g_dev, tflag, NULL);
	if (IS_ERR_OR_NULL(s->tid))
		return -EIO;
	seg_cfg.va = (u64)(uintptr_t)s->buf;
	seg_cfg.len = RECV_AREA + len;
	seg_cfg.token_id = s->tid;
	seg_cfg.token_value.token = token;
	seg_cfg.flag.bs.token_policy = UBCORE_TOKEN_PLAIN_TEXT;
	seg_cfg.flag.bs.access = UBCORE_ACCESS_READ | UBCORE_ACCESS_WRITE;
	seg_cfg.flag.bs.token_id_valid = UBCORE_TOKEN_ID_VALID;
	s->seg = ubcore_register_seg(g_dev, &seg_cfg, NULL);
	if (IS_ERR_OR_NULL(s->seg))
		return -EIO;
	return 0;
}

static void side_teardown(struct side *s)
{
	if (!IS_ERR_OR_NULL(s->seg))
		ubcore_unregister_seg(s->seg);
	if (!IS_ERR_OR_NULL(s->tid))
		ubcore_free_token_id(s->tid);
	if (!IS_ERR_OR_NULL(s->jetty))
		ubcore_delete_jetty(s->jetty);
	if (!IS_ERR_OR_NULL(s->jfr))
		ubcore_delete_jfr(s->jfr);
	if (!IS_ERR_OR_NULL(s->jfc))
		ubcore_delete_jfc(s->jfc);
	vfree(s->buf);
	memset(s, 0, sizeof(*s));
}

/* Wait for one completion on @s's jfc. */
static int wait_cr(struct side *s, struct ubcore_cr *cr)
{
	int i;

	for (i = 0; i < 5000; i++) {
		int n = ubcore_poll_jfc(s->jfc, 1, cr);

		if (n == 1)
			return 0;
		if (n < 0)
			return n;
		usleep_range(1000, 2000);
	}
	return -ETIMEDOUT;
}

static int server_post_recvs(struct side *s)
{
	struct ubcore_jfr_wr *bad;
	u32 i;

	for (i = 0; i < msgs; i++) {
		struct ubcore_sge sge = {
			.addr = (u64)(uintptr_t)(s->buf + i * MSG_SIZE),
			.len = MSG_SIZE,
			.tseg = s->seg,
		};
		struct ubcore_jfr_wr wr = {
			.src = { .sge = &sge, .num_sge = 1 },
			.user_ctx = 1000 + i,
		};

		if (ubcore_post_jetty_recv_wr(s->jetty, &wr, &bad))
			return -EIO;
	}
	return 0;
}

/* Check the receives of @msgs SENDs of salt @salt, and the data */
static int server_check(struct side *s, u32 salt)
{
	struct ubcore_cr cr;
	u32 i, j;

	for (i = 0; i < msgs; i++) {
		if (wait_cr(s, &cr) || cr.status != UBCORE_CR_SUCCESS ||
		    !cr.flag.bs.s_r || cr.completion_len != MSG_SIZE ||
		    cr.user_ctx != 1000 + i || cr.imm_data != 0x1000 + i) {
			pr_err("FAIL receive %u: status %d len %u ctx %llu\n", i,
			       cr.status, cr.completion_len, cr.user_ctx);
			return -EIO;
		}
		for (j = 0; j < MSG_SIZE; j++) {
			if (s->buf[i * MSG_SIZE + j] != pattern(j, salt + i)) {
				pr_err("FAIL receive %u data at %u\n", i, j);
				return -EIO;
			}
		}
	}
	return 0;
}

static int client_run(struct side *c, union ubcore_eid *eid, u32 tid,
		      u64 va)
{
	struct ubcore_tjetty_cfg tcfg = {
		.id = { .eid = *eid, .id = jetty_id },
		.trans_mode = UBCORE_TP_RM,
		.type = UBCORE_JETTY,
		.token_value = { token },
		.tp_type = UBCORE_CTP,
	};
	struct ubcore_target_seg_cfg scfg = {
		.seg = {
			.ubva = { .eid = *eid, .va = va },
			.len = len,
			.token_id = tid,
		},
		.token_value = { token },
	};
	struct ubcore_target_seg *rseg;
	struct ubcore_tjetty *tjetty;
	struct ubcore_jfs_wr *bad;
	struct ubcore_cr cr;
	u8 *rw = c->buf + RECV_AREA;
	u32 i, j, n = len;
	int ret = -EIO;

	tcfg.flag.bs.token_policy = UBCORE_TOKEN_PLAIN_TEXT;
	tjetty = ubcore_import_jetty(c->dev, &tcfg, NULL);
	if (IS_ERR_OR_NULL(tjetty)) {
		pr_err("FAIL import jetty: %ld\n", PTR_ERR(tjetty));
		return -EIO;
	}
	scfg.seg.attr.bs.token_policy = UBCORE_TOKEN_PLAIN_TEXT;
	rseg = ubcore_import_seg(c->dev, &scfg, NULL);
	if (IS_ERR_OR_NULL(rseg)) {
		pr_err("FAIL import seg\n");
		goto out_tjetty;
	}

	/* SEND with immediate: @msgs messages of MSG_SIZE */
	for (i = 0; i < msgs; i++) {
		struct ubcore_sge sge = {
			.addr = (u64)(uintptr_t)c->buf,
			.len = MSG_SIZE,
			.tseg = c->seg,
		};
		struct ubcore_jfs_wr wr = {
			.opcode = UBCORE_OPC_SEND_IMM,
			.user_ctx = i,
			.tjetty = tjetty,
			.send = {
				.src = { .sge = &sge, .num_sge = 1 },
				.imm_data = 0x1000 + i,
			},
		};

		for (j = 0; j < MSG_SIZE; j++)
			c->buf[j] = pattern(j, 1 + i);
		wr.flag.bs.complete_enable = 1;
		if (ubcore_post_jetty_send_wr(c->jetty, &wr, &bad) ||
		    wait_cr(c, &cr) || cr.status != UBCORE_CR_SUCCESS) {
			pr_err("FAIL send %u: status %d\n", i, cr.status);
			goto out_seg;
		}
	}
	pr_info("send: %u x %u bytes ok\n", msgs, MSG_SIZE);

	/* WRITE the rw area, then READ it back into a cleared one */
	for (j = 0; j < n; j++)
		rw[j] = pattern(j, 99);
	{
		struct ubcore_sge lsge = {
			.addr = (u64)(uintptr_t)rw, .len = n, .tseg = c->seg,
		};
		struct ubcore_sge rsge = { .addr = va, .len = n, .tseg = rseg };
		struct ubcore_jfs_wr wr = {
			.opcode = UBCORE_OPC_WRITE,
			.user_ctx = 200,
			.tjetty = tjetty,
			.rw = {
				.src = { .sge = &lsge, .num_sge = 1 },
				.dst = { .sge = &rsge, .num_sge = 1 },
			},
		};

		wr.flag.bs.complete_enable = 1;
		if (ubcore_post_jetty_send_wr(c->jetty, &wr, &bad) ||
		    wait_cr(c, &cr) || cr.status != UBCORE_CR_SUCCESS) {
			pr_err("FAIL write: status %d\n", cr.status);
			goto out_seg;
		}
		memset(rw, 0, n);
		wr.opcode = UBCORE_OPC_READ;
		wr.user_ctx = 201;
		wr.rw.src.sge = &rsge;
		wr.rw.dst.sge = &lsge;
		if (ubcore_post_jetty_send_wr(c->jetty, &wr, &bad) ||
		    wait_cr(c, &cr) || cr.status != UBCORE_CR_SUCCESS) {
			pr_err("FAIL read: status %d\n", cr.status);
			goto out_seg;
		}
		for (j = 0; j < n; j++) {
			if (rw[j] != pattern(j, 99)) {
				pr_err("FAIL read data at %u\n", j);
				goto out_seg;
			}
		}
		pr_info("write + read: %u bytes ok\n", n);

		/* a wrong segment token is refused */
		scfg.token_value.token = token + 1;
		ubcore_unimport_seg(rseg);
		rseg = ubcore_import_seg(c->dev, &scfg, NULL);
		if (IS_ERR_OR_NULL(rseg))
			goto out_tjetty;
		rsge.tseg = rseg;
		wr.opcode = UBCORE_OPC_READ;
		wr.user_ctx = 202;
		if (ubcore_post_jetty_send_wr(c->jetty, &wr, &bad) ||
		    wait_cr(c, &cr) ||
		    cr.status != UBCORE_CR_REM_ACCESS_ABORT_ERR) {
			pr_err("FAIL bad token: status %d\n", cr.status);
			goto out_seg;
		}
		pr_info("bad token refused ok\n");
	}
	ret = 0;
out_seg:
	ubcore_unimport_seg(rseg);
out_tjetty:
	ubcore_unimport_jetty(tjetty);
	return ret;
}

static int __init ktest_init(void)
{
	union ubcore_eid eid = { 0 };
	int ret;

	ret = ubcore_register_client(&ktest_client);
	if (ret)
		return ret;
	if (!g_dev) {
		pr_err("FAIL no device %s\n", device);
		ret = -ENODEV;
		goto err;
	}

	if (!strcmp(role, "server") || !strcmp(role, "loop")) {
		ret = side_setup(&srv, jetty_id);
		if (!ret)
			ret = server_post_recvs(&srv);
		if (ret) {
			pr_err("FAIL server setup: %d\n", ret);
			side_teardown(&srv);
			goto err;
		}
		srv_up = true;
		pr_info("server: eid %pI6c jetty %u token 0x%x seg_token_id %u seg_va 0x%llx len %u\n",
			g_dev->eid_table.eid_entries[0].eid.raw, jetty_id, token,
			srv.tid->token_id, (u64)(uintptr_t)(srv.buf + RECV_AREA),
			len);
	}
	if (!strcmp(role, "client") || !strcmp(role, "loop")) {
		u32 tid = seg_token_id;
		u64 va = seg_va;

		if (!strcmp(role, "loop")) {
			eid = g_dev->eid_table.eid_entries[0].eid;
			tid = srv.tid->token_id;
			va = (u64)(uintptr_t)(srv.buf + RECV_AREA);
		} else if (in6_pton(peer_eid, -1, eid.raw, -1, NULL) != 1) {
			pr_err("FAIL bad peer_eid %s\n", peer_eid);
			ret = -EINVAL;
			goto err_srv;
		}
		ret = side_setup(&cli, jetty_id + 1);
		if (!ret)
			ret = client_run(&cli, &eid, tid, va);
		side_teardown(&cli);
		if (ret)
			goto err_srv;
		if (!strcmp(role, "loop")) {
			ret = server_check(&srv, 1);
			if (ret)
				goto err_srv;
		}
		pr_info("PASS client\n");
	}
	return 0;

err_srv:
	if (srv_up)
		side_teardown(&srv);
	srv_up = false;
err:
	ubcore_unregister_client(&ktest_client);
	return ret;
}

static void __exit ktest_exit(void)
{
	if (srv_up && !strcmp(role, "server")) {
		if (server_check(&srv, 1) == 0)
			pr_info("PASS server: %u messages received\n", msgs);
	}
	if (srv_up)
		side_teardown(&srv);
	ubcore_unregister_client(&ktest_client);
}

module_init(ktest_init);
module_exit(ktest_exit);
MODULE_DESCRIPTION("kernel URMA test for the sudma provider");
MODULE_LICENSE("GPL");
