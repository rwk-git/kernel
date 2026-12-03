/*
 * Software UDMA (sudma) device interface
 *
 * The interface between the QEMU "ub-sudma" PCI device, the guest kernel
 * module "sudma" and the user-space URMA provider "liburma_sudma". This
 * file is the reference copy; the kernel and UMDK carry identical copies.
 * It uses only fixed-size C types so that it builds in all three places.
 * All fields are little-endian.
 *
 * See ub_mem_design.md section 14.
 *
 * Copyright (c) 2026 Rick Wertenbroek
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef SUDMA_ABI_H
#define SUDMA_ABI_H

#define SUDMA_ABI_VERSION           1

#define SUDMA_PCI_VENDOR_ID         0x1b36
#define SUDMA_PCI_DEVICE_ID         0x0014

/* BARs */
#define SUDMA_BAR_REGS              0   /* registers, SUDMA_REGS_SIZE */
#define SUDMA_BAR_DB                2   /* doorbell pages */
#define SUDMA_BAR_MSIX              4

#define SUDMA_REGS_SIZE             0x1000
#define SUDMA_DB_PAGE_SIZE          0x1000
#define SUDMA_PAGE_SIZE             0x1000

/*
 * Registers in BAR 0, all 32 bits wide.
 * CMD: write the command block address, then write 1 to CMD_DOORBELL. The
 * command has completed when the write returns; CMD_STATUS (and the
 * block's status field) hold the result.
 * EQ: the event queue, a ring of struct sudma_eqe in guest memory, one
 * contiguous range. EQ_SIZE is log2 of the entry count (0: disabled).
 * Writing EQ_CI acknowledges entries; an interrupt (MSI-X vector 0) is
 * raised whenever a new entry is written while the queue was empty.
 */
#define SUDMA_REG_ID                0x00    /* SUDMA_ID */
#define SUDMA_REG_ABI_VERSION       0x04
#define SUDMA_REG_MAX_JFC           0x08
#define SUDMA_REG_MAX_SQ            0x0c
#define SUDMA_REG_MAX_RQ            0x10
#define SUDMA_REG_MAX_SEG           0x14
#define SUDMA_REG_MAX_SGE           0x18
#define SUDMA_REG_MAX_MSG           0x1c    /* bytes per work request */
#define SUDMA_REG_EID0              0x20    /* EID bytes 0-3 ... */
#define SUDMA_REG_EID3              0x2c    /* ... to 12-15 */
#define SUDMA_REG_CMD_ADDR_LO       0x30
#define SUDMA_REG_CMD_ADDR_HI       0x34
#define SUDMA_REG_CMD_DOORBELL      0x38
#define SUDMA_REG_CMD_STATUS        0x3c
#define SUDMA_REG_EQ_ADDR_LO        0x40
#define SUDMA_REG_EQ_ADDR_HI        0x44
#define SUDMA_REG_EQ_SIZE           0x48
#define SUDMA_REG_EQ_CI             0x4c
#define SUDMA_REG_MAX_TARGET        0x50
#define SUDMA_REG_MAX_INLINE        0x54

#define SUDMA_ID                    0x4d445553  /* "SUDM" */

/*
 * Doorbells in BAR 2: one page per queue, page number
 * SUDMA_DB_SQ_BASE + sq id, SUDMA_DB_RQ_BASE(max_sq) + rq id and
 * SUDMA_DB_JFC_BASE(max_sq, max_rq) + jfc id. A 32-bit write at offset 0:
 * - SQ, RQ: the new producer index (free running, modulo 2^32)
 * - JFC: the consumer index in bits 30:0, SUDMA_DB_JFC_ARM in bit 31 to
 *   request an event for the next completion
 */
#define SUDMA_DB_SQ_BASE            0
#define SUDMA_DB_RQ_BASE(max_sq)    (max_sq)
#define SUDMA_DB_JFC_BASE(max_sq, max_rq) ((max_sq) + (max_rq))
#define SUDMA_DB_JFC_ARM            (1u << 31)
#define SUDMA_DB_JFC_CI_MASK        0x7fffffffu

/* Commands */
enum sudma_cmd_opcode {
    SUDMA_CMD_NOP = 0,
    SUDMA_CMD_CREATE_JFC = 1,
    SUDMA_CMD_DESTROY_JFC = 2,
    SUDMA_CMD_CREATE_SQ = 3,
    SUDMA_CMD_DESTROY_SQ = 4,
    SUDMA_CMD_CREATE_RQ = 5,
    SUDMA_CMD_DESTROY_RQ = 6,
    SUDMA_CMD_SET_TARGET = 7,
    SUDMA_CMD_CLEAR_TARGET = 8,
    SUDMA_CMD_REG_SEG = 9,
    SUDMA_CMD_UNREG_SEG = 10,
    SUDMA_CMD_MODIFY_SQ = 11,
    SUDMA_CMD_MODIFY_RQ = 12,
};

/*
 * Command status values (also in CMD_STATUS); errno numbers as on Linux
 * so that the driver can return them directly.
 */
#define SUDMA_CMD_OK                0
#define SUDMA_CMD_EINVAL            22
#define SUDMA_CMD_EBUSY             16
#define SUDMA_CMD_ENOENT            2
#define SUDMA_CMD_EEXIST            17
#define SUDMA_CMD_EFAULT            14
#define SUDMA_CMD_ENOSPC            28

/*
 * A queue's memory: @pages points at an array of @nr_pages little-endian
 * 64-bit guest physical addresses, one per SUDMA_PAGE_SIZE page. Entries
 * never cross a page. The ring has 2^@log_depth entries of 2^@entry_shift
 * bytes.
 */
struct sudma_cmd_queue {
    uint64_t pages;
    uint32_t nr_pages;
    uint8_t log_depth;
    uint8_t entry_shift;
    uint16_t rsvd;
};

/*
 * The command block, 64 bytes. @id selects the object; the driver chooses
 * all ids (0 .. MAX_* - 1). @status is written by the device.
 *
 * CREATE_JFC:   q (entry_shift must be 6: struct sudma_cqe)
 * CREATE_SQ:    q; a0 = jfc id; a1 = source id (jetty or jfs id reported
 *               to receivers)
 * CREATE_RQ:    q; a0 = jfc id
 * SET_TARGET:   id = jetty or jfr id that remote senders address;
 *               a0 = rq id; a1 = token value (0: no check)
 * REG_SEG:      id = token id; q.pages/q.nr_pages = page list;
 *               a0 = va; a1 = length; a2 = token value (0: no check);
 *               a3 = SUDMA_SEG_* access flags; the first page holds
 *               va, at offset va % SUDMA_PAGE_SIZE
 * MODIFY_SQ/RQ: a0 = SUDMA_QSTATE_*
 * DESTROY_*, CLEAR_TARGET, UNREG_SEG: id only
 */
struct sudma_cmd {
    uint32_t opcode;
    uint32_t status;
    uint32_t id;
    uint32_t rsvd;
    struct sudma_cmd_queue q;
    uint64_t a0;
    uint64_t a1;
    uint64_t a2;
    uint64_t a3;
};

#define SUDMA_SEG_LOCAL_WRITE       (1u << 0)
#define SUDMA_SEG_REMOTE_READ       (1u << 1)
#define SUDMA_SEG_REMOTE_WRITE      (1u << 2)

#define SUDMA_QSTATE_READY          0
#define SUDMA_QSTATE_ERROR          1   /* flush all posted entries */

/* Event queue entry, 16 bytes */
enum sudma_eqe_type {
    SUDMA_EQE_COMP = 1,         /* id = jfc id */
    SUDMA_EQE_SQ_ERR = 2,       /* id = sq id */
    SUDMA_EQE_RQ_ERR = 3,       /* id = rq id */
};

struct sudma_eqe {
    uint32_t type;
    uint32_t id;
    uint32_t data;
    uint32_t phase;             /* bit 0: flips on each pass of the ring */
};

/* Work request opcodes */
enum sudma_wr_opcode {
    SUDMA_OP_SEND = 0,
    SUDMA_OP_SEND_IMM = 1,
    SUDMA_OP_WRITE = 2,
    SUDMA_OP_WRITE_IMM = 3,
    SUDMA_OP_READ = 4,
    SUDMA_OP_RECV = 0x80,       /* only in receive completions */
};

#define SUDMA_WQE_SIGNALED          (1u << 0)
#define SUDMA_WQE_INLINE            (1u << 1)
#define SUDMA_WQE_SOLICITED         (1u << 2)
#define SUDMA_WQE_FENCE             (1u << 3)

/* Scatter/gather entry: @va inside the local segment @token_id */
struct sudma_sge {
    uint64_t va;
    uint32_t len;
    uint32_t token_id;
};

/*
 * Send queue entry: this 64-byte header, then @num_sge SGEs, or @len bytes
 * of inline data with SUDMA_WQE_INLINE. The whole entry fits in
 * 2^entry_shift bytes.
 * SEND*:  dst_id = target jetty/jfr id, dst_token = its token value
 * WRITE*: rva/rtoken_id/rtoken = remote segment address, token id and
 *         token value; *_IMM also consumes a receive entry at dst_id
 *         (dst_token)
 * READ:   reads the SGE total at rva (rtoken_id, rtoken) into the SGEs
 * A token value of 0 on the target (jfr or segment) means no check.
 */
struct sudma_wqe {
    uint8_t opcode;
    uint8_t flags;
    uint8_t num_sge;
    uint8_t rsvd0;
    uint32_t len;               /* inline data length; else ignored */
    uint64_t user_ctx;
    uint8_t dst_eid[16];
    uint32_t dst_id;
    uint32_t dst_token;
    uint64_t rva;
    uint32_t rtoken_id;
    uint32_t rtoken;
    uint64_t imm;
};

/* Receive queue entry: this 16-byte header, then @num_sge SGEs */
struct sudma_rqe {
    uint64_t user_ctx;
    uint8_t num_sge;
    uint8_t rsvd[7];
};

/* Completion status */
enum sudma_cqe_status {
    SUDMA_CQE_OK = 0,
    SUDMA_CQE_LOC_LEN_ERR = 1,      /* message longer than the buffers */
    SUDMA_CQE_LOC_ACCESS_ERR = 2,   /* bad local segment, bounds, access */
    SUDMA_CQE_REM_ACCESS_ERR = 3,   /* bad remote token, bounds, access */
    SUDMA_CQE_REM_INVALID = 4,      /* no such target or peer */
    SUDMA_CQE_RNR = 5,              /* receiver had no receive entry */
    SUDMA_CQE_FLUSH = 6,            /* queue in error state */
    SUDMA_CQE_TRANSPORT_ERR = 7,    /* peer lost */
    SUDMA_CQE_LOC_OP_ERR = 8,       /* malformed work request */
};

#define SUDMA_CQE_F_RECV            (1u << 0)
#define SUDMA_CQE_F_IMM             (1u << 1)

/*
 * Completion queue entry, 64 bytes. @phase bit 0 is the owner bit: it is
 * 1 on the first pass of the ring, 0 on the second, and so on, so new
 * entries are recognised without reading the device's producer index.
 */
struct sudma_cqe {
    uint64_t user_ctx;
    uint8_t status;
    uint8_t opcode;             /* enum sudma_wr_opcode */
    uint8_t flags;              /* SUDMA_CQE_F_* */
    uint8_t phase;
    uint32_t byte_len;
    uint64_t imm;
    uint32_t local_id;          /* sq or rq id */
    uint32_t src_id;            /* receive: sender's source id */
    uint8_t src_eid[16];        /* receive: sender's EID */
    uint8_t rsvd[16];
};

/*
 * Provider-private data (ubcore "udata") between liburma_sudma and the
 * kernel module. The user provider allocates its rings in its own memory
 * (page aligned) and passes them in; the kernel pins them, programs the
 * device and returns the ids and the mmap offset of the doorbell page.
 */
#define SUDMA_MMAP_SQ               1
#define SUDMA_MMAP_RQ               2
#define SUDMA_MMAP_JFC              3
/* mmap offset (in pages) of the doorbell of queue @id of kind @type */
#define SUDMA_MMAP_PGOFF(type, id)  (((uint64_t)(type) << 20) | (id))

struct sudma_ctx_resp {
    uint32_t abi_version;
    uint32_t max_sge;
    uint32_t max_inline;
    uint32_t max_msg;
    uint8_t eid[16];
};

struct sudma_queue_req {
    uint64_t ring_va;           /* page aligned */
    uint32_t ring_len;          /* bytes, a multiple of SUDMA_PAGE_SIZE */
    uint8_t log_depth;
    uint8_t entry_shift;
    uint16_t rsvd;
};

struct sudma_queue_resp {
    uint32_t qid;               /* device sq, rq or jfc id */
    uint32_t id;                /* jfs, jfr or jetty id (0 for a jfc) */
    uint64_t db_pgoff;          /* SUDMA_MMAP_PGOFF() of the doorbell */
};

/* A jetty: its send queue, and the receive queue of its jfr */
struct sudma_jetty_req {
    struct sudma_queue_req sq;
};

#endif /* SUDMA_ABI_H */
