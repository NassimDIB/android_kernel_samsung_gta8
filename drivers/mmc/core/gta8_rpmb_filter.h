/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Bring-up safety net for the gta8 test kernel: policy applied to raw MMC
 * ioctl commands (MMC_IOC_CMD / MMC_IOC_MULTI_CMD) aimed at the internal eMMC.
 *
 * The policy is a pure function of the command descriptor and of the data
 * buffer already copied into the kernel, so it can be built and exercised
 * from a userspace test harness as well.
 *
 * gta8_rpmb=ro  (default) RPMB: only read-type requests may reach the card.
 *                         Other areas: only SEND_EXT_CSD and SEND_STATUS.
 * gta8_rpmb=off           RPMB: every command is refused.
 *                         Other areas: same as "ro".
 * gta8_rpmb=rw            No filtering at all (mainline behaviour).
 */
#ifndef _GTA8_RPMB_FILTER_H
#define _GTA8_RPMB_FILTER_H

#ifdef __KERNEL__
#include <linux/types.h>
#endif

enum gta8_rpmb_mode {
	GTA8_RPMB_RO = 0,
	GTA8_RPMB_OFF,
	GTA8_RPMB_RW,
};

struct gta8_ioc_view {
	u32 opcode;
	u32 arg;
	u32 write_flag;
	u32 blksz;
	u32 blocks;
	u32 is_acmd;
	const u8 *buf;
	u64 buf_bytes;
};

#define GTA8_RPMB_FRAME_SIZE		512
#define GTA8_RPMB_REQ_RESP_OFFSET	510
#define GTA8_RPMB_RELIABLE_WRITE	0x80000000U

#define GTA8_RPMB_REQ_PROGRAM_KEY	0x0001
#define GTA8_RPMB_REQ_GET_COUNTER	0x0002
#define GTA8_RPMB_REQ_WRITE_DATA	0x0003
#define GTA8_RPMB_REQ_READ_DATA		0x0004
#define GTA8_RPMB_REQ_RESULT_READ	0x0005

#define GTA8_MMC_SEND_EXT_CSD		8
#define GTA8_MMC_SEND_STATUS		13
#define GTA8_MMC_READ_MULTIPLE_BLOCK	18
#define GTA8_MMC_WRITE_MULTIPLE_BLOCK	25

/* Request type of the first frame, or -1 when there is no complete frame. */
static inline int gta8_rpmb_req_type(const struct gta8_ioc_view *v)
{
	if (!v->buf || v->buf_bytes < GTA8_RPMB_FRAME_SIZE)
		return -1;
	return (v->buf[GTA8_RPMB_REQ_RESP_OFFSET] << 8) |
		v->buf[GTA8_RPMB_REQ_RESP_OFFSET + 1];
}

/*
 * RPMB area, read-only mode.
 *
 * The block driver issues CMD23 itself for every command sent through the
 * RPMB character device; its argument is the block count plus bit 31 of
 * write_flag. A state-changing RPMB request (key programming, authenticated
 * write, authenticated device configuration write) needs a request frame of
 * the matching type carried by CMD25. So only two shapes are let through,
 * with exact matches on every field that selects what the card does:
 *
 *  - CMD25 carrying exactly one frame whose request type is a read-type
 *    request, with the reliable-write bit clear;
 *  - CMD18 fetching response frames.
 *
 * Opcodes are compared for equality so that values aliasing to another
 * command index once truncated by a host controller are refused too.
 */
static inline const char *gta8_rpmb_ro_check(const struct gta8_ioc_view *v)
{
	if (v->is_acmd)
		return "application command";

	switch (v->opcode) {
	case GTA8_MMC_READ_MULTIPLE_BLOCK:
		if (v->write_flag)
			return "write_flag set on a read command";
		if (v->blksz != GTA8_RPMB_FRAME_SIZE || !v->blocks)
			return "unexpected read geometry";
		return NULL;
	case GTA8_MMC_WRITE_MULTIPLE_BLOCK:
		if (v->write_flag & GTA8_RPMB_RELIABLE_WRITE)
			return "reliable write";
		if (v->write_flag != 1)
			return "unexpected write_flag";
		if (v->blksz != GTA8_RPMB_FRAME_SIZE || v->blocks != 1 ||
		    v->buf_bytes != GTA8_RPMB_FRAME_SIZE || !v->buf)
			return "request is not exactly one frame";
		switch (gta8_rpmb_req_type(v)) {
		case GTA8_RPMB_REQ_GET_COUNTER:
		case GTA8_RPMB_REQ_READ_DATA:
		case GTA8_RPMB_REQ_RESULT_READ:
			return NULL;
		case GTA8_RPMB_REQ_PROGRAM_KEY:
			return "authentication key programming";
		case GTA8_RPMB_REQ_WRITE_DATA:
			return "authenticated data write";
		default:
			return "unknown request type";
		}
	default:
		return "opcode not allowed on RPMB";
	}
}

/*
 * User area and boot areas: nothing that can change the card or switch the
 * accessed partition. Only the two status/identification reads commonly
 * used by health tooling are kept.
 */
static inline const char *gta8_raw_check(const struct gta8_ioc_view *v)
{
	if (v->is_acmd)
		return "application command";

	switch (v->opcode) {
	case GTA8_MMC_SEND_EXT_CSD:
		if (v->write_flag)
			return "write_flag set on a read command";
		if (v->blksz != 512 || v->blocks != 1)
			return "unexpected read geometry";
		return NULL;
	case GTA8_MMC_SEND_STATUS:
		if (v->write_flag || v->buf_bytes)
			return "data phase on SEND_STATUS";
		if (v->arg & 0xffff)
			return "SEND_STATUS with HPI/SQS bits";
		return NULL;
	default:
		return "raw command not allowed on internal eMMC";
	}
}

/* Returns NULL when the command may be issued, else the refusal reason. */
static inline const char *gta8_ioc_check(enum gta8_rpmb_mode mode, int rpmb,
					 const struct gta8_ioc_view *v)
{
	if (mode == GTA8_RPMB_RW)
		return NULL;
	if (!rpmb)
		return gta8_raw_check(v);
	if (mode != GTA8_RPMB_RO)
		return "RPMB access disabled";
	return gta8_rpmb_ro_check(v);
}

#endif /* _GTA8_RPMB_FILTER_H */
