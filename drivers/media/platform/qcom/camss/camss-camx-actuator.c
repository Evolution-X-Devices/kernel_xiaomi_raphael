// SPDX-License-Identifier: GPL-2.0-only
/* CamX lens actuator access on the OnePlus 7 Pro and Xiaomi raphael. */

#include <linux/bits.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/list.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include <media/i2c/guacamole-vcm.h>
#include <media/i2c/raphael-vcm.h>
#include <media/v4l2-ctrls.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "camss-camx-priv.h"

#define CAMX_ACTUATOR_ENTITY	(MEDIA_ENT_F_OLD_BASE + 9)
#define CAMX_ACTUATOR_INIT	0
#define CAMX_ACTUATOR_AUTO	1
#define CAMX_ACTUATOR_MANUAL	2
#define CAMX_ACTUATOR_NOP	127
#define CAMX_CMD_BUF_GENERIC	9
#define CAMX_ACTUATOR_I2C_INFO	4
#define CAMX_ACTUATOR_FAST_PLUS	3
#define CAMX_ACTUATOR_POLL	0x09010101
#define CAMX_ACTUATOR_WRITE	0x05010001
#define CAMX_ACTUATOR_BYTE	0x0101
#define CAMX_ACTUATOR_WORD	0x0102
#define CAMX_ACTUATOR_WAIT_US	0x0902
#define CAMX_ACTUATOR_WAIT_MS	0x0903

enum camx_actuator_state {
	CAMX_ACTUATOR_ACQUIRED,
	CAMX_ACTUATOR_CONFIGURED,
	CAMX_ACTUATOR_STARTED,
};

struct camx_actuator_i2c_info {
	u16 address;
	u8 frequency;
	u8 type;
};

static_assert(sizeof(struct cam_actuator_query_cap) == 8);
static_assert(sizeof(struct camx_actuator_i2c_info) == 4);

struct camx_actuator_file {
	struct v4l2_fh fh;
	u64 generation;
	s32 session;
	s32 device;
};

#define CAMX_ACTUATOR_MAX_DYN_OPS	8

struct camx_actuator_reg_op {
	u16 reg;
	u16 val;
	bool word;
};

struct camx_actuator_move {
	u32 delay_us;
	u16 position;
	u8 num_ops;
	struct camx_actuator_reg_op ops[CAMX_ACTUATOR_MAX_DYN_OPS];
};

struct camx_actuator_request {
	struct list_head list;
	struct camx_actuator_move move;
	u64 id;
};

struct camss_camx_actuator {
	struct camss_camx *camx;
	struct v4l2_subdev *sd;
	struct video_device *video;
	struct v4l2_ctrl *focus;
	struct camx_actuator_file *lease;
	const struct guacamole_vcm_profile *profile;
	struct list_head requests;
	enum camx_actuator_state state;
	enum camx_sensor_slot slot;
	u32 index;
	bool dynamic;
	bool configured;
};

static const u32 camx_actuator_power[] = {
	0x02000001, 4, 0, 0, 0x09030005,
	0x03000001, 4, 0, 0, 0x09030001,
};

static bool camx_actuator_is_ready(const struct camss_camx_actuator *actuator)
{
	return actuator->dynamic ? actuator->configured : (actuator->profile != NULL);
}

static int camx_actuator_read_cmd(struct cam_crm_memory *mem, const struct camx_cmd_buf *cmd,
				  u32 type, size_t length, void *data)
{
	if (cmd->type != type || cmd->length != length || cmd->length > cmd->size ||
	    !IS_ALIGNED(cmd->offset, sizeof(u32)))
		return -EINVAL;

	return camss_camx_read(mem, cmd->handle, cmd->offset, cmd->size, length, data);
}

#if IS_BUILTIN(CONFIG_VIDEO_RAPHAEL_VCM)
/*
 * Generic CamX I2C command interpreter for raphael VCMs: executes random/seq
 * byte/word writes and waits directly on the actuator's CCI bus.
 */
static int camx_actuator_exec_dynamic_i2c(struct camss_camx_actuator *actuator,
					  const u8 *buf, size_t len,
					  struct camx_actuator_move *out_move)
{
	size_t pos = 0;
	int ret;

	if (out_move)
		*out_move = (struct camx_actuator_move) {};

	while (pos + 4 <= len) {
		u8 cmd_type = buf[pos + 3];

		if (cmd_type == CAMX_ACTUATOR_I2C_INFO) {
			u16 slave = get_unaligned_le16(buf + pos) >> 1;

			if (!out_move) {
				ret = raphael_vcm_enable(actuator->sd, (u8)slave);
				if (ret)
					return ret;
			}
			pos += 4;
		} else if (cmd_type == 0x05 || cmd_type == 0x06) {
			/* Random (0x05) or sequential (0x06) I2C write */
			u16 count = get_unaligned_le16(buf + pos);
			u8 data_type = buf[pos + 4];
			bool word = data_type == 2;
			size_t entry_bytes = cmd_type == 0x05 ? 8 : 4;
			u32 seq_reg = 0;

			if (pos + 8 > len || !count)
				return -EINVAL;
			if (cmd_type == 0x06) {
				if (pos + 12 > len)
					return -EINVAL;
				seq_reg = get_unaligned_le32(buf + pos + 8);
				pos += 12;
			} else {
				pos += 8;
			}
			if (pos + (size_t)count * entry_bytes > len)
				return -EINVAL;

			for (unsigned int i = 0; i < count; i++) {
				u32 r_addr, r_val;

				if (cmd_type == 0x05) {
					r_addr = get_unaligned_le32(buf + pos + i * 8);
					r_val = get_unaligned_le32(buf + pos + i * 8 + 4);
				} else {
					r_addr = seq_reg + i * (word ? 2 : 1);
					r_val = get_unaligned_le32(buf + pos + i * 4);
				}

				if (out_move) {
					if (out_move->num_ops >= CAMX_ACTUATOR_MAX_DYN_OPS)
						return -EINVAL;
					out_move->ops[out_move->num_ops++] = (struct camx_actuator_reg_op) {
						.reg = (u16)r_addr,
						.val = (u16)r_val,
						.word = word,
					};
				} else {
					ret = raphael_vcm_write(actuator->sd, (u16)r_addr,
								(u16)r_val, word);
					if (ret)
						return ret;
				}
			}
			pos += (size_t)count * entry_bytes;
		} else if (cmd_type == 0x09) {
			u8 op = buf[pos + 2];
			u16 wait_val = get_unaligned_le16(buf + pos);

			if (op == 0x01) {
				/* Poll command (20 bytes) */
				if (pos + 20 > len)
					return -EINVAL;
				if (!out_move)
					fsleep(1000);
				pos += 20;
			} else {
				u32 delay_us = (op == 0x03) ? (u32)wait_val * 1000 : wait_val;

				if (out_move)
					out_move->delay_us += min_t(u32, delay_us, 20000);
				else if (delay_us)
					fsleep(min_t(u32, delay_us, 20000));
				pos += 4;
			}
		} else {
			return -EINVAL;
		}
	}

	return pos == len ? 0 : -EINVAL;
}

static int camx_actuator_init_dynamic(struct camss_camx_actuator *actuator,
				      struct cam_crm_memory *mem,
				      const struct camx_cmd_buf *cmd,
				      unsigned int num_cmd)
{
	struct camx_actuator_i2c_info info;
	u8 *i2c_buf __free(kfree) = NULL;
	int ret;

	if (num_cmd < 1)
		return -EINVAL;

	if (cmd[0].type == CAMX_CMD_BUF_GENERIC && cmd[0].length == sizeof(info)) {
		ret = camx_actuator_read_cmd(mem, &cmd[0], CAMX_CMD_BUF_GENERIC,
					     sizeof(info), &info);
		if (ret)
			return ret;
		if (info.type != CAMX_ACTUATOR_I2C_INFO)
			return -EINVAL;
		ret = raphael_vcm_enable(actuator->sd, (u8)(info.address >> 1));
		if (ret)
			return ret;
	}

	for (unsigned int i = 0; i < num_cmd; i++) {
		if (cmd[i].type != CAMX_CMD_BUF_I2C || !cmd[i].length)
			continue;
		if (cmd[i].length > SZ_4K || cmd[i].length > cmd[i].size ||
		    !IS_ALIGNED(cmd[i].offset, sizeof(u32)))
			return -EINVAL;

		kfree(i2c_buf);
		i2c_buf = kmalloc(cmd[i].length, GFP_KERNEL_ACCOUNT);
		if (!i2c_buf)
			return -ENOMEM;
		ret = camss_camx_read(mem, cmd[i].handle, cmd[i].offset,
				      cmd[i].size, cmd[i].length, i2c_buf);
		if (ret)
			return ret;
		ret = camx_actuator_exec_dynamic_i2c(actuator, i2c_buf, cmd[i].length, NULL);
		if (ret)
			return ret;
	}

	actuator->configured = true;
	if (actuator->state == CAMX_ACTUATOR_ACQUIRED)
		actuator->state = CAMX_ACTUATOR_CONFIGURED;
	return 0;
}

static int camx_actuator_parse_dynamic_move(struct camss_camx_actuator *actuator,
					    struct cam_crm_memory *mem,
					    const struct camx_cmd_buf *cmd,
					    struct camx_actuator_move *move)
{
	u8 buf[128];
	int ret;

	if (!cmd->length || cmd->length > sizeof(buf) || cmd->length > cmd->size ||
	    cmd->type != CAMX_CMD_BUF_I2C || !IS_ALIGNED(cmd->offset, sizeof(u32)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd->handle, cmd->offset, cmd->size, cmd->length, buf);
	if (ret)
		return ret;
	return camx_actuator_exec_dynamic_i2c(actuator, buf, cmd->length, move);
}
#endif

static int camx_actuator_init(struct camss_camx_actuator *actuator,
			      struct cam_crm_memory *mem, const struct camx_cmd_buf *cmd)
{
#if IS_BUILTIN(CONFIG_VIDEO_GUACAMOLE_VCM)
	const struct guacamole_vcm_profile *profile;
	struct camx_actuator_i2c_info info;
	u32 power[ARRAY_SIZE(camx_actuator_power)];
	u32 settings[10];
	bool ofilm;
	int ret;

	ret = camss_camx_sensor_is_ofilm(actuator->camx, actuator->slot, &ofilm);
	if (ret)
		return ret;
	profile = guacamole_vcm_profile(actuator->sd, ofilm);
	if (!profile)
		return -ENODEV;
	ret = camx_actuator_read_cmd(mem, &cmd[0], CAMX_CMD_BUF_GENERIC, sizeof(info), &info);
	if (ret)
		return ret;
	if (info.address != profile->address << 1 || info.frequency != CAMX_ACTUATOR_FAST_PLUS ||
	    info.type != CAMX_ACTUATOR_I2C_INFO)
		return -EINVAL;

	ret = camx_actuator_read_cmd(mem, &cmd[1], CAMX_CMD_BUF_GENERIC, sizeof(power), power);
	if (ret)
		return ret;
	power[0] &= ~GENMASK(23, 16);
	power[5] &= ~GENMASK(23, 16);
	if (memcmp(power, camx_actuator_power, sizeof(power)))
		return -EINVAL;

	ret = camx_actuator_read_cmd(mem, &cmd[2], CAMX_CMD_BUF_I2C,
				    profile->position_shift ? sizeof(settings) : 5 * sizeof(u32),
				    settings);
	if (ret)
		return ret;
	if (settings[0] != CAMX_ACTUATOR_POLL || (u16)settings[1] != profile->ready_timeout_ms ||
	    settings[2] != profile->ready_reg || settings[3] > U16_MAX || settings[4] != U16_MAX)
		return -EINVAL;
	if (profile->position_shift &&
	    (settings[5] != CAMX_ACTUATOR_WRITE || (u16)settings[6] != CAMX_ACTUATOR_BYTE ||
	     settings[7] != GUACAMOLE_AK7374_CONTROL || settings[8] != GUACAMOLE_AK7374_ACTIVE ||
	     settings[9] != (CAMX_ACTUATOR_WAIT_US << 16 | 100)))
		return -EINVAL;

	ret = guacamole_vcm_enable(actuator->sd, profile);
	if (!ret) {
		actuator->profile = profile;
		if (actuator->state == CAMX_ACTUATOR_ACQUIRED)
			actuator->state = CAMX_ACTUATOR_CONFIGURED;
	}
	return ret;
#else
	return -ENODEV;
#endif
}

static int camx_actuator_parse_move(const struct guacamole_vcm_profile *profile,
				    struct cam_crm_memory *mem, const struct camx_cmd_buf *cmd,
				    struct camx_actuator_move *move)
{
	u32 settings[5], code;
	u16 delay;
	int ret;

	*move = (struct camx_actuator_move) {};
	if (cmd->length != 4 * sizeof(u32) && cmd->length != sizeof(settings))
		return -EINVAL;
	ret = camx_actuator_read_cmd(mem, cmd, CAMX_CMD_BUF_I2C, cmd->length, settings);
	if (ret)
		return ret;
	if (settings[0] != CAMX_ACTUATOR_WRITE || (u16)settings[1] != CAMX_ACTUATOR_WORD ||
	    settings[2] != profile->position_reg)
		return -EINVAL;
	code = settings[3];
	if (!IS_ALIGNED(code, BIT(profile->position_shift)) ||
	    code >> profile->position_shift > GUACAMOLE_VCM_MAX_POSITION)
		return -ERANGE;

	move->position = code >> profile->position_shift;
	move->delay_us = 0;
	if (cmd->length != sizeof(settings))
		return 0;

	delay = settings[4];
	switch (settings[4] >> 16) {
	case CAMX_ACTUATOR_WAIT_US:
		if (!delay || delay >= 2000)
			return -EINVAL;
		move->delay_us = delay;
		return 0;
	case CAMX_ACTUATOR_WAIT_MS:
		if (delay < 2 || delay > DIV_ROUND_UP(U16_MAX, 1000))
			return -EINVAL;
		move->delay_us = delay * 1000;
		return 0;
	default:
		return -EINVAL;
	}
}

static int camx_actuator_move(struct camss_camx_actuator *actuator,
			      const struct camx_actuator_move *move)
{
	int ret = 0;

#if IS_BUILTIN(CONFIG_VIDEO_RAPHAEL_VCM)
	if (actuator->dynamic) {
		for (unsigned int i = 0; i < move->num_ops; i++) {
			ret = raphael_vcm_write(actuator->sd, move->ops[i].reg,
						move->ops[i].val, move->ops[i].word);
			if (ret)
				return ret;
		}
		if (move->delay_us)
			fsleep(move->delay_us);
		return 0;
	}
#endif

	ret = v4l2_ctrl_s_ctrl(actuator->focus, move->position);
	if (!ret && move->delay_us)
		fsleep(move->delay_us);
	return ret;
}

static struct camss_camx_actuator *camx_actuator_for_device(struct camss_camx *camx, s32 device)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < ARRAY_SIZE(camx->actuators); i++) {
		struct camss_camx_actuator *actuator = camx->actuators[i];

		if (actuator && actuator->lease && actuator->lease->device == device)
			return actuator;
	}
	return NULL;
}

static int camx_actuator_apply(struct camss_camx *camx, s32 device, u64 request_id)
{
	struct camss_camx_actuator *actuator = camx_actuator_for_device(camx, device);
	struct camx_actuator_request *req;
	int ret;

	if (!actuator)
		return 0;
	list_for_each_entry(req, &actuator->requests, list) {
		if (req->id != request_id)
			continue;
		ret = camx_actuator_move(actuator, &req->move);
		list_del(&req->list);
		kfree(req);
		return ret;
	}
	return 0;
}

static void camx_actuator_cancel(struct camss_camx *camx, s32 device, u64 request_id)
{
	struct camss_camx_actuator *actuator = camx_actuator_for_device(camx, device);
	struct camx_actuator_request *req, *tmp;

	if (!actuator)
		return;
	list_for_each_entry_safe(req, tmp, &actuator->requests, list) {
		if (request_id && req->id != request_id)
			continue;
		list_del(&req->list);
		kfree(req);
	}
}

static const struct camss_camx_timing_ops camx_actuator_timing_ops = {
	.apply = camx_actuator_apply,
	.cancel = camx_actuator_cancel,
};

static int camx_actuator_notify(struct camss_camx_actuator *actuator, u64 request_id)
{
	int ret;

	ret = camss_camx_stage_device_request(actuator->camx, actuator->lease->device,
					      request_id, CAMX_FRAME_TIMING_NORMAL);
	/* CamX may send both a lens command and a NOP for one frame. */
	return ret == -EALREADY ? 0 : ret;
}

static int camx_actuator_stage_move(struct camss_camx_actuator *actuator,
				    u64 request_id, const struct camx_actuator_move *move)
{
	struct camx_actuator_request *req;
	int ret;

	list_for_each_entry(req, &actuator->requests, list)
		if (req->id == request_id)
			return -EALREADY;
	req = kmalloc_obj(*req, GFP_KERNEL_ACCOUNT);
	if (!req)
		return -ENOMEM;
	req->id = request_id;
	req->move = *move;
	list_add_tail(&req->list, &actuator->requests);
	ret = camx_actuator_notify(actuator, request_id);
	if (ret)
		camx_actuator_cancel(actuator->camx, actuator->lease->device, request_id);
	return ret;
}

static int camx_actuator_config(struct camss_camx_actuator *actuator,
				struct camx_actuator_file *ctx, struct cam_crm_memory *mem,
				void __user *arg, u32 size)
{
	struct cam_config_dev_cmd config;
	struct camx_actuator_move move;
	struct camx_cmd_buf cmd[3];
	struct camx_packet pkt;
	size_t cmd_offset, offset, bytes;
	u32 handle;
	int ret;

	if (size != sizeof(config))
		return -EINVAL;
	if (copy_from_user(&config, arg, sizeof(config)))
		return -EFAULT;
	if (actuator->lease != ctx || config.session_handle != ctx->session ||
	    config.dev_handle != ctx->device)
		return -ENOENT;
	handle = config.packet_handle;
	if ((config.packet_handle != handle && config.packet_handle != (u64)(s64)(s32)handle) ||
	    config.offset > SIZE_MAX || !IS_ALIGNED(config.offset, sizeof(u32)))
		return -EINVAL;

	ret = camss_camx_read(mem, handle, config.offset, sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	pkt.op_code &= GENMASK(23, 0);
	if (pkt.size < sizeof(pkt) || pkt.request_id > S64_MAX ||
	    pkt.num_io_configs || pkt.num_patches)
		return -EINVAL;
	if (pkt.op_code == CAMX_ACTUATOR_NOP) {
		if (!camx_actuator_is_ready(actuator))
			return -EPIPE;
		if (!pkt.request_id)
			return -EINVAL;
		if (!pkt.num_cmd_buf)
			return camx_actuator_notify(actuator, pkt.request_id);
	}
	if (!pkt.num_cmd_buf || pkt.num_cmd_buf > ARRAY_SIZE(cmd) ||
	    (!actuator->dynamic && pkt.num_cmd_buf != 1 && pkt.num_cmd_buf != ARRAY_SIZE(cmd)) ||
	    !IS_ALIGNED(pkt.cmd_buf_offset, sizeof(u32)))
		return -EINVAL;

	bytes = pkt.num_cmd_buf * sizeof(*cmd);
	if (check_add_overflow(sizeof(pkt), pkt.cmd_buf_offset, &cmd_offset) ||
	    cmd_offset > pkt.size || bytes > pkt.size - cmd_offset ||
	    check_add_overflow((size_t)config.offset, cmd_offset, &offset))
		return -EINVAL;
	ret = camss_camx_read(mem, handle, offset, pkt.size - cmd_offset, bytes, cmd);
	if (ret)
		return ret;

#if IS_BUILTIN(CONFIG_VIDEO_RAPHAEL_VCM)
	if (actuator->dynamic &&
	    (pkt.num_cmd_buf > 1 || (!actuator->configured && pkt.op_code == CAMX_ACTUATOR_INIT))) {
		if (pkt.op_code != CAMX_ACTUATOR_INIT || pkt.request_id)
			return -EINVAL;
		return camx_actuator_init_dynamic(actuator, mem, cmd, pkt.num_cmd_buf);
	}
#endif

	if (pkt.num_cmd_buf == ARRAY_SIZE(cmd)) {
		if (pkt.op_code != CAMX_ACTUATOR_INIT || pkt.request_id)
			return -EINVAL;
		return camx_actuator_init(actuator, mem, cmd);
	}
	if (!camx_actuator_is_ready(actuator))
		return -EPIPE;
	if (pkt.op_code == CAMX_ACTUATOR_NOP) {
		if (cmd[0].length)
			return -EINVAL;
		return camx_actuator_notify(actuator, pkt.request_id);
	}
	if (pkt.op_code != CAMX_ACTUATOR_INIT && pkt.op_code != CAMX_ACTUATOR_AUTO &&
	    pkt.op_code != CAMX_ACTUATOR_MANUAL)
		return -EINVAL;

#if IS_BUILTIN(CONFIG_VIDEO_RAPHAEL_VCM)
	if (actuator->dynamic)
		ret = camx_actuator_parse_dynamic_move(actuator, mem, cmd, &move);
	else
#endif
		ret = camx_actuator_parse_move(actuator->profile, mem, cmd, &move);
	if (ret)
		return ret;
	if (pkt.op_code == CAMX_ACTUATOR_MANUAL) {
		if (!pkt.request_id)
			return -EINVAL;
		return camx_actuator_stage_move(actuator, pkt.request_id, &move);
	}
	ret = camx_actuator_move(actuator, &move);
	if (ret || !pkt.request_id)
		return ret;
	ret = camx_actuator_notify(actuator, pkt.request_id);
	return ret == -ENOLINK ? 0 : ret;
}

static int camx_actuator_acquire(struct camss_camx_actuator *actuator, struct camx_actuator_file *ctx,
				 struct camss_camx_file *owner, void __user *arg, u32 size)
{
	struct cam_sensor_acquire_dev acquire;
	s32 handle;

	if (size != sizeof(acquire))
		return -EINVAL;
	if (copy_from_user(&acquire, arg, sizeof(acquire)))
		return -EFAULT;
	if (acquire.handle_type != CAM_HANDLE_USER_POINTER || acquire.reserved || acquire.info_handle)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, acquire.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (!actuator->camx->sensors[actuator->slot])
		return -ENODEV;
	if (actuator->lease)
		return -EBUSY;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE, acquire.session_handle);
	if (handle < 0)
		return handle;
	acquire.device_handle = handle;
	if (copy_to_user(arg, &acquire, sizeof(acquire))) {
		camss_camx_handle_drop(owner, handle);
		return -EFAULT;
	}
	camss_camx_handle_timing(owner, handle, 1, &camx_actuator_timing_ops);

	ctx->session = acquire.session_handle;
	ctx->device = handle;
	actuator->lease = ctx;
	actuator->state = CAMX_ACTUATOR_ACQUIRED;
	return 0;
}

static int camx_actuator_drop_lease(struct camss_camx_actuator *actuator)
{
	int ret = 0;

	if (!actuator->lease)
		return 0;
	camx_actuator_cancel(actuator->camx, actuator->lease->device, 0);
#if IS_BUILTIN(CONFIG_VIDEO_RAPHAEL_VCM)
	if (actuator->dynamic)
		ret = raphael_vcm_disable(actuator->sd);
#endif
#if IS_BUILTIN(CONFIG_VIDEO_GUACAMOLE_VCM)
	if (!actuator->dynamic)
		ret = guacamole_vcm_disable(actuator->sd);
#endif
	if (ret)
		dev_warn(actuator->sd->dev, "failed to stop actuator: %pe\n", ERR_PTR(ret));
	camss_camx_handle_drop(actuator->camx->owner, actuator->lease->device);
	actuator->profile = NULL;
	actuator->configured = false;
	actuator->lease = NULL;
	return ret;
}

static int camx_actuator_change_state(struct camss_camx_actuator *actuator,
				      struct camx_actuator_file *ctx,
				      const struct cam_control *ctl, void __user *arg)
{
	struct cam_release_dev_cmd cmd;

	if (ctl->size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (actuator->lease != ctx || cmd.session_handle != ctx->session || cmd.dev_handle != ctx->device)
		return -ENOENT;

	switch (ctl->op_code) {
	case CAM_START_DEV:
		if (actuator->state != CAMX_ACTUATOR_CONFIGURED)
			return -EINVAL;
		actuator->state = CAMX_ACTUATOR_STARTED;
		return 0;
	case CAM_STOP_DEV:
		if (actuator->state != CAMX_ACTUATOR_STARTED)
			return -EINVAL;
		camx_actuator_cancel(actuator->camx, ctx->device, 0);
		actuator->state = CAMX_ACTUATOR_CONFIGURED;
		return 0;
	case CAM_RELEASE_DEV:
		if (actuator->state == CAMX_ACTUATOR_STARTED)
			return -EBUSY;
		return camx_actuator_drop_lease(actuator);
	default:
		return -ENOTTY;
	}
}

u32 camss_camx_actuator_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	lockdep_assert_held(&camx->lock);
	return camx->actuators[slot] ? camx->actuators[slot]->index : U32_MAX;
}

void camss_camx_actuator_release_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	lockdep_assert_held(&camx->lock);
	if (camx->actuators[slot])
		camx_actuator_drop_lease(camx->actuators[slot]);
}

void camss_camx_actuators_release(struct camss_camx *camx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camx->actuators); i++)
		camss_camx_actuator_release_slot(camx, i);
}

static int camx_actuator_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct camss_camx_actuator *actuator = video_get_drvdata(video);
	struct camss_camx *camx = actuator->camx;
	struct camx_actuator_file *ctx;

	guard(mutex)(&camx->lock);
	if (!camx->online || camx->actuators[actuator->slot] != actuator)
		return -ENODEV;
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;

	ctx = kzalloc_obj(*ctx, GFP_KERNEL_ACCOUNT);
	if (!ctx)
		return -ENOMEM;
	ctx->generation = camx->owner->generation;
	v4l2_fh_init(&ctx->fh, video);
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int camx_actuator_close(struct file *file)
{
	struct camss_camx_actuator *actuator = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_actuator_file *ctx = container_of(fh, typeof(*ctx), fh);
	int ret = 0;

	scoped_guard(mutex, &actuator->camx->lock)
		if (actuator->lease == ctx)
			ret = camx_actuator_drop_lease(actuator);
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);
	return ret;
}

static long camx_actuator_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx_actuator *actuator = video_drvdata(file);
	const struct cam_actuator_query_cap caps = { .slot_info = actuator->index };
	struct camss_camx *camx = actuator->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_actuator_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct camss_camx_file *owner;
	struct cam_control ctl;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return camss_camx_event_ioctl(file, cmd, arg);
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (!ctl.handle || ctl.reserved || ctl.handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;
	data = u64_to_user_ptr(ctl.handle);

	guard(mutex)(&camx->lock);
	if (!camx->online || camx->actuators[actuator->slot] != actuator)
		return -ENODEV;
	owner = camx->owner;
	if (!owner || owner->generation != ctx->generation || owner->tgid != task_tgid(current))
		return -EACCES;

	switch (ctl.op_code) {
	case CAM_QUERY_CAP:
		if (ctl.size != sizeof(caps))
			return -EINVAL;
		return copy_to_user(data, &caps, sizeof(caps)) ? -EFAULT : 0;
	case CAM_ACQUIRE_DEV:
		return camx_actuator_acquire(actuator, ctx, owner, data, ctl.size);
	case CAM_CONFIG_DEV:
		return camx_actuator_config(actuator, ctx, owner->mem, data, ctl.size);
	case CAM_START_DEV:
	case CAM_STOP_DEV:
	case CAM_RELEASE_DEV:
		return camx_actuator_change_state(actuator, ctx, &ctl, data);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long camx_actuator_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_actuator_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_actuator_fops = {
	.owner = THIS_MODULE,
	.open = camx_actuator_open,
	.release = camx_actuator_close,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camx_actuator_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_actuator_compat_ioctl,
#endif
};

static void camx_actuator_free(struct video_device *video)
{
	kfree(video_get_drvdata(video));
	video_device_release(video);
}

int camss_camx_actuator_register(struct camss_camx *camx, struct v4l2_subdev *sd)
{
	struct camss_camx_actuator *actuator;
	struct v4l2_ctrl *focus;
	struct video_device *video;
	enum camx_sensor_slot slot;
	u32 index;
	bool dynamic = false;
	int ret;

#if IS_BUILTIN(CONFIG_VIDEO_RAPHAEL_VCM)
	int r_slot = raphael_vcm_slot(sd);

	if (r_slot >= 0) {
		slot = r_slot == 0 ? CAMX_MAIN_SLOT : CAMX_TELEPHOTO_SLOT;
		index = (u32)r_slot;
		dynamic = true;
	}
#endif

	if (!dynamic) {
#if IS_BUILTIN(CONFIG_VIDEO_GUACAMOLE_VCM)
		enum guacamole_vcm_slot g_idx = guacamole_vcm_slot(sd);

		switch (g_idx) {
		case GUACAMOLE_VCM_MAIN:
			slot = CAMX_MAIN_SLOT;
			break;
		case GUACAMOLE_VCM_TELEPHOTO:
			slot = CAMX_TELEPHOTO_SLOT;
			break;
		case GUACAMOLE_VCM_ULTRAWIDE:
			slot = CAMX_ULTRAWIDE_SLOT;
			break;
		default:
			return -ENODEV;
		}
		index = g_idx;
#else
		return -ENODEV;
#endif
	}

	focus = v4l2_ctrl_find(sd->ctrl_handler, V4L2_CID_FOCUS_ABSOLUTE);
	if (!focus)
		return -ENODEV;

	guard(mutex)(&camx->lock);
	if (camx->actuators[slot])
		return -EBUSY;
	actuator = kzalloc_obj(*actuator);
	if (!actuator)
		return -ENOMEM;
	video = video_device_alloc();
	if (!video) {
		kfree(actuator);
		return -ENOMEM;
	}
	actuator->camx = camx;
	actuator->sd = sd;
	actuator->video = video;
	actuator->focus = focus;
	actuator->slot = slot;
	actuator->index = index;
	actuator->dynamic = dynamic;
	INIT_LIST_HEAD(&actuator->requests);
	strscpy(video->name, "cam-actuator");
	video->dev_parent = sd->dev;
	video->fops = &camx_actuator_fops;
	video->release = camx_actuator_free;
	video_set_drvdata(video, actuator);
	ret = camss_camx_register_devnode(camx, video, CAMX_ACTUATOR_ENTITY);
	if (!ret)
		camx->actuators[slot] = actuator;
	return ret;
}

void camss_camx_actuator_unregister(struct camss_camx *camx, struct v4l2_subdev *sd)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camx->actuators); i++) {
		struct camss_camx_actuator *actuator;

		scoped_guard(mutex, &camx->lock) {
			actuator = camx->actuators[i];
			if (actuator && actuator->sd == sd) {
				camx_actuator_drop_lease(actuator);
				camx->actuators[i] = NULL;
			} else {
				actuator = NULL;
			}
		}
		if (!actuator)
			continue;
		media_device_unregister_entity(&actuator->video->entity);
		video_unregister_device(actuator->video);
		return;
	}
}
