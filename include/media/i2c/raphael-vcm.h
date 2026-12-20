/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_RAPHAEL_VCM_H
#define MEDIA_I2C_RAPHAEL_VCM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define RAPHAEL_VCM_REGISTERED		_IO('C', 10)
#define RAPHAEL_VCM_UNREGISTERED	_IO('C', 11)

struct v4l2_subdev;

int raphael_vcm_slot(struct v4l2_subdev *sd);
int raphael_vcm_enable(struct v4l2_subdev *sd, u8 slave_addr);
int raphael_vcm_disable(struct v4l2_subdev *sd);
int raphael_vcm_write(struct v4l2_subdev *sd, u16 reg, u16 val, bool word);

#endif
