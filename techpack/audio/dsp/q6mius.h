/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _Q6MIUS_H
#define _Q6MIUS_H

#include <linux/types.h>

struct snd_soc_component;

#define MIUS_MODULE_TX		0x0f010201
#define MIUS_PARAM_SET		2
#define MIUS_EVENT_OPCODE	0x0ff10208

#ifdef CONFIG_US_PROXIMITY
void q6mius_receive(const void *payload, u32 size);
void q6mius_reset(void);
int q6mius_add_controls(struct snd_soc_component *component);
int afe_mius_set_param(void *data, u32 size);
#else
static inline void q6mius_receive(const void *payload, u32 size) { }
static inline void q6mius_reset(void) { }
static inline int q6mius_add_controls(struct snd_soc_component *component)
{
	return 0;
}
#endif

#endif
