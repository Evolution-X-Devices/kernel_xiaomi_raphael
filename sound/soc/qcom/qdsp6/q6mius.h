/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_Q6MIUS_H
#define _QCOM_Q6MIUS_H

#include <linux/types.h>

struct apr_resp_pkt;
struct device;
struct snd_soc_component;

#define Q6MIUS_EVENT	0x0ff10208

void q6mius_attach(struct device *dev);
void q6mius_detach(struct device *dev);
void q6mius_ssr_down(struct device *dev);
void q6mius_ssr_up(struct device *dev);
void q6mius_receive(struct device *dev, const struct apr_resp_pkt *pkt);
void q6mius_set_instance_id_support(bool supported);
int q6mius_add_controls(struct snd_soc_component *component);

#endif
