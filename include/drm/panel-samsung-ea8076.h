/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DRM_PANEL_SAMSUNG_EA8076_H
#define _DRM_PANEL_SAMSUNG_EA8076_H

#include <linux/notifier.h>

/* Called with the new enum msm_dpu_panel_power_state while committing a frame. */
int ea8076_register_notifier(struct notifier_block *nb);
int ea8076_unregister_notifier(struct notifier_block *nb);

#endif
