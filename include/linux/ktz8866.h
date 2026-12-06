/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_KTZ8866_H
#define _LINUX_KTZ8866_H

#include <linux/kconfig.h>

#if IS_REACHABLE(CONFIG_BACKLIGHT_KTZ8866)
void ktz8866_bias_enable(void);
void ktz8866_bias_disable(void);
#else
static inline void ktz8866_bias_enable(void)
{
}

static inline void ktz8866_bias_disable(void)
{
}
#endif

#endif
