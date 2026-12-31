/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MSTAR_CTV_LED_H
#define _LINUX_MSTAR_CTV_LED_H

#include <linux/of.h>

struct device;

#define MSTAR_CTV_LED_GPIO 4

/*
 * Explicit board opt-in. The FG95 and FG95-V3 boards use a single PM pad
 * for both colours, red low and green high. Other boards retain legacy
 * behaviour; a matching GPIO number alone is not sufficient.
 */
static inline bool mstar_ctv_led_selected(struct device_node *node)
{
	u32 led, invert, bl, vcc;

	if (!IS_ENABLED(CONFIG_MSTAR_M7332) ||
	    !IS_ENABLED(CONFIG_MSTAR_SYSFS_BACKLIGHT) ||
	    !IS_ENABLED(CONFIG_MSTAR_GPIO) || !node ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "backlight") ||
	    (!IS_ENABLED(CONFIG_MSTAR_FG95_STATUS_LED) &&
	     !of_property_read_bool(node, "mstar,fg95-status-led")) ||
	    of_property_read_bool(node, "led-pwm-control-support") ||
	    of_property_read_u32(node, "led_gpio", &led) || led != MSTAR_CTV_LED_GPIO ||
	    of_property_read_u32(node, "led_gpio_invert", &invert) || invert ||
	    of_property_read_u32(node, "bl_ctrl", &bl) || bl == led)
		return false;
	if (!of_property_read_u32(node, "vcc_gpio", &vcc) && vcc == led)
		return false;
	return true;
}

int mstar_ctv_led_register(struct device *dev, unsigned int gpio);
void mstar_ctv_led_unregister(struct device *dev);
void mstar_ctv_led_blank(struct device *dev, bool blank);
void mstar_ctv_led_suspend(struct device *dev, bool suspend);

#endif
