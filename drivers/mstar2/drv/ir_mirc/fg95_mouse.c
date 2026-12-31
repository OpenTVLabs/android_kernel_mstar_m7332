// SPDX-License-Identifier: GPL-2.0
#include "ir_core.h"

#define FG95_MOUSE_SCAN 0x7f4d
#define FG95_MOUSE_STEP 12

void fg95_mouse_register(struct mstar_ir_dev *dev, struct device *parent)
{
	struct input_dev *mouse = devm_input_allocate_device(parent);
	int ret;

	if (!mouse) {
		dev_warn(parent, "Cannot allocate FG95 IR mouse\n");
		return;
	}

	mouse->name = "FG95 IR Mouse";
	mouse->phys = "fg95-ir/input0";
	mouse->id.bustype = BUS_VIRTUAL;
	input_set_capability(mouse, EV_KEY, BTN_LEFT);
	input_set_capability(mouse, EV_REL, REL_X);
	input_set_capability(mouse, EV_REL, REL_Y);
	ret = input_register_device(mouse);
	if (ret) {
		dev_warn(parent, "Cannot register FG95 IR mouse: %d\n", ret);
		return;
	}
	dev->mouse = mouse;
}

bool fg95_mouse_keydown(struct mstar_ir_dev *dev, bool repeat)
{
	struct input_dev *mouse = dev->mouse;

	if (!mouse || (dev->last_scancode >> 8) != (FG95_MOUSE_SCAN >> 8))
		return false;

	if (dev->last_scancode == FG95_MOUSE_SCAN &&
	    dev->last_keycode == KEY_MOUSE) {
		if (!repeat)
			dev->mouse_mode = !dev->mouse_mode;
		return true;
	}

	if (!dev->mouse_mode)
		return false;

	switch (dev->last_keycode) {
	case KEY_LEFT:
		input_report_rel(mouse, REL_X, -FG95_MOUSE_STEP);
		break;
	case KEY_RIGHT:
		input_report_rel(mouse, REL_X, FG95_MOUSE_STEP);
		break;
	case KEY_UP:
		input_report_rel(mouse, REL_Y, -FG95_MOUSE_STEP);
		break;
	case KEY_DOWN:
		input_report_rel(mouse, REL_Y, FG95_MOUSE_STEP);
		break;
	case KEY_ENTER:
		if (repeat)
			return true;
		input_report_key(mouse, BTN_LEFT, 1);
		break;
	default:
		return false;
	}
	input_sync(mouse);
	return true;
}

void fg95_mouse_repeat(struct mstar_ir_dev *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->keylock, flags);
	if (dev->mouse_key)
		fg95_mouse_keydown(dev, true);
	spin_unlock_irqrestore(&dev->keylock, flags);
}

void fg95_mouse_keyup(struct mstar_ir_dev *dev)
{
	if (dev->last_keycode == KEY_ENTER) {
		input_report_key(dev->mouse, BTN_LEFT, 0);
		input_sync(dev->mouse);
	}
	dev->mouse_key = false;
}
