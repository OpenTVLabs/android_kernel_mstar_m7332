// SPDX-License-Identifier: GPL-2.0-only
/*
 * Single owner of the FG95 dual-colour status indicator.  The red and green
 * diodes are selected by opposite levels of one pad, not two GPIO outputs.
 * No register writes are made until the board explicitly opts in.
 */
#include <linux/device.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mstar_ctv_led.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>

#if IS_ENABLED(CONFIG_MSTAR_GPIO)
#include "../gpio/mdrv_gpio.h"
#endif

enum led_pattern {
	LED_STEADY,
	LED_BLINK,
	LED_REMOTE,
};

static DEFINE_MUTEX(lifecycle_lock);
static DEFINE_MUTEX(led_lock);
static struct device *led_owner;
static struct class *led_class;
static unsigned int led_gpio;
static bool led_active, led_blank, led_suspended;
static int led_color = -1, blink_duration = -1;
static unsigned int blink_interval = 50;
static enum led_pattern pattern;
static unsigned long next_tick, deadline;
static bool finite;
static int next_color;

#define LED_MAX_MS (24U * 60U * 60U * 1000U)
#define LED_FIRST_MS 100U
#define LED_REMOTE_MS 400U

static void led_tick(struct work_struct *work);
static DECLARE_DELAYED_WORK(led_work, led_tick);

/* Caller holds led_lock, and has reserved this output GPIO. */
static void led_drive(int green)
{
	#if IS_ENABLED(CONFIG_MSTAR_GPIO)
	if (green)
		MDrv_GPIO_Pull_High(led_gpio);
	else
		MDrv_GPIO_Pull_Low(led_gpio);
#endif
	led_color = green;
}

static void led_stop(void)
{
	pattern = LED_STEADY;
	finite = false;
	blink_duration = -1;
	cancel_delayed_work(&led_work);
}

static void led_schedule(unsigned int ms)
{
	unsigned long delta = max_t(unsigned long, 1, msecs_to_jiffies(ms));

	next_tick = jiffies + delta;
	mod_delayed_work(system_wq, &led_work, delta);
}

static void led_tick(struct work_struct *work)
{
	unsigned long now;

	mutex_lock(&led_lock);
	if (!led_active || led_blank || led_suspended ||
	    pattern == LED_STEADY)
		goto out;
	/* A queued callback from an earlier request cannot advance a new one. */
	now = jiffies;
	if (time_before(now, next_tick)) {
		mod_delayed_work(system_wq, &led_work, next_tick - now);
		goto out;
	}
	if (finite && time_after_eq(now, deadline)) {
		led_drive(1);
		led_stop();
		goto out;
	}
	led_drive(next_color);
	next_color = !next_color;
	led_schedule(pattern == LED_REMOTE ? LED_FIRST_MS : blink_interval);
out:
	mutex_unlock(&led_lock);
}

static int led_writable(void)
{
	if (!led_active)
		return -ENODEV;
	if (led_blank || led_suspended)
		return -EBUSY;
	return 0;
}

static ssize_t color_show(struct class *cls, struct class_attribute *attr,
			  char *buf)
{
	ssize_t ret;

	mutex_lock(&led_lock);
	ret = scnprintf(buf, PAGE_SIZE, "current color :%d\n", led_color);
	mutex_unlock(&led_lock);
	return ret;
}

static ssize_t color_store(struct class *cls, struct class_attribute *attr,
			   const char *buf, size_t count)
{
	unsigned int color;
	int ret = kstrtouint(buf, 0, &color);

	if (ret || color > 1)
		return -EINVAL;
	mutex_lock(&led_lock);
	ret = led_writable();
	if (!ret) {
		led_stop();
		led_drive(color);
	}
	mutex_unlock(&led_lock);
	return ret ? ret : count;
}
static CLASS_ATTR_RW(color);

static ssize_t blink_show(struct class *cls, struct class_attribute *attr,
			  char *buf)
{
	ssize_t ret;

	mutex_lock(&led_lock);
	ret = scnprintf(buf, PAGE_SIZE, "current blink :%d\n", blink_duration);
	mutex_unlock(&led_lock);
	return ret;
}

static ssize_t blink_store(struct class *cls, struct class_attribute *attr,
			   const char *buf, size_t count)
{
	unsigned int duration;
	int ret = kstrtouint(buf, 0, &duration);

	if (ret || duration > LED_MAX_MS)
		return -EINVAL;
	mutex_lock(&led_lock);
	ret = led_writable();
	if (!ret && duration && duration < 3 * blink_interval)
		ret = -EINVAL;
	if (!ret) {
		led_stop();
		pattern = LED_BLINK;
		blink_duration = duration;
		finite = duration != 0;
		deadline = jiffies + msecs_to_jiffies(duration);
		next_color = 1;
		led_schedule(LED_FIRST_MS);
	}
	mutex_unlock(&led_lock);
	return ret ? ret : count;
}
static CLASS_ATTR_RW(blink);

static ssize_t blink_freq_show(struct class *cls, struct class_attribute *attr,
			       char *buf)
{
	ssize_t ret;

	mutex_lock(&led_lock);
	ret = scnprintf(buf, PAGE_SIZE, "current blink_freq :%u\n",
			blink_interval);
	mutex_unlock(&led_lock);
	return ret;
}

static ssize_t blink_freq_store(struct class *cls, struct class_attribute *attr,
				const char *buf, size_t count)
{
	unsigned int interval;
	int ret = kstrtouint(buf, 0, &interval);

	if (ret || !interval || interval > LED_MAX_MS / 3)
		return -EINVAL;
	mutex_lock(&led_lock);
	ret = led_writable();
	if (!ret)
		blink_interval = interval;
	mutex_unlock(&led_lock);
	return ret ? ret : count;
}
static CLASS_ATTR_RW(blink_freq);

static ssize_t remote_show(struct class *cls, struct class_attribute *attr,
			   char *buf)
{
	return 0;
}

static ssize_t remote_store(struct class *cls, struct class_attribute *attr,
			    const char *buf, size_t count)
{
	unsigned int value;
	int ret = kstrtouint(buf, 0, &value);

	if (ret || value != 1)
		return -EINVAL;
	mutex_lock(&led_lock);
	ret = led_writable();
	if (!ret) {
		led_stop();
		pattern = LED_REMOTE;
		finite = true;
		deadline = jiffies + msecs_to_jiffies(LED_REMOTE_MS);
		next_color = 1;
		led_schedule(LED_FIRST_MS);
	}
	mutex_unlock(&led_lock);
	return ret ? ret : count;
}
static CLASS_ATTR_RW(remote);

static ssize_t help_show(struct class *cls, struct class_attribute *attr,
			 char *buf)
{
	return scnprintf(buf, PAGE_SIZE,
		"color: 0 red, 1 green\n"
		"blink: 0 continuous, positive duration in milliseconds\n"
		"blink_freq: interval in milliseconds (default 50)\n"
		"remote: 1 for remote feedback\n");
}
static CLASS_ATTR_RO(help);

static struct class_attribute * const led_attrs[] = {
	&class_attr_color, &class_attr_blink, &class_attr_blink_freq,
	&class_attr_remote, &class_attr_help,
};

int mstar_ctv_led_register(struct device *dev, unsigned int gpio)
{
	unsigned int i;
	int ret;

	if (!mstar_ctv_led_selected(dev->of_node) || gpio != MSTAR_CTV_LED_GPIO)
		return -EINVAL;
	mutex_lock(&lifecycle_lock);
	if (led_owner) {
		ret = -EBUSY;
		goto out;
	}
	ret = gpio_request(gpio, "ctv-status-led");
	if (ret)
		goto out;
	/* Do not change pinmux or output enable; the board must configure it. */
	ret = gpiod_get_direction(gpio_to_desc(gpio));
	if (ret) {
		if (ret > 0)
			ret = -EIO;
		goto free_gpio;
	}
	led_class = class_create(THIS_MODULE, "ctv_led");
	if (IS_ERR(led_class)) {
		ret = PTR_ERR(led_class);
		led_class = NULL;
		goto free_gpio;
	}
	mutex_lock(&led_lock);
	led_gpio = gpio;
	led_owner = dev;
	led_blank = false;
	led_suspended = false;
	led_color = -1;
	blink_duration = -1;
	blink_interval = 50;
	pattern = LED_STEADY;
	finite = false;
	/* Publish active only after all class files have been installed. */
	mutex_unlock(&led_lock);
	for (i = 0; i < ARRAY_SIZE(led_attrs); i++) {
		ret = class_create_file(led_class, led_attrs[i]);
		if (ret)
			goto destroy_class;
	}
	mutex_lock(&led_lock);
	led_active = true;
	mutex_unlock(&led_lock);
	goto out;

destroy_class:
	while (i)
		class_remove_file(led_class, led_attrs[--i]);
	class_destroy(led_class);
	led_class = NULL;
	mutex_lock(&led_lock);
	led_owner = NULL;
	mutex_unlock(&led_lock);
free_gpio:
	gpio_free(gpio);
out:
	mutex_unlock(&lifecycle_lock);
	return ret;
}

void mstar_ctv_led_unregister(struct device *dev)
{
	unsigned int i;

	mutex_lock(&lifecycle_lock);
	mutex_lock(&led_lock);
	if (led_owner != dev) {
		mutex_unlock(&led_lock);
		goto out;
	}
	led_active = false;
	led_stop();
	mutex_unlock(&led_lock);
	cancel_delayed_work_sync(&led_work);
	for (i = 0; i < ARRAY_SIZE(led_attrs); i++)
		class_remove_file(led_class, led_attrs[i]);
	class_destroy(led_class);
	led_class = NULL;
	gpio_free(led_gpio);
	mutex_lock(&led_lock);
	led_owner = NULL;
	mutex_unlock(&led_lock);
out:
	mutex_unlock(&lifecycle_lock);
}

void mstar_ctv_led_blank(struct device *dev, bool blank)
{
	mutex_lock(&led_lock);
	if (led_active && led_owner == dev) {
		led_blank = blank;
		if (blank) {
			led_stop();
			if (!led_suspended)
				led_drive(0);
		}
	}
	mutex_unlock(&led_lock);
}

void mstar_ctv_led_suspend(struct device *dev, bool suspend)
{
	mutex_lock(&led_lock);
	if (led_active && led_owner == dev) {
		led_suspended = suspend;
		if (suspend)
			led_stop();
		else if (led_blank)
			led_drive(0);
	}
	mutex_unlock(&led_lock);
}
