// SPDX-License-Identifier: GPL-2.0-only
/*
 * Egis ET516 fingerprint sensor behind a QSEE app
 *
 * The secure world owns the SPI bus of the sensor. A signed app there captures,
 * enrolls and matches. This driver powers the sensor, reports its interrupt,
 * loads the app and passes messages to it.
 *
 * The power sequence follows the downstream ET5xx driver.
 * Copyright (C) 2016 Samsung Electronics.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include <uapi/linux/et516.h>

/* Messages, or the image of the app, and then the empty table of buffers. */
#define ET516_POOL_SIZE		(ET516_BUFFER_SIZE + PAGE_SIZE)
#define ET516_MAX_SEGMENTS	100

struct et516 {
	struct miscdevice misc;
	struct device *dev;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	const char *app_name;
	const char *library_name;
	struct qcom_tzmem_pool *pool;
	void *buffer;

	struct mutex lock;	/* protects everything below and the buffer */
	wait_queue_head_t wait;
	u32 app_id;
	int irq;
	bool open;
	bool waiting;
	bool wake;
	bool stuck;		/* the secure world may still use the buffer */
	bool fired;
};

static irqreturn_t et516_interrupt(int irq, void *data)
{
	struct et516 *sensor = data;

	/* The line stays low until the secure app has served the sensor. */
	disable_irq_nosync(irq);
	WRITE_ONCE(sensor->fired, true);
	pm_wakeup_event(sensor->dev, 1000);
	wake_up_interruptible(&sensor->wait);

	return IRQ_HANDLED;
}

static void et516_stop_waiting(struct et516 *sensor)
{
	if (!sensor->waiting)
		return;

	if (sensor->wake)
		disable_irq_wake(sensor->irq);
	free_irq(sensor->irq, sensor);
	sensor->wake = false;
	sensor->waiting = false;
	WRITE_ONCE(sensor->fired, false);
}

static int et516_start_waiting(struct et516 *sensor)
{
	int ret;

	et516_stop_waiting(sensor);
	ret = request_irq(sensor->irq, et516_interrupt, 0, "et516", sensor);
	if (ret)
		return ret;

	sensor->waiting = true;
	if (device_may_wakeup(sensor->dev))
		sensor->wake = !enable_irq_wake(sensor->irq);

	return 0;
}

static void et516_power_off(struct et516 *sensor)
{
	pinctrl_pm_select_sleep_state(sensor->dev);
	gpiod_set_value_cansleep(sensor->reset, 1);
	gpiod_set_value_cansleep(sensor->enable, 0);
}

static int et516_power_on(struct et516 *sensor)
{
	int ret;

	gpiod_set_value_cansleep(sensor->enable, 1);
	usleep_range(1100, 1150);
	gpiod_set_value_cansleep(sensor->reset, 0);
	ret = pinctrl_pm_select_default_state(sensor->dev);
	if (ret) {
		et516_power_off(sensor);
		return ret;
	}
	usleep_range(10000, 10050);

	return 0;
}

static ssize_t et516_read_file(struct et516 *sensor, const char *name, void *dest, size_t room)
{
	const struct firmware *fw;
	ssize_t size;
	int ret;

	ret = request_firmware(&fw, name, sensor->dev);
	if (ret)
		return ret;

	size = fw->size;
	if (size && size <= room)
		memcpy(dest, fw->data, size);
	else
		size = -EFBIG;
	release_firmware(fw);

	return size;
}

/* Load the metadata (.mdt) and its segments (.b00, .b01, ...). */
static int et516_load(struct et516 *sensor, const char *name, u32 *app_id)
{
	const struct elf64_hdr *elf = sensor->buffer;
	ssize_t metadata_size, size;
	size_t base_len, used;
	char path[128];

	if (!strends(name, ".mdt"))
		return -EINVAL;
	base_len = strlen(name) - strlen(".mdt");

	metadata_size = et516_read_file(sensor, name, sensor->buffer, ET516_BUFFER_SIZE);
	if (metadata_size < 0)
		return metadata_size;
	if (metadata_size < sizeof(*elf) || memcmp(elf->e_ident, ELFMAG, SELFMAG) ||
	    elf->e_ident[EI_CLASS] != ELFCLASS64 ||
	    elf->e_ident[EI_DATA] != ELFDATA2LSB ||
	    le16_to_cpu((__force __le16)elf->e_machine) != EM_AARCH64)
		return -ENOEXEC;

	unsigned int segments = le16_to_cpu((__force __le16)elf->e_phnum);

	if (!segments || segments > ET516_MAX_SEGMENTS)
		return -ENOEXEC;

	used = metadata_size;
	for (unsigned int i = 0; i < segments; i++) {
		if (snprintf(path, sizeof(path), "%.*s.b%02u", (int)base_len, name, i) >=
		    sizeof(path))
			return -ENAMETOOLONG;

		size = et516_read_file(sensor, path, sensor->buffer + used,
				       ET516_BUFFER_SIZE - used);
		if (size < 0)
			return size;
		used += size;
	}

	return qcom_scm_qseecom_load(sensor->buffer, metadata_size, used, app_id);
}

static int et516_start_app(struct et516 *sensor)
{
	int ret;

	ret = et516_load(sensor, sensor->library_name, NULL);
	if (!ret)
		ret = et516_load(sensor, sensor->app_name, &sensor->app_id);
	if (ret == -EINPROGRESS)
		sensor->stuck = true;
	if (ret)
		dev_err(sensor->dev, "failed to start the secure app: %d\n", ret);

	return ret;
}

static void et516_stop_app(struct et516 *sensor)
{
	int ret;

	if (!sensor->app_id || sensor->stuck)
		return;

	ret = qcom_scm_qseecom_app_shutdown(sensor->app_id);
	if (ret)
		dev_warn(sensor->dev, "failed to stop the secure app: %d\n", ret);
	if (ret == -EINPROGRESS)
		sensor->stuck = true;
	sensor->app_id = 0;
}

static int et516_exchange(struct et516 *sensor, const struct et516_exchange *msg)
{
	void *request = sensor->buffer, *response, *sgl = sensor->buffer + ET516_BUFFER_SIZE;
	size_t offset;
	int ret;

	if (!msg->request_size || !msg->response_size ||
	    msg->request_size > ET516_BUFFER_SIZE || msg->response_size > ET516_BUFFER_SIZE)
		return -EINVAL;

	offset = ALIGN(msg->request_size, 64);
	if (offset + msg->response_size > ET516_BUFFER_SIZE)
		return -EINVAL;
	response = sensor->buffer + offset;

	memset(request, 0, offset);
	memset(sgl, 0, QCOM_SCM_QSEECOM_SGL_SIZE);
	if (copy_from_user(request, u64_to_user_ptr(msg->request), msg->request_size) ||
	    copy_from_user(response, u64_to_user_ptr(msg->response), msg->response_size)) {
		ret = -EFAULT;
		goto clear;
	}

	ret = qcom_scm_qseecom_app_send_sgl(sensor->app_id, request, msg->request_size,
					    response, msg->response_size, sgl);
	if (ret == -EINPROGRESS) {
		sensor->stuck = true;
		return ret;
	}
	if (ret)
		goto clear;

	if (copy_to_user(u64_to_user_ptr(msg->request), request, msg->request_size) ||
	    copy_to_user(u64_to_user_ptr(msg->response), response, msg->response_size))
		ret = -EFAULT;
clear:
	memzero_explicit(sensor->buffer, offset + msg->response_size);
	return ret;
}

static long et516_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct et516 *sensor = file->private_data;
	void __user *argp = (void __user *)arg;
	struct et516_exchange msg;
	u32 value;

	if (cmd == ET516_IOC_EXCHANGE) {
		if (copy_from_user(&msg, argp, sizeof(msg)))
			return -EFAULT;
	} else if (cmd == ET516_IOC_POWER || cmd == ET516_IOC_WAIT) {
		if (get_user(value, (u32 __user *)argp))
			return -EFAULT;
		if (value > 1)
			return -EINVAL;
	} else {
		return -ENOTTY;
	}

	guard(mutex)(&sensor->lock);

	if (sensor->stuck)
		return -EIO;

	switch (cmd) {
	case ET516_IOC_EXCHANGE:
		return et516_exchange(sensor, &msg);
	case ET516_IOC_POWER:
		if (value)
			return et516_power_on(sensor);
		et516_stop_waiting(sensor);
		et516_power_off(sensor);
		return 0;
	default:
		if (value)
			return et516_start_waiting(sensor);
		et516_stop_waiting(sensor);
		return 0;
	}
}

static __poll_t et516_poll(struct file *file, poll_table *wait)
{
	struct et516 *sensor = file->private_data;

	poll_wait(file, &sensor->wait, wait);

	return READ_ONCE(sensor->fired) ? EPOLLIN | EPOLLRDNORM : 0;
}

static int et516_open(struct inode *inode, struct file *file)
{
	struct et516 *sensor = container_of(file->private_data, struct et516, misc);
	int ret;

	guard(mutex)(&sensor->lock);

	if (sensor->stuck)
		return -EIO;
	if (sensor->open)
		return -EBUSY;

	ret = et516_power_on(sensor);
	if (ret)
		return ret;

	ret = et516_start_app(sensor);
	if (ret) {
		et516_power_off(sensor);
		return ret;
	}

	sensor->open = true;
	file->private_data = sensor;

	return nonseekable_open(inode, file);
}

static int et516_release(struct inode *inode, struct file *file)
{
	struct et516 *sensor = file->private_data;

	guard(mutex)(&sensor->lock);

	et516_stop_waiting(sensor);
	et516_stop_app(sensor);
	et516_power_off(sensor);
	sensor->open = false;

	return 0;
}

static const struct file_operations et516_fops = {
	.owner = THIS_MODULE,
	.open = et516_open,
	.release = et516_release,
	.unlocked_ioctl = et516_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.poll = et516_poll,
};

static int et516_probe(struct platform_device *pdev)
{
	const struct qcom_tzmem_pool_config config = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = ET516_POOL_SIZE,
	};
	struct device *dev = &pdev->dev;
	struct reserved_mem *region;
	struct et516 *sensor;
	phys_addr_t phys;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	init_waitqueue_head(&sensor->wait);
	ret = devm_mutex_init(dev, &sensor->lock);
	if (ret)
		return ret;

	sensor->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->enable))
		return dev_err_probe(dev, PTR_ERR(sensor->enable), "no enable GPIO\n");

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "no reset GPIO\n");

	sensor->irq = platform_get_irq(pdev, 0);
	if (sensor->irq < 0)
		return sensor->irq;

	ret = of_property_read_string_index(dev->of_node, "firmware-name", 0,
					    &sensor->app_name);
	if (!ret)
		ret = of_property_read_string_index(dev->of_node, "firmware-name", 1,
						    &sensor->library_name);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware names\n");

	struct device_node *node __free(device_node) =
		of_parse_phandle(dev->of_node, "memory-region", 0);

	region = node ? of_reserved_mem_lookup(node) : NULL;
	if (!region || !of_property_read_bool(node, "no-map"))
		return dev_err_probe(dev, -EINVAL, "no memory for secure apps\n");

	ret = qcom_scm_qseecom_set_app_region(region->base, region->size);
	if (ret)
		return dev_err_probe(dev, ret, "memory for secure apps refused\n");

	/* Not devm: must stay if the secure world still uses it. */
	sensor->pool = qcom_tzmem_pool_new(&config);
	if (IS_ERR(sensor->pool))
		return PTR_ERR(sensor->pool);

	sensor->buffer = qcom_tzmem_alloc(sensor->pool, ET516_POOL_SIZE, GFP_KERNEL);
	if (!sensor->buffer) {
		ret = -ENOMEM;
		goto free_pool;
	}

	phys = qcom_tzmem_to_phys(sensor->buffer);
	if (!phys || phys + ET516_POOL_SIZE - 1 > U32_MAX) {
		ret = -ENOMEM;
		goto free_buffer;
	}

	et516_power_off(sensor);
	device_init_wakeup(dev, of_property_read_bool(dev->of_node, "wakeup-source"));
	platform_set_drvdata(pdev, sensor);

	sensor->misc.minor = MISC_DYNAMIC_MINOR;
	sensor->misc.name = "et516";
	sensor->misc.fops = &et516_fops;
	sensor->misc.parent = dev;
	sensor->misc.mode = 0600;
	ret = misc_register(&sensor->misc);
	if (ret) {
		device_init_wakeup(dev, false);
		goto free_buffer;
	}

	return 0;

free_buffer:
	qcom_tzmem_free(sensor->buffer);
free_pool:
	qcom_tzmem_pool_free(sensor->pool);
	return ret;
}

static void et516_remove(struct platform_device *pdev)
{
	struct et516 *sensor = platform_get_drvdata(pdev);

	misc_deregister(&sensor->misc);
	device_init_wakeup(&pdev->dev, false);
	if (!sensor->stuck) {
		qcom_tzmem_free(sensor->buffer);
		qcom_tzmem_pool_free(sensor->pool);
	}
}

static const struct of_device_id et516_of_match[] = {
	{ .compatible = "egistec,et516" },
	{ }
};
MODULE_DEVICE_TABLE(of, et516_of_match);

static struct platform_driver et516_driver = {
	.probe = et516_probe,
	.remove = et516_remove,
	.driver = {
		.name = "et516",
		.of_match_table = et516_of_match,
		/* An open file uses the device: only unload the module. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(et516_driver);

MODULE_DESCRIPTION("Egis ET516 fingerprint sensor behind a QSEE app");
MODULE_LICENSE("GPL");
