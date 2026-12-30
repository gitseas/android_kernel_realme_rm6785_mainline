// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal mainline-shaped platform driver for Oppo/Realme MT6785 (RM6785)
 * FPC1541 side/rear fingerprint sensor (Trustonic Kinibi TEE-driven).
 *
 * The trusted application in Kinibi TEE owns the SPI0 bus and biometric data.
 * This driver:
 *  - reads the board hardware ID GPIO (GPIO106: 0 = F_1541, 1 = G_3626) and
 *    exposes /proc/fp_id without a trailing newline (matching vendor procfs);
 *  - for F_1541, manages power/reset/IRQ GPIOs, the optional SPI0 clock gate,
 *    wakeup sources, and the /sys/bus/platform/devices/fpc_interrupt/ sysfs
 *    interface expected by vendor.oplus.hardware.biometrics.fingerprint@2.1.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>

#define FPC_RESET_LOW_US		1000
#define FPC_RESET_HIGH_US		1250
#define FPC_IRQ_WAKELOCK_MS		500
#define FPC_TTW_HOLD_MS			1000

#define WAKELOCK_DISABLE		0
#define WAKELOCK_ENABLE			1
#define WAKELOCK_TIMEOUT_ENABLE		2
#define WAKELOCK_TIMEOUT_DISABLE	3

struct oplus_fpc_data {
	struct device *dev;
	struct gpio_desc *id_gpio;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vdd_en_gpio;
	struct clk *spi_clk;
	struct mutex clk_lock; /* serialises spi_clk enable/disable */
	bool clk_enabled;
	int irq;
	bool irq_enabled;
	spinlock_t irq_lock; /* serialises irq_enabled transitions */
	struct wakeup_source *fpc_wl;
	struct wakeup_source *ttw_wl;
	struct wakeup_source *irq_wl;
	struct proc_dir_entry *fp_id_entry;
	const char *fp_id;
};

static int fp_id_show(struct seq_file *m, void *v)
{
	struct oplus_fpc_data *fp = m->private;

	seq_puts(m, fp->fp_id);
	return 0;
}

static int fp_id_open(struct inode *inode, struct file *file)
{
	return single_open(file, fp_id_show, pde_data(inode));
}

static const struct proc_ops fp_id_proc_ops = {
	.proc_open	= fp_id_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static void oplus_fpc_power_set(struct oplus_fpc_data *fp, bool on)
{
	if (!fp->vdd_en_gpio)
		return;

	gpiod_set_value_cansleep(fp->vdd_en_gpio, on ? 1 : 0);
	msleep(30);
}

static int oplus_fpc_enable_irq(struct oplus_fpc_data *fp, bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&fp->irq_lock, flags);
	if (enable && !fp->irq_enabled) {
		enable_irq(fp->irq);
		enable_irq_wake(fp->irq);
		fp->irq_enabled = true;
	} else if (!enable && fp->irq_enabled) {
		disable_irq_wake(fp->irq);
		disable_irq_nosync(fp->irq);
		fp->irq_enabled = false;
	}
	spin_unlock_irqrestore(&fp->irq_lock, flags);

	return 0;
}

static irqreturn_t oplus_fpc_irq_handler(int irq, void *data)
{
	struct oplus_fpc_data *fp = data;

	if (fp->irq_wl)
		__pm_wakeup_event(fp->irq_wl, FPC_IRQ_WAKELOCK_MS);

	sysfs_notify(&fp->dev->kobj, NULL, "irq");
	return IRQ_HANDLED;
}

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);
	int val = gpiod_get_value_cansleep(fp->irq_gpio);

	return sysfs_emit(buf, "%d\n", val > 0 ? 1 : 0);
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(irq);

static ssize_t irq_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fp->irq_enabled ? 1 : 0);
}

static ssize_t irq_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);
	int op, ret;

	ret = kstrtoint(buf, 10, &op);
	if (ret)
		return ret;

	oplus_fpc_enable_irq(fp, op != 0);
	return count;
}
static DEVICE_ATTR_RW(irq_enable);

static ssize_t regulator_enable_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);
	int op, ret;

	ret = kstrtoint(buf, 10, &op);
	if (ret)
		return ret;

	if (op == 1)
		oplus_fpc_power_set(fp, true);
	else if (op == 0)
		oplus_fpc_power_set(fp, false);

	return count;
}
static DEVICE_ATTR_WO(regulator_enable);

static ssize_t clk_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);
	int ret = 0;

	if (!fp->spi_clk || !count)
		return count;

	mutex_lock(&fp->clk_lock);
	if (buf[0] == '1' && !fp->clk_enabled) {
		ret = clk_prepare_enable(fp->spi_clk);
		if (!ret)
			fp->clk_enabled = true;
	} else if (buf[0] == '0' && fp->clk_enabled) {
		clk_disable_unprepare(fp->spi_clk);
		fp->clk_enabled = false;
	}
	mutex_unlock(&fp->clk_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(clk_enable);

static ssize_t wakelock_enable_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);
	int op, ret;

	ret = kstrtoint(buf, 10, &op);
	if (ret)
		return ret;

	switch (op) {
	case WAKELOCK_ENABLE:
		if (fp->fpc_wl)
			__pm_stay_awake(fp->fpc_wl);
		break;
	case WAKELOCK_DISABLE:
		if (fp->fpc_wl)
			__pm_relax(fp->fpc_wl);
		break;
	case WAKELOCK_TIMEOUT_ENABLE:
		if (fp->ttw_wl)
			__pm_wakeup_event(fp->ttw_wl, FPC_TTW_HOLD_MS);
		break;
	case WAKELOCK_TIMEOUT_DISABLE:
		if (fp->ttw_wl)
			__pm_relax(fp->ttw_wl);
		break;
	default:
		break;
	}

	return count;
}
static DEVICE_ATTR_WO(wakelock_enable);

static ssize_t irq_unexpected_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct oplus_fpc_data *fp = dev_get_drvdata(dev);

	if (fp->reset_gpio) {
		gpiod_set_value_cansleep(fp->reset_gpio, 0);
		usleep_range(FPC_RESET_LOW_US, FPC_RESET_LOW_US + 500);
		gpiod_set_value_cansleep(fp->reset_gpio, 1);
		usleep_range(FPC_RESET_HIGH_US, FPC_RESET_HIGH_US + 500);
	}

	return count;
}
static DEVICE_ATTR_WO(irq_unexpected);

static struct attribute *oplus_fpc_attrs[] = {
	&dev_attr_irq.attr,
	&dev_attr_irq_enable.attr,
	&dev_attr_regulator_enable.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_wakelock_enable.attr,
	&dev_attr_irq_unexpected.attr,
	NULL
};

static const struct attribute_group oplus_fpc_attr_group = {
	.attrs = oplus_fpc_attrs,
};

static int oplus_fpc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct oplus_fpc_data *fp;
	int id_val, ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	mutex_init(&fp->clk_lock);
	spin_lock_init(&fp->irq_lock);
	platform_set_drvdata(pdev, fp);

	fp->id_gpio = devm_gpiod_get_optional(dev, "id", GPIOD_IN);
	if (IS_ERR(fp->id_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->id_gpio),
				     "failed to get id gpio\n");

	if (fp->id_gpio) {
		id_val = gpiod_get_value_cansleep(fp->id_gpio);
		if (id_val < 0)
			return id_val;
		fp->fp_id = id_val ? "G_3626" : "F_1541";
	} else {
		fp->fp_id = "F_1541";
	}

	fp->fp_id_entry = proc_create_data("fp_id", 0444, NULL,
					   &fp_id_proc_ops, fp);
	if (!fp->fp_id_entry)
		dev_warn(dev, "failed to create /proc/fp_id\n");

	dev_info(dev, "detected fingerprint id: %s\n", fp->fp_id);

	if (strcmp(fp->fp_id, "F_1541") != 0)
		return 0;

	fp->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fp->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->irq_gpio),
				     "failed to get irq gpio\n");

	fp->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->reset_gpio),
				     "failed to get reset gpio\n");

	fp->vdd_en_gpio = devm_gpiod_get_optional(dev, "vdd-en", GPIOD_OUT_LOW);
	if (IS_ERR(fp->vdd_en_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->vdd_en_gpio),
				     "failed to get vdd-en gpio\n");

	fp->spi_clk = devm_clk_get_optional(dev, "spi-clk");
	if (IS_ERR(fp->spi_clk))
		return dev_err_probe(dev, PTR_ERR(fp->spi_clk),
				     "failed to get spi-clk\n");

	fp->irq = gpiod_to_irq(fp->irq_gpio);
	if (fp->irq < 0)
		return dev_err_probe(dev, fp->irq, "failed to map irq gpio\n");

	fp->fpc_wl = wakeup_source_register(dev, "fpc_wl");
	fp->ttw_wl = wakeup_source_register(dev, "fpc_ttw_wl");
	fp->irq_wl = wakeup_source_register(dev, "fpc_irq_wl");

	ret = devm_request_threaded_irq(dev, fp->irq, NULL,
					oplus_fpc_irq_handler,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT |
					IRQF_NO_AUTOEN,
					dev_name(dev), fp);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request irq %d\n", fp->irq);
		goto err_ws;
	}

	ret = devm_device_add_group(dev, &oplus_fpc_attr_group);
	if (ret) {
		dev_err_probe(dev, ret, "failed to create sysfs group\n");
		goto err_ws;
	}

	/* Match vendor fpc_irq_probe(): enable power rail, release reset. */
	oplus_fpc_power_set(fp, true);
	gpiod_set_value_cansleep(fp->reset_gpio, 1);
	usleep_range(FPC_RESET_HIGH_US, FPC_RESET_HIGH_US + 500);

	dev_info(dev, "FPC1541 interrupt interface ready (irq %d)\n", fp->irq);
	return 0;

err_ws:
	wakeup_source_unregister(fp->irq_wl);
	wakeup_source_unregister(fp->ttw_wl);
	wakeup_source_unregister(fp->fpc_wl);
	if (fp->fp_id_entry)
		proc_remove(fp->fp_id_entry);
	return ret;
}

static void oplus_fpc_remove(struct platform_device *pdev)
{
	struct oplus_fpc_data *fp = platform_get_drvdata(pdev);

	if (fp->irq_enabled)
		oplus_fpc_enable_irq(fp, false);

	mutex_lock(&fp->clk_lock);
	if (fp->clk_enabled) {
		clk_disable_unprepare(fp->spi_clk);
		fp->clk_enabled = false;
	}
	mutex_unlock(&fp->clk_lock);

	wakeup_source_unregister(fp->irq_wl);
	wakeup_source_unregister(fp->ttw_wl);
	wakeup_source_unregister(fp->fpc_wl);

	if (fp->fp_id_entry)
		proc_remove(fp->fp_id_entry);
}

static const struct of_device_id oplus_fpc_of_match[] = {
	{ .compatible = "fpc,fpc_irq" },
	{ }
};
MODULE_DEVICE_TABLE(of, oplus_fpc_of_match);

static struct platform_driver oplus_fpc_driver = {
	.driver = {
		.name = "fpc_irq",
		.of_match_table = oplus_fpc_of_match,
	},
	.probe = oplus_fpc_probe,
	.remove = oplus_fpc_remove,
};
module_platform_driver(oplus_fpc_driver);

MODULE_DESCRIPTION("Oppo/Realme MT6785 FPC1541 fingerprint IRQ/power driver");
MODULE_LICENSE("GPL");
