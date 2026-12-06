// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm QSEECOM bridge driver for FocalTech FTE7001 fingerprint sensor
 * (e.g. Huawei MateBook E Go / gaokun3 on SC8280XP).
 *
 * On these platforms, the fingerprint sensor's SPI bus (QSEE_SPI_DEVICE_22)
 * is protected by Qualcomm TrustZone (XPU) and accessed exclusively through
 * the signed OEM QSEE Trusted Application (fingerpr.mbn), while the HLOS
 * receives the sensor interrupt GPIO (and optional reset GPIO).
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <uapi/linux/qcom_focalfp.h>

#define FOCALFP_DEFAULT_FW_NAME		"qcom/sc8280xp/HUAWEI/gaokun3/fingerpr.mbn"
#define FOCALFP_TA_BUF_SIZE		SZ_32K

struct focalfp_ta_hdr {
	__le32 cmd;
	__le32 wlen;
	__le32 rlen;
} __packed;

struct focalfp_dev {
	struct device *dev;
	struct miscdevice miscdev;
	struct qcom_tzmem_pool *mempool;

	const char *fw_name;
	struct work_struct load_work;

	struct mutex lock; /* serializes TA lifecycle and QSEECOM calls */
	u32 app_id;
	bool ta_loaded;
	bool ta_owned;

	struct gpio_desc *reset_gpio;
	int irq;
	atomic64_t irq_count;
	wait_queue_head_t irq_wq;
};

struct focalfp_file_ctx {
	struct focalfp_dev *fp;
	u64 last_irq_count;
};

static bool focalfp_cmd_returns_in_req(u32 cmd)
{
	return cmd == FOCALFP_TA_CMD_SPI_PROBE ||
	       cmd == FOCALFP_TA_CMD_SPI_PROBE_ALT;
}

static int focalfp_ensure_ta_loaded_locked(struct focalfp_dev *fp)
{
	const struct firmware *fw;
	u32 app_id = 0;
	int ret;

	lockdep_assert_held(&fp->lock);

	if (fp->ta_loaded)
		return 0;

	/* Check whether the TA is already resident in QSEE. */
	ret = qcom_scm_qseecom_app_get_id("smplap64", &app_id);
	if (ret == -ENOENT)
		ret = qcom_scm_qseecom_app_get_id("fingerpr", &app_id);
	if (!ret && app_id) {
		fp->app_id = app_id;
		fp->ta_loaded = true;
		fp->ta_owned = false;
		dev_info(fp->dev, "attached to resident QSEE TA (app_id=%u)\n",
			 app_id);
		return 0;
	}

	ret = request_firmware(&fw, fp->fw_name, fp->dev);
	if (ret) {
		dev_warn(fp->dev, "failed to request TA firmware %s: %d\n",
			 fp->fw_name, ret);
		return ret;
	}

	ret = qcom_scm_qseecom_app_start(fw->data, fw->size, &app_id);
	release_firmware(fw);
	if (ret) {
		dev_err(fp->dev, "failed to load QSEE TA %s: %d\n",
			fp->fw_name, ret);
		return ret;
	}

	fp->app_id = app_id;
	fp->ta_loaded = true;
	fp->ta_owned = true;
	dev_info(fp->dev, "loaded QSEE TA %s (app_id=%u)\n",
		 fp->fw_name, app_id);

	return 0;
}

static int focalfp_exec_ta_cmd_locked(struct focalfp_dev *fp, u32 cmd,
				      const void *tx_data, u32 tx_len,
				      void *rx_data, u32 rx_len,
				      u32 *ta_status)
{
	struct focalfp_ta_hdr *req_hdr;
	void *req_buf, *rsp_buf;
	size_t req_size, rsp_size;
	int ret;

	lockdep_assert_held(&fp->lock);

	if (tx_len > FOCALFP_MAX_PAYLOAD_SIZE ||
	    rx_len > FOCALFP_MAX_PAYLOAD_SIZE)
		return -EINVAL;

	ret = focalfp_ensure_ta_loaded_locked(fp);
	if (ret)
		return ret;

	req_size = sizeof(*req_hdr) + tx_len;
	if (focalfp_cmd_returns_in_req(cmd))
		req_size = max_t(size_t, req_size, sizeof(*req_hdr) + rx_len);
	rsp_size = sizeof(*req_hdr) + rx_len;

	if (req_size > FOCALFP_TA_BUF_SIZE || rsp_size > FOCALFP_TA_BUF_SIZE)
		return -EINVAL;

	req_buf = qcom_tzmem_alloc(fp->mempool, req_size, GFP_KERNEL);
	if (!req_buf)
		return -ENOMEM;

	rsp_buf = qcom_tzmem_alloc(fp->mempool, rsp_size, GFP_KERNEL);
	if (!rsp_buf) {
		qcom_tzmem_free(req_buf);
		return -ENOMEM;
	}

	memset(req_buf, 0, req_size);
	memset(rsp_buf, 0, rsp_size);

	req_hdr = req_buf;
	req_hdr->cmd = cpu_to_le32(cmd);
	req_hdr->wlen = cpu_to_le32(tx_len);
	req_hdr->rlen = cpu_to_le32(rx_len);

	if (tx_len && tx_data)
		memcpy(req_buf + sizeof(*req_hdr), tx_data, tx_len);

	ret = qcom_scm_qseecom_app_send(fp->app_id, req_buf, req_size,
					rsp_buf, rsp_size);
	if (!ret) {
		if (ta_status)
			*ta_status = le32_to_cpu(req_hdr->cmd);

		if (rx_len && rx_data) {
			const void *src = focalfp_cmd_returns_in_req(cmd) ?
					  req_buf : rsp_buf;
			memcpy(rx_data, src + sizeof(*req_hdr), rx_len);
		}
	}

	qcom_tzmem_free(rsp_buf);
	qcom_tzmem_free(req_buf);
	return ret;
}

static int focalfp_do_probe_locked(struct focalfp_dev *fp,
				   struct focalfp_probe_result *out)
{
	static const u8 spi_mode1[3] = { 0, 0, 0 };
	static const u8 wake_byte = 0x00;
	u32 status = 0;
	u8 buf[7] = {};
	int ret;

	/*
	 * FT9769 requires SPI mode 1 (CPHA=1). fingerpr.mbn's cmd 0x8023
	 * switches QSEE_SPI_DEVICE_22 to mode 1 when given a 3-byte payload.
	 */
	ret = focalfp_exec_ta_cmd_locked(fp, FOCALFP_TA_CMD_SPI_MODE,
					 spi_mode1, sizeof(spi_mode1),
					 NULL, 0, &status);
	if (ret)
		return ret;

	/* Send 1-byte wake pulse and wait 20 ms for FT9769 MCU to exit STOP */
	ret = focalfp_exec_ta_cmd_locked(fp, FOCALFP_TA_CMD_SPI_WRITE,
					 &wake_byte, sizeof(wake_byte),
					 NULL, 0, &status);
	if (ret)
		return ret;
	msleep(20);

	ret = focalfp_exec_ta_cmd_locked(fp, FOCALFP_TA_CMD_SPI_PROBE,
					 NULL, 0, buf, sizeof(buf), &status);
	if (ret)
		return ret;

	memset(out, 0, sizeof(*out));
	out->ta_status = status;
	out->len = sizeof(buf);
	memcpy(out->data, buf, sizeof(buf));
	return 0;
}

static void focalfp_reset_hw(struct focalfp_dev *fp)
{
	if (!fp->reset_gpio)
		return;

	gpiod_set_value_cansleep(fp->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(fp->reset_gpio, 0);
	msleep(20);
}

static void focalfp_load_work_fn(struct work_struct *work)
{
	struct focalfp_dev *fp = container_of(work, struct focalfp_dev, load_work);
	struct focalfp_probe_result res;
	int ret;

	mutex_lock(&fp->lock);
	ret = focalfp_do_probe_locked(fp, &res);
	mutex_unlock(&fp->lock);

	if (ret) {
		dev_info(fp->dev,
			 "deferred TA init/probe did not complete yet (%d); will retry on access\n",
			 ret);
		return;
	}

	dev_info(fp->dev,
		 "SPI probe via QSEE TA succeeded: status=0x%04x data=%*ph\n",
		 res.ta_status, res.len, res.data);
}

static irqreturn_t focalfp_irq_handler(int irq, void *data)
{
	struct focalfp_dev *fp = data;

	atomic64_inc(&fp->irq_count);
	wake_up_interruptible(&fp->irq_wq);

	return IRQ_HANDLED;
}

static int focalfp_open(struct inode *inode, struct file *file)
{
	struct focalfp_dev *fp = container_of(file->private_data,
					      struct focalfp_dev, miscdev);
	struct focalfp_file_ctx *ctx;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->fp = fp;
	ctx->last_irq_count = atomic64_read(&fp->irq_count);
	file->private_data = ctx;

	return 0;
}

static int focalfp_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static ssize_t focalfp_read(struct file *file, char __user *buf,
			    size_t count, loff_t *ppos)
{
	struct focalfp_file_ctx *ctx = file->private_data;
	struct focalfp_dev *fp = ctx->fp;
	u64 cnt;
	int ret;

	if (count < sizeof(cnt))
		return -EINVAL;

	if (file->f_flags & O_NONBLOCK) {
		cnt = atomic64_read(&fp->irq_count);
		if (cnt == ctx->last_irq_count)
			return -EAGAIN;
	} else {
		ret = wait_event_interruptible(fp->irq_wq,
			(cnt = atomic64_read(&fp->irq_count)) != ctx->last_irq_count);
		if (ret)
			return ret;
	}

	ctx->last_irq_count = cnt;
	if (copy_to_user(buf, &cnt, sizeof(cnt)))
		return -EFAULT;

	return sizeof(cnt);
}

static __poll_t focalfp_poll(struct file *file, poll_table *wait)
{
	struct focalfp_file_ctx *ctx = file->private_data;
	struct focalfp_dev *fp = ctx->fp;

	poll_wait(file, &fp->irq_wq, wait);

	if (atomic64_read(&fp->irq_count) != ctx->last_irq_count)
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

static long focalfp_ioctl_ta_cmd(struct focalfp_dev *fp, void __user *argp)
{
	struct focalfp_ta_cmd cmd;
	void *tx_kbuf = NULL, *rx_kbuf = NULL;
	int ret;

	if (copy_from_user(&cmd, argp, sizeof(cmd)))
		return -EFAULT;

	if (cmd.tx_len > FOCALFP_MAX_PAYLOAD_SIZE ||
	    cmd.rx_len > FOCALFP_MAX_PAYLOAD_SIZE)
		return -EINVAL;

	if (cmd.tx_len) {
		if (!cmd.tx_buf)
			return -EINVAL;
		tx_kbuf = memdup_user(u64_to_user_ptr(cmd.tx_buf), cmd.tx_len);
		if (IS_ERR(tx_kbuf))
			return PTR_ERR(tx_kbuf);
	}

	if (cmd.rx_len) {
		if (!cmd.rx_buf) {
			kfree(tx_kbuf);
			return -EINVAL;
		}
		rx_kbuf = kzalloc(cmd.rx_len, GFP_KERNEL);
		if (!rx_kbuf) {
			kfree(tx_kbuf);
			return -ENOMEM;
		}
	}

	mutex_lock(&fp->lock);
	ret = focalfp_exec_ta_cmd_locked(fp, cmd.cmd, tx_kbuf, cmd.tx_len,
					 rx_kbuf, cmd.rx_len, &cmd.ta_status);
	mutex_unlock(&fp->lock);

	if (!ret && cmd.rx_len) {
		if (copy_to_user(u64_to_user_ptr(cmd.rx_buf), rx_kbuf, cmd.rx_len))
			ret = -EFAULT;
	}

	if (!ret && copy_to_user(argp, &cmd, sizeof(cmd)))
		ret = -EFAULT;

	kfree(rx_kbuf);
	kfree(tx_kbuf);
	return ret;
}

static long focalfp_ioctl_spi_xfer(struct focalfp_dev *fp, void __user *argp)
{
	struct focalfp_spi_xfer xfer;
	void *tx_kbuf = NULL, *rx_kbuf = NULL;
	u32 status = 0;
	int ret = 0;

	if (copy_from_user(&xfer, argp, sizeof(xfer)))
		return -EFAULT;

	if (xfer.flags ||
	    xfer.tx_len > FOCALFP_MAX_PAYLOAD_SIZE ||
	    xfer.rx_len > FOCALFP_MAX_PAYLOAD_SIZE ||
	    xfer.delay_us > 500000)
		return -EINVAL;

	if (xfer.tx_len) {
		if (!xfer.tx_buf)
			return -EINVAL;
		tx_kbuf = memdup_user(u64_to_user_ptr(xfer.tx_buf), xfer.tx_len);
		if (IS_ERR(tx_kbuf))
			return PTR_ERR(tx_kbuf);
	}

	if (xfer.rx_len) {
		if (!xfer.rx_buf) {
			kfree(tx_kbuf);
			return -EINVAL;
		}
		rx_kbuf = kzalloc(xfer.rx_len, GFP_KERNEL);
		if (!rx_kbuf) {
			kfree(tx_kbuf);
			return -ENOMEM;
		}
	}

	mutex_lock(&fp->lock);

	if (xfer.tx_len) {
		ret = focalfp_exec_ta_cmd_locked(fp, FOCALFP_TA_CMD_SPI_WRITE,
						 tx_kbuf, xfer.tx_len,
						 NULL, 0, &status);
		if (ret)
			goto out_unlock;
	}

	if (xfer.tx_len && xfer.rx_len && xfer.delay_us)
		usleep_range(xfer.delay_us, xfer.delay_us + 500);

	if (xfer.rx_len) {
		ret = focalfp_exec_ta_cmd_locked(fp, FOCALFP_TA_CMD_SPI_READ,
						 NULL, 0,
						 rx_kbuf, xfer.rx_len, &status);
		if (ret)
			goto out_unlock;
	}

out_unlock:
	mutex_unlock(&fp->lock);

	if (!ret && xfer.rx_len) {
		if (copy_to_user(u64_to_user_ptr(xfer.rx_buf), rx_kbuf, xfer.rx_len))
			ret = -EFAULT;
	}

	kfree(rx_kbuf);
	kfree(tx_kbuf);
	return ret;
}

static long focalfp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct focalfp_file_ctx *ctx = file->private_data;
	struct focalfp_dev *fp = ctx->fp;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case FOCALFP_IOC_GET_INFO: {
		struct focalfp_info info = {};

		mutex_lock(&fp->lock);
		info.app_id = fp->app_id;
		if (fp->ta_loaded)
			info.flags |= FOCALFP_INFO_FLAG_LOADED;
		mutex_unlock(&fp->lock);

		if (fp->reset_gpio)
			info.flags |= FOCALFP_INFO_FLAG_HAS_RESET;
		if (fp->irq > 0)
			info.flags |= FOCALFP_INFO_FLAG_HAS_IRQ;
		info.irq_count = atomic64_read(&fp->irq_count);

		if (copy_to_user(argp, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}

	case FOCALFP_IOC_PROBE: {
		struct focalfp_probe_result res;
		int ret;

		mutex_lock(&fp->lock);
		ret = focalfp_do_probe_locked(fp, &res);
		mutex_unlock(&fp->lock);
		if (ret)
			return ret;

		if (copy_to_user(argp, &res, sizeof(res)))
			return -EFAULT;
		return 0;
	}

	case FOCALFP_IOC_TA_CMD:
		return focalfp_ioctl_ta_cmd(fp, argp);

	case FOCALFP_IOC_SPI_XFER:
		return focalfp_ioctl_spi_xfer(fp, argp);

	case FOCALFP_IOC_RESET:
		if (!fp->reset_gpio)
			return -EOPNOTSUPP;
		mutex_lock(&fp->lock);
		focalfp_reset_hw(fp);
		mutex_unlock(&fp->lock);
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations focalfp_fops = {
	.owner = THIS_MODULE,
	.open = focalfp_open,
	.release = focalfp_release,
	.read = focalfp_read,
	.poll = focalfp_poll,
	.unlocked_ioctl = focalfp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t app_id_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct focalfp_dev *fp = dev_get_drvdata(dev);
	u32 app_id;

	mutex_lock(&fp->lock);
	app_id = fp->ta_loaded ? fp->app_id : 0;
	mutex_unlock(&fp->lock);

	return sysfs_emit(buf, "%u\n", app_id);
}
static DEVICE_ATTR_RO(app_id);

static ssize_t irq_count_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct focalfp_dev *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%llu\n", (u64)atomic64_read(&fp->irq_count));
}
static DEVICE_ATTR_RO(irq_count);

static ssize_t probe_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct focalfp_dev *fp = dev_get_drvdata(dev);
	struct focalfp_probe_result res;
	int ret;

	mutex_lock(&fp->lock);
	ret = focalfp_do_probe_locked(fp, &res);
	mutex_unlock(&fp->lock);
	if (ret)
		return ret;

	return sysfs_emit(buf, "status=0x%04x data=%*ph\n",
			  res.ta_status, res.len, res.data);
}
static DEVICE_ATTR_RO(probe);

static struct attribute *focalfp_attrs[] = {
	&dev_attr_app_id.attr,
	&dev_attr_irq_count.attr,
	&dev_attr_probe.attr,
	NULL,
};
ATTRIBUTE_GROUPS(focalfp);

static int focalfp_probe(struct platform_device *pdev)
{
	struct qcom_tzmem_pool_config pool_cfg = {
		.initial_size = SZ_64K,
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct device *dev = &pdev->dev;
	struct focalfp_dev *fp;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	mutex_init(&fp->lock);
	init_waitqueue_head(&fp->irq_wq);
	INIT_WORK(&fp->load_work, focalfp_load_work_fn);

	if (device_property_read_string(dev, "firmware-name", &fp->fw_name))
		fp->fw_name = FOCALFP_DEFAULT_FW_NAME;

	fp->mempool = devm_qcom_tzmem_pool_new(dev, &pool_cfg);
	if (IS_ERR(fp->mempool))
		return dev_err_probe(dev, PTR_ERR(fp->mempool),
				     "failed to create TZ memory pool\n");

	fp->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(fp->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->reset_gpio),
				     "failed to acquire reset GPIO\n");

	fp->irq = platform_get_irq_optional(pdev, 0);
	if (fp->irq > 0) {
		ret = devm_request_irq(dev, fp->irq, focalfp_irq_handler,
				       0, "focaltech_fp", fp);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request fingerprint IRQ\n");
	} else if (fp->irq < 0 && fp->irq != -ENXIO) {
		return fp->irq;
	}

	fp->miscdev.minor = MISC_DYNAMIC_MINOR;
	fp->miscdev.name = "focaltech_fp";
	fp->miscdev.fops = &focalfp_fops;
	fp->miscdev.parent = dev;

	ret = misc_register(&fp->miscdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register misc device\n");

	platform_set_drvdata(pdev, fp);

	/*
	 * Load fingerpr.mbn and run the initial SPI probe asynchronously so
	 * probing never blocks boot if rootfs/firmware is mounted later.
	 */
	schedule_work(&fp->load_work);

	dev_info(dev, "registered /dev/%s (fw=%s, irq=%d, reset_gpio=%s)\n",
		 fp->miscdev.name, fp->fw_name, fp->irq,
		 fp->reset_gpio ? "yes" : "no");

	return 0;
}

static void focalfp_remove(struct platform_device *pdev)
{
	struct focalfp_dev *fp = platform_get_drvdata(pdev);

	cancel_work_sync(&fp->load_work);
	misc_deregister(&fp->miscdev);

	mutex_lock(&fp->lock);
	if (fp->ta_loaded && fp->ta_owned) {
		qcom_scm_qseecom_app_shutdown(fp->app_id);
		fp->ta_loaded = false;
		fp->ta_owned = false;
		fp->app_id = 0;
	}
	mutex_unlock(&fp->lock);
}

static const struct of_device_id focalfp_of_match[] = {
	{ .compatible = "focaltech,fte7001-qsee" },
	{ }
};
MODULE_DEVICE_TABLE(of, focalfp_of_match);

static struct platform_driver focalfp_driver = {
	.probe = focalfp_probe,
	.remove = focalfp_remove,
	.driver = {
		.name = "qcom-qseecom-focalfp",
		.of_match_table = focalfp_of_match,
		.dev_groups = focalfp_groups,
	},
};
module_platform_driver(focalfp_driver);

MODULE_DESCRIPTION("Qualcomm QSEECOM bridge driver for FocalTech FTE7001 fingerprint sensor");
MODULE_LICENSE("GPL");
