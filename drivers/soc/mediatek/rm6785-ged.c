// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal MediaTek GED (/proc/ged) bridge + Gralloc Extra (GE) driver for
 * Begonia (MT6785) on Linux 7.3.10.
 *
 * Vendor android.hardware.graphics.allocator@4.0-service-mediatek,
 * libgralloc_extra.so, and libged.so open /proc/ged and issue
 * GED_BRIDGE_COMMAND_GE_{ALLOC,GET,SET,INFO} to attach an anonymous file
 * descriptor (ge_fd) carrying per-buffer metadata regions to every
 * GraphicBuffer native_handle_t. Without /proc/ged, ged_ge_alloc() returns -1
 * and binder rejects allocator@4.0 replies with -EBADF ("invalid fd, -1").
 */
#define pr_fmt(fmt) "begonia-ged: " fmt

#include <linux/anon_inodes.h>
#include <linux/atomic.h>
#include <linux/compat.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

#define GED_OK			0
#define GED_ERROR_FAIL		1
#define GED_ERROR_OOM		2
#define GED_ERROR_INVALID_PARAMS 4

#define GED_GET_BRIDGE_ID(x)	_IOC_NR(x)

#define GED_BRIDGE_COMMAND_QUERY_TARGET_FPS	11
#define GED_BRIDGE_COMMAND_GE_ALLOC		100
#define GED_BRIDGE_COMMAND_GE_GET		101
#define GED_BRIDGE_COMMAND_GE_SET		102
#define GED_BRIDGE_COMMAND_GE_INFO		105

#define GE_ALLOC_STRUCT_NUM	14
#define GE_MAX_REGIONS		64
#define GE_MAX_REGION_BYTES	(64 * 1024)
#define GED_MAX_IO_SIZE		(64 * 1024)

struct ged_bridge_package {
	u32 ui32FunctionID;
	s32 i32Size;
	void __user *pvParamIn;
	s32 i32InBufferSize;
	void __user *pvParamOut;
	s32 i32OutBufferSize;
};

#ifdef CONFIG_COMPAT
struct ged_bridge_package_32 {
	u32 ui32FunctionID;
	s32 i32Size;
	u32 ui32ParamIn;
	s32 i32InBufferSize;
	u32 ui32ParamOut;
	s32 i32OutBufferSize;
};
#endif

struct ged_in_ge_alloc {
	s32 region_num;
	u32 region_sizes[];
};

struct ged_out_ge_alloc {
	s32 ge_fd;
	s32 eError;
};

struct ged_in_ge_get {
	s32 ge_fd;
	s32 region_id;
	s32 uint32_offset;
	s32 uint32_size;
};

struct ged_out_ge_get {
	s32 eError;
	u32 data[];
};

struct ged_in_ge_set {
	s32 ge_fd;
	s32 region_id;
	s32 uint32_offset;
	s32 uint32_size;
	u32 data[];
};

struct ged_out_ge_set {
	s32 eError;
};

struct ged_in_ge_info {
	s32 ge_fd;
};

struct ged_out_ge_info {
	u64 unique_id;
	s32 eError;
};

struct ged_out_target_fps {
	s32 fps;
};

struct bg_ge_entry {
	u64 unique_id;
	int region_num;
	u32 *region_sizes;
	u32 **region_data;
	spinlock_t lock;
};

static atomic64_t bg_ge_serial = ATOMIC64_INIT(1);

static int bg_ge_entry_release(struct inode *inode, struct file *file)
{
	struct bg_ge_entry *entry = file->private_data;
	int i;

	if (entry) {
		for (i = 0; i < entry->region_num; i++)
			kfree(entry->region_data[i]);
		kfree(entry->region_data);
		kfree(entry->region_sizes);
		kfree(entry);
	}
	return 0;
}

static const struct file_operations bg_ge_entry_fops = {
	.release = bg_ge_entry_release,
};

static bool bg_ge_valid_range(const struct bg_ge_entry *entry,
			      int region_id, int u32_off, int u32_cnt)
{
	u64 start_bytes, end_bytes;

	if (region_id < 0 || region_id >= entry->region_num)
		return false;
	if (u32_off < 0 || u32_cnt < 0)
		return false;
	start_bytes = (u64)u32_off * sizeof(u32);
	end_bytes = ((u64)u32_off + (u64)u32_cnt) * sizeof(u32);
	if (end_bytes < start_bytes || end_bytes > entry->region_sizes[region_id])
		return false;
	return true;
}

static int bg_ge_alloc(int region_num, const u32 *region_sizes, int avail_regions)
{
	struct bg_ge_entry *entry;
	struct file *file;
	int fd, i;

	if (region_num <= 0 || region_num > GE_MAX_REGIONS)
		region_num = GE_ALLOC_STRUCT_NUM;

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return -1;
	spin_lock_init(&entry->lock);
	entry->region_num = region_num;
	entry->region_sizes = kcalloc(region_num, sizeof(u32), GFP_KERNEL);
	entry->region_data = kcalloc(region_num, sizeof(u32 *), GFP_KERNEL);
	if (!entry->region_sizes || !entry->region_data)
		goto err_free;

	for (i = 0; i < region_num; i++) {
		u32 sz = (i < avail_regions) ? region_sizes[i] : 0;

		if (sz > GE_MAX_REGION_BYTES)
			sz = GE_MAX_REGION_BYTES;
		entry->region_sizes[i] = sz;
	}
	entry->unique_id = (u64)atomic64_inc_return(&bg_ge_serial);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0)
		goto err_free;

	file = anon_inode_getfile("gralloc_extra", &bg_ge_entry_fops, entry, 0);
	if (IS_ERR(file)) {
		put_unused_fd(fd);
		goto err_free;
	}

	fd_install(fd, file);
	return fd;

err_free:
	kfree(entry->region_data);
	kfree(entry->region_sizes);
	kfree(entry);
	return -1;
}

static int bg_ge_get(int ge_fd, int region_id, int u32_off, int u32_cnt, u32 *out)
{
	struct file *file = fget(ge_fd);
	struct bg_ge_entry *entry;
	unsigned long flags;
	u32 *data;

	if (!file || file->f_op != &bg_ge_entry_fops) {
		if (file)
			fput(file);
		return -EFAULT;
	}
	entry = file->private_data;
	if (!bg_ge_valid_range(entry, region_id, u32_off, u32_cnt)) {
		fput(file);
		return -EFAULT;
	}

	spin_lock_irqsave(&entry->lock, flags);
	data = entry->region_data[region_id];
	if (data)
		memcpy(out, data + u32_off, (size_t)u32_cnt * sizeof(u32));
	else
		memset(out, 0, (size_t)u32_cnt * sizeof(u32));
	spin_unlock_irqrestore(&entry->lock, flags);

	fput(file);
	return GED_OK;
}

static int bg_ge_set(int ge_fd, int region_id, int u32_off, int u32_cnt, const u32 *in)
{
	struct file *file = fget(ge_fd);
	struct bg_ge_entry *entry;
	unsigned long flags;
	u32 *data;

	if (!file || file->f_op != &bg_ge_entry_fops) {
		if (file)
			fput(file);
		return -EFAULT;
	}
	entry = file->private_data;
	if (!bg_ge_valid_range(entry, region_id, u32_off, u32_cnt)) {
		fput(file);
		return -EFAULT;
	}

	spin_lock_irqsave(&entry->lock, flags);
	while (!entry->region_data[region_id]) {
		u32 sz = entry->region_sizes[region_id];
		void *buf;

		spin_unlock_irqrestore(&entry->lock, flags);
		buf = kzalloc(sz ? sz : sizeof(u32), GFP_KERNEL);
		if (!buf) {
			fput(file);
			return -EFAULT;
		}
		spin_lock_irqsave(&entry->lock, flags);
		if (entry->region_data[region_id]) {
			spin_unlock_irqrestore(&entry->lock, flags);
			kfree(buf);
			spin_lock_irqsave(&entry->lock, flags);
			break;
		}
		entry->region_data[region_id] = buf;
	}
	data = entry->region_data[region_id];
	memcpy(data + u32_off, in, (size_t)u32_cnt * sizeof(u32));
	spin_unlock_irqrestore(&entry->lock, flags);

	fput(file);
	return GED_OK;
}

static long bg_ged_dispatch(struct ged_bridge_package *pkg)
{
	unsigned int bridge_id = GED_GET_BRIDGE_ID(pkg->ui32FunctionID);
	size_t in_sz, out_sz;
	void *in_buf = NULL, *out_buf = NULL;
	long ret = 0;

	if (pkg->i32InBufferSize < 0 || pkg->i32OutBufferSize < 0 ||
	    pkg->i32InBufferSize > GED_MAX_IO_SIZE ||
	    pkg->i32OutBufferSize > GED_MAX_IO_SIZE)
		return -EINVAL;

	in_sz = pkg->i32InBufferSize;
	out_sz = pkg->i32OutBufferSize;

	/*
	 * MTK libged.so passes i32InBufferSize == sizeof(GED_BRIDGE_IN_GE_ALLOC)
	 * (4 bytes) even though the trailing region_sizes[GE_ALLOC_STRUCT_NUM]
	 * array follows in userspace (matching Suzaku ged_main.c).
	 */
	if (bridge_id == GED_BRIDGE_COMMAND_GE_ALLOC) {
		size_t min_ge_in = sizeof(struct ged_in_ge_alloc) +
				   sizeof(u32) * GE_ALLOC_STRUCT_NUM;

		if (in_sz < min_ge_in)
			in_sz = min_ge_in;
	}

	if (in_sz > 0) {
		in_buf = kmalloc(in_sz, GFP_KERNEL);
		if (!in_buf)
			return -ENOMEM;
		if (copy_from_user(in_buf, pkg->pvParamIn, in_sz)) {
			ret = -EFAULT;
			goto out;
		}
	}

	if (out_sz > 0) {
		out_buf = kzalloc(out_sz, GFP_KERNEL);
		if (!out_buf) {
			ret = -ENOMEM;
			goto out;
		}
	}

	switch (bridge_id) {
	case GED_BRIDGE_COMMAND_GE_ALLOC: {
		struct ged_in_ge_alloc *in = in_buf;
		struct ged_out_ge_alloc *out = out_buf;
		int avail;

		if (in_sz < sizeof(*in) || out_sz < sizeof(*out)) {
			ret = -EINVAL;
			goto out;
		}
		avail = (in_sz - sizeof(*in)) / sizeof(u32);
		out->ge_fd = bg_ge_alloc(in->region_num, in->region_sizes, avail);
		out->eError = (out->ge_fd >= 0) ? GED_OK : GED_ERROR_OOM;
		break;
	}
	case GED_BRIDGE_COMMAND_GE_GET: {
		struct ged_in_ge_get *in = in_buf;
		struct ged_out_ge_get *out = out_buf;

		if (in_sz < sizeof(*in) || out_sz < sizeof(*out)) {
			ret = -EINVAL;
			goto out;
		}
		if (in->uint32_size < 0 ||
		    (out_sz - sizeof(*out)) < (size_t)in->uint32_size * sizeof(u32)) {
			ret = -EFAULT;
			goto out;
		}
		out->eError = bg_ge_get(in->ge_fd, in->region_id,
					in->uint32_offset, in->uint32_size,
					out->data);
		break;
	}
	case GED_BRIDGE_COMMAND_GE_SET: {
		struct ged_in_ge_set *in = in_buf;
		struct ged_out_ge_set *out = out_buf;

		if (in_sz < sizeof(*in) || out_sz < sizeof(*out)) {
			ret = -EINVAL;
			goto out;
		}
		if (in->uint32_size < 0 ||
		    (in_sz - sizeof(*in)) < (size_t)in->uint32_size * sizeof(u32)) {
			ret = -EFAULT;
			goto out;
		}
		out->eError = bg_ge_set(in->ge_fd, in->region_id,
					in->uint32_offset, in->uint32_size,
					in->data);
		break;
	}
	case GED_BRIDGE_COMMAND_GE_INFO: {
		struct ged_in_ge_info *in = in_buf;
		struct ged_out_ge_info *out = out_buf;
		struct file *file;

		if (in_sz < sizeof(*in) || out_sz < sizeof(*out)) {
			ret = -EINVAL;
			goto out;
		}
		file = fget(in->ge_fd);
		if (!file || file->f_op != &bg_ge_entry_fops) {
			if (file)
				fput(file);
			ret = -EFAULT;
			goto out;
		}
		out->unique_id = ((struct bg_ge_entry *)file->private_data)->unique_id;
		out->eError = GED_OK;
		fput(file);
		break;
	}
	case GED_BRIDGE_COMMAND_QUERY_TARGET_FPS: {
		if (out_sz >= sizeof(struct ged_out_target_fps))
			((struct ged_out_target_fps *)out_buf)->fps = 60;
		break;
	}
	default:
		/* Zeroed out_buf has eError == GED_OK (0) for hint/log/dvfs calls. */
		break;
	}

	if (out_sz > 0 && copy_to_user(pkg->pvParamOut, out_buf, out_sz))
		ret = -EFAULT;

out:
	kfree(in_buf);
	kfree(out_buf);
	return ret;
}

static long bg_ged_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ged_bridge_package pkg;

	if (copy_from_user(&pkg, (void __user *)arg, sizeof(pkg)))
		return -EFAULT;
	return bg_ged_dispatch(&pkg);
}

#ifdef CONFIG_COMPAT
static long bg_ged_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ged_bridge_package_32 pkg32;
	struct ged_bridge_package pkg;

	if (copy_from_user(&pkg32, compat_ptr(arg), sizeof(pkg32)))
		return -EFAULT;
	pkg.ui32FunctionID = pkg32.ui32FunctionID;
	pkg.i32Size = sizeof(pkg);
	pkg.pvParamIn = compat_ptr(pkg32.ui32ParamIn);
	pkg.i32InBufferSize = pkg32.i32InBufferSize;
	pkg.pvParamOut = compat_ptr(pkg32.ui32ParamOut);
	pkg.i32OutBufferSize = pkg32.i32OutBufferSize;
	return bg_ged_dispatch(&pkg);
}
#endif

static int bg_ged_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int bg_ged_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t bg_ged_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	return 0;
}

static ssize_t bg_ged_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos)
{
	return count;
}

static const struct proc_ops bg_ged_proc_ops = {
	.proc_open		= bg_ged_open,
	.proc_release		= bg_ged_release,
	.proc_read		= bg_ged_read,
	.proc_write		= bg_ged_write,
	.proc_ioctl		= bg_ged_ioctl,
#ifdef CONFIG_COMPAT
	.proc_compat_ioctl	= bg_ged_compat_ioctl,
#endif
};

static int __init begonia_ged_init(void)
{
	if (!proc_create("ged", 0666, NULL, &bg_ged_proc_ops))
		return -ENOMEM;
	pr_info("registered /proc/ged (GE regions=%d)\n", GE_ALLOC_STRUCT_NUM);
	return 0;
}
device_initcall(begonia_ged_init);
