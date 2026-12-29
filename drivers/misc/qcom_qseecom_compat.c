// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal /dev/ion and /dev/qseecom compatibility shims for running
 * Qualcomm vendor QSEECom clients (keymaster, gatekeeper) on mainline.
 *
 * The vendor libion.so allocates ION buffers and the vendor libQSEEComAPI.so
 * passes those dma-buf fds to /dev/qseecom.  This driver backs /dev/ion with
 * the CMA dma-heap and translates the QSEECOM ioctls into the QSEECOM SCM
 * calls implemented by the mainline qcom_scm driver.
 */

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/fcntl.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#define QSEECOM_IOC_MAGIC	0x97
#define QSEOS_VERSION_14	0x14

struct qseecom_send_cmd_req {
	void __user *cmd_req_buf;
	unsigned int cmd_req_len;
	void __user *resp_buf;
	unsigned int resp_len;
};

struct qseecom_load_img_req {
	u32 mdt_len;
	u32 img_len;
	s32 ifd_data_fd;
	char img_name[64];
	u32 app_arch;
	u32 app_id;
};

struct qseecom_set_sb_mem_param_req {
	s32 ifd_data_fd;
	void __user *virt_sb_base;
	u32 sb_len;
};

struct qseecom_qseos_version_req {
	unsigned int qseos_version;
};

struct qseecom_qseos_app_load_query {
	char app_name[64];
	u32 app_id;
	u32 app_arch;
};

#define QSEECOM_IOCTL_SEND_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 3, struct qseecom_send_cmd_req)
#define QSEECOM_IOCTL_LOAD_APP_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 7, struct qseecom_load_img_req)
#define QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct qseecom_set_sb_mem_param_req)
#define QSEECOM_IOCTL_UNLOAD_APP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 9)
#define QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 10, struct qseecom_qseos_version_req)
#define QSEECOM_IOCTL_PERF_ENABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 11)
#define QSEECOM_IOCTL_PERF_DISABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 12)
#define QSEECOM_IOCTL_APP_LOADED_QUERY_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 15, struct qseecom_qseos_app_load_query)
#define QSEECOM_IOCTL_SET_BUS_SCALING_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 23, int)

#define ION_IOC_MAGIC		'I'

struct ion_allocation_data_modern {
	__u64 len;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 fd;
	__u32 unused;
};

struct ion_allocation_data_legacy {
	__u64 len;
	__u64 align;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 fd;
	__u32 unused;
};

struct ion_fd_data {
	__u32 handle;
	__u32 fd;
};

struct ion_heap_query {
	__u32 cnt;
	__u32 reserved0;
	__u64 heaps;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_heap_data {
	char name[32];
	__u32 type;
	__u32 heap_id;
	__u32 reserved0;
	__u32 reserved1;
	__u32 reserved2;
};

#define ION_IOC_ALLOC_MODERN \
	_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data_modern)
#define ION_IOC_ALLOC_LEGACY \
	_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data_legacy)
#define ION_IOC_FREE \
	_IOWR(ION_IOC_MAGIC, 1, __u32)
#define ION_IOC_MAP \
	_IOWR(ION_IOC_MAGIC, 2, struct ion_fd_data)
#define ION_IOC_SHARE \
	_IOWR(ION_IOC_MAGIC, 4, struct ion_fd_data)
#define ION_IOC_IMPORT \
	_IOWR(ION_IOC_MAGIC, 5, struct ion_fd_data)
#define ION_IOC_HEAP_QUERY \
	_IOWR(ION_IOC_MAGIC, 8, struct ion_heap_query)
#define ION_IOC_IS_MODULAR_HEAPS \
	_IOR(ION_IOC_MAGIC, 9, __u32)

static struct miscdevice ion_misc;
static struct miscdevice qseecom_misc;

struct qseecom_file {
	struct mutex lock;
	struct dma_buf *sb_dmabuf;
	struct dma_buf_attachment *sb_attach;
	struct sg_table *sb_sgt;
	phys_addr_t sb_phys;
	size_t sb_len;
	void __user *user_virt_sb_base;
	u32 app_id;
	bool loaded_by_us;
	char app_name[64];
};

static struct dma_buf *ion_alloc_cma(unsigned long len)
{
	struct dma_buf *dmabuf;

	dmabuf = dma_heap_buffer_alloc_by_name("default_cma_region", len,
					       O_RDWR | O_CLOEXEC, 0);
	if (IS_ERR(dmabuf) && PTR_ERR(dmabuf) == -ENODEV)
		dmabuf = dma_heap_buffer_alloc_by_name("linux,cma", len,
						       O_RDWR | O_CLOEXEC, 0);
	return dmabuf;
}

static int ion_install_fd(struct dma_buf *dmabuf)
{
	int fd;

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0)
		dma_buf_put(dmabuf);
	return fd;
}

static int ion_dup_fd(u32 handle)
{
	struct fd f;
	int fd;

	f = fdget(handle);
	if (fd_empty(f))
		return -EBADF;

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		fdput(f);
		return fd;
	}

	fd_install(fd, get_file(fd_file(f)));
	fdput(f);
	return fd;
}

static long ion_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	struct dma_buf *dmabuf;
	int fd;

	switch (cmd) {
	case ION_IOC_ALLOC_MODERN: {
		struct ion_allocation_data_modern data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		dmabuf = ion_alloc_cma(data.len);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		fd = ion_install_fd(dmabuf);
		if (fd < 0)
			return fd;
		data.fd = fd;
		if (copy_to_user(argp, &data, sizeof(data))) {
			close_fd(fd);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_ALLOC_LEGACY: {
		struct ion_allocation_data_legacy data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		dmabuf = ion_alloc_cma(data.len);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		fd = ion_install_fd(dmabuf);
		if (fd < 0)
			return fd;
		data.fd = fd;
		if (copy_to_user(argp, &data, sizeof(data))) {
			close_fd(fd);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_FREE:
		/*
		 * Report ENOTTY so the vendor libion.so detects the modern
		 * (dma-buf fd based) ION interface instead of the legacy
		 * handle based one.
		 */
		return -ENOTTY;
	case ION_IOC_MAP:
	case ION_IOC_SHARE:
	case ION_IOC_IMPORT: {
		struct ion_fd_data data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		fd = ion_dup_fd(data.handle);
		if (fd < 0)
			return fd;
		data.fd = fd;
		if (copy_to_user(argp, &data, sizeof(data))) {
			close_fd(fd);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_IS_MODULAR_HEAPS: {
		u32 val = 1;

		if (copy_to_user(argp, &val, sizeof(val)))
			return -EFAULT;
		return 0;
	}
	case ION_IOC_HEAP_QUERY: {
		struct ion_heap_query q;

		if (copy_from_user(&q, argp, sizeof(q)))
			return -EFAULT;
		if (q.heaps && q.cnt >= 1) {
			struct ion_heap_data hd = {};

			strscpy(hd.name, "cma", sizeof(hd.name));
			if (copy_to_user((void __user *)(uintptr_t)q.heaps,
					 &hd, sizeof(hd)))
				return -EFAULT;
		}
		q.cnt = 1;
		if (copy_to_user(argp, &q, sizeof(q)))
			return -EFAULT;
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static int ion_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int ion_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations ion_fops = {
	.owner = THIS_MODULE,
	.open = ion_open,
	.release = ion_release,
	.unlocked_ioctl = ion_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ion_ioctl,
#endif
};

static void qseecom_release_sb(struct qseecom_file *qf)
{
	if (!qf->sb_dmabuf)
		return;

	dma_buf_unmap_attachment(qf->sb_attach, qf->sb_sgt,
				 DMA_BIDIRECTIONAL);
	dma_buf_detach(qf->sb_dmabuf, qf->sb_attach);
	dma_buf_put(qf->sb_dmabuf);
	qf->sb_dmabuf = NULL;
	qf->sb_attach = NULL;
	qf->sb_sgt = NULL;
	qf->sb_phys = 0;
	qf->sb_len = 0;
	qf->user_virt_sb_base = NULL;
}

static int qseecom_import_sb(struct qseecom_file *qf, int fd,
			     void __user *virt, u32 len)
{
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	int ret;

	if (fd < 0)
		return -EINVAL;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	attach = dma_buf_attach(dmabuf, ion_misc.this_device);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		goto err_put;
	}

	sgt = dma_buf_map_attachment(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto err_detach;
	}

	if (!sgt->sgl || !sgt->nents) {
		ret = -EINVAL;
		goto err_unmap;
	}

	qseecom_release_sb(qf);

	qf->sb_dmabuf = dmabuf;
	qf->sb_attach = attach;
	qf->sb_sgt = sgt;
	qf->sb_phys = sg_dma_address(sgt->sgl);
	qf->sb_len = len ? len : sgt->sgl->length;
	qf->user_virt_sb_base = virt;
	return 0;

err_unmap:
	dma_buf_unmap_attachment(attach, sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(dmabuf, attach);
err_put:
	dma_buf_put(dmabuf);
	return ret;
}

static int qseecom_load_app(struct qseecom_file *qf,
			    struct qseecom_load_img_req *req)
{
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	phys_addr_t phys;
	size_t len;
	u32 app_id;
	int ret;

	req->img_name[sizeof(req->img_name) - 1] = '\0';

	ret = qcom_scm_qseecom_app_get_id(req->img_name, &app_id);
	if (!ret) {
		req->app_id = app_id;
		qf->app_id = app_id;
		qf->loaded_by_us = false;
		strscpy(qf->app_name, req->img_name, sizeof(qf->app_name));
		return 0;
	}
	if (ret != -ENOENT)
		return ret;

	if (req->ifd_data_fd < 0)
		return -EINVAL;

	dmabuf = dma_buf_get(req->ifd_data_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	attach = dma_buf_attach(dmabuf, ion_misc.this_device);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		goto err_put;
	}

	sgt = dma_buf_map_attachment(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto err_detach;
	}

	if (!sgt->sgl || !sgt->nents) {
		ret = -EINVAL;
		goto err_unmap;
	}

	phys = sg_dma_address(sgt->sgl);
	len = sgt->sgl->length;
	if (req->mdt_len > len || req->img_len > len) {
		ret = -EINVAL;
		goto err_unmap;
	}

	dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);

	ret = qcom_scm_qseecom_app_start(req->mdt_len, req->img_len, phys,
					 &app_id);
	if (!ret) {
		req->app_id = app_id;
		qf->app_id = app_id;
		qf->loaded_by_us = true;
		strscpy(qf->app_name, req->img_name, sizeof(qf->app_name));
	}

err_unmap:
	dma_buf_unmap_attachment(attach, sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(dmabuf, attach);
err_put:
	dma_buf_put(dmabuf);
	return ret;
}

static int qseecom_send_cmd(struct qseecom_file *qf,
			    struct qseecom_send_cmd_req *req)
{
	u64 cmd_off, rsp_off;
	phys_addr_t req_phys, rsp_phys;
	int ret;

	if (!qf->app_id || !qf->sb_dmabuf)
		return -EINVAL;

	if (!req->cmd_req_buf || !req->resp_buf)
		return -EINVAL;

	if ((u64)req->cmd_req_buf < (u64)qf->user_virt_sb_base ||
	    (u64)req->resp_buf < (u64)qf->user_virt_sb_base)
		return -EINVAL;

	cmd_off = (u64)req->cmd_req_buf - (u64)qf->user_virt_sb_base;
	rsp_off = (u64)req->resp_buf - (u64)qf->user_virt_sb_base;

	if (cmd_off > qf->sb_len || req->cmd_req_len > qf->sb_len - cmd_off)
		return -EINVAL;
	if (rsp_off > qf->sb_len || req->resp_len > qf->sb_len - rsp_off)
		return -EINVAL;

	req_phys = qf->sb_phys + cmd_off;
	rsp_phys = qf->sb_phys + rsp_off;

	dma_buf_begin_cpu_access(qf->sb_dmabuf, DMA_BIDIRECTIONAL);
	dma_buf_end_cpu_access(qf->sb_dmabuf, DMA_BIDIRECTIONAL);

	ret = qcom_scm_qseecom_app_send_phys(qf->app_id, req_phys,
					     req->cmd_req_len, rsp_phys,
					     req->resp_len);

	dma_buf_begin_cpu_access(qf->sb_dmabuf, DMA_BIDIRECTIONAL);
	dma_buf_end_cpu_access(qf->sb_dmabuf, DMA_BIDIRECTIONAL);

	return ret;
}

static int qseecom_unload_app(struct qseecom_file *qf)
{
	int ret = 0;

	if (qf->app_id && qf->loaded_by_us)
		ret = qcom_scm_qseecom_app_shutdown(qf->app_id);

	qf->app_id = 0;
	qf->loaded_by_us = false;
	return ret;
}

static int qseecom_query_app_loaded(struct qseecom_file *qf,
				    struct qseecom_qseos_app_load_query *req)
{
	u32 app_id;
	int ret;

	req->app_name[sizeof(req->app_name) - 1] = '\0';

	ret = qcom_scm_qseecom_app_get_id(req->app_name, &app_id);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return ret;

	req->app_id = app_id;
	req->app_arch = 0;
	qf->app_id = app_id;
	qf->loaded_by_us = false;
	strscpy(qf->app_name, req->app_name, sizeof(qf->app_name));
	return -EEXIST;
}

static long qseecom_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct qseecom_file *qf = file->private_data;
	void __user *argp = (void __user *)arg;
	int ret;

	mutex_lock(&qf->lock);

	switch (cmd) {
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ: {
		struct qseecom_qseos_version_req req;

		if (copy_from_user(&req, argp, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		req.qseos_version = QSEOS_VERSION_14;
		ret = copy_to_user(argp, &req, sizeof(req)) ? -EFAULT : 0;
		break;
	}
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ: {
		struct qseecom_set_sb_mem_param_req req;

		if (copy_from_user(&req, argp, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = qseecom_import_sb(qf, req.ifd_data_fd,
					req.virt_sb_base, req.sb_len);
		break;
	}
	case QSEECOM_IOCTL_LOAD_APP_REQ: {
		struct qseecom_load_img_req req;

		if (copy_from_user(&req, argp, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = qseecom_load_app(qf, &req);
		if (!ret && copy_to_user(argp, &req, sizeof(req)))
			ret = -EFAULT;
		break;
	}
	case QSEECOM_IOCTL_SEND_CMD_REQ: {
		struct qseecom_send_cmd_req req;

		if (copy_from_user(&req, argp, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = qseecom_send_cmd(qf, &req);
		break;
	}
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		ret = qseecom_unload_app(qf);
		break;
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ: {
		struct qseecom_qseos_app_load_query req;

		if (copy_from_user(&req, argp, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = qseecom_query_app_loaded(qf, &req);
		if (ret == -EEXIST && copy_to_user(argp, &req, sizeof(req)))
			ret = -EFAULT;
		break;
	}
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
		ret = 0;
		break;
	case QSEECOM_IOCTL_SET_BUS_SCALING_REQ: {
		int val;

		if (copy_from_user(&val, argp, sizeof(val))) {
			ret = -EFAULT;
			break;
		}
		ret = 0;
		break;
	}
	default:
		ret = -ENOTTY;
		break;
	}

	mutex_unlock(&qf->lock);
	return ret;
}

static int qseecom_open(struct inode *inode, struct file *file)
{
	struct qseecom_file *qf;

	qf = kzalloc(sizeof(*qf), GFP_KERNEL);
	if (!qf)
		return -ENOMEM;

	mutex_init(&qf->lock);
	file->private_data = qf;
	return 0;
}

static int qseecom_release(struct inode *inode, struct file *file)
{
	struct qseecom_file *qf = file->private_data;

	if (qf->app_id && qf->loaded_by_us)
		qcom_scm_qseecom_app_shutdown(qf->app_id);

	qseecom_release_sb(qf);
	kfree(qf);
	return 0;
}

static const struct file_operations qseecom_fops = {
	.owner = THIS_MODULE,
	.open = qseecom_open,
	.release = qseecom_release,
	.unlocked_ioctl = qseecom_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = qseecom_ioctl,
#endif
};

static int __init qcom_qseecom_compat_init(void)
{
	int ret;

	ion_misc.minor = MISC_DYNAMIC_MINOR;
	ion_misc.name = "ion";
	ion_misc.fops = &ion_fops;

	ret = misc_register(&ion_misc);
	if (ret)
		return ret;

	ion_misc.this_device->dma_mask =
		&ion_misc.this_device->coherent_dma_mask;
	ion_misc.this_device->coherent_dma_mask = DMA_BIT_MASK(64);

	qseecom_misc.minor = MISC_DYNAMIC_MINOR;
	qseecom_misc.name = "qseecom";
	qseecom_misc.fops = &qseecom_fops;

	ret = misc_register(&qseecom_misc);
	if (ret) {
		misc_deregister(&ion_misc);
		return ret;
	}

	qseecom_misc.this_device->dma_mask =
		&qseecom_misc.this_device->coherent_dma_mask;
	qseecom_misc.this_device->coherent_dma_mask = DMA_BIT_MASK(64);

	pr_info("qcom_qseecom_compat: registered /dev/ion and /dev/qseecom\n");
	return 0;
}

static void __exit qcom_qseecom_compat_exit(void)
{
	misc_deregister(&qseecom_misc);
	misc_deregister(&ion_misc);
}

module_init(qcom_qseecom_compat_init);
module_exit(qcom_qseecom_compat_exit);

MODULE_DESCRIPTION("Qualcomm QSEECOM and ION compatibility shims");
MODULE_LICENSE("GPL");
