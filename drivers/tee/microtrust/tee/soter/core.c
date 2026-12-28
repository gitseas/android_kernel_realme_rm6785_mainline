/*
 * Copyright (c) 2015-2019, MICROTRUST Incorporated
 * Copyright (c) 2015, Linaro Limited
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/version.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <tee_drv.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#define IMSG_TAG "[tz_driver]"
#include <imsg_log.h>

#include "soter_private.h"
#include "soter_smc.h"
#include <nt_smc_call.h>


#define SOTER_SHM_NUM_PRIV_PAGES	1
//#define TEEI_DTS_RESERVED_MEM

static struct reserved_mem *reserved_mem;
static atomic_t is_shm_pool_available = ATOMIC_INIT(0);
static DECLARE_COMPLETION(shm_pool_registered);

int teei_new_capi_init(void)
{
	int ret;

	if (!reserved_mem)
		ret = -ENODEV;
	else
		ret = soter_register_shm_pool(reserved_mem->base, reserved_mem->size);
	if (ret > 0)
		ret = -EIO;
	atomic_set(&is_shm_pool_available, ret ? ret : 1);
	complete_all(&shm_pool_registered);
	return ret;
}

static int soter_wait_for_pool(void)
{
	int status = atomic_read(&is_shm_pool_available);
	long ret;

	if (!status) {
		ret = wait_for_completion_interruptible_timeout(&shm_pool_registered,
								msecs_to_jiffies(10000));
		if (ret < 0)
			return -EINTR;
		if (!ret)
			return -ETIMEDOUT;
		status = atomic_read(&is_shm_pool_available);
	}
	if (status != 1)
		return status < 0 ? status : -EIO;
	return 0;
}

static void soter_get_version(struct tee_device *teedev,
			      struct tee_ioctl_version_data *vers)
{
	struct tee_ioctl_version_data v = {
		.impl_id = 0x0,
		.impl_caps = 0x0,
		.gen_caps = TEE_GEN_CAP_GP,
	};
	*vers = v;
}

static int soter_open(struct tee_context *ctx)
{
	struct soter_context_data *ctxdata;
	int ret;

	ret = soter_wait_for_pool();
	if (ret)
		return ret;
	ctxdata = kzalloc(sizeof(*ctxdata), GFP_KERNEL);
	if (!ctxdata)
		return -ENOMEM;

	mutex_init(&ctxdata->mutex);
	INIT_LIST_HEAD(&ctxdata->sess_list);

	ctx->data = ctxdata;

	return 0;
}

static void soter_release(struct tee_context *ctx)
{
	struct soter_context_data *ctxdata = ctx->data;
	struct tee_shm *shm;
	struct optee_msg_arg *arg = NULL;
	phys_addr_t parg;
	struct soter_session *sess;
	struct soter_session *sess_tmp;

	if (!ctxdata)
		return;

	shm = isee_shm_alloc(ctx, sizeof(struct optee_msg_arg), TEE_SHM_MAPPED);
	if (!IS_ERR(shm)) {
		arg = isee_shm_get_va(shm, 0);
		/*
		 * If va2pa fails for some reason, we can't call
		 * soter_close_session(), only free the memory. Secure OS
		 * will leak sessions and finally refuse more sessions, but
		 * we will at least let normal world reclaim its memory.
		 */
		if (!IS_ERR(arg))
			isee_shm_va2pa(shm, arg, &parg);
	}

	list_for_each_entry_safe(sess, sess_tmp, &ctxdata->sess_list,
				list_node) {
		list_del(&sess->list_node);
		if (!IS_ERR_OR_NULL(arg)) {
			memset(arg, 0, sizeof(*arg));
			arg->cmd = OPTEE_MSG_CMD_CLOSE_SESSION;
			arg->session = sess->session_id;
			soter_do_call_with_arg(ctx, parg);
		}
		kfree(sess);
	}
	kfree(ctxdata);

	if (!IS_ERR(shm))
		isee_shm_free(shm);

	ctx->data = NULL;
}

static struct tee_driver_ops soter_ops = {
	.get_version = soter_get_version,
	.open = soter_open,
	.release = soter_release,
	.open_session = soter_open_session,
	.close_session = soter_close_session,
	.invoke_func = soter_invoke_func,
	.cancel_req = soter_cancel_func,
};

static struct tee_desc soter_desc = {
	.name = "soter-clnt",
	.ops = &soter_ops,
	.owner = THIS_MODULE,
};

static struct soter_priv *soter_priv;

struct tee_device *isee_get_teedev(void)
{
	if (soter_priv != NULL)
		return soter_priv->teedev;

	IMSG_ERROR("[%s][%d] soter_priv is NULL!\n", __func__, __LINE__);
	return NULL;
}


#ifndef TEEI_DTS_RESERVED_MEM
static size_t teei_get_reserved_mem_size(void)
{
	unsigned long mem_size = 0;

	mem_size = teei_secure_call(N_GET_RESERVED_MEM_SIZE, 0, 0, 0);

	return (size_t)mem_size;
}

static phys_addr_t teei_get_reserved_mem_paddr(void)
{
	unsigned long phys_addr = 0;

	phys_addr = teei_secure_call(N_GET_RESERVED_MEM_PADDR, 0, 0, 0);

	return (phys_addr_t)phys_addr;
}
#endif


/*
 * Verify the secure-world shared-memory window before mapping or registering
 * it: if any page in [paddr, paddr + size) is backed by Linux System RAM
 * (pfn_valid() true, i.e. not excluded by a bootloader no-map mblock), refuse
 * with -EBUSY instead of aliasing or corrupting kernel memory.
 */
static int soter_validate_shm_range(phys_addr_t paddr, size_t size)
{
	phys_addr_t end;
	unsigned long pfn, end_pfn;

	if (!paddr || paddr % PAGE_SIZE || size % PAGE_SIZE)
		return -EINVAL;

	if (size < 2 * SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE) {
		IMSG_ERROR("too small shared memory area (%zu)\n", size);
		return -EINVAL;
	}
	if (check_add_overflow(paddr, (phys_addr_t)size, &end)) {
		IMSG_ERROR("shared memory range overflow (0x%llx + %zu)\n",
			   (unsigned long long)paddr, size);
		return -EINVAL;
	}

	pfn = PFN_DOWN(paddr);
	end_pfn = PFN_DOWN(end);
	for (; pfn < end_pfn; pfn++) {
		if (pfn_valid(pfn)) {
			IMSG_ERROR("soter shm [0x%llx..0x%llx) overlaps Linux RAM (pfn %#lx), refusing\n",
				   (unsigned long long)paddr,
				   (unsigned long long)end, pfn);
			return -EBUSY;
		}
	}

	return 0;
}

static int soter_match_window(phys_addr_t paddr, size_t size,
			      phys_addr_t base, phys_addr_t extent)
{
	if (base != paddr || extent != size || size != SZ_8M ||
	    !IS_ALIGNED(paddr, SZ_16M) ||
	    paddr < 0x40000000ULL || paddr > 0x90000000ULL - SZ_8M)
		return -EINVAL;
	return soter_validate_shm_range(paddr, size);
}

static int soter_ranges_disjoint(phys_addr_t a, phys_addr_t len_a,
				 phys_addr_t b, phys_addr_t len_b)
{
	phys_addr_t end_a, end_b;

	if (!len_a || !len_b || check_add_overflow(a, len_a, &end_a) ||
	    check_add_overflow(b, len_b, &end_b))
		return -EINVAL;
	return end_a <= b || end_b <= a ? 0 : -EBUSY;
}

static struct reserved_mem *soter_window;

/* Run before the first secure call, even on explicit module load. */
int soter_check_board(void)
{
	struct device_node *dev __free(device_node) = NULL;
	struct device_node *window __free(device_node) = NULL;
	struct device_node *parent __free(device_node) = NULL;
	struct device_node *reservations __free(device_node) = NULL;
	struct reserved_mem *r;
	int ret;

	soter_window = NULL;
	if (!of_machine_is_compatible("xiaomi,rosemary"))
		return -ENODEV;
	dev = of_find_compatible_node(NULL, NULL, "microtrust,utos");
	if (!dev || !of_device_is_available(dev) ||
	    of_reserved_mem_region_count(dev) != 1)
		return -ENODEV;
	window = of_parse_phandle(dev, "memory-region", 0);
	if (!window || !of_device_is_available(window) ||
	    !of_device_is_compatible(window, "microtrust,shared_mem") ||
	    !of_property_read_bool(window, "no-map") ||
	    of_property_read_bool(window, "reusable"))
		return -ENODEV;
	parent = of_get_parent(window);
	reservations = of_find_node_by_path("/reserved-memory");
	if (!parent || parent != reservations)
		return -EINVAL;
	r = of_reserved_mem_lookup(window);
	if (!r)
		return -EINVAL;
	ret = soter_match_window(r->base, r->size, r->base, r->size);
	if (ret)
		return ret;

	for_each_available_child_of_node_scoped(parent, node) {
		struct reserved_mem *peer;
		struct resource reg;
		int count, i;

		if (!of_property_present(node, "reg")) {
			peer = of_reserved_mem_lookup(node);
			if (!peer)
				return -EINVAL;
			if (node == window)
				continue;
			ret = soter_ranges_disjoint(r->base, r->size,
						    peer->base, peer->size);
			if (ret)
				return ret;
			continue;
		}
		/* On MT6785 each static reservation uses two cells per field. */
		count = of_property_count_u32_elems(node, "reg");
		if (count <= 0 || count % 4 || of_n_addr_cells(node) != 2 ||
		    of_n_size_cells(node) != 2)
			return -EINVAL;
		for (i = 0; i < count / 4; i++) {
			if (of_address_to_resource(node, i, &reg))
				return -EINVAL;
			if (node == window) {
				if (count != 4 || reg.start != r->base ||
				    resource_size(&reg) != r->size)
					return -EINVAL;
				continue;
			}
			ret = soter_ranges_disjoint(r->base, r->size, reg.start,
						    resource_size(&reg));
			if (ret)
				return ret;
		}
	}
	soter_window = r;
	return 0;
}

static struct tee_shm_pool *
soter_config_shm_memremap(void **memremaped_shm)
{
	struct tee_shm_pool *pool;
	unsigned long vaddr;
	phys_addr_t paddr;
	size_t size;
	int ret;
	void *va;
	struct tee_shm_pool_mem_info priv_info;
	struct tee_shm_pool_mem_info dmabuf_info;

	if (!soter_window)
		return ERR_PTR(-ENODEV);

#ifdef TEEI_DTS_RESERVED_MEM
	if (!reserved_mem) {
		IMSG_ERROR("cannot find reserved memory in device tree\n");
		return ERR_PTR(-EINVAL);
	}

	paddr = reserved_mem->base;
	size = reserved_mem->size;
#else
	reserved_mem = kmalloc(sizeof(struct reserved_mem), GFP_KERNEL);
	if (reserved_mem == NULL) {
		IMSG_ERROR("Failed to malloc reserved_mem struct\n");
		return ERR_PTR(-ENOMEM);
	}

	size = teei_get_reserved_mem_size();
	if (size == 0) {
		IMSG_ERROR("Failed to get the reserved memory size.\n");
		kfree(reserved_mem);
		reserved_mem = NULL;
		return ERR_PTR(-EINVAL);
	}

	paddr = teei_get_reserved_mem_paddr();
	if (paddr == 0) {
		IMSG_ERROR("Failed to reserved shared memory\n");
		kfree(reserved_mem);
		reserved_mem = NULL;
		return ERR_PTR(-EINVAL);
	}

	reserved_mem->base = paddr;
	reserved_mem->size = size;
#endif

	IMSG_INFO("reserved memory @ 0x%llx, size %zx\n",
		(unsigned long long)paddr, size);

	ret = soter_match_window(paddr, size, soter_window->base,
				 soter_window->size);
	if (ret) {
#ifndef TEEI_DTS_RESERVED_MEM
		kfree(reserved_mem);
		reserved_mem = NULL;
#endif
		return ERR_PTR(ret);
	}

	va = ioremap_cache(paddr, size);

	if (!va) {
		IMSG_ERROR("shared memory ioremap failed\n");
#ifndef TEEI_DTS_RESERVED_MEM
		kfree(reserved_mem);
		reserved_mem = NULL;
#endif
		return ERR_PTR(-ENOMEM);
	}
	vaddr = (unsigned long)va;

	priv_info.vaddr = vaddr;
	priv_info.paddr = paddr;
	priv_info.size = SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE;
	dmabuf_info.vaddr = vaddr + SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE;
	dmabuf_info.paddr = paddr + SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE;
	dmabuf_info.size = size - SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE;

	pool = isee_shm_pool_alloc_res_mem(&priv_info, &dmabuf_info);
	if (IS_ERR_OR_NULL(pool)) {
		if (!pool)
			pool = ERR_PTR(-ENOMEM);
		iounmap(va);
#ifndef TEEI_DTS_RESERVED_MEM
		kfree(reserved_mem);
		reserved_mem = NULL;
#endif
		goto out;
	}

	*memremaped_shm = va;
out:
	return pool;
}

static void soter_remove(struct soter_priv *soter)
{
	/*
	 * The device has to be unregistered before we can free the
	 * other resources.
	 */
	isee_device_unregister(soter->teedev);

	isee_shm_pool_free(soter->pool);
	if (soter->memremaped_shm)
		iounmap(soter->memremaped_shm);
#ifndef TEEI_DTS_RESERVED_MEM
	kfree(reserved_mem);
	reserved_mem = NULL;
#endif

	kfree(soter);
}

extern int is_teei_boot(void);
static int  soter_driver_init(void)
{
	struct tee_shm_pool *pool = NULL;
	struct tee_device *teedev = NULL;
	void *memremaped_shm = NULL;
	int rc;

	if (is_teei_boot() == 0)
		return 0;

	soter_priv = kzalloc(sizeof(*soter_priv), GFP_KERNEL);
	if (!soter_priv) {
		rc = -ENOMEM;
		goto err;
	}

	pool = soter_config_shm_memremap(&memremaped_shm);
	if (IS_ERR_OR_NULL(pool)) {
		rc = pool ? PTR_ERR(pool) : -ENOMEM;
		pool = NULL;
		goto err;
	}
	soter_priv->pool = pool;
	soter_priv->memremaped_shm = memremaped_shm;

	teedev = isee_device_alloc(&soter_desc, NULL, pool, soter_priv);
	if (IS_ERR(teedev)) {
		rc = PTR_ERR(teedev);
		goto err;
	}
	soter_priv->teedev = teedev;

	rc = isee_device_register(teedev);
	if (rc)
		goto err;

	return 0;

err:
	if (soter_priv) {
		/*
		 * isee_device_unregister() is safe to call even if the
		 * devices hasn't been registered with
		 * tee_device_register() yet.
		 */
		isee_device_unregister(soter_priv->teedev);
		kfree(soter_priv);
		soter_priv = NULL;
	}
	if (pool)
		isee_shm_pool_free(pool);
	if (memremaped_shm)
		iounmap(memremaped_shm);
#ifndef TEEI_DTS_RESERVED_MEM
	kfree(reserved_mem);
	reserved_mem = NULL;
#endif
	return rc;
}
int cz_init_soter_driver_init(void) { return soter_driver_init(); }

static void  soter_driver_exit(void)
{
	if (soter_priv)
		soter_remove(soter_priv);
	soter_priv = NULL;
}
void cz_exit_soter_driver_exit(void) { soter_driver_exit(); }

#ifdef TEEI_DTS_RESERVED_MEM
static int  shared_mem_pool_setup(struct reserved_mem *rmem)
{
	reserved_mem = rmem;
	return 0;
}
#endif

MODULE_AUTHOR("Microtrust");
MODULE_DESCRIPTION("Soter driver");
MODULE_VERSION("1.0");
MODULE_LICENSE("GPL v2");
