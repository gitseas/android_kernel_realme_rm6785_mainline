// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 /dev/mtk_disp_mgr bridge for Begonia on Linux 7.3.10.
 *
 * Implements the MediaTek HWC2 disp_session ioctl ABI, 60 Hz VSYNC hrtimer,
 * and real dma_fence/sync_file timelines, presenting SurfaceFlinger's
 * composited FramebufferTarget directly into the live LK-initialized CSOT
 * NT36672A OVL0 scanout buffer without touching DSI/panel power or timing.
 */
#define pr_fmt(fmt) "begonia-disp: " fmt

#include <linux/fb.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/sync_file.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

extern struct fb_info *get_fb_info(unsigned int idx);
extern void put_fb_info(struct fb_info *fb_info);
#define bg_diag_log pr_info
static atomic_t g_screen_on = ATOMIC_INIT(1);
static inline bool bg_screen_is_on(void) { return atomic_read(&g_screen_on) != 0; }

#define DISP_SESSION_DEVICE	"mtk_disp_mgr"
#define DISP_NO_ION_FD		((int)(~0U >> 1))
#define RSZ_RES_LIST_NUM	8
#define MULTI_CONFIG_NUM	3
#define MAKE_DISP_FORMAT_ID(id, bpp) (((id) << 8) | (bpp))
#define DISP_SESSION_TYPE(id)	(((id) >> 16) & 0xff)
#define MAKE_DISP_SESSION(t, d)	((unsigned int)((t) << 16 | (d)))

enum DISP_IF_TYPE {
	DISP_IF_TYPE_DBI = 0,
	DISP_IF_TYPE_DPI,
	DISP_IF_TYPE_DSI0,
};

enum DISP_IF_FORMAT {
	DISP_IF_FORMAT_RGB565 = 0,
	DISP_IF_FORMAT_RGB666,
	DISP_IF_FORMAT_RGB888,
};

enum DISP_IF_MODE {
	DISP_IF_MODE_VIDEO = 0,
	DISP_IF_MODE_COMMAND,
};

enum DISP_ORIENTATION {
	DISP_ORIENTATION_0 = 0,
	DISP_ORIENTATION_90 = 1,
	DISP_ORIENTATION_180 = 2,
	DISP_ORIENTATION_270 = 3,
};

enum DISP_FORMAT {
	DISP_FORMAT_UNKNOWN = 0,
	DISP_FORMAT_RGB565 = MAKE_DISP_FORMAT_ID(1, 2),
	DISP_FORMAT_RGB888 = MAKE_DISP_FORMAT_ID(2, 3),
	DISP_FORMAT_BGR888 = MAKE_DISP_FORMAT_ID(3, 3),
	DISP_FORMAT_ARGB8888 = MAKE_DISP_FORMAT_ID(4, 4),
	DISP_FORMAT_ABGR8888 = MAKE_DISP_FORMAT_ID(5, 4),
	DISP_FORMAT_RGBA8888 = MAKE_DISP_FORMAT_ID(6, 4),
	DISP_FORMAT_BGRA8888 = MAKE_DISP_FORMAT_ID(7, 4),
	DISP_FORMAT_YUV422 = MAKE_DISP_FORMAT_ID(8, 2),
	DISP_FORMAT_XRGB8888 = MAKE_DISP_FORMAT_ID(9, 4),
	DISP_FORMAT_XBGR8888 = MAKE_DISP_FORMAT_ID(10, 4),
	DISP_FORMAT_RGBX8888 = MAKE_DISP_FORMAT_ID(11, 4),
	DISP_FORMAT_BGRX8888 = MAKE_DISP_FORMAT_ID(12, 4),
	DISP_FORMAT_PARGB8888 = MAKE_DISP_FORMAT_ID(17, 4),
	DISP_FORMAT_PABGR8888 = MAKE_DISP_FORMAT_ID(18, 4),
	DISP_FORMAT_PRGBA8888 = MAKE_DISP_FORMAT_ID(19, 4),
	DISP_FORMAT_PBGRA8888 = MAKE_DISP_FORMAT_ID(20, 4),
	DISP_FORMAT_DIM = MAKE_DISP_FORMAT_ID(21, 0),
};

enum DISP_LAYER_TYPE { DISP_LAYER_2D = 0 };
enum DISP_BUFFER_TYPE { DISP_NORMAL_BUFFER = 0 };
enum DISP_BUFFER_SOURCE {
	DISP_BUFFER_ION = 0,
	DISP_BUFFER_ALPHA = 1,
	DISP_BUFFER_MVA = 2,
};
enum DISP_ALPHA_TYPE { DISP_ALPHA_ONE = 0 };
enum DISP_SESSION_TYPE {
	DISP_SESSION_PRIMARY = 1,
	DISP_SESSION_EXTERNAL = 2,
	DISP_SESSION_MEMORY = 3,
};
enum DISP_YUV_RANGE_ENUM { DISP_YUV_BT601_FULL = 0 };
enum DISP_MODE {
	DISP_INVALID_SESSION_MODE = 0,
	DISP_SESSION_DIRECT_LINK_MODE = 1,
	DISP_SESSION_DECOUPLE_MODE = 2,
};
enum DISP_SESSION_USER {
	SESSION_USER_INVALID = -1,
	SESSION_USER_HWC = 0,
};
enum DISP_DC_TYPE { DISP_OUTPUT_UNKNOWN = 0 };
enum EXTD_TRIGGER_MODE { TRIGGER_NORMAL = 0 };

struct disp_session_config {
	enum DISP_SESSION_TYPE type;
	unsigned int device_id;
	enum DISP_MODE mode;
	unsigned int session_id;
	enum DISP_SESSION_USER user;
	unsigned int present_fence_idx;
	enum DISP_DC_TYPE dc_type;
	int need_merge;
	enum EXTD_TRIGGER_MODE tigger_mode;
};

struct disp_session_vsync_config {
	unsigned int session_id;
	unsigned int vsync_cnt;
	unsigned long long vsync_ts;
	int lcm_fps;
};

struct disp_input_config {
	void *src_base_addr;
	void *src_phy_addr;
	enum DISP_BUFFER_SOURCE buffer_source;
	enum DISP_BUFFER_TYPE security;
	enum DISP_FORMAT src_fmt;
	enum DISP_ALPHA_TYPE src_alpha;
	enum DISP_ALPHA_TYPE dst_alpha;
	enum DISP_YUV_RANGE_ENUM yuv_range;
	int dataspace;

	enum DISP_ORIENTATION layer_rotation;
	enum DISP_LAYER_TYPE layer_type;
	enum DISP_ORIENTATION video_rotation;

	__u32 next_buff_idx;
	int src_fence_fd;
	void *src_fence_struct;

	__u32 src_color_key;
	__u32 frm_sequence;
	__u32 dim_color;

	void *dirty_roi_addr;
	__u16 dirty_roi_num;

	__u16 src_v_pitch;
	__u16 src_pitch;
	__u16 src_offset_x, src_offset_y;
	__u16 src_width, src_height;
	__u16 tgt_offset_x, tgt_offset_y;
	__u16 tgt_width, tgt_height;

	__u8 alpha_enable;
	__u8 alpha;
	__u8 sur_aen;
	__u8 src_use_color_key;
	__u8 layer_id;
	__u8 layer_enable;
	__u8 src_direct_link;

	__u8 isTdshp;
	__u8 identity;
	__u8 connected_type;
	__s8 ext_sel_layer;

	__u8 compress;
};

struct disp_output_config {
	void *va;
	void *pa;
	enum DISP_FORMAT fmt;
	unsigned int x;
	unsigned int y;
	unsigned int width;
	unsigned int height;
	unsigned int pitch;
	unsigned int pitchUV;
	enum DISP_BUFFER_TYPE security;
	unsigned int buff_idx;
	unsigned int interface_idx;
	int src_fence_fd;
	void *src_fence_struct;
	unsigned int frm_sequence;
};

struct disp_ccorr_config {
	bool is_dirty;
	int mode;
	int color_matrix[16];
	bool featureFlag;
};

struct disp_session_input_config {
	enum DISP_SESSION_USER setter;
	unsigned int session_id;
	unsigned int config_layer_num;
	struct disp_input_config config[12];
	struct disp_ccorr_config ccorr_config;
};

struct disp_session_output_config {
	unsigned int session_id;
	struct disp_output_config config;
};

struct disp_session_layer_num_config {
	unsigned int session_id;
	unsigned int max_layer_num;
};

struct disp_frame_cfg_t {
	enum DISP_SESSION_USER setter;
	unsigned int session_id;

	unsigned int input_layer_num;
	struct disp_input_config input_cfg[12];
	unsigned int overlap_layer_num;

	unsigned int const_layer_num;
	struct disp_input_config const_layer[1];

	int output_en;
	struct disp_output_config output_cfg;

	enum DISP_MODE mode;
	unsigned int present_fence_idx;
	int prev_present_fence_fd;
	void *prev_present_fence_struct;
	enum EXTD_TRIGGER_MODE tigger_mode;
	enum DISP_SESSION_USER user;

	struct disp_ccorr_config ccorr_config;

	int res_idx;
	unsigned int hrt_weight;
	unsigned int hrt_idx;

	bool hbm_en;
	int active_config;
};

struct disp_session_info {
	unsigned int session_id;
	unsigned int maxLayerNum;
	unsigned int isHwVsyncAvailable;
	enum DISP_IF_TYPE displayType;
	unsigned int displayWidth;
	unsigned int displayHeight;
	unsigned int displayFormat;
	enum DISP_IF_MODE displayMode;
	unsigned int vsyncFPS;
	unsigned int physicalWidth;
	unsigned int physicalHeight;
	unsigned int physicalWidthUm;
	unsigned int physicalHeightUm;
	unsigned int density;
	unsigned int isConnected;
	unsigned int isHDCPSupported;
	unsigned int isOVLDisabled;
	unsigned int is3DSupport;
	unsigned int const_layer_num;
	unsigned int updateFPS;
	unsigned int is_updateFPS_stable;
};

struct disp_buffer_info {
	unsigned int session_id;
	unsigned int layer_id;
	unsigned int layer_en;
	int ion_fd;
	unsigned int cache_sync;
	unsigned int index;
	int fence_fd;
	unsigned int interface_index;
	int interface_fence_fd;
};

struct disp_present_fence {
	unsigned int session_id;
	int present_fence_fd;
	unsigned int present_fence_index;
};

enum DISP_CAP_OUTPUT_MODE { DISP_OUTPUT_CAP_DIRECT_LINK = 0 };
enum DISP_CAP_OUTPUT_PASS { DISP_OUTPUT_CAP_SINGLE_PASS = 0 };

enum DISP_FEATURE {
	DISP_FEATURE_HRT = 0x00000002,
	DISP_FEATURE_FENCE_WAIT = 0x00000008,
	DISP_FEATURE_DYNFPS = 0x00000800,
};

struct disp_caps_info {
	enum DISP_CAP_OUTPUT_MODE output_mode;
	enum DISP_CAP_OUTPUT_PASS output_pass;
	unsigned int max_layer_num;
	unsigned int disp_feature;
	int is_support_frame_cfg_ioctl;
	int is_output_rotated;
	int lcm_degree;
	unsigned int rsz_in_res_list[RSZ_RES_LIST_NUM][3];
	unsigned int rsz_list_length;
	unsigned int rsz_in_max[2];
	int is_support_three_session;
	int lcm_color_mode;
	unsigned int max_luminance;
	unsigned int average_luminance;
	unsigned int min_luminance;
};

struct layer_config {
	unsigned int ovl_id;
	enum DISP_FORMAT src_fmt;
	int dataspace;
	unsigned int dst_offset_x, dst_offset_y;
	unsigned int dst_width, dst_height;
	int ext_sel_layer;
	unsigned int src_offset_x, src_offset_y;
	unsigned int src_width, src_height;
	unsigned int layer_caps;
	unsigned int clip;
	__u8 compress;
};

struct disp_layer_info {
	struct layer_config *input_config[2];
	int disp_mode[2];
	int layer_num[2];
	int gles_head[2];
	int gles_tail[2];
	int hrt_num;
	int res_idx;
	unsigned int hrt_weight;
	unsigned int hrt_idx;
	int active_config_id[2];
};

struct disp_scenario_config_t {
	unsigned int session_id;
	unsigned int scenario;
};

struct dyn_config_info {
	unsigned int vsyncFPS;
	unsigned int vact_timing_fps;
	unsigned int width;
	unsigned int height;
};

struct multi_configs {
	unsigned int config_num;
	struct dyn_config_info dyn_cfgs[MULTI_CONFIG_NUM];
};

#define DISP_IOW(num, dtype)	_IOW('O', num, dtype)
#define DISP_IOR(num, dtype)	_IOR('O', num, dtype)

#define DISP_IOCTL_CREATE_SESSION		DISP_IOW(201, struct disp_session_config)
#define DISP_IOCTL_DESTROY_SESSION		DISP_IOW(202, struct disp_session_config)
#define DISP_IOCTL_TRIGGER_SESSION		DISP_IOW(203, struct disp_session_config)
#define DISP_IOCTL_PREPARE_INPUT_BUFFER		DISP_IOW(204, struct disp_buffer_info)
#define DISP_IOCTL_PREPARE_OUTPUT_BUFFER	DISP_IOW(205, struct disp_buffer_info)
#define DISP_IOCTL_SET_INPUT_BUFFER		DISP_IOW(206, struct disp_session_input_config)
#define DISP_IOCTL_SET_OUTPUT_BUFFER		DISP_IOW(207, struct disp_session_output_config)
#define DISP_IOCTL_GET_SESSION_INFO		DISP_IOW(208, struct disp_session_info)
#define DISP_IOCTL_SET_SESSION_MODE		DISP_IOW(209, struct disp_session_config)
#define DISP_IOCTL_GET_SESSION_MODE		DISP_IOW(210, struct disp_session_config)
#define DISP_IOCTL_SET_SESSION_TYPE		DISP_IOW(211, struct disp_session_config)
#define DISP_IOCTL_GET_SESSION_TYPE		DISP_IOW(212, struct disp_session_config)
#define DISP_IOCTL_WAIT_FOR_VSYNC		DISP_IOW(213, struct disp_session_vsync_config)
#define DISP_IOCTL_SET_MAX_LAYER_NUM		DISP_IOW(214, struct disp_session_layer_num_config)
#define DISP_IOCTL_GET_VSYNC_FPS		DISP_IOW(215, unsigned int)
#define DISP_IOCTL_SET_VSYNC_FPS		DISP_IOW(216, unsigned int)
#define DISP_IOCTL_GET_PRESENT_FENCE		DISP_IOW(217, struct disp_present_fence)
#define DISP_IOCTL_GET_IS_DRIVER_SUSPEND	DISP_IOW(218, unsigned int)
#define DISP_IOCTL_GET_DISPLAY_CAPS		DISP_IOW(219, struct disp_caps_info)
#define DISP_IOCTL_FRAME_CONFIG			DISP_IOW(221, struct disp_session_output_config)
#define DISP_IOCTL_QUERY_VALID_LAYER		DISP_IOW(222, struct disp_layer_info)
#define DISP_IOCTL_SET_SCENARIO			DISP_IOW(223, struct disp_scenario_config_t)
#define DISP_IOCTL_WAIT_ALL_JOBS_DONE		DISP_IOW(224, unsigned int)
#define DISP_IOCTL_SCREEN_FREEZE		DISP_IOW(225, unsigned int)
#define DISP_IOCTL_WAIT_DISP_SELF_REFRESH	DISP_IOW(227, unsigned int)
#define DISP_IOCTL_WAIT_FPS_CHANGE		DISP_IOW(228, unsigned int)
#define DISP_IOCTL_TOUCH_HINT			DISP_IOW(229, unsigned int)
#define DISP_IOCTL_GET_SUPPORTED_FPS		DISP_IOW(230, unsigned int)
#define DISP_IOCTL_GET_MULTI_CONFIGS		DISP_IOR(231, struct multi_configs)

#define BG_DISP_W		1080U
#define BG_DISP_H		2400U
#define BG_DISP_DEFAULT_PITCH	(1088U * 4U)
#define BG_DISP_VSYNC_NS	11111111ULL
#define BG_DISP_MAX_SLOTS	64
#define BG_ZC_RING_SIZE		16

struct bg_buf_slot {
	bool used;
	u32 layer_id;
	u32 idx;
	struct dma_buf *dmabuf;
	struct dma_fence *fence;
};

struct bg_disp_state {
	dev_t devno;
	struct cdev cdev;
	struct class *cls;
	struct device *dev;

	void *fb_va;
	u64 fb_phys;
	void *fb_ring_va[3];
	u64 fb_ring_phys[3];
	u32 fb_ring_cnt;
	u32 fb_pitch;
	u32 fb_size;
	u32 fb_buf_cap;
	u32 ovl_layer;
	u32 ping_pong;
	bool fbdc_active;
	bool zc_init_done;
	u32 last_con;
	dma_addr_t last_iova;
	struct device *ovl_dev;
	struct dma_buf *zc_buf[BG_ZC_RING_SIZE];
	struct dma_buf_attachment *zc_att[BG_ZC_RING_SIZE];
	struct sg_table *zc_sgt[BG_ZC_RING_SIZE];
	dma_addr_t zc_iova[BG_ZC_RING_SIZE];
	int zc_idx;
	void __iomem *ovl_regs;
	void __iomem *rdma_regs;
	void __iomem *mmsys_regs;
	int rdma_irq;
	u64 hw_vsync_last_ns;

	struct mutex lock;
	spinlock_t fence_lock;
	u64 fence_ctx;
	u32 next_buf_idx;
	u32 next_present_idx;
	struct bg_buf_slot slots[BG_DISP_MAX_SLOTS];
	struct dma_fence *last_present_fence;
	struct dma_fence *pending_present_fence;
	struct dma_fence *pending_release_fence;
	struct dma_fence *active_release_fence;

	struct hrtimer vsync_timer;
	wait_queue_head_t vsync_wq;
	wait_queue_head_t idle_wq;
	atomic_t vsync_cnt;
	u64 vsync_ts;
	u64 frame_count;
};

static struct bg_disp_state *g_disp;

bool rm6785_disp_owns_ovl0(void);
bool rm6785_disp_owns_ovl0(void)
{
	return g_disp && g_disp->fbdc_active;
}
EXPORT_SYMBOL_GPL(rm6785_disp_owns_ovl0);

static const char *bg_fence_driver_name(struct dma_fence *f)
{
	return "begonia-disp";
}

static const char *bg_fence_timeline_name(struct dma_fence *f)
{
	return "mtk_disp_mgr";
}

static const struct dma_fence_ops bg_disp_fence_ops = {
	.get_driver_name = bg_fence_driver_name,
	.get_timeline_name = bg_fence_timeline_name,
};

static int bg_create_sync_fence(struct dma_fence **out_fence, u32 seqno)
{
	struct dma_fence *fence;
	struct sync_file *sf;
	int fd;

	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return -ENOMEM;
	dma_fence_init(fence, &bg_disp_fence_ops, &g_disp->fence_lock,
		       g_disp->fence_ctx, seqno);
	sf = sync_file_create(fence);
	if (!sf) {
		dma_fence_signal(fence);
		dma_fence_put(fence);
		return -ENOMEM;
	}
	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		fput(sf->file);
		dma_fence_signal(fence);
		dma_fence_put(fence);
		return fd;
	}
	fd_install(fd, sf->file);
	/* Keep one reference for signaling on frame present. */
	*out_fence = fence;
	return fd;
}

static void bg_signal_vsync_fences(struct bg_disp_state *d, ktime_t ts)
{
	struct dma_fence *pf = NULL, *rf = NULL;
	unsigned long flags;

	spin_lock_irqsave(&d->fence_lock, flags);
	pf = d->pending_present_fence;
	d->pending_present_fence = NULL;
	if (pf)
		dma_fence_signal_timestamp_locked(pf, ts);
	/* Previous frame is no longer being scanned out by OVL0; release it now. */
	rf = d->active_release_fence;
	d->active_release_fence = d->pending_release_fence;
	d->pending_release_fence = NULL;
	if (rf)
		dma_fence_signal_timestamp_locked(rf, ts);
	spin_unlock_irqrestore(&d->fence_lock, flags);

	if (pf)
		dma_fence_put(pf);
	if (rf)
		dma_fence_put(rf);
}

static irqreturn_t __maybe_unused bg_rdma_vsync_isr(int irq, void *dev_id)
{
	struct bg_disp_state *d = dev_id;
	u32 sta = readl(d->rdma_regs + 0x004U);

	if (!sta)
		return IRQ_NONE;
	writel(~sta, d->rdma_regs + 0x004U);
	if (sta & BIT(1)) { /* RDMA_FRAME_START = physical panel VSYNC */
		ktime_t now_kt = ktime_get();
		u64 now = ktime_to_ns(now_kt);

		d->vsync_ts = now;
		WRITE_ONCE(d->hw_vsync_last_ns, now);
		bg_signal_vsync_fences(d, now_kt);
		atomic_inc(&d->vsync_cnt);
		wake_up_interruptible_all(&d->vsync_wq);
	}
	return IRQ_HANDLED;
}

void rm6785_disp_hw_vsync(void);
void rm6785_disp_hw_vsync(void)
{
	struct bg_disp_state *d = g_disp;
	ktime_t now_kt;
	u64 now;

	if (!d || !d->fbdc_active)
		return;
	now_kt = ktime_get();
	now = ktime_to_ns(now_kt);
	d->vsync_ts = now;
	WRITE_ONCE(d->hw_vsync_last_ns, now);
	bg_signal_vsync_fences(d, now_kt);
	atomic_inc(&d->vsync_cnt);
	wake_up_interruptible_all(&d->vsync_wq);
}
EXPORT_SYMBOL_GPL(rm6785_disp_hw_vsync);

static enum hrtimer_restart bg_vsync_cb(struct hrtimer *t)
{
	struct bg_disp_state *d = container_of(t, struct bg_disp_state, vsync_timer);
	ktime_t now_kt = ktime_get();
	u64 now = ktime_to_ns(now_kt);
	u64 period_ns = bg_screen_is_on() ? BG_DISP_VSYNC_NS : 250000000ULL;

	if (bg_screen_is_on()) {
		if (now - READ_ONCE(d->hw_vsync_last_ns) < 40000000ULL) {
			/* Real hardware OVL0/RDMA0 VSYNC is active — stay quiet. */
			hrtimer_forward_now(t, ns_to_ktime(100000000ULL));
			return HRTIMER_RESTART;
		}
		/* Re-arm RDMA_FRAME_START IRQ after display resume if needed */
		if (d->rdma_regs && readl(d->rdma_regs + 0x000U) != BIT(1))
			writel(BIT(1), d->rdma_regs + 0x000U);
	}

	d->vsync_ts = now;
	bg_signal_vsync_fences(d, now_kt);
	atomic_inc(&d->vsync_cnt);
	wake_up_interruptible_all(&d->vsync_wq);
	hrtimer_forward(t, now_kt, ns_to_ktime(period_ns));
	return HRTIMER_RESTART;
}

void begonia_disp_set_screen(bool on);
void begonia_disp_set_screen(bool on)
{
	struct bg_disp_state *d = g_disp;

	if (!d)
		return;

	if (!on) {
		atomic_set(&g_screen_on, 0);
		if (d->rdma_regs) {
			writel(0, d->rdma_regs + 0x000U); /* mask RDMA0 IRQs */
			writel(0, d->rdma_regs + 0x004U); /* clear pending status */
		}
		hrtimer_cancel(&d->vsync_timer);
		bg_signal_vsync_fences(d, ktime_get());
		wake_up_interruptible_all(&d->vsync_wq);
	} else {
		atomic_set(&g_screen_on, 1);
		if (d->rdma_regs) {
			writel(0, d->rdma_regs + 0x004U);
			writel(BIT(1), d->rdma_regs + 0x000U); /* RDMA_FRAME_START */
		}
		hrtimer_start(&d->vsync_timer, ns_to_ktime(100000000ULL),
			      HRTIMER_MODE_REL);
	}
}
EXPORT_SYMBOL(begonia_disp_set_screen);

static void bg_release_slot_locked(struct bg_buf_slot *s)
{
	if (!s->used)
		return;
	if (s->fence) {
		dma_fence_signal(s->fence);
		dma_fence_put(s->fence);
		s->fence = NULL;
	}
	if (s->dmabuf) {
		dma_buf_put(s->dmabuf);
		s->dmabuf = NULL;
	}
	s->used = false;
}

static bool bg_fmt_needs_rb_swap(enum DISP_FORMAT fmt)
{
	switch (fmt) {
	case DISP_FORMAT_RGBA8888:
	case DISP_FORMAT_RGBX8888:
	case DISP_FORMAT_PRGBA8888:
	case DISP_FORMAT_ABGR8888:
	case DISP_FORMAT_XBGR8888:
	case DISP_FORMAT_PABGR8888:
		return true;
	default:
		return false;
	}
}

#define BG_OVL_DATAPATH_CON	0x024U
#define BG_OVL_L0_CON		0x030U
#define BG_OVL_L0_SRC_SIZE	0x038U
#define BG_OVL_L0_OFFSET	0x03CU
#define BG_OVL_L0_PITCH_MSB	0x040U
#define BG_OVL_L0_PITCH		0x044U
#define BG_OVL_L0_CLIP		0x04CU
#define BG_OVL_FBDC_CFG1	0x804U
#define BG_OVL_L0_ADDR		0xF40U
#define BG_OVL_L0_HDR_ADDR	0xF44U
#define BG_OVL_L0_HDR_PITCH	0xF48U
#define BG_OVL_LAYER_STRIDE	0x20U

static u32 bg_ovl_con_for_fmt(enum DISP_FORMAT fmt)
{
	u32 con;

	switch (fmt) {
	case DISP_FORMAT_PRGBA8888:
		con = (3U << 12) | BIT(23) | BIT(25);
		break;
	case DISP_FORMAT_PARGB8888:
		con = (3U << 12) | BIT(23) | BIT(24);
		break;
	case DISP_FORMAT_PABGR8888:
		con = (3U << 12) | BIT(23) | BIT(24) | BIT(25);
		break;
	case DISP_FORMAT_PBGRA8888:
		con = (3U << 12) | BIT(23);
		break;
	case DISP_FORMAT_ARGB8888:
		con = (3U << 12) | BIT(24);
		break;
	case DISP_FORMAT_ABGR8888:
	case DISP_FORMAT_XBGR8888:
		con = (3U << 12);
		break;
	case DISP_FORMAT_BGRA8888:
	case DISP_FORMAT_BGRX8888:
		con = (2U << 12);
		break;
	case DISP_FORMAT_RGBA8888:
	case DISP_FORMAT_RGBX8888:
	default:
		con = (2U << 12) | BIT(24);
		break;
	}
	return con | BIT(8) | 0xffU;
}

static void bg_ovl_program_fbdc(u64 buf_phys, const struct disp_input_config *cfg,
				u32 src_w, u32 src_h, u32 src_pitch_bytes)
{
	void __iomem *ovl = g_disp->ovl_regs;
	u32 l = g_disp->ovl_layer;
	u32 l_off = l * BG_OVL_LAYER_STRIDE;
	u32 tile_w = 32U, tile_h = 8U;
	u32 pitch_px = src_pitch_bytes / 4U;
	u32 v_pitch = cfg->src_v_pitch ? cfg->src_v_pitch : ALIGN(src_h, tile_h);
	u32 tiles = (ALIGN(pitch_px, tile_w) / tile_w) * (ALIGN(v_pitch, tile_h) / tile_h);
	u32 hdr_off = ALIGN(tiles * 16U, 1024U);
	u32 hdr_pitch = (pitch_px / tile_w) * 16U;
	u32 w_align = ALIGN(src_w, tile_w);
	u32 h_align = ALIGN(src_h, 4U);
	u32 pitch_x8 = src_pitch_bytes * tile_h;
	u32 clip = ((w_align > src_w) ? ((w_align - src_w) << 8) : 0U) |
		   ((h_align > src_h) ? ((h_align - src_h) << 24) : 0U);
	u32 dst_x = min_t(u32, cfg->tgt_offset_x, BG_DISP_W);
	u32 dst_y = min_t(u32, cfg->tgt_offset_y, BG_DISP_H);
	u32 old_pitch = readl(ovl + BG_OVL_L0_PITCH + l_off);
	u32 con = bg_ovl_con_for_fmt(cfg->src_fmt);

	if (!g_disp->fbdc_active) {
		if (g_disp->mmsys_regs)
			writel(BIT(16), g_disp->mmsys_regs + 0x118U);
		/* Ensure OVL background color behind cutout/notch is solid black */
		writel(0xff000000U, ovl + 0x028U);
		/* Keep OVL0 layer l active and OVL0 enabled (mediatek-drm owns pipeline). */
		writel(readl(ovl + 0x02cU) | BIT(l), ovl + 0x02cU);
		writel(0x1U, ovl + 0x00cU);
		/* AFBC (Mali) must NOT set PVRIC bits in OVL_FBDC_CFG1! */
		writel(con, ovl + BG_OVL_L0_CON + l_off);
		g_disp->last_con = con;
		writel((h_align << 16) | w_align, ovl + BG_OVL_L0_SRC_SIZE + l_off);
		writel((dst_y << 16) | dst_x, ovl + BG_OVL_L0_OFFSET + l_off);
		writel(BIT(20) | ((pitch_x8 >> 16) & 0xfU),
		       ovl + BG_OVL_L0_PITCH_MSB + l_off);
		writel((old_pitch & 0xffff0000U) | (pitch_x8 & 0xffffU),
		       ovl + BG_OVL_L0_PITCH + l_off);
		writel(clip, ovl + BG_OVL_L0_CLIP + l_off);
		writel((u32)buf_phys, ovl + BG_OVL_L0_HDR_ADDR + l_off);
		writel(hdr_pitch, ovl + BG_OVL_L0_HDR_PITCH + l_off);
		writel((u32)(buf_phys + hdr_off), ovl + BG_OVL_L0_ADDR + l_off);
		writel(readl(ovl + BG_OVL_DATAPATH_CON) | BIT(0) | BIT(24) | BIT(25) | BIT(26) |
		       BIT(4 + l), ovl + BG_OVL_DATAPATH_CON);
		g_disp->fbdc_active = true;
		pr_info("OVL0 L%u HW AFBC enabled (hdr_off=%#x hdr_pitch=%u %ux%u pitch=%u v_pitch=%u dp=%#x src_con=%#x con=%#x cfg1=%#x)\n",
			l, hdr_off, hdr_pitch, w_align, h_align, src_pitch_bytes, v_pitch,
			readl(ovl + BG_OVL_DATAPATH_CON), readl(ovl + 0x02cU),
			readl(ovl + BG_OVL_L0_CON + l_off), readl(ovl + BG_OVL_FBDC_CFG1));
		return;
	}

	if (con != g_disp->last_con || readl(ovl + BG_OVL_L0_CON + l_off) != con) {
		writel(con, ovl + BG_OVL_L0_CON + l_off);
		g_disp->last_con = con;
		pr_info("OVL0 L%u fmt updated: fmt=%#x con=%#x\n", l, cfg->src_fmt, con);
	}
	{
		u32 want_dp = BIT(0) | BIT(24) | BIT(25) | BIT(26) | BIT(4 + l);
		u32 cur_dp = readl(ovl + BG_OVL_DATAPATH_CON);

		if ((cur_dp & want_dp) != want_dp) {
			writel(cur_dp | want_dp, ovl + BG_OVL_DATAPATH_CON);
			writel(0xff000000U, ovl + 0x028U);
			writel(readl(ovl + 0x02cU) | BIT(l), ovl + 0x02cU);
			writel(0x1U, ovl + 0x00cU);
			pr_info_ratelimited("OVL0 L%u AFBC datapath restored (was %#x)\n",
					    l, cur_dp);
		}
	}
	writel((h_align << 16) | w_align, ovl + BG_OVL_L0_SRC_SIZE + l_off);
	writel((dst_y << 16) | dst_x, ovl + BG_OVL_L0_OFFSET + l_off);
	writel(BIT(20) | ((pitch_x8 >> 16) & 0xfU),
	       ovl + BG_OVL_L0_PITCH_MSB + l_off);
	writel((old_pitch & 0xffff0000U) | (pitch_x8 & 0xffffU),
	       ovl + BG_OVL_L0_PITCH + l_off);
	writel(clip, ovl + BG_OVL_L0_CLIP + l_off);
	writel(hdr_pitch, ovl + BG_OVL_L0_HDR_PITCH + l_off);
	writel((u32)buf_phys, ovl + BG_OVL_L0_HDR_ADDR + l_off);
	writel((u32)(buf_phys + hdr_off), ovl + BG_OVL_L0_ADDR + l_off);
	if (!(readl(ovl + 0x004U) & BIT(1)))
		writel(BIT(1), ovl + 0x004U);
}

static void bg_disp_init_zc(void)
{
	struct device_node *np;
	struct platform_device *pdev;
	void __iomem *l0;

	if (g_disp->zc_init_done)
		return;
	g_disp->zc_init_done = true;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-disp-ovl");
	if (np) {
		pdev = of_find_device_by_node(np);
		of_node_put(np);
		if (pdev)
			g_disp->ovl_dev = &pdev->dev;
	}
	if (!g_disp->ovl_dev) {
		pr_warn("ovl0 platform device not found; AFBC zero-copy disabled\n");
		return;
	}

	g_disp->ovl_regs = ioremap(0x14008000UL, 0x1000);
	g_disp->mmsys_regs = ioremap(0x14000000UL, 0x1000);
	if (!g_disp->ovl_regs) {
		pr_warn("failed to map OVL0 regs\n");
		return;
	}

	l0 = ioremap(0x14017000UL, 0x1000);
	if (l0) {
		u32 p1 = readl(l0 + 0x380 + 1 * 4);
		u32 p3 = readl(l0 + 0x380 + 3 * 4);

		pr_info("ZC init: ovl_dev=%s larb0 p1(HDR)=%#x p3(OVL0)=%#x ovl_en=%#x src_con=%#x dp=%#x\n",
			dev_name(g_disp->ovl_dev), p1, p3,
			readl(g_disp->ovl_regs + 0x00cU),
			readl(g_disp->ovl_regs + 0x02cU),
			readl(g_disp->ovl_regs + BG_OVL_DATAPATH_CON));
		iounmap(l0);
	}
}

static bool bg_present_afbc_iommu(struct dma_buf *dmabuf,
				  const struct disp_input_config *cfg)
{
	struct dma_buf_attachment *att = NULL;
	struct sg_table *sgt = NULL;
	struct dma_buf *old_buf = NULL;
	struct dma_buf_attachment *old_att = NULL;
	struct sg_table *old_sgt = NULL;
	dma_addr_t iova = 0;
	u32 src_w, src_h, src_pitch_px, src_pitch_bytes;
	int i, slot = -1;

	bg_disp_init_zc();
	if (!g_disp->ovl_dev || !g_disp->ovl_regs)
		return false;

	mutex_lock(&g_disp->lock);
	for (i = 0; i < BG_ZC_RING_SIZE; i++) {
		if (g_disp->zc_buf[i] == dmabuf && g_disp->zc_iova[i]) {
			iova = g_disp->zc_iova[i];
			slot = i;
			break;
		}
	}
	mutex_unlock(&g_disp->lock);

	if (slot < 0) {
		att = dma_buf_attach(dmabuf, g_disp->ovl_dev);
		if (IS_ERR(att)) {
			pr_warn_ratelimited("dma_buf_attach(ovl0) failed: %ld\n", PTR_ERR(att));
			return false;
		}
		sgt = dma_buf_map_attachment_unlocked(att, DMA_TO_DEVICE);
		if (IS_ERR(sgt)) {
			pr_warn_ratelimited("dma_buf_map_attachment(ovl0) failed: %ld\n", PTR_ERR(sgt));
			dma_buf_detach(dmabuf, att);
			return false;
		}
		if (sgt->nents != 1) {
			pr_warn_ratelimited("AFBC sg_table not contiguous in IOVA (nents=%u)\n",
					    sgt->nents);
			dma_buf_unmap_attachment_unlocked(att, sgt, DMA_TO_DEVICE);
			dma_buf_detach(dmabuf, att);
			return false;
		}
		iova = sg_dma_address(sgt->sgl);
		get_dma_buf(dmabuf);

		mutex_lock(&g_disp->lock);
		slot = g_disp->zc_idx & (BG_ZC_RING_SIZE - 1);
		if (g_disp->zc_iova[slot] && g_disp->zc_iova[slot] == g_disp->last_iova) {
			g_disp->zc_idx++;
			slot = g_disp->zc_idx & (BG_ZC_RING_SIZE - 1);
		}
		g_disp->zc_idx++;
		old_buf = g_disp->zc_buf[slot];
		old_att = g_disp->zc_att[slot];
		old_sgt = g_disp->zc_sgt[slot];
		g_disp->zc_buf[slot] = dmabuf;
		g_disp->zc_att[slot] = att;
		g_disp->zc_sgt[slot] = sgt;
		g_disp->zc_iova[slot] = iova;
		mutex_unlock(&g_disp->lock);
	}

	src_w = min_t(u32, cfg->src_width ? cfg->src_width : BG_DISP_W, BG_DISP_W);
	src_h = min_t(u32, cfg->src_height ? cfg->src_height : BG_DISP_H, BG_DISP_H);
	src_pitch_px = cfg->src_pitch ? cfg->src_pitch : src_w;
	src_pitch_bytes = src_pitch_px < 2048 ? src_pitch_px * 4U : src_pitch_px;
	if (src_pitch_bytes < src_w * 4U)
		src_pitch_bytes = src_w * 4U;

	bg_ovl_program_fbdc((u64)iova, cfg, src_w, src_h, src_pitch_bytes);
	wmb();
	g_disp->last_iova = iova;

	if (old_sgt)
		dma_buf_unmap_attachment_unlocked(old_att, old_sgt, DMA_TO_DEVICE);
	if (old_att)
		dma_buf_detach(old_buf, old_att);
	if (old_buf)
		dma_buf_put(old_buf);

	g_disp->frame_count++;
	if (g_disp->frame_count == 1 || g_disp->frame_count == 5 ||
	    (g_disp->frame_count % 300) == 0)
		pr_info("presented ZERO-COPY IOMMU AFBC frame #%llu iova=%pad fmt=%#x %ux%u pitch=%u\n",
			g_disp->frame_count, &iova, cfg->src_fmt, src_w, src_h, src_pitch_bytes);
	return true;
}

static void bg_blit_to_scanout(struct dma_buf *dmabuf,
			       const struct disp_input_config *cfg)
{
	struct fb_info *info;
	struct iosys_map map;
	u32 src_w, src_h, src_pitch_px, src_pitch_bytes, dst_pitch_bytes, dst_h;
	u32 y, x;
	const u8 *src_base;
	u8 *dst_base;
	bool swap_rb;

	if (!dmabuf || !bg_screen_is_on())
		return;

	if (cfg->compress) {
		if (bg_present_afbc_iommu(dmabuf, cfg))
			return;
		pr_info_ratelimited("compressed AFBC frame fmt=%#x %ux%u size=%zu (IOMMU fallback skipped)\n",
				    cfg->src_fmt, cfg->src_width, cfg->src_height,
				    dmabuf->size);
		return;
	}

	info = get_fb_info(0);
	if (IS_ERR_OR_NULL(info))
		return;

	dst_base = info->screen_buffer ? (u8 *)info->screen_buffer :
		   (u8 __force *)info->screen_base;
	dst_pitch_bytes = info->fix.line_length;
	dst_h = info->var.yres ? info->var.yres : BG_DISP_H;
	if (!dst_base || !dst_pitch_bytes) {
		put_fb_info(info);
		return;
	}

	src_w = min_t(u32, cfg->src_width ? cfg->src_width : BG_DISP_W,
		      info->var.xres ? info->var.xres : BG_DISP_W);
	src_h = min_t(u32, cfg->src_height ? cfg->src_height : BG_DISP_H, dst_h);
	src_pitch_px = cfg->src_pitch ? cfg->src_pitch : src_w;
	src_pitch_bytes = src_pitch_px < 2048 ? src_pitch_px * 4U : src_pitch_px;
	if (src_pitch_bytes < src_w * 4U)
		src_pitch_bytes = src_w * 4U;

	if (dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE)) {
		put_fb_info(info);
		return;
	}
	if (dma_buf_vmap_unlocked(dmabuf, &map)) {
		dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
		put_fb_info(info);
		return;
	}
	if (iosys_map_is_null(&map) || map.is_iomem)
		goto out_unmap;

	src_base = map.vaddr;
	swap_rb = bg_fmt_needs_rb_swap(cfg->src_fmt);

	if ((u64)src_h * src_pitch_bytes > dmabuf->size)
		src_h = div_u64(dmabuf->size, src_pitch_bytes);
	if (src_h > dst_h)
		src_h = dst_h;
	if ((u64)src_h * dst_pitch_bytes > info->fix.smem_len)
		src_h = div_u64(info->fix.smem_len, dst_pitch_bytes);

	if (swap_rb) {
		for (y = 0; y < src_h; y++) {
			const u32 *sp = (const u32 *)(src_base + (size_t)y * src_pitch_bytes);
			u32 *dp = (u32 *)(dst_base + (size_t)y * dst_pitch_bytes);

			for (x = 0; x < src_w; x++) {
				u32 p = sp[x];
				/* [R,G,B,A] -> [B,G,R,0xff] for XRGB8888/BGRA8888 fb0 */
				dp[x] = 0xff000000U |
					((p & 0x000000ffU) << 16) |
					(p & 0x0000ff00U) |
					((p & 0x00ff0000U) >> 16);
			}
		}
	} else {
		for (y = 0; y < src_h; y++) {
			const u32 *sp = (const u32 *)(src_base + (size_t)y * src_pitch_bytes);
			u32 *dp = (u32 *)(dst_base + (size_t)y * dst_pitch_bytes);

			for (x = 0; x < src_w; x++)
				dp[x] = sp[x] | 0xff000000U;
		}
	}

	g_disp->frame_count++;
	if (g_disp->frame_count == 1 || g_disp->frame_count == 5 ||
	    (g_disp->frame_count % 300) == 0)
		pr_info("presented frame #%llu fmt=%#x %ux%u pitch=%u dst_pitch=%u swap=%d (%s)\n",
			g_disp->frame_count, cfg->src_fmt, src_w, src_h,
			src_pitch_bytes, dst_pitch_bytes, swap_rb, info->fix.id);

out_unmap:
	dma_buf_vunmap_unlocked(dmabuf, &map);
	dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
	put_fb_info(info);
}

static long bg_disp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case DISP_IOCTL_CREATE_SESSION: {
		struct disp_session_config cfg;

		if (copy_from_user(&cfg, uarg, sizeof(cfg)))
			return -EFAULT;
		if (cfg.type == DISP_SESSION_PRIMARY)
			cfg.session_id = MAKE_DISP_SESSION(DISP_SESSION_PRIMARY, 0);
		else
			cfg.session_id = MAKE_DISP_SESSION(cfg.type, cfg.device_id);
		if (copy_to_user(uarg, &cfg, sizeof(cfg)))
			return -EFAULT;
		pr_info("create_session type=%d id=%#x\n", cfg.type, cfg.session_id);
		return 0;
	}
	case DISP_IOCTL_DESTROY_SESSION:
	case DISP_IOCTL_TRIGGER_SESSION:
	case DISP_IOCTL_SET_SESSION_MODE:
	case DISP_IOCTL_GET_SESSION_MODE:
	case DISP_IOCTL_SET_SESSION_TYPE:
	case DISP_IOCTL_GET_SESSION_TYPE:
	case DISP_IOCTL_SET_MAX_LAYER_NUM:
	case DISP_IOCTL_SET_VSYNC_FPS:
	case DISP_IOCTL_SET_SCENARIO:
	case DISP_IOCTL_WAIT_ALL_JOBS_DONE:
	case DISP_IOCTL_SCREEN_FREEZE:
	case DISP_IOCTL_SET_INPUT_BUFFER:
	case DISP_IOCTL_SET_OUTPUT_BUFFER:
		return 0;

	case DISP_IOCTL_GET_IS_DRIVER_SUSPEND: {
		unsigned int susp = 0;

		return copy_to_user(uarg, &susp, sizeof(susp)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_GET_VSYNC_FPS: {
		unsigned int fps = 9000;

		return copy_to_user(uarg, &fps, sizeof(fps)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_GET_SUPPORTED_FPS: {
		unsigned int fps = 90;

		return copy_to_user(uarg, &fps, sizeof(fps)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_GET_MULTI_CONFIGS: {
		struct multi_configs mc;

		memset(&mc, 0, sizeof(mc));
		mc.config_num = 1;
		mc.dyn_cfgs[0].vsyncFPS = 9000;
		mc.dyn_cfgs[0].vact_timing_fps = 9000;
		mc.dyn_cfgs[0].width = BG_DISP_W;
		mc.dyn_cfgs[0].height = BG_DISP_H;
		return copy_to_user(uarg, &mc, sizeof(mc)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_GET_DISPLAY_CAPS: {
		struct disp_caps_info caps;

		memset(&caps, 0, sizeof(caps));
		caps.output_mode = DISP_OUTPUT_CAP_DIRECT_LINK;
		caps.output_pass = DISP_OUTPUT_CAP_SINGLE_PASS;
		caps.max_layer_num = 4;
		caps.disp_feature = DISP_FEATURE_HRT | DISP_FEATURE_FENCE_WAIT |
				    DISP_FEATURE_DYNFPS;
		caps.is_support_frame_cfg_ioctl = 1;
		caps.is_output_rotated = 0;
		caps.lcm_degree = 0;
		return copy_to_user(uarg, &caps, sizeof(caps)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_GET_SESSION_INFO: {
		struct disp_session_info info;
		unsigned int sid;

		if (copy_from_user(&info, uarg, sizeof(info)))
			return -EFAULT;
		sid = info.session_id;
		memset(&info, 0, sizeof(info));
		info.session_id = sid;
		info.maxLayerNum = 4;
		info.isHwVsyncAvailable = 1;
		info.displayType = DISP_IF_TYPE_DSI0;
		info.displayWidth = BG_DISP_W;
		info.displayHeight = BG_DISP_H;
		info.displayFormat = DISP_IF_FORMAT_RGB888;
		info.displayMode = DISP_IF_MODE_VIDEO;
		info.vsyncFPS = 9000;
		/* RM6785 6.5" 1080x2400 panel: ~68 mm x 150 mm */
		info.physicalWidth = 68;
		info.physicalHeight = 150;
		info.physicalWidthUm = 68000;
		info.physicalHeightUm = 150000;
		info.density = 420;
		info.isConnected = (DISP_SESSION_TYPE(sid) == DISP_SESSION_PRIMARY) ? 1 : 0;
		info.updateFPS = 9000;
		info.is_updateFPS_stable = 1;
		return copy_to_user(uarg, &info, sizeof(info)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_WAIT_FOR_VSYNC: {
		struct disp_session_vsync_config vc;
		int prev;

		if (copy_from_user(&vc, uarg, sizeof(vc)))
			return -EFAULT;
		prev = atomic_read(&g_disp->vsync_cnt);
		if (wait_event_interruptible_timeout(g_disp->vsync_wq,
						     atomic_read(&g_disp->vsync_cnt) != prev,
						     msecs_to_jiffies(100)) == -ERESTARTSYS)
			return -ERESTARTSYS;
		vc.vsync_cnt = (unsigned int)atomic_read(&g_disp->vsync_cnt);
		vc.vsync_ts = g_disp->vsync_ts ? g_disp->vsync_ts : ktime_get_ns();
		vc.lcm_fps = 9000;
		return copy_to_user(uarg, &vc, sizeof(vc)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_QUERY_VALID_LAYER: {
		struct disp_layer_info li;
		int di;

		if (copy_from_user(&li, uarg, sizeof(li)))
			return -EFAULT;
		/* Force GLES (CLIENT) composition so SurfaceFlinger renders a
		 * single composited FramebufferTarget layer into OVL slot 0.
		 * Populate every layer_config's ovl_id=0 and ext_sel_layer=-1
		 * because HWCDisplay::beforePresent() reads ovl_id[gles_head]
		 * and aborts if it remains -1 (0xffffffff >= maxLayerNum).
		 */
		li.disp_mode[0] = DISP_SESSION_DIRECT_LINK_MODE;
		for (di = 0; di < 2; di++) {
			int n = li.layer_num[di];

			if (n > 0 && n <= 64 && li.input_config[di]) {
				struct layer_config __user *ucfg =
					(struct layer_config __user *)li.input_config[di];
				int i;

				for (i = 0; i < n; i++) {
					struct layer_config lc;

					if (copy_from_user(&lc, &ucfg[i], sizeof(lc)))
						return -EFAULT;
					lc.ovl_id = 0;
					lc.ext_sel_layer = -1;
					lc.layer_caps |= 0x20U; /* NO_FBDC: request linear for fb0 bridge */
					if (copy_to_user(&ucfg[i], &lc, sizeof(lc)))
						return -EFAULT;
				}
				li.gles_head[di] = 0;
				li.gles_tail[di] = n - 1;
			} else {
				li.gles_head[di] = -1;
				li.gles_tail[di] = -1;
			}
		}
		li.hrt_num = (li.layer_num[0] > 0) ? 1 : 0;
		li.hrt_weight = 0;
		li.hrt_idx = 0;
		return copy_to_user(uarg, &li, sizeof(li)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_PREPARE_INPUT_BUFFER:
	case DISP_IOCTL_PREPARE_OUTPUT_BUFFER: {
		struct disp_buffer_info bi;
		struct dma_buf *dmabuf = NULL;
		struct dma_fence *fence = NULL;
		int fd = -1, slot_i;
		u32 idx;

		if (copy_from_user(&bi, uarg, sizeof(bi)))
			return -EFAULT;
		if (bi.layer_en && bi.ion_fd >= 0 && bi.ion_fd != DISP_NO_ION_FD) {
			dmabuf = dma_buf_get(bi.ion_fd);
			if (IS_ERR(dmabuf))
				dmabuf = NULL;
		}
		mutex_lock(&g_disp->lock);
		idx = ++g_disp->next_buf_idx;
		if (idx == 0)
			idx = ++g_disp->next_buf_idx;
		fd = bg_create_sync_fence(&fence, idx);
		if (fd < 0) {
			mutex_unlock(&g_disp->lock);
			if (dmabuf)
				dma_buf_put(dmabuf);
			return fd;
		}
		slot_i = idx % BG_DISP_MAX_SLOTS;
		bg_release_slot_locked(&g_disp->slots[slot_i]);
		g_disp->slots[slot_i].used = true;
		g_disp->slots[slot_i].layer_id = bi.layer_id;
		g_disp->slots[slot_i].idx = idx;
		g_disp->slots[slot_i].dmabuf = dmabuf;
		g_disp->slots[slot_i].fence = fence;
		mutex_unlock(&g_disp->lock);

		bi.index = idx;
		bi.fence_fd = fd;
		bi.interface_index = 0;
		bi.interface_fence_fd = -1;
		return copy_to_user(uarg, &bi, sizeof(bi)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_GET_PRESENT_FENCE: {
		struct disp_present_fence pf;
		struct dma_fence *fence = NULL;
		int fd;
		u32 idx;

		if (copy_from_user(&pf, uarg, sizeof(pf)))
			return -EFAULT;
		mutex_lock(&g_disp->lock);
		idx = ++g_disp->next_present_idx;
		fd = bg_create_sync_fence(&fence, idx);
		if (fd < 0) {
			mutex_unlock(&g_disp->lock);
			return fd;
		}
		if (g_disp->last_present_fence) {
			dma_fence_signal(g_disp->last_present_fence);
			dma_fence_put(g_disp->last_present_fence);
		}
		g_disp->last_present_fence = fence;
		mutex_unlock(&g_disp->lock);

		pf.present_fence_fd = fd;
		pf.present_fence_index = idx;
		return copy_to_user(uarg, &pf, sizeof(pf)) ? -EFAULT : 0;
	}
	case DISP_IOCTL_FRAME_CONFIG: {
		struct disp_frame_cfg_t *fc;
		unsigned int i, n;
		int best = -1;

		fc = kzalloc(sizeof(*fc), GFP_KERNEL);
		if (!fc)
			return -ENOMEM;
		if (copy_from_user(fc, uarg, sizeof(*fc))) {
			kfree(fc);
			return -EFAULT;
		}
		n = min_t(unsigned int, fc->input_layer_num, 12U);
		{
			/* Pick the primary (largest area) enabled buffer layer so a small
			 * auxiliary/cutout layer cannot overwrite the main framebuffer's
			 * OVL0 geometry/offset.
			 */
			u64 best_area = 0;

			for (i = 0; i < n; i++) {
				const struct disp_input_config *ic = &fc->input_cfg[i];
				u64 area;

				if (!ic->layer_enable || ic->buffer_source == DISP_BUFFER_ALPHA)
					continue;
				area = (u64)(ic->src_width ? ic->src_width : BG_DISP_W) *
				       (u64)(ic->src_height ? ic->src_height : BG_DISP_H);
				if (best < 0 || area >= best_area) {
					best = i;
					best_area = area;
				}
			}
			for (i = 0; i < n; i++) {
				const struct disp_input_config *ic = &fc->input_cfg[i];

				if (!ic->layer_enable || ic->buffer_source == DISP_BUFFER_ALPHA)
					continue;
				if (ic->src_fence_fd >= 0) {
					struct dma_fence *acq = sync_file_get_fence(ic->src_fence_fd);

					if (acq) {
						dma_fence_wait_timeout(acq, false,
								       msecs_to_jiffies(200));
						dma_fence_put(acq);
					}
				}
			}
			if (best >= 0) {
				const struct disp_input_config *ic = &fc->input_cfg[best];
				struct dma_buf *dmabuf = NULL;
				int slot_i;

				mutex_lock(&g_disp->lock);
				slot_i = ic->next_buff_idx % BG_DISP_MAX_SLOTS;
				if (g_disp->slots[slot_i].used &&
				    g_disp->slots[slot_i].idx == ic->next_buff_idx &&
				    g_disp->slots[slot_i].dmabuf) {
					dmabuf = g_disp->slots[slot_i].dmabuf;
					get_dma_buf(dmabuf);
				}
				mutex_unlock(&g_disp->lock);

				if (dmabuf) {
					bg_blit_to_scanout(dmabuf, ic);
					dma_buf_put(dmabuf);
				}
			}
		}

		/* Arm present fence and active layer's release fence to signal at the
		 * exact next hardware RDMA0 VSYNC (FRAME_START) so SurfaceFlinger's
		 * VsyncReactor locks onto real 60.00Hz phase and Mali never overwrites
		 * a live OVL0 scanout buffer.
		 */
		{
			struct dma_fence *pf = NULL, *rf = NULL;
			struct dma_fence *old_pf = NULL, *old_rf = NULL;
			unsigned long flags;
			int best_slot = (best >= 0) ?
				(fc->input_cfg[best].next_buff_idx % BG_DISP_MAX_SLOTS) : -1;

			mutex_lock(&g_disp->lock);
			if (best_slot >= 0 && g_disp->slots[best_slot].used &&
			    g_disp->slots[best_slot].idx == fc->input_cfg[best].next_buff_idx &&
			    g_disp->slots[best_slot].fence && bg_screen_is_on()) {
				rf = g_disp->slots[best_slot].fence;
				g_disp->slots[best_slot].fence = NULL;
			}
			for (i = 0; i < BG_DISP_MAX_SLOTS; i++)
				bg_release_slot_locked(&g_disp->slots[i]);
			pf = g_disp->last_present_fence;
			g_disp->last_present_fence = NULL;
			mutex_unlock(&g_disp->lock);

			if (bg_screen_is_on()) {
				spin_lock_irqsave(&g_disp->fence_lock, flags);
				if (pf) {
					old_pf = g_disp->pending_present_fence;
					g_disp->pending_present_fence = pf;
					if (old_pf)
						dma_fence_signal_locked(old_pf);
				}
				if (rf) {
					old_rf = g_disp->pending_release_fence;
					g_disp->pending_release_fence = rf;
					if (old_rf)
						dma_fence_signal_locked(old_rf);
				}
				spin_unlock_irqrestore(&g_disp->fence_lock, flags);
				if (old_pf)
					dma_fence_put(old_pf);
				if (old_rf)
					dma_fence_put(old_rf);
			} else {
				if (pf) {
					dma_fence_signal(pf);
					dma_fence_put(pf);
				}
				if (rf) {
					dma_fence_signal(rf);
					dma_fence_put(rf);
				}
			}
		}

		kfree(fc);
		return 0;
	}
	case DISP_IOCTL_WAIT_DISP_SELF_REFRESH:
	case DISP_IOCTL_WAIT_FPS_CHANGE:
	case DISP_IOCTL_TOUCH_HINT:
		/* Event listener threads block here; never busy-spin. */
		if (wait_event_interruptible(g_disp->idle_wq, false))
			return -ERESTARTSYS;
		return 0;

	default:
		/*
		 * Block PQServiceHAL / AALMain event-wait ioctls (ddp_drv.h
		 * magic 'x': AAL_GET_HIST=16, CCORR_GET_IRQ=111) so
		 * vendor.mediatek.hardware.pq@2.2-service never busy-spins
		 * 2 CPU cores at ~196% CPU.
		 */
		if (_IOC_TYPE(cmd) == 'x' &&
		    (_IOC_NR(cmd) == 16 || _IOC_NR(cmd) == 111)) {
			if (wait_event_interruptible(g_disp->idle_wq, false))
				return -ERESTARTSYS;
			return 0;
		}
		{
			static unsigned int seen[16];
			static int n_seen;
			int k;

			for (k = 0; k < n_seen; k++)
				if (seen[k] == cmd)
					break;
			if (k == n_seen && n_seen < 16) {
				seen[n_seen++] = cmd;
				bg_diag_log("disp ioctl default cmd=%#x type=%c nr=%u\n",
					    cmd, _IOC_TYPE(cmd), _IOC_NR(cmd));
			}
		}
		/* PQ / AAL / CCORR / TDSHP vendor ioctls: safe no-op. */
		return 0;
	}
}

static int bg_disp_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int bg_disp_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations bg_disp_fops = {
	.owner		= THIS_MODULE,
	.open		= bg_disp_open,
	.release	= bg_disp_release,
	.unlocked_ioctl	= bg_disp_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= bg_disp_ioctl,
#endif
};

static void __init bg_disp_map_lk_scanout(struct bg_disp_state *d)
{
	/* Keep mediatek-drm owning OVL0/RDMA0/DSI0; frames blit to fb0. */
	pr_info("using mediatek-drm fb0 backend (1080x2400@90Hz)\n");
}

static int bg_disp_pm_notify(struct notifier_block *nb,
			     unsigned long event, void *unused)
{
	if (event == PM_SUSPEND_PREPARE)
		begonia_disp_set_screen(false);
	else if (event == PM_POST_SUSPEND)
		begonia_disp_set_screen(true);
	return NOTIFY_DONE;
}

static struct notifier_block bg_disp_pm_nb = {
	.notifier_call = bg_disp_pm_notify,
};

static int __init begonia_disp_init(void)
{
	struct bg_disp_state *d;
	int ret;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	mutex_init(&d->lock);
	spin_lock_init(&d->fence_lock);
	init_waitqueue_head(&d->vsync_wq);
	init_waitqueue_head(&d->idle_wq);
	d->fence_ctx = dma_fence_context_alloc(1);

	ret = alloc_chrdev_region(&d->devno, 0, 1, DISP_SESSION_DEVICE);
	if (ret)
		goto err_free;

	cdev_init(&d->cdev, &bg_disp_fops);
	d->cdev.owner = THIS_MODULE;
	ret = cdev_add(&d->cdev, d->devno, 1);
	if (ret)
		goto err_chrdev;

	d->cls = class_create(DISP_SESSION_DEVICE);
	if (IS_ERR(d->cls)) {
		ret = PTR_ERR(d->cls);
		goto err_cdev;
	}
	d->dev = device_create(d->cls, NULL, d->devno, NULL, DISP_SESSION_DEVICE);
	if (IS_ERR(d->dev)) {
		ret = PTR_ERR(d->dev);
		goto err_class;
	}

	g_disp = d;
	bg_disp_map_lk_scanout(d);

	hrtimer_setup(&d->vsync_timer, bg_vsync_cb, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	hrtimer_start(&d->vsync_timer, ns_to_ktime(BG_DISP_VSYNC_NS), HRTIMER_MODE_REL);
	register_pm_notifier(&bg_disp_pm_nb);

	pr_info("registered /dev/%s (1080x2400@90Hz)\n", DISP_SESSION_DEVICE);
	return 0;

err_class:
	class_destroy(d->cls);
err_cdev:
	cdev_del(&d->cdev);
err_chrdev:
	unregister_chrdev_region(d->devno, 1);
err_free:
	kfree(d);
	return ret;
}
device_initcall(begonia_disp_init);
