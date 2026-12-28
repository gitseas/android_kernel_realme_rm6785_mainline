// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek SCP sensorhub: one IIO device per sensor.
 *
 * The shape follows the two upstream examples that already do this through a
 * remote processor: cros_ec_sensors builds the channels from the sensor type
 * with a shared scale and sampling frequency
 * (drivers/iio/common/cros_ec_sensors/cros_ec_sensors.c:240-275), and it pushes
 * every sample from wherever the EC's data arrives with
 * iio_push_to_buffers_with_timestamp()
 * (cros_ec_sensors_core.c:200-208, :730). The cezanne port does the same for
 * this very hub (cezanne-linux-port/linux/drivers/scp/sensor/scp_iio.c:43-67 for
 * the descriptors and the scales, :250-262 for the scale callback).
 *
 * The samples arrive unsolicited from the SCP, so the buffer needs no trigger of
 * its own: the client pushes each frame as it drains the ring, and the frame's
 * arrival time is recorded by IIO. What the buffer's lifetime controls is the sensor:
 * enabling a buffer ACTIVATEs the sensor on the hub and disabling it switches the
 * sensor off again, which is what keeps the hub from sampling when nothing reads.
 */
#include <linux/bits.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/time64.h>
#include <linux/unaligned.h>
#include <linux/units.h>

#include "mtk-sensorhub.h"
#include "mtk-sensorhub-scale.h"

/* a frame's payload is little-endian s32 words: up to three of them */
#define MTK_SH_MAX_CHANNELS	3

struct mtk_sh_iio {
	struct mtk_sh_sensor *sensor;	/* rate_uhz is kept here, so it is not const */
	struct mtk_sh *sh;
	struct iio_chan_spec chans[MTK_SH_MAX_CHANNELS + 1];
	bool deliver;			/* protected by sh->lock */
};

static const char * const mtk_sh_axis_name[MTK_SH_MAX_CHANNELS] = {
	"x", "y", "z",
};

/* ICM40607: Android reports 12.5..200 Hz. Keep the two endpoints and
 * the 50 Hz rate used on the POCO until other rates have been verified.
 */
static const int mtk_sh_imu_rates[] = { 12, 500000, 50, 0, 200, 0 };

static int mtk_sh_read_avail(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan, const int **vals,
			     int *type, int *length, long mask)
{
	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	*vals = mtk_sh_imu_rates;
	*type = IIO_VAL_INT_PLUS_MICRO;
	*length = ARRAY_SIZE(mtk_sh_imu_rates);

	return IIO_AVAIL_LIST;
}

static u64 mtk_sh_period_ns(u32 rate_uhz)
{
	return div_u64((u64)NSEC_PER_SEC * MICROHZ_PER_HZ, rate_uhz);
}

static int mtk_sh_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct mtk_sh_iio *priv = iio_priv(indio_dev);
	s32 sval, sval2;
	u32 rate;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		ret = mtk_sh_scale(priv->sensor->type, &sval, &sval2);
		if (ret < 0)
			return ret;
		*val = sval;
		*val2 = sval2;
		return ret;
	case IIO_CHAN_INFO_SAMP_FREQ:
		rate = READ_ONCE(priv->sensor->rate_uhz);
		*val = rate / MICROHZ_PER_HZ;
		*val2 = rate % MICROHZ_PER_HZ;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static int mtk_sh_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct mtk_sh_iio *priv = iio_priv(indio_dev);
	unsigned int i;
	u32 rate;
	int ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(mtk_sh_imu_rates); i += 2)
		if (mtk_sh_imu_rates[i] == val && mtk_sh_imu_rates[i + 1] == val2)
			break;
	if (i == ARRAY_SIZE(mtk_sh_imu_rates))
		return -EINVAL;

	/* Batch while disabled, as in SCP_nanoHub.c:init_sensor_config_cmd.
	 * Keep the stream state unchanged and commit only a confirmed rate.
	 */
	IIO_DEV_GUARD_CURRENT_MODE(indio_dev);
	rate = val * MICROHZ_PER_HZ + val2;
	ret = mtk_sh_chre_config(priv->sh, priv->sensor->type,
				 iio_buffer_enabled(indio_dev), mtk_sh_period_ns(rate), 0);
	if (!ret)
		WRITE_ONCE(priv->sensor->rate_uhz, rate);

	return ret;
}

static const struct iio_info mtk_sh_info = {
	.read_raw = mtk_sh_read_raw,
	.read_avail = mtk_sh_read_avail,
	.write_raw = mtk_sh_write_raw,
};

/*
 * The hub only samples what is enabled, so the buffer is the switch: preenable
 * sends CHRE ConfigCmd ENABLE (with DVFS vote on 0->1 transition) and
 * postdisable sends ConfigCmd DISABLE. Both run from process context.
 */
static int mtk_sh_buffer_preenable(struct iio_dev *indio_dev)
{
	struct mtk_sh_iio *priv = iio_priv(indio_dev);
	u64 period_ns = mtk_sh_period_ns(priv->sensor->rate_uhz);

	return mtk_sh_chre_config(priv->sh, priv->sensor->type, true,
				  period_ns, 0);
}

static int mtk_sh_buffer_postdisable(struct iio_dev *indio_dev)
{
	struct mtk_sh_iio *priv = iio_priv(indio_dev);

	return mtk_sh_chre_config(priv->sh, priv->sensor->type, false, 0, 0);
}

/*
 * Keep IRQ delivery inside the lifetime of the active scan mask. Never
 * hold the receive lock while waiting for a reply from the SCP.
 */
static int mtk_sh_start_delivery(struct iio_dev *indio)
{
	struct mtk_sh_iio *priv = iio_priv(indio);

	guard(mutex)(&priv->sh->lock);
	priv->deliver = true;
	return 0;
}

static int mtk_sh_stop_delivery(struct iio_dev *indio)
{
	struct mtk_sh_iio *priv = iio_priv(indio);

	guard(mutex)(&priv->sh->lock);
	priv->deliver = false;
	return 0;
}

static const struct iio_buffer_setup_ops mtk_sh_buffer_ops = {
	.preenable = mtk_sh_buffer_preenable,
	.postenable = mtk_sh_start_delivery,
	.predisable = mtk_sh_stop_delivery,
	.postdisable = mtk_sh_buffer_postdisable,
};

static int mtk_sh_build_channels(struct mtk_sh_iio *priv, unsigned int *n)
{
	const struct mtk_sh_sensor *sensor = priv->sensor;
	unsigned int i, chans = 1;
	enum iio_chan_type type;

	switch (sensor->type) {
	case MTK_SH_TYPE_ACCEL:
		type = IIO_ACCEL;
		chans = MTK_SH_MAX_CHANNELS;
		break;
	case MTK_SH_TYPE_GYRO:
		type = IIO_ANGL_VEL;
		chans = MTK_SH_MAX_CHANNELS;
		break;
	case MTK_SH_TYPE_MAG:
		type = IIO_MAGN;
		chans = MTK_SH_MAX_CHANNELS;
		break;
	case MTK_SH_TYPE_ORIENTATION:
		type = IIO_ROT;
		chans = MTK_SH_MAX_CHANNELS;
		break;
	case MTK_SH_TYPE_LIGHT:
		type = IIO_LIGHT;
		break;
	case MTK_SH_TYPE_PROXIMITY:
		type = IIO_PROXIMITY;
		break;
	default:
		return -EINVAL;
	}

	for (i = 0; i < chans; i++) {
		struct iio_chan_spec *chan = &priv->chans[i];

		chan->type = type;
		chan->channel = i;
		chan->scan_index = i;
		chan->scan_type.sign = 's';
		chan->scan_type.realbits = 32;
		chan->scan_type.storagebits = 32;
		chan->scan_type.endianness = IIO_LE;
		/* Standard consumers look for in_accel_scale or in_anglvel_scale.
		 * Retain the existing device-wide scale file for older readers.
		 */
		chan->info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE);
		chan->info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SCALE) |
						BIT(IIO_CHAN_INFO_SAMP_FREQ);
		chan->info_mask_shared_by_all_available =
			BIT(IIO_CHAN_INFO_SAMP_FREQ);
		if (chans > 1) {
			chan->modified = 1;
			chan->channel2 = IIO_MOD_X + i;
			chan->datasheet_name = mtk_sh_axis_name[i];
		}
	}

	priv->chans[chans] = IIO_CHAN_SOFT_TIMESTAMP(chans);
	*n = chans;
	return 0;
}

int mtk_sh_iio_register(struct mtk_sh *sh)
{
	unsigned int i;
	int ret;

	for (i = 0; i < sh->num_sensors; i++) {
		struct mtk_sh_sensor *sensor = &sh->sensors[i];
		struct mtk_sh_iio *priv;
		struct iio_dev *indio;
		unsigned int nchans = 0;
		char *name;

		indio = devm_iio_device_alloc(sh->dev, sizeof(*priv));
		if (!indio)
			return -ENOMEM;

		priv = iio_priv(indio);
		priv->sensor = sensor;
		priv->sh = sh;

		ret = mtk_sh_build_channels(priv, &nchans);
		if (ret)
			return ret;

		name = devm_kasprintf(sh->dev, GFP_KERNEL, "mtk-sensorhub-%s",
				      sensor->name);
		if (!name)
			return -ENOMEM;

		indio->name = name;
		indio->info = &mtk_sh_info;
		indio->modes = INDIO_BUFFER_SOFTWARE;
		indio->channels = priv->chans;
		indio->num_channels = nchans + 1;

		/*
		 * No trigger of its own: the frames come from the SCP, and the
		 * client pushes them as it drains the ring (cros_ec_sensors
		 * does the same from the EC's data path,
		 * cros_ec_sensors_core.c:200-208).
		 */
		ret = devm_iio_kfifo_buffer_setup(sh->dev, indio,
						  &mtk_sh_buffer_ops);
		if (ret)
			return ret;

		ret = iio_device_set_clock(indio, CLOCK_BOOTTIME);
		if (ret)
			return ret;

		ret = devm_iio_device_register(sh->dev, indio);
		if (ret)
			return ret;

		mutex_lock(&sh->lock);
		sensor->indio = indio;
		mutex_unlock(&sh->lock);
		dev_info(sh->dev, "iio device %s created\n", name);
	}

	return 0;
}

/*
 * Push one frame into the buffer of its sensor. The payload is already the
 * little-endian s32 words the scan type describes; proximity is inverted because
 * the hub reports 0 for near and IIO wants a bigger value for nearer.
 */
void mtk_sh_iio_push(struct mtk_sh *sh, const struct mtk_sh_frame *frame)
{
	unsigned int i;

	for (i = 0; i < sh->num_sensors; i++) {
		struct mtk_sh_sensor *sensor = &sh->sensors[i];
		struct iio_dev *indio;
		struct mtk_sh_iio *priv;
		IIO_DECLARE_BUFFER_WITH_TS(__le32, scan, MTK_SH_MAX_CHANNELS) = {};
		unsigned int axis, pos = 0;

		if (sensor->type != frame->type || !sensor->indio)
			continue;
		indio = sensor->indio;
		priv = iio_priv(indio);
		if (!priv->deliver)
			return;

		/* Pack the requested channels. Forcing an XYZ scan misplaces
		 * the timestamp for readers asking for only X or Y.
		 */
		iio_for_each_active_channel(indio, axis) {
			if (axis >= MTK_SH_MAX_CHANNELS ||
			    axis >= frame->payload_len / sizeof(*scan))
				return;
			scan[pos++] = cpu_to_le32(get_unaligned_le32(frame->payload +
								     axis * 4));
		}
		if (frame->type == MTK_SH_TYPE_PROXIMITY)
			scan[0] = cpu_to_le32(!scan[0]);

		/*
		 * Firmware timestamps are in the SCP domain, which can reset
		 * independently and is not synchronized to the IIO clock yet.
		 * Report arrival time, never pass a raw SCP counter as AP time.
		 */
		iio_push_to_buffers_with_ts(indio, scan, sizeof(scan), iio_get_time_ns(indio));
		return;
	}
}
