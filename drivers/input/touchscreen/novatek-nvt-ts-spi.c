// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Novatek NT36672C SPI no-flash touchscreen driver (vendor 4.19 parity port).
 *
 * Adapted from Berkcan-1/android_kernel_xiaomi_begonia_linux-7.3-mainline
 * (novatek-nvt-ts-spi) and the RM6785 vendor 4.19 NT36672C_noflash driver
 * (nvt_drivers_nt36672c_noflash.c + touch_interfaces.c):
 *   - Direct spi_sync() matching vendor CTP_SPI_READ / CTP_SPI_WRITE
 *     (SPI_TANSFER_LEN = 512, DUMMY_BYTES = 1, GFP_DMA contiguous buffers),
 *   - Vendor MTK SPI CS timing (cs_setuptime=25 -> 230 ns, hold/idle 73 ns),
 *     capped at 8 MHz (15 MHz failed chip-id readback on Linux 7.3.4),
 *   - Vendor 4.19 post-boot flow: chip_ver_trim -> bootloader_reset
 *     (spi_rd_fast=0x40) -> Write_Partition -> BLD HW CRC -> fw_crc_enable
 *     -> boot_ready -> fw_info -> read_pid -> post-boot host commands
 *     (0x7c 0x28, 0x51, 0x78) -> point_data_checksum IRQ handler,
 *   - Oppo/Realme "FwUp" 0x50-byte firmware container auto-unwrapping,
 *   - Deferred firmware retry when /odm is not yet mounted during early probe.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include "novatek-nvt-ts-spi.h"

#define OPPO_FWUP_HEADER_LEN	0x50
#define NVT_SPI_TRANSFER_LEN	512
#define NVT_SPI_DUMMY_BYTES	1
#define NVT_SPI_MAX_FREQ_HZ	8000000
#define NVT_SPI_WRITE_MASK(a)	((a) | 0x80)
#define NVT_SPI_READ_MASK(a)	((a) & 0x7f)

#define NVT_POINT_DATA_LEN	78
#define NVT_POINT_CHECKSUM_LEN	65
#define NVT_ID_BYTE_MAX		6

#define NVT_FW_RETRY_MS		1000
#define NVT_FW_MAX_RETRIES	60
#define NVT_INIT_DELAY_MS	2500

#define NVT_SWRST_N8_ADDR	0x03f0fe
#define NVT_SPI_RD_FAST_ADDR	0x03f310

#define NVT_EVENT_BUF_ADDR	0x22d00
#define NVT_BOOT_RDY_ADDR	0x3f10d
#define NVT_ILM_LENGTH_ADDR	0x3f118
#define NVT_DLM_LENGTH_ADDR	0x3f130
#define NVT_ILM_DES_ADDR	0x3f128
#define NVT_DLM_DES_ADDR	0x3f12c
#define NVT_G_ILM_CRC_ADDR	0x3f100
#define NVT_G_DLM_CRC_ADDR	0x3f104
#define NVT_R_ILM_CRC_ADDR	0x3f120
#define NVT_R_DLM_CRC_ADDR	0x3f124
#define NVT_BLD_CRC_EN_ADDR	0x3f30e
#define NVT_BLD_CRC_FLAG_ADDR	0x3f133

#define NVT_EVENT_HOST_CMD	0x50
#define NVT_EVENT_RESET_STATE	0x60
#define NVT_EVENT_FWINFO	0x78
#define NVT_EVENT_PROJECTID	0x9a

#define NVT_RESET_STATE_INIT	0xa0
#define NVT_RESET_STATE_MAX	0xaf

struct nvt_bin_map {
	u32 bin_addr;
	u32 sram_addr;
	u32 size;
	u32 crc;
};

struct nvt_ts_spi_data {
	struct device *dev;
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data regulators[2];
	struct touchscreen_properties prop;
	struct delayed_work init_work;
	struct delayed_work resume_work;
	const char *fw_name;
	u8 *fwbuf;
	u8 *fw_cache;
	size_t fw_cache_size;
	int irq;
	int max_touches;
	int retries;
	u8 fw_ver;
	u8 fw_sub_ver;
	u16 nvt_pid;
	bool registered;
	bool irq_disabled;
};

/* Match vendor 4.19 spi_read_write() + CTP_SPI_READ(). */
static int nvt_spi_read(struct spi_device *spi, u8 *buf, size_t len)
{
	size_t total = len + NVT_SPI_DUMMY_BYTES;
	struct spi_transfer t = { .len = total };
	struct spi_message m;
	u8 *tx_buf, *rx_buf;
	int ret, retries;

	buf[0] = NVT_SPI_READ_MASK(buf[0]);

	tx_buf = kmalloc(total, GFP_KERNEL | GFP_DMA);
	rx_buf = kmalloc(total, GFP_KERNEL | GFP_DMA);
	if (!tx_buf || !rx_buf) {
		kfree(tx_buf);
		kfree(rx_buf);
		return -ENOMEM;
	}

	memset(tx_buf, 0x00, total);
	memcpy(tx_buf, buf, len);
	memset(rx_buf, 0xff, total);
	t.tx_buf = tx_buf;
	t.rx_buf = rx_buf;

	for (retries = 0; retries < 5; retries++) {
		spi_message_init(&m);
		spi_message_add_tail(&t, &m);
		ret = spi_sync(spi, &m);
		if (ret == 0)
			break;
	}

	if (ret == 0 && len > 1)
		memcpy(buf + 1, rx_buf + 2, len - 1);

	kfree(tx_buf);
	kfree(rx_buf);
	return ret;
}

/* Match vendor 4.19 spi_read_write() + CTP_SPI_WRITE(). */
static int nvt_spi_write(struct spi_device *spi, u8 *buf, size_t len)
{
	struct spi_transfer t = { .len = len };
	struct spi_message m;
	u8 *tx_buf;
	int ret, retries;

	buf[0] = NVT_SPI_WRITE_MASK(buf[0]);

	tx_buf = kmalloc(len, GFP_KERNEL | GFP_DMA);
	if (!tx_buf)
		return -ENOMEM;
	memcpy(tx_buf, buf, len);
	t.tx_buf = tx_buf;

	for (retries = 0; retries < 5; retries++) {
		spi_message_init(&m);
		spi_message_add_tail(&t, &m);
		ret = spi_sync(spi, &m);
		if (ret == 0)
			break;
	}

	kfree(tx_buf);
	return ret;
}

static int nvt_set_page(struct spi_device *spi, u32 addr)
{
	u8 buf[3] = { 0xff, (addr >> 15) & 0xff, (addr >> 7) & 0xff };

	return nvt_spi_write(spi, buf, sizeof(buf));
}

static int nvt_write_addr(struct spi_device *spi, u32 addr, u8 data)
{
	u8 buf[2];
	int ret;

	ret = nvt_set_page(spi, addr);
	if (ret)
		return ret;

	buf[0] = addr & 0x7f;
	buf[1] = data;
	return nvt_spi_write(spi, buf, sizeof(buf));
}

static void nvt_bootloader_reset(struct spi_device *spi)
{
	nvt_write_addr(spi, NVT_SWRST_N8_ADDR, 0x69);
	mdelay(5);
	nvt_write_addr(spi, NVT_SPI_RD_FAST_ADDR, 0x40);
}

static int nvt_check_chip_ver_trim(struct nvt_ts_spi_data *data)
{
	static const u8 nt36672c_id[NVT_ID_BYTE_MAX] = { 0x0c, 0xff, 0xff, 0x72, 0x66, 0x03 };
	static const u8 nt36672c_mask[NVT_ID_BYTE_MAX] = { 1, 0, 0, 1, 1, 1 };
	u8 buf[8];
	int retry, i;

	for (retry = 0; retry < 5; retry++) {
		nvt_bootloader_reset(data->spi);
		nvt_set_page(data->spi, 0x1f600);

		memset(buf, 0, sizeof(buf));
		buf[0] = 0x4e;
		if (nvt_spi_read(data->spi, buf, 7))
			continue;

		for (i = 0; i < NVT_ID_BYTE_MAX; i++) {
			if (nt36672c_mask[i] && buf[i + 1] != nt36672c_id[i])
				break;
		}
		if (i == NVT_ID_BYTE_MAX) {
			dev_info(data->dev, "chip id: %*ph\n", 6, buf + 1);
			return 0;
		}
		msleep(10);
	}

	dev_err(data->dev, "chip id mismatch: %*ph\n", 6, buf + 1);
	return -ENODEV;
}

static int nvt_write_partition(struct nvt_ts_spi_data *data,
			       const u8 *fw_data, size_t fw_size)
{
	struct nvt_bin_map *maps;
	u32 tmp_end, pos, info_sec, ovly_info, ovly_sec, partition, i;
	int ret = 0;

	if (fw_size < 0x30)
		return -EINVAL;

	tmp_end = get_unaligned_le32(fw_data);
	if (tmp_end < 0x30 || tmp_end > fw_size)
		return -EINVAL;

	info_sec = 0;
	for (pos = 0x30; pos < tmp_end; pos += 0x10)
		info_sec++;

	ovly_info = (fw_data[0x28] & 0x10) >> 4;
	ovly_sec = ovly_info ? (fw_data[0x28] & 0x0f) : 0;
	partition = 2 + ovly_sec + info_sec;

	maps = kcalloc(partition, sizeof(*maps), GFP_KERNEL);
	if (!maps)
		return -ENOMEM;

	for (i = 0; i < 2; i++) {
		maps[i].bin_addr = get_unaligned_le32(fw_data + i * 12);
		maps[i].sram_addr = get_unaligned_le32(fw_data + 4 + i * 12);
		maps[i].size = get_unaligned_le32(fw_data + 8 + i * 12);
		maps[i].crc = get_unaligned_le32(fw_data + 0x18 + i * 4);
	}
	for (i = 0; i < info_sec; i++) {
		pos = 0x30 + 0x10 * i;
		maps[2 + i].sram_addr = get_unaligned_le32(fw_data + pos);
		maps[2 + i].size = get_unaligned_le32(fw_data + pos + 4);
		maps[2 + i].bin_addr = get_unaligned_le32(fw_data + pos + 8);
		maps[2 + i].crc = get_unaligned_le32(fw_data + pos + 12);
	}
	for (i = 0; i < ovly_sec; i++) {
		pos = maps[1].bin_addr + 0x10 * i;
		if (pos + 16 > fw_size) {
			ret = -EINVAL;
			goto out;
		}
		maps[2 + info_sec + i].sram_addr = get_unaligned_le32(fw_data + pos);
		maps[2 + info_sec + i].size = get_unaligned_le32(fw_data + pos + 4);
		maps[2 + info_sec + i].bin_addr = get_unaligned_le32(fw_data + pos + 8);
		maps[2 + info_sec + i].crc = get_unaligned_le32(fw_data + pos + 12);
	}

	/* Upload every partition in 512-byte chunks (vendor 4.19 Write_Partition). */
	memset(data->fwbuf, 0, NVT_SPI_TRANSFER_LEN + 1);
	for (i = 0; i < partition; i++) {
		u32 sram = maps[i].sram_addr;
		u32 bin = maps[i].bin_addr;
		u32 size = maps[i].size;

		if (size == 0)
			continue;

		size = size + 1;
		if ((size_t)bin + size > fw_size) {
			ret = -EINVAL;
			goto out;
		}

		while (size > 0) {
			u16 len = min_t(u32, NVT_SPI_TRANSFER_LEN, size);

			ret = nvt_set_page(data->spi, sram);
			if (ret)
				goto out;

			data->fwbuf[0] = sram & 0x7f;
			memcpy(data->fwbuf + 1, fw_data + bin, len);
			ret = nvt_spi_write(data->spi, data->fwbuf, len + 1);
			if (ret)
				goto out;

			sram += len;
			bin += len;
			size -= len;
		}
	}

	/* Program ILM and DLM hardware CRC banks (vendor support_hw_crc == 2). */
	for (i = 0; i < 2; i++) {
		u32 des_addr = i ? NVT_DLM_DES_ADDR : NVT_ILM_DES_ADDR;
		u32 len_addr = i ? NVT_DLM_LENGTH_ADDR : NVT_ILM_LENGTH_ADDR;
		u32 crc_addr = i ? NVT_G_DLM_CRC_ADDR : NVT_G_ILM_CRC_ADDR;
		u32 sram = maps[i].sram_addr;
		u32 sz = maps[i].size;
		u32 crc = maps[i].crc;
		u8 buf[5];

		nvt_set_page(data->spi, des_addr);

		buf[0] = des_addr & 0x7f;
		buf[1] = sram & 0xff;
		buf[2] = (sram >> 8) & 0xff;
		buf[3] = (sram >> 16) & 0xff;
		nvt_spi_write(data->spi, buf, 4);

		buf[0] = len_addr & 0x7f;
		buf[1] = sz & 0xff;
		buf[2] = (sz >> 8) & 0xff;
		buf[3] = (sz >> 16) & 0x01;
		nvt_spi_write(data->spi, buf, 4);

		buf[0] = crc_addr & 0x7f;
		buf[1] = crc & 0xff;
		buf[2] = (crc >> 8) & 0xff;
		buf[3] = (crc >> 16) & 0xff;
		buf[4] = (crc >> 24) & 0xff;
		nvt_spi_write(data->spi, buf, 5);
	}

out:
	kfree(maps);
	return ret;
}

static void nvt_bld_crc_enable(struct spi_device *spi)
{
	u8 buf[2];

	nvt_set_page(spi, NVT_BLD_CRC_EN_ADDR);
	buf[0] = NVT_BLD_CRC_EN_ADDR & 0x7f;
	buf[1] = 0xff;
	nvt_spi_read(spi, buf, 2);

	buf[0] = NVT_BLD_CRC_EN_ADDR & 0x7f;
	buf[1] |= BIT(7);
	nvt_spi_write(spi, buf, 2);
}

static void nvt_fw_crc_enable(struct spi_device *spi)
{
	u8 buf[2];

	nvt_set_page(spi, NVT_EVENT_BUF_ADDR);

	buf[0] = NVT_EVENT_RESET_STATE & 0x7f;
	buf[1] = 0x00;
	nvt_spi_write(spi, buf, 2);

	buf[0] = NVT_EVENT_HOST_CMD & 0x7f;
	buf[1] = 0xae;
	nvt_spi_write(spi, buf, 2);
}

static void nvt_boot_ready(struct spi_device *spi)
{
	nvt_write_addr(spi, NVT_BOOT_RDY_ADDR, 0x01);
	mdelay(5);
	nvt_set_page(spi, NVT_EVENT_BUF_ADDR);
}

static int nvt_check_fw_reset_state(struct spi_device *spi, u8 state,
				    u8 *out_status)
{
	u8 buf[8];
	int retry;

	for (retry = 0; retry <= 10; retry++) {
		msleep(10);
		memset(buf, 0, sizeof(buf));
		buf[0] = NVT_EVENT_RESET_STATE;
		if (!nvt_spi_read(spi, buf, 6) &&
		    buf[1] >= state && buf[1] <= NVT_RESET_STATE_MAX) {
			if (out_status)
				*out_status = buf[1];
			return 0;
		}
	}

	if (out_status)
		*out_status = buf[1];
	return -ETIMEDOUT;
}

static void nvt_log_bld_hw_crc(struct nvt_ts_spi_data *data)
{
	u8 flag[2] = { NVT_BLD_CRC_FLAG_ADDR & 0x7f, 0 };
	u8 r_ilm[5] = { NVT_R_ILM_CRC_ADDR & 0x7f, 0 };
	u8 r_dlm[5] = { NVT_R_DLM_CRC_ADDR & 0x7f, 0 };
	u8 g_ilm[5] = { NVT_G_ILM_CRC_ADDR & 0x7f, 0 };
	u8 g_dlm[5] = { NVT_G_DLM_CRC_ADDR & 0x7f, 0 };

	nvt_set_page(data->spi, NVT_BLD_CRC_FLAG_ADDR);
	nvt_spi_read(data->spi, flag, 2);
	nvt_spi_read(data->spi, g_ilm, 5);
	nvt_spi_read(data->spi, r_ilm, 5);
	nvt_spi_read(data->spi, g_dlm, 5);
	nvt_spi_read(data->spi, r_dlm, 5);

	dev_info(data->dev,
		 "crc_flag=0x%02x (done=%d ilm=%d dlm=%d) g_ilm=%*ph r_ilm=%*ph g_dlm=%*ph r_dlm=%*ph\n",
		 flag[1], (flag[1] >> 2) & 1, flag[1] & 1, (flag[1] >> 1) & 1,
		 4, g_ilm + 1, 4, r_ilm + 1, 4, g_dlm + 1, 4, r_dlm + 1);
}

static void nvt_read_pid(struct nvt_ts_spi_data *data)
{
	u8 buf[4] = { 0 };

	nvt_set_page(data->spi, NVT_EVENT_BUF_ADDR | NVT_EVENT_PROJECTID);
	buf[0] = NVT_EVENT_PROJECTID;
	nvt_spi_read(data->spi, buf, 3);
	data->nvt_pid = (buf[2] << 8) | buf[1];
	nvt_set_page(data->spi, NVT_EVENT_BUF_ADDR);
}

static int nvt_get_fw_info(struct nvt_ts_spi_data *data)
{
	u8 buf[64];
	int retry;

	for (retry = 0; retry < 4; retry++) {
		nvt_set_page(data->spi, NVT_EVENT_BUF_ADDR | NVT_EVENT_FWINFO);
		memset(buf, 0, sizeof(buf));
		buf[0] = NVT_EVENT_FWINFO;
		nvt_spi_read(data->spi, buf, 17);

		data->fw_ver = buf[1];
		data->fw_sub_ver = buf[14];
		if ((buf[1] + buf[2]) == 0xff) {
			data->max_touches = buf[10];
			if (!data->max_touches || data->max_touches > NVT_TS_MAX_TOUCHES)
				data->max_touches = NVT_TS_MAX_TOUCHES;
			nvt_read_pid(data);
			dev_info(data->dev,
				 "fw_ver=0x%02x fw_type=0x%02x pid=0x%04x\n",
				 data->fw_ver, data->fw_sub_ver, data->nvt_pid);
			return 0;
		}
	}

	dev_err(data->dev, "invalid FW info: %*ph\n", 16, buf + 1);
	return -EIO;
}

static int nvt_send_host_cmd(struct spi_device *spi, u8 cmd, u8 subcmd,
			     bool has_sub)
{
	u8 buf[3];
	int i;

	nvt_set_page(spi, NVT_EVENT_BUF_ADDR);
	buf[0] = NVT_EVENT_HOST_CMD;
	buf[1] = cmd;
	buf[2] = subcmd;
	nvt_spi_write(spi, buf, has_sub ? 3 : 2);

	for (i = 0; i < 20; i++) {
		mdelay(10);
		buf[0] = NVT_EVENT_HOST_CMD;
		buf[1] = 0xff;
		if (!nvt_spi_read(spi, buf, 2) && buf[1] == 0x00)
			return 0;
	}

	return -ETIMEDOUT;
}

static int nvt_ts_point_data_checksum(const u8 *buf, u8 length)
{
	u8 checksum = 0;
	u8 i;

	for (i = 0; i < length - 1; i++)
		checksum += buf[i + 1];
	checksum = ~checksum + 1;

	return (checksum == buf[length]) ? 0 : -EIO;
}

static int nvt_upload_firmware(struct nvt_ts_spi_data *data,
			       const u8 *fw_data, size_t fw_size, bool quiet)
{
	u8 point_data[NVT_POINT_DATA_LEN + 2] = { 0 };
	u8 status = 0;
	int ret;

	/* Unwrap Oppo/Realme "FwUp" container (0x50 header + payload_len @ +12). */
	if (fw_size >= OPPO_FWUP_HEADER_LEN && !memcmp(fw_data, "FwUp", 4)) {
		u32 payload_len = get_unaligned_le32(fw_data + 12);

		if (payload_len < 0x30 ||
		    OPPO_FWUP_HEADER_LEN + (size_t)payload_len > fw_size)
			return -EINVAL;
		fw_data += OPPO_FWUP_HEADER_LEN;
		fw_size = payload_len;
	}

	nvt_bootloader_reset(data->spi);

	ret = nvt_write_partition(data, fw_data, fw_size);
	if (ret) {
		dev_err(data->dev, "Write_Partition failed: %d\n", ret);
		return ret;
	}

	nvt_bld_crc_enable(data->spi);
	nvt_fw_crc_enable(data->spi);
	nvt_boot_ready(data->spi);

	ret = nvt_check_fw_reset_state(data->spi, NVT_RESET_STATE_INIT, &status);
	if (!quiet || ret)
		dev_info(data->dev, "fw boot status=0x%02x ret=%d\n", status, ret);
	if (ret) {
		nvt_log_bld_hw_crc(data);
		return ret;
	}

	/* Match 4.19 nvt_fw_update_sub() post-boot reads. */
	nvt_spi_read(data->spi, point_data, NVT_POINT_DATA_LEN + 1);
	ret = nvt_get_fw_info(data);
	if (ret)
		return ret;
	memset(point_data, 0, sizeof(point_data));
	nvt_spi_read(data->spi, point_data, NVT_POINT_DATA_LEN + 1);

	/*
	 * Match vendor 4.19 post-fw_check host commands (edge_limit,
	 * charge_mode, and touch report activation sequence).
	 */
	if (nvt_send_host_cmd(data->spi, 0x7c, 0x28, true))
		dev_warn(data->dev, "host cmd 0x7c 0x28 timed out\n");
	if (nvt_send_host_cmd(data->spi, 0x51, 0x00, false))
		dev_warn(data->dev, "host cmd 0x51 timed out\n");
	if (nvt_send_host_cmd(data->spi, 0x78, 0x00, false))
		dev_warn(data->dev, "host cmd 0x78 timed out\n");

	nvt_set_page(data->spi, NVT_EVENT_BUF_ADDR);
	return 0;
}

static irqreturn_t nvt_ts_spi_irq(int irq, void *dev_id)
{
	struct nvt_ts_spi_data *data = dev_id;
	u8 point_data[NVT_POINT_DATA_LEN + 2] = { 0 };
	int i, slot, x, y;
	bool active;
	u8 *touch;

	if (nvt_spi_read(data->spi, point_data, NVT_POINT_DATA_LEN + 1))
		return IRQ_HANDLED;

	if (nvt_ts_point_data_checksum(point_data, NVT_POINT_CHECKSUM_LEN))
		return IRQ_HANDLED;

	for (i = 0; i < data->max_touches; i++) {
		touch = &point_data[1 + i * NVT_TS_TOUCH_SIZE];
		if (touch[0] == NVT_TS_TOUCH_INVALID)
			continue;

		slot = touch[0] >> NVT_TS_TOUCH_SLOT_SHIFT;
		if (slot < 1 || slot > data->max_touches)
			continue;

		switch (touch[0] & NVT_TS_TOUCH_TYPE_MASK) {
		case NVT_TS_TOUCH_NEW:
		case NVT_TS_TOUCH_UPDATE:
			active = true;
			break;
		case NVT_TS_TOUCH_RELEASE:
			active = false;
			break;
		default:
			continue;
		}

		slot--;
		x = (touch[1] << 4) | (touch[3] >> 4);
		y = (touch[2] << 4) | (touch[3] & 0x0f);

		input_mt_slot(data->input, slot);
		input_mt_report_slot_state(data->input, MT_TOOL_FINGER, active);
		touchscreen_report_pos(data->input, &data->prop, x, y, true);
	}

	input_mt_sync_frame(data->input);
	input_sync(data->input);
	return IRQ_HANDLED;
}

static void nvt_ts_spi_init_work(struct work_struct *work)
{
	struct nvt_ts_spi_data *data =
		container_of(work, struct nvt_ts_spi_data, init_work.work);
	const struct firmware *fw = NULL;
	struct device *dev = data->dev;
	struct input_dev *input;
	u32 width, height;
	int ret;

	ret = request_firmware(&fw, data->fw_name, dev);
	if (ret) {
		if (ret == -ENOENT && ++data->retries < NVT_FW_MAX_RETRIES) {
			if (data->retries == 1 || data->retries == 10)
				dev_info(dev, "waiting for firmware %s (try %d)\n",
					 data->fw_name, data->retries);
			schedule_delayed_work(&data->init_work,
					      msecs_to_jiffies(NVT_FW_RETRY_MS));
			return;
		}
		dev_err(dev, "unable to load firmware %s: %d\n",
			data->fw_name, ret);
		return;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(data->regulators),
				    data->regulators);
	if (ret) {
		release_firmware(fw);
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return;
	}

	ret = nvt_check_chip_ver_trim(data);
	if (ret)
		dev_warn(dev, "chip id mismatch (%d), attempting firmware upload\n",
			 ret);

	ret = nvt_upload_firmware(data, fw->data, fw->size, false);
	if (!ret) {
		data->fw_cache = devm_kmemdup(dev, fw->data, fw->size, GFP_KERNEL);
		if (data->fw_cache)
			data->fw_cache_size = fw->size;
		else
			dev_warn(dev, "failed to cache fw for resume (%zu bytes)\n",
				 fw->size);
	}
	release_firmware(fw);
	if (ret) {
		dev_err(dev, "firmware upload failed: %d\n", ret);
		return;
	}

	if (device_property_read_u32(dev, "touchscreen-size-x", &width))
		width = 1080;
	if (device_property_read_u32(dev, "touchscreen-size-y", &height))
		height = 2400;

	input = devm_input_allocate_device(dev);
	if (!input)
		return;

	input->name = "novatek-nt36672c-ts";
	input->id.bustype = BUS_SPI;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, width - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, height - 1, 0, 0);
	touchscreen_parse_properties(input, true, &data->prop);

	ret = input_mt_init_slots(input, data->max_touches,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return;

	data->input = input;
	input_set_drvdata(input, data);

	ret = devm_request_threaded_irq(dev, data->irq, NULL, nvt_ts_spi_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN |
					IRQF_TRIGGER_FALLING,
					dev_name(dev), data);
	if (ret) {
		dev_err(dev, "failed to request irq: %d\n", ret);
		return;
	}

	ret = input_register_device(input);
	if (ret) {
		dev_err(dev, "failed to register input device: %d\n", ret);
		return;
	}

	/* Park xdata page at event_buffer before enabling IRQs (4.19 parity). */
	nvt_set_page(data->spi, NVT_EVENT_BUF_ADDR);

	enable_irq(data->irq);
	data->registered = true;
	dev_info(dev, "NT36672C SPI touch ready (%dx%d, %d slots, fw=0x%02x pid=0x%04x)\n",
		 width, height, data->max_touches, data->fw_ver, data->nvt_pid);
}

static void nvt_ts_spi_resume_work(struct work_struct *work);

static int nvt_ts_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct nvt_ts_spi_data *data;
	int ret;

	if (!spi->irq)
		return dev_err_probe(dev, -EINVAL, "missing irq\n");

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->fwbuf = devm_kzalloc(dev, NVT_SPI_TRANSFER_LEN + 1 + NVT_SPI_DUMMY_BYTES,
				   GFP_KERNEL | GFP_DMA);
	if (!data->fwbuf)
		return -ENOMEM;

	ret = device_property_read_string(dev, "firmware-name", &data->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "missing firmware-name\n");

	/*
	 * Match vendor 4.19 mtk_chip_config (cs_setuptime=25 @ 109.2 MHz,
	 * cfg0=0x00180007, cfg1 low=0x07, SPI_MODE_0, MSB first). Cap SPI3
	 * at 8 MHz because 15 MHz readback is unreliable on Linux 7.3.4.
	 */
	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;
	if (!spi->max_speed_hz || spi->max_speed_hz > NVT_SPI_MAX_FREQ_HZ)
		spi->max_speed_hz = NVT_SPI_MAX_FREQ_HZ;
	spi->cs_setup.value = 230;
	spi->cs_setup.unit = SPI_DELAY_UNIT_NSECS;
	spi->cs_hold.value = 73;
	spi->cs_hold.unit = SPI_DELAY_UNIT_NSECS;
	spi->cs_inactive.value = 73;
	spi->cs_inactive.unit = SPI_DELAY_UNIT_NSECS;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup failed\n");

	data->dev = dev;
	data->spi = spi;
	data->irq = spi->irq;

	data->regulators[0].supply = "vcc";
	data->regulators[1].supply = "iovcc";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(data->regulators),
				      data->regulators);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get regulators\n");

	data->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(data->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(data->reset_gpio),
				     "failed to request reset GPIO\n");

	INIT_DELAYED_WORK(&data->init_work, nvt_ts_spi_init_work);
	INIT_DELAYED_WORK(&data->resume_work, nvt_ts_spi_resume_work);
	dev_set_drvdata(dev, data);

	dev_info(dev, "NT36672C SPI touch probed (irq=%d, fw=%s, hz=%u)\n",
		 data->irq, data->fw_name, spi->max_speed_hz);
	schedule_delayed_work(&data->init_work,
			      msecs_to_jiffies(NVT_INIT_DELAY_MS));
	return 0;
}

static void nvt_ts_spi_resume_work(struct work_struct *work)
{
	struct nvt_ts_spi_data *data =
		container_of(work, struct nvt_ts_spi_data, resume_work.work);
	int i, ret;

	if (!data->registered)
		return;

	for (i = 0; i < data->max_touches; i++) {
		input_mt_slot(data->input, i);
		input_mt_report_slot_state(data->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(data->input);
	input_sync(data->input);

	if (data->fw_cache && data->fw_cache_size) {
		ret = nvt_upload_firmware(data, data->fw_cache,
					  data->fw_cache_size, true);
		if (ret)
			dev_err(data->dev, "resume fw upload failed: %d\n", ret);
	} else {
		nvt_set_page(data->spi, NVT_EVENT_BUF_ADDR);
	}

	if (data->irq_disabled) {
		data->irq_disabled = false;
		enable_irq(data->irq);
	}
}

static void nvt_ts_spi_remove(struct spi_device *spi)
{
	struct nvt_ts_spi_data *data = dev_get_drvdata(&spi->dev);

	cancel_delayed_work_sync(&data->init_work);
	cancel_delayed_work_sync(&data->resume_work);
	if (data->registered && !data->irq_disabled) {
		disable_irq(data->irq);
		data->irq_disabled = true;
	}
}

static int nvt_ts_spi_suspend(struct device *dev)
{
	struct nvt_ts_spi_data *data = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&data->resume_work);
	if (data->registered && !data->irq_disabled) {
		disable_irq(data->irq);
		synchronize_irq(data->irq);
		data->irq_disabled = true;
	}
	return 0;
}

static int nvt_ts_spi_resume(struct device *dev)
{
	struct nvt_ts_spi_data *data = dev_get_drvdata(dev);

	if (data->registered)
		schedule_delayed_work(&data->resume_work, msecs_to_jiffies(150));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nvt_ts_spi_pm_ops, nvt_ts_spi_suspend,
				nvt_ts_spi_resume);

static const struct of_device_id nvt_ts_spi_of_match[] = {
	{ .compatible = "novatek,nt36672c-ts" },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_ts_spi_of_match);

static const struct spi_device_id nvt_ts_spi_id[] = {
	{ "nt36672c-ts", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, nvt_ts_spi_id);

static struct spi_driver nvt_ts_spi_driver = {
	.driver = {
		.name = "novatek-nvt-ts-spi",
		.of_match_table = nvt_ts_spi_of_match,
		.pm = pm_sleep_ptr(&nvt_ts_spi_pm_ops),
	},
	.probe = nvt_ts_spi_probe,
	.remove = nvt_ts_spi_remove,
	.id_table = nvt_ts_spi_id,
};
module_spi_driver(nvt_ts_spi_driver);

MODULE_DESCRIPTION("Novatek NT36672C SPI no-flash touchscreen driver");
MODULE_LICENSE("GPL");
