// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Novatek NT36672C/A SPI no-flash touchscreen driver.
 *
 * Adapted from Dinolek / mappazinho's novatek-nvt-ts-spi driver and Hans de
 * Goede's novatek-nvt-ts core, with:
 *   - NT36672C memory map (event_buffer = 0x22d00 from vendor RM6785 4.19),
 *   - Oppo/Realme "FwUp" 0x50-byte firmware container auto-unwrapping,
 *   - IRQ enabled only after firmware upload/boot (eyesblue 0222 fix),
 *   - Deferred firmware retry when /odm is not yet mounted during early probe.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include "novatek-nvt-ts-spi.h"

#define INFO_PARTITIONS_OFFSET	0x30
#define OPPO_FWUP_HEADER_LEN	0x50
#define NVT_TS_SPI_TRANSFER_LEN	(63 * SZ_1K)
#define NVT_TS_SPI_FORCE_PAGE	BIT(24)
#define NVT_TS_FW_RETRY_MS	1000
#define NVT_TS_FW_MAX_RETRIES	60

struct bootloader_header {
	__le32 bin_addr;
	__le32 sram_addr;
	__le32 size;
};

struct partition_header {
	__le32 sram_addr;
	__le32 size;
	__le32 bin_addr;
	__le32 crc;
};

struct firmware_header {
	struct {
		struct bootloader_header ilm;
		struct bootloader_header dlm;
	} partition;
	struct {
		__le32 ilm;
		__le32 dlm;
	} crc;
	u8 reserved[8];
	struct {
		u8 count : 4;
		bool enabled : 1;
	} overlay;
};

struct nvt_ts_spi_data {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data regulators[2];
	struct touchscreen_properties prop;
	const struct nvt_ts_spi_chip_data *chip;
	const struct nvt_ts_spi_memory_map *mem_map;
	struct delayed_work init_work;
	const char *fw_name;
	int irq;
	int max_touches;
	int retries;
	bool registered;
	u8 buf[NVT_TS_TOUCH_SIZE * NVT_TS_MAX_TOUCHES];
};

static const int nvt_ts_spi_irq_type[4] = {
	IRQF_TRIGGER_RISING,
	IRQF_TRIGGER_FALLING,
	IRQF_TRIGGER_LOW,
	IRQF_TRIGGER_HIGH,
};

static int nvt_ts_spi_bootloader_reset(struct regmap *regmap,
				       const struct nvt_ts_spi_memory_map *mm)
{
	int ret;

	ret = regmap_write(regmap, mm->software_reset_n8, 0x69);
	if (ret)
		return ret;

	msleep(20);

	return regmap_write(regmap, mm->spi_rd_fast, 0x00);
}

static int nvt_ts_spi_upload_partition(struct device *dev,
				       struct regmap *regmap,
				       const u8 *fw_data, size_t fw_size,
				       u32 sram_addr, u32 raw_size,
				       u32 bin_addr)
{
	size_t size = (size_t)raw_size + 1;
	size_t off = 0;

	if ((size_t)bin_addr + size > fw_size) {
		dev_err(dev, "partition exceeds firmware size (%zu > %zu)\n",
			(size_t)bin_addr + size, fw_size);
		return -EINVAL;
	}

	if (size == 1)
		return 0;

	while (off < size) {
		size_t chunk = min(NVT_TS_SPI_TRANSFER_LEN, size - off);
		int ret;

		ret = regmap_raw_write(regmap,
				       (sram_addr + off) | NVT_TS_SPI_FORCE_PAGE,
				       fw_data + bin_addr + off, chunk);
		if (ret) {
			dev_err(dev, "write partition @0x%08x failed: %d\n",
				sram_addr + (u32)off, ret);
			return ret;
		}
		off += chunk;
	}

	return 0;
}

static int nvt_ts_spi_upload_part_hdr(struct device *dev, struct regmap *regmap,
				      const u8 *fw_data, size_t fw_size,
				      const struct partition_header *ph)
{
	return nvt_ts_spi_upload_partition(dev, regmap, fw_data, fw_size,
					   le32_to_cpu(ph->sram_addr),
					   le32_to_cpu(ph->size),
					   le32_to_cpu(ph->bin_addr));
}

static int nvt_ts_spi_write_crc(struct regmap *regmap, u32 dest_addr, u32 dest,
				u32 length_addr, u32 length, u32 crc_addr,
				u32 crc)
{
	__le32 v_dest = cpu_to_le32(dest);
	__le32 v_len = cpu_to_le32(length);
	__le32 v_crc = cpu_to_le32(crc);
	int ret;

	ret = regmap_raw_write(regmap, dest_addr, &v_dest, 3);
	if (ret)
		return ret;
	ret = regmap_raw_write(regmap, length_addr, &v_len, 3);
	if (ret)
		return ret;
	return regmap_raw_write(regmap, crc_addr, &v_crc, 4);
}

static int nvt_ts_spi_enable_crc(struct regmap *regmap,
				 const struct nvt_ts_spi_memory_map *mm)
{
	int ret;

	ret = regmap_set_bits(regmap, mm->bootloader_crc_enable, BIT(7));
	if (ret)
		return ret;
	ret = regmap_write(regmap, mm->event_buffer | NVT_TS_RESET_STATUS_START,
			   0x00);
	if (ret)
		return ret;
	return regmap_write(regmap, mm->event_buffer | NVT_TS_HOST_COMMAND_START,
			    0xae);
}

static int nvt_ts_spi_upload_firmware(struct nvt_ts_spi_data *data,
				      const struct firmware *fw)
{
	const struct nvt_ts_spi_memory_map *mm = data->mem_map;
	const struct firmware_header *hdr;
	const struct partition_header *ph;
	struct device *dev = data->dev;
	const u8 *fw_data = fw->data;
	size_t fw_size = fw->size;
	u32 ilm_bin, ilm_sram, ilm_size, dlm_bin, dlm_sram, dlm_size;
	size_t info_count, i;
	unsigned int status = 0;
	int ret;

	/* Unwrap Oppo/Realme "FwUp" container (0x50 header + payload_len @ +12). */
	if (fw_size >= OPPO_FWUP_HEADER_LEN && !memcmp(fw_data, "FwUp", 4)) {
		u32 payload_len = get_unaligned_le32(fw_data + 12);

		if (payload_len < sizeof(*hdr) ||
		    OPPO_FWUP_HEADER_LEN + (size_t)payload_len > fw_size) {
			dev_err(dev, "invalid FwUp container size %u (fw=%zu)\n",
				payload_len, fw_size);
			return -EINVAL;
		}
		fw_data += OPPO_FWUP_HEADER_LEN;
		fw_size = payload_len;
	}

	if (fw_size < sizeof(*hdr)) {
		dev_err(dev, "firmware too small (%zu bytes)\n", fw_size);
		return -EINVAL;
	}

	hdr = (const struct firmware_header *)fw_data;
	ilm_bin = le32_to_cpu(hdr->partition.ilm.bin_addr);
	ilm_sram = le32_to_cpu(hdr->partition.ilm.sram_addr);
	ilm_size = le32_to_cpu(hdr->partition.ilm.size);
	dlm_bin = le32_to_cpu(hdr->partition.dlm.bin_addr);
	dlm_sram = le32_to_cpu(hdr->partition.dlm.sram_addr);
	dlm_size = le32_to_cpu(hdr->partition.dlm.size);

	if (ilm_bin < INFO_PARTITIONS_OFFSET || ilm_bin > fw_size) {
		dev_err(dev, "invalid ILM offset 0x%x\n", ilm_bin);
		return -EINVAL;
	}

	ret = nvt_ts_spi_bootloader_reset(data->regmap, mm);
	if (ret)
		return ret;

	{
		u8 id[6] = {};

		if (!regmap_raw_read(data->regmap, 0x1f64e, id, sizeof(id)))
			dev_info(dev, "chip id: %*ph\n", (int)sizeof(id), id);
	}

	ret = nvt_ts_spi_upload_partition(dev, data->regmap, fw_data, fw_size,
					  ilm_sram, ilm_size, ilm_bin);
	if (ret)
		return ret;
	ret = nvt_ts_spi_upload_partition(dev, data->regmap, fw_data, fw_size,
					  dlm_sram, dlm_size, dlm_bin);
	if (ret)
		return ret;

	info_count = DIV_ROUND_UP(ilm_bin - INFO_PARTITIONS_OFFSET, sizeof(*ph));
	if (INFO_PARTITIONS_OFFSET + info_count * sizeof(*ph) > fw_size)
		return -EINVAL;
	ph = (const struct partition_header *)(fw_data + INFO_PARTITIONS_OFFSET);
	for (i = 0; i < info_count; i++) {
		ret = nvt_ts_spi_upload_part_hdr(dev, data->regmap, fw_data,
						 fw_size, &ph[i]);
		if (ret)
			return ret;
	}

	if (hdr->overlay.enabled) {
		if ((size_t)dlm_bin + hdr->overlay.count * sizeof(*ph) > fw_size)
			return -EINVAL;
		ph = (const struct partition_header *)(fw_data + dlm_bin);
		for (i = 0; i < hdr->overlay.count; i++) {
			ret = nvt_ts_spi_upload_part_hdr(dev, data->regmap,
							 fw_data, fw_size, &ph[i]);
			if (ret)
				return ret;
		}
	}

	ret = nvt_ts_spi_write_crc(data->regmap, mm->destination.ilm, ilm_sram,
				   mm->length.ilm, ilm_size,
				   mm->golden_checksum.ilm,
				   le32_to_cpu(hdr->crc.ilm));
	if (ret)
		return ret;
	ret = nvt_ts_spi_write_crc(data->regmap, mm->destination.dlm, dlm_sram,
				   mm->length.dlm, dlm_size,
				   mm->golden_checksum.dlm,
				   le32_to_cpu(hdr->crc.dlm));
	if (ret)
		return ret;

	ret = nvt_ts_spi_enable_crc(data->regmap, mm);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, mm->boot_ready, 0x01);
	if (ret)
		return ret;

	msleep(5);

	ret = regmap_read_poll_timeout(data->regmap,
				       mm->event_buffer | NVT_TS_RESET_STATUS_START,
				       status, status >= 0xa0 && status <= 0xaf,
				       10000, 1000000);
	if (ret)
		dev_err(dev, "firmware boot timeout, status=0x%02x\n", status);

	return ret;
}

static int nvt_ts_spi_raw_tx(struct spi_device *spi, const u8 *src, size_t len)
{
	u8 *tx_buf;
	struct spi_transfer xfer;
	struct spi_message msg;
	int ret;

	tx_buf = kmalloc(len, GFP_KERNEL | GFP_DMA);
	if (!tx_buf)
		return -ENOMEM;

	memcpy(tx_buf, src, len);
	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = tx_buf;
	xfer.len = len;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(spi, &msg);
	kfree(tx_buf);
	return ret;
}

static int nvt_ts_spi_set_page(struct spi_device *spi, u32 addr)
{
	u8 buf[3] = { 0xff, (addr >> 15) & 0xff, (addr >> 7) & 0xff };

	return nvt_ts_spi_raw_tx(spi, buf, sizeof(buf));
}

static int nvt_ts_spi_read(void *context, const void *reg_buf, size_t reg_size,
			   void *val_buf, size_t val_size)
{
	struct spi_device *spi = to_spi_device(context);
	u32 reg = *(const u32 *)reg_buf;
	size_t total = val_size + 2; /* cmd + 1 dummy byte + val_size */
	u8 *tx_buf, *rx_buf;
	struct spi_transfer xfer;
	struct spi_message msg;
	int ret;

	ret = nvt_ts_spi_set_page(spi, reg);
	if (ret)
		return ret;

	tx_buf = kmalloc(total, GFP_KERNEL | GFP_DMA);
	rx_buf = kmalloc(total, GFP_KERNEL | GFP_DMA);
	if (!tx_buf || !rx_buf) {
		kfree(tx_buf);
		kfree(rx_buf);
		return -ENOMEM;
	}

	memset(tx_buf, 0xff, total);
	tx_buf[0] = reg & GENMASK(6, 0);
	memset(rx_buf, 0xff, total);

	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = tx_buf;
	xfer.rx_buf = rx_buf;
	xfer.len = total;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(spi, &msg);
	if (!ret)
		memcpy(val_buf, rx_buf + 2, val_size);

	kfree(tx_buf);
	kfree(rx_buf);
	return ret;
}

static int nvt_ts_spi_write(void *context, const void *data, size_t count)
{
	struct spi_device *spi = to_spi_device(context);
	u32 reg = *(const u32 *)data;
	size_t val_len = count - sizeof(u32);
	size_t total = val_len + 1;
	u8 *tx_buf;
	int ret;

	ret = nvt_ts_spi_set_page(spi, reg);
	if (ret)
		return ret;

	tx_buf = kmalloc(total, GFP_KERNEL | GFP_DMA);
	if (!tx_buf)
		return -ENOMEM;

	tx_buf[0] = (reg & GENMASK(6, 0)) | BIT(7);
	memcpy(tx_buf + 1, data + sizeof(u32), val_len);

	ret = nvt_ts_spi_raw_tx(spi, tx_buf, total);
	kfree(tx_buf);
	return ret;
}

static const struct regmap_config nvt_ts_spi_regmap_conf = {
	.reg_bits = 32,
	.val_bits = 8,
	.read = nvt_ts_spi_read,
	.write = nvt_ts_spi_write,
};

static irqreturn_t nvt_ts_spi_irq(int irq, void *dev_id)
{
	struct nvt_ts_spi_data *data = dev_id;
	int i, ret, slot, x, y;
	bool active;
	u8 *touch;

	ret = regmap_raw_read(data->regmap,
			      data->mem_map->event_buffer | NVT_TS_TOUCH_START,
			      data->buf, data->max_touches * NVT_TS_TOUCH_SIZE);
	if (ret)
		return IRQ_HANDLED;

	for (i = 0; i < data->max_touches; i++) {
		touch = &data->buf[i * NVT_TS_TOUCH_SIZE];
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
	int ret, irq_type;
	u32 width, height;

	ret = request_firmware(&fw, data->fw_name, dev);
	if (ret) {
		if (ret == -ENOENT && ++data->retries < NVT_TS_FW_MAX_RETRIES) {
			if (data->retries == 1 || data->retries == 10)
				dev_info(dev, "waiting for firmware %s (try %d)\n",
					 data->fw_name, data->retries);
			schedule_delayed_work(&data->init_work,
					      msecs_to_jiffies(NVT_TS_FW_RETRY_MS));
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

	gpiod_set_value_cansleep(data->reset_gpio, 0);
	msleep(20);

	ret = nvt_ts_spi_upload_firmware(data, fw);
	release_firmware(fw);
	if (ret) {
		dev_err(dev, "firmware upload failed: %d\n", ret);
		return;
	}

	msleep(100);
	ret = regmap_raw_read(data->regmap,
			      data->mem_map->event_buffer | NVT_TS_PARAMETERS_START,
			      data->buf, NVT_TS_PARAMS_SIZE);
	if (ret) {
		dev_err(dev, "failed to read parameters: %d\n", ret);
		return;
	}

	if (data->chip->strict_id) {
		width = get_unaligned_be16(&data->buf[NVT_TS_PARAMS_WIDTH]);
		height = get_unaligned_be16(&data->buf[NVT_TS_PARAMS_HEIGHT]);
		data->max_touches = data->buf[NVT_TS_PARAMS_MAX_TOUCH];
		irq_type = data->buf[NVT_TS_PARAMS_IRQ_TYPE];
	} else {
		/*
		 * Oppo/Realme NT36672C firmware uses EVENT_MAP_FWINFO:
		 * buf[0]=fw_ver, buf[1]=~fw_ver (sum == 0xff), and panel
		 * dimensions come from DT rather than buf[4..7].
		 */
		if ((data->buf[0] + data->buf[1]) != 0xff) {
			dev_err(dev, "invalid FW info: %*ph\n",
				NVT_TS_PARAMS_SIZE, data->buf);
			return;
		}
		if (device_property_read_u32(dev, "touchscreen-size-x", &width))
			width = 1080;
		if (device_property_read_u32(dev, "touchscreen-size-y", &height))
			height = 2400;
		data->max_touches = data->buf[NVT_TS_PARAMS_MAX_TOUCH];
		if (!data->max_touches || data->max_touches > NVT_TS_MAX_TOUCHES)
			data->max_touches = NVT_TS_MAX_TOUCHES;
		irq_type = data->buf[NVT_TS_PARAMS_IRQ_TYPE];
		if (irq_type >= ARRAY_SIZE(nvt_ts_spi_irq_type))
			irq_type = 1; /* IRQF_TRIGGER_FALLING */
	}

	dev_info(dev, "fw_ver=0x%02x %dx%d touches=%d irq_type=%d\n",
		 data->buf[0], width, height, data->max_touches, irq_type);

	if (!width || !height || width > NVT_TS_MAX_SIZE ||
	    height > NVT_TS_MAX_SIZE || !data->max_touches ||
	    data->max_touches > NVT_TS_MAX_TOUCHES ||
	    irq_type >= ARRAY_SIZE(nvt_ts_spi_irq_type) ||
	    (data->chip->strict_id &&
	     (data->buf[NVT_TS_PARAMS_WAKE_TYPE] != data->chip->wake_type ||
	      data->buf[NVT_TS_PARAMS_CHIP_ID] != data->chip->chip_id))) {
		dev_err(dev, "unsupported parameters: %*ph\n",
			NVT_TS_PARAMS_SIZE, data->buf);
		return;
	}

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
					nvt_ts_spi_irq_type[irq_type],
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

	/* Enable IRQ only after firmware upload and boot complete. */
	enable_irq(data->irq);
	data->registered = true;
	dev_info(dev, "NT36672C SPI touch ready (%dx%d, %d slots)\n",
		 width, height, data->max_touches);
}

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

	data->chip = device_get_match_data(dev);
	if (!data->chip || !data->chip->memory_map)
		return -EINVAL;

	ret = device_property_read_string(dev, "firmware-name", &data->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "missing firmware-name\n");

	data->dev = dev;
	data->irq = spi->irq;
	data->mem_map = data->chip->memory_map;
	data->regmap = devm_regmap_init(dev, NULL, spi, &nvt_ts_spi_regmap_conf);
	if (IS_ERR(data->regmap))
		return PTR_ERR(data->regmap);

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
	dev_set_drvdata(dev, data);

	/* Defer firmware load so /odm can finish mounting on Android. */
	dev_info(dev, "NT36672C SPI touch probed (irq=%d, fw=%s)\n",
		 data->irq, data->fw_name);
	schedule_delayed_work(&data->init_work, msecs_to_jiffies(2000));
	return 0;
}

static void nvt_ts_spi_remove(struct spi_device *spi)
{
	struct nvt_ts_spi_data *data = dev_get_drvdata(&spi->dev);

	cancel_delayed_work_sync(&data->init_work);
	if (data->registered)
		disable_irq(data->irq);
}

static const struct nvt_ts_spi_memory_map nvt_nt36672c_memory_map = {
	.event_buffer = 0x22d00,
	.software_reset_n8 = 0x3f0fe,
	.spi_rd_fast = 0x3f310,
	.bootloader_crc_enable = 0x3f30e,
	.boot_ready = 0x3f10d,
	.length = {
		.ilm = 0x3f118,
		.dlm = 0x3f130,
	},
	.destination = {
		.ilm = 0x3f128,
		.dlm = 0x3f12c,
	},
	.golden_checksum = {
		.ilm = 0x3f100,
		.dlm = 0x3f104,
	},
};

static const struct nvt_ts_spi_chip_data nvt_nt36672c_ts_data = {
	.memory_map = &nvt_nt36672c_memory_map,
	.strict_id = false,
};

static const struct of_device_id nvt_ts_spi_of_match[] = {
	{ .compatible = "novatek,nt36672c-ts", .data = &nvt_nt36672c_ts_data },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_ts_spi_of_match);

static const struct spi_device_id nvt_ts_spi_id[] = {
	{ "nt36672c-ts", (kernel_ulong_t)&nvt_nt36672c_ts_data },
	{ }
};
MODULE_DEVICE_TABLE(spi, nvt_ts_spi_id);

static struct spi_driver nvt_ts_spi_driver = {
	.driver = {
		.name = "novatek-nvt-ts-spi",
		.of_match_table = nvt_ts_spi_of_match,
	},
	.probe = nvt_ts_spi_probe,
	.remove = nvt_ts_spi_remove,
	.id_table = nvt_ts_spi_id,
};
module_spi_driver(nvt_ts_spi_driver);

MODULE_DESCRIPTION("Novatek NT36672C SPI no-flash touchscreen driver");
MODULE_LICENSE("GPL");
