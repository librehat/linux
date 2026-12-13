// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for FocalTech FT8201AB SPI Zero-Flash TDDI touchscreens
 *
 * Based on the Samsung Galaxy Tab A8 (SM-X200/SM-X205) downstream
 * FocalTech SPI v2 driver.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define FT8201AB_MAX_POINTS		10
#define FT8201AB_ONE_TCH_LEN		6
#define FT8201AB_TOUCH_READ_LEN		(FT8201AB_MAX_POINTS * FT8201AB_ONE_TCH_LEN + 2)
#define FT8201AB_TOUCH_BUF_LEN		(FT8201AB_TOUCH_READ_LEN + 1)

#define FT8201AB_DEFAULT_MAX_X		1200
#define FT8201AB_DEFAULT_MAX_Y		1920

/* FocalTech SPI v2 framing */
#define FT8201AB_SPI_DUMMY_BYTES	3
#define FT8201AB_SPI_HDR_LEN		4
#define FT8201AB_SPI_WRITE_CMD		0x00
#define FT8201AB_SPI_DATA_CRC_EN	0x20
#define FT8201AB_SPI_READ_CMD		(0x80 | FT8201AB_SPI_DATA_CRC_EN)
#define FT8201AB_SPI_CRC_LEN		2
#define FT8201AB_SPI_RETRY_COUNT	3
#define FT8201AB_CS_HIGH_DELAY_US	150

#define FT8201AB_PRAM_CHUNK_SZ		4080
#define FT8201AB_SPI_BUF_SZ		(FT8201AB_PRAM_CHUNK_SZ + 16)

/* Chip & ROM boot IDs */
#define FT8201AB_CHIP_ID_H		0x82
#define FT8201AB_ROM_ID_L		0x01
#define FT8201AB_ROM_ID_L_ALT		0xA1

/* ROM boot & application commands / registers */
#define FT8201AB_CMD_START1		0x55
#define FT8201AB_CMD_START2		0xAA
#define FT8201AB_CMD_START_APP		0x08
#define FT8201AB_CMD_READ_ID		0x90
#define FT8201AB_CMD_SET_PRAM_ADDR	0xAD
#define FT8201AB_CMD_PRAM_WRITE		0xAE
#define FT8201AB_CMD_ECC_CALC		0xCC
#define FT8201AB_CMD_ECC_READ		0xCD
#define FT8201AB_CMD_ECC_FINISH		0xCE
#define FT8201AB_ECC_OK_VAL		0xA5
#define FT8201AB_ECC_POLY		0x8408

#define FT8201AB_REG_TOUCH_DATA		0x01
#define FT8201AB_REG_CHIP_ID		0xA3
#define FT8201AB_REG_FW_VER		0xA6
#define FT8201AB_REG_VENDOR_ID		0xA8
#define FT8201AB_REG_BOOT_STATE		0xD0
#define FT8201AB_BOOT_STATE_ROM		0x01

/* Touch event flags */
#define FT8201AB_TOUCH_DOWN		0
#define FT8201AB_TOUCH_UP		1
#define FT8201AB_TOUCH_CONTACT		2

/* Firmware binary header */
#define FT8201AB_FW_MIN_LEN		0x120
#define FT8201AB_FW_MAX_PRAM_LEN	(96 * 1024)
#define FT8201AB_FW_INFO_OFF		0x100

/* Async firmware & resume timings */
#define FT8201AB_BOOT_FW_DELAY_MS	400
#define FT8201AB_BOOT_FW_RETRY_MS	2000
#define FT8201AB_BOOT_FW_MAX_RETRIES	12
#define FT8201AB_RESUME_DELAY_MS	50

struct ft8201ab_ts {
	struct spi_device *spi;
	struct input_dev *input_dev;
	struct touchscreen_properties props;
	struct gpio_desc *reset_gpio;

	struct mutex bus_lock;		/* serializes SPI tx_buf / rx_buf */
	struct mutex lock;		/* serializes IC/FW state and IRQ */
	u8 *tx_buf;
	u8 *rx_buf;
	u8 *fw_pkt_buf;

	const char *fw_name;
	u8 *fw_data;
	size_t fw_size;
	unsigned int fw_retries;
	bool fw_ready;
	bool irq_enabled;
	bool suspended;

	struct delayed_work fw_work;
	struct delayed_work resume_work;
};

struct ft8201ab_panel_fw_map {
	const char *lcd_name;
	const char *fw_name;
};

static const struct ft8201ab_panel_fw_map ft8201ab_panel_fw_table[] = {
	{ "lcd_ft8201ab_boe_boe_mipi_hdp", "focaltech_ts_fw_boe.bin" },
};

static const char *ft8201ab_select_fw_name(struct device *dev)
{
	const char *dt_fw;
	size_t i;

	if (saved_command_line && strstr(saved_command_line, "lcd_name=") &&
	    !strstr(saved_command_line, "ft8201ab")) {
		dev_info(dev, "Non-FT8201AB panel in cmdline, skipping probe\n");
		return ERR_PTR(-ENODEV);
	}

	if (device_property_read_string(dev, "firmware-name", &dt_fw) == 0 &&
	    dt_fw[0] != '\0')
		return dt_fw;

	if (saved_command_line) {
		for (i = 0; i < ARRAY_SIZE(ft8201ab_panel_fw_table); i++) {
			if (strstr(saved_command_line,
				   ft8201ab_panel_fw_table[i].lcd_name))
				return ft8201ab_panel_fw_table[i].fw_name;
		}
	}

	return "focaltech_ts_fw_boe.bin";
}

static u16 ft8201ab_crc16_kermit(const u8 *data, size_t len)
{
	u16 crc = 0xFFFF;
	size_t i;
	int j;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (j = 0; j < 8; j++) {
			if (crc & 0x01)
				crc = (crc >> 1) ^ FT8201AB_ECC_POLY;
			else
				crc >>= 1;
		}
	}

	return crc;
}

static int ft8201ab_spi_write(struct ft8201ab_ts *ts, const u8 *buf, size_t len)
{
	struct spi_transfer xfer = { 0 };
	struct spi_message msg;
	size_t datalen, txlen;
	int retry, ret = -EIO;

	if (!len || len > FT8201AB_PRAM_CHUNK_SZ + 1)
		return -EINVAL;

	datalen = len - 1;

	mutex_lock(&ts->bus_lock);

	ts->tx_buf[0] = buf[0];
	ts->tx_buf[1] = FT8201AB_SPI_WRITE_CMD;
	ts->tx_buf[2] = (datalen >> 8) & 0xFF;
	ts->tx_buf[3] = datalen & 0xFF;

	if (datalen > 0) {
		memset(&ts->tx_buf[FT8201AB_SPI_HDR_LEN], 0,
		       FT8201AB_SPI_DUMMY_BYTES);
		memcpy(&ts->tx_buf[FT8201AB_SPI_HDR_LEN + FT8201AB_SPI_DUMMY_BYTES],
		       &buf[1], datalen);
		txlen = FT8201AB_SPI_HDR_LEN + FT8201AB_SPI_DUMMY_BYTES + datalen;
	} else {
		txlen = FT8201AB_SPI_HDR_LEN;
	}

	for (retry = 0; retry < FT8201AB_SPI_RETRY_COUNT; retry++) {
		memset(&xfer, 0, sizeof(xfer));
		xfer.tx_buf = ts->tx_buf;
		xfer.rx_buf = ts->rx_buf;
		xfer.len = txlen;

		spi_message_init(&msg);
		spi_message_add_tail(&xfer, &msg);

		ret = spi_sync(ts->spi, &msg);
		if (ret == 0 && (ts->rx_buf[3] & 0xA0) == 0)
			break;

		ret = -EIO;
		udelay(FT8201AB_CS_HIGH_DELAY_US);
	}

	if (ret < 0)
		dev_err_ratelimited(&ts->spi->dev,
				    "SPI write cmd 0x%02x (%zu B) failed (status=0x%02x): %d\n",
				    buf[0], len, ts->rx_buf[3], ret);

	udelay(FT8201AB_CS_HIGH_DELAY_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int ft8201ab_spi_read(struct ft8201ab_ts *ts, u8 cmd, u8 *data,
			     size_t datalen)
{
	struct spi_transfer xfer = { 0 };
	struct spi_message msg;
	size_t dp, txlen;
	u16 crc_calc, crc_read;
	int retry, ret = -EIO;

	if (!datalen || datalen > FT8201AB_PRAM_CHUNK_SZ)
		return -EINVAL;

	dp = FT8201AB_SPI_HDR_LEN + FT8201AB_SPI_DUMMY_BYTES;
	txlen = dp + datalen + FT8201AB_SPI_CRC_LEN;

	mutex_lock(&ts->bus_lock);

	ts->tx_buf[0] = cmd;
	ts->tx_buf[1] = FT8201AB_SPI_READ_CMD;
	ts->tx_buf[2] = (datalen >> 8) & 0xFF;
	ts->tx_buf[3] = datalen & 0xFF;
	memset(&ts->tx_buf[FT8201AB_SPI_HDR_LEN], 0,
	       FT8201AB_SPI_DUMMY_BYTES + datalen + FT8201AB_SPI_CRC_LEN);

	for (retry = 0; retry < FT8201AB_SPI_RETRY_COUNT; retry++) {
		memset(&xfer, 0, sizeof(xfer));
		xfer.tx_buf = ts->tx_buf;
		xfer.rx_buf = ts->rx_buf;
		xfer.len = txlen;

		spi_message_init(&msg);
		spi_message_add_tail(&xfer, &msg);

		ret = spi_sync(ts->spi, &msg);
		if (ret == 0 && (ts->rx_buf[3] & 0xA0) == 0) {
			crc_calc = ft8201ab_crc16_kermit(&ts->rx_buf[dp], datalen);
			crc_read = get_unaligned_le16(&ts->rx_buf[dp + datalen]);
			if (crc_calc == crc_read) {
				memcpy(data, &ts->rx_buf[dp], datalen);
				break;
			}
			dev_dbg_ratelimited(&ts->spi->dev,
					    "SPI read cmd 0x%02x CRC mismatch (calc=0x%04x read=0x%04x)\n",
					    cmd, crc_calc, crc_read);
		}

		ret = -EIO;
		udelay(FT8201AB_CS_HIGH_DELAY_US);
	}

	if (ret < 0)
		dev_err_ratelimited(&ts->spi->dev,
				    "SPI read cmd 0x%02x (%zu B) failed (status=0x%02x): %d\n",
				    cmd, datalen, ts->rx_buf[3], ret);

	udelay(FT8201AB_CS_HIGH_DELAY_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int ft8201ab_read_reg(struct ft8201ab_ts *ts, u8 reg, u8 *val)
{
	return ft8201ab_spi_read(ts, reg, val, 1);
}

static void ft8201ab_pin_reset(struct ft8201ab_ts *ts)
{
	if (!ts->reset_gpio)
		return;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
}

static bool ft8201ab_is_rom_id(const u8 id[2])
{
	return id[0] == FT8201AB_CHIP_ID_H &&
	       (id[1] == FT8201AB_ROM_ID_L || id[1] == FT8201AB_ROM_ID_L_ALT);
}

static int ft8201ab_detect(struct ft8201ab_ts *ts)
{
	u8 start_cmd[2] = { FT8201AB_CMD_START1, FT8201AB_CMD_START2 };
	u8 id[2] = { 0 };
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ft8201ab_pin_reset(ts);
		msleep(12);

		ret = ft8201ab_spi_write(ts, start_cmd, sizeof(start_cmd));
		if (ret)
			continue;

		msleep(12);
		ret = ft8201ab_spi_read(ts, FT8201AB_CMD_READ_ID, id, sizeof(id));
		if (ret == 0 && ft8201ab_is_rom_id(id)) {
			dev_info(&ts->spi->dev,
				 "Detected FocalTech FT8201AB (boot ID 0x%02x%02x)\n",
				 id[0], id[1]);
			return 0;
		}
	}

	dev_err(&ts->spi->dev,
		"FT8201AB detection failed (last ID 0x%02x%02x)\n",
		id[0], id[1]);
	return -ENODEV;
}

static int ft8201ab_enter_boot(struct ft8201ab_ts *ts)
{
	u8 start_cmd = FT8201AB_CMD_START1;
	u8 id[2] = { 0 };
	int i, j, ret;

	for (i = 0; i < 30; i++) {
		ft8201ab_pin_reset(ts);
		msleep(8);

		for (j = 0; j < 3; j++) {
			ret = ft8201ab_spi_write(ts, &start_cmd, 1);
			if (ret)
				continue;

			msleep(8);
			ret = ft8201ab_spi_read(ts, FT8201AB_CMD_READ_ID,
						id, sizeof(id));
			if (ret == 0 && id[0] == FT8201AB_CHIP_ID_H &&
			    id[1] == FT8201AB_ROM_ID_L)
				return 0;
		}
	}

	dev_err(&ts->spi->dev, "Failed to enter ROM boot mode (last ID 0x%02x%02x)\n",
		id[0], id[1]);
	return -EIO;
}

static u16 ft8201ab_ecc_calc_host(const u8 *buf, size_t len)
{
	u16 ecc = 0;
	size_t i;
	int j;

	for (i = 0; i < len; i += 2) {
		ecc ^= get_unaligned_be16(&buf[i]);
		for (j = 0; j < 16; j++) {
			if (ecc & 0x01)
				ecc = (ecc >> 1) ^ FT8201AB_ECC_POLY;
			else
				ecc >>= 1;
		}
	}

	return ecc;
}

static int ft8201ab_ecc_check(struct ft8201ab_ts *ts, const u8 *buf,
			      size_t len, u32 saddr)
{
	u8 cmd[7];
	u8 ecc_buf[2];
	u8 status = 0;
	u16 ecc_host, ecc_tp;
	int i, ret;

	ecc_host = ft8201ab_ecc_calc_host(buf, len);

	cmd[0] = FT8201AB_CMD_ECC_CALC;
	cmd[1] = (saddr >> 16) & 0xFF;
	cmd[2] = (saddr >> 8) & 0xFF;
	cmd[3] = saddr & 0xFF;
	cmd[4] = (len >> 16) & 0xFF;
	cmd[5] = (len >> 8) & 0xFF;
	cmd[6] = len & 0xFF;

	ret = ft8201ab_spi_write(ts, cmd, sizeof(cmd));
	if (ret)
		return ret;

	usleep_range(2000, 2500);

	for (i = 0; i < 100; i++) {
		ret = ft8201ab_read_reg(ts, FT8201AB_CMD_ECC_FINISH, &status);
		if (ret)
			return ret;

		if (status == FT8201AB_ECC_OK_VAL)
			break;

		usleep_range(1000, 1500);
	}

	if (status != FT8201AB_ECC_OK_VAL) {
		dev_err(&ts->spi->dev, "ECC finish timeout (status=0x%02x)\n",
			status);
		return -EIO;
	}

	ret = ft8201ab_spi_read(ts, FT8201AB_CMD_ECC_READ,
				ecc_buf, sizeof(ecc_buf));
	if (ret)
		return ret;

	ecc_tp = get_unaligned_be16(ecc_buf);
	if (ecc_tp != ecc_host) {
		dev_err(&ts->spi->dev,
			"PRAM ECC mismatch (tp=0x%04x host=0x%04x)\n",
			ecc_tp, ecc_host);
		return -EIO;
	}

	return 0;
}

static int ft8201ab_write_pram(struct ft8201ab_ts *ts, const u8 *buf,
			       size_t len)
{
	u8 addr_cmd[4];
	size_t offset, chunk;
	int ret;

	for (offset = 0; offset < len; offset += chunk) {
		chunk = min_t(size_t, FT8201AB_PRAM_CHUNK_SZ, len - offset);

		addr_cmd[0] = FT8201AB_CMD_SET_PRAM_ADDR;
		addr_cmd[1] = (offset >> 16) & 0xFF;
		addr_cmd[2] = (offset >> 8) & 0xFF;
		addr_cmd[3] = offset & 0xFF;

		ret = ft8201ab_spi_write(ts, addr_cmd, sizeof(addr_cmd));
		if (ret)
			return ret;

		ts->fw_pkt_buf[0] = FT8201AB_CMD_PRAM_WRITE;
		memcpy(&ts->fw_pkt_buf[1], buf + offset, chunk);

		ret = ft8201ab_spi_write(ts, ts->fw_pkt_buf, 1 + chunk);
		if (ret)
			return ret;
	}

	return 0;
}

static int ft8201ab_download_fw_locked(struct ft8201ab_ts *ts, const u8 *data,
				       size_t size, bool need_reset)
{
	struct device *dev = &ts->spi->dev;
	u16 code_len, code_len_n;
	size_t pram_size;
	u8 start_app = FT8201AB_CMD_START_APP;
	u8 chip_id = 0, fw_ver = 0, vendor_id = 0;
	int attempt, retry, ret;

	if (size < FT8201AB_FW_MIN_LEN) {
		dev_err(dev, "Firmware too small (%zu B)\n", size);
		return -EINVAL;
	}

	code_len = get_unaligned_be16(&data[FT8201AB_FW_INFO_OFF]);
	code_len_n = get_unaligned_be16(&data[FT8201AB_FW_INFO_OFF + 2]);
	if ((u16)(code_len + code_len_n) != 0xFFFF) {
		dev_err(dev, "Invalid firmware header lengths (0x%04x / 0x%04x)\n",
			code_len, code_len_n);
		return -EINVAL;
	}

	pram_size = (size_t)code_len * 2;
	if (pram_size < FT8201AB_FW_MIN_LEN || pram_size > size ||
	    pram_size > FT8201AB_FW_MAX_PRAM_LEN || (pram_size % 2) != 0) {
		dev_err(dev, "Invalid PRAM firmware size (%zu B, file %zu B)\n",
			pram_size, size);
		return -EINVAL;
	}

	for (attempt = 0; attempt < 3; attempt++) {
		if (need_reset || attempt > 0) {
			ret = ft8201ab_enter_boot(ts);
			if (ret)
				continue;
		}

		ret = ft8201ab_write_pram(ts, data, pram_size);
		if (ret)
			continue;

		ret = ft8201ab_ecc_check(ts, data, pram_size, 0);
		if (ret)
			continue;

		ret = ft8201ab_spi_write(ts, &start_app, 1);
		if (ret)
			continue;

		msleep(10);
		break;
	}

	if (attempt >= 3)
		return -EIO;

	for (retry = 0; retry < 10; retry++) {
		ret = ft8201ab_read_reg(ts, FT8201AB_REG_CHIP_ID, &chip_id);
		if (ret == 0 && chip_id == FT8201AB_CHIP_ID_H)
			break;
		msleep(20);
	}

	if (chip_id != FT8201AB_CHIP_ID_H)
		dev_warn(dev, "Chip ID not ready after FW start (0x%02x)\n",
			 chip_id);

	ft8201ab_read_reg(ts, FT8201AB_REG_FW_VER, &fw_ver);
	ft8201ab_read_reg(ts, FT8201AB_REG_VENDOR_ID, &vendor_id);

	dev_info(dev,
		 "FT8201AB FW loaded (%s): chip=0x%02x fw=0x%02x vendor=0x%02x\n",
		 ts->fw_name, chip_id, fw_ver, vendor_id);

	return 0;
}

static void ft8201ab_release_all_touches(struct ft8201ab_ts *ts)
{
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

static void ft8201ab_recover_fw_locked(struct ft8201ab_ts *ts)
{
	struct device *dev = &ts->spi->dev;
	u8 id[2] = { 0 };
	u8 boot_state = 0;
	int ret;

	if (!ts->fw_data)
		return;

	ret = ft8201ab_spi_read(ts, FT8201AB_CMD_READ_ID, id, sizeof(id));
	if (ret || id[0] != FT8201AB_CHIP_ID_H || id[1] != FT8201AB_ROM_ID_L)
		return;

	ret = ft8201ab_read_reg(ts, FT8201AB_REG_BOOT_STATE, &boot_state);
	if (ret || boot_state != FT8201AB_BOOT_STATE_ROM)
		return;

	dev_info_ratelimited(dev, "SRAM loss detected (0xEF), reloading FW\n");
	ret = ft8201ab_download_fw_locked(ts, ts->fw_data, ts->fw_size, false);
	if (ret)
		ret = ft8201ab_download_fw_locked(ts, ts->fw_data,
						  ts->fw_size, true);
	if (ret)
		dev_err_ratelimited(dev, "FW recovery failed: %d\n", ret);
}

static void ft8201ab_fw_work_fn(struct work_struct *work)
{
	struct ft8201ab_ts *ts = container_of(work, struct ft8201ab_ts,
					      fw_work.work);
	struct device *dev = &ts->spi->dev;
	const struct firmware *fw;
	u8 *cached;
	int ret;

	ret = request_firmware(&fw, ts->fw_name, dev);
	if (ret < 0) {
		if (ts->fw_retries < FT8201AB_BOOT_FW_MAX_RETRIES) {
			ts->fw_retries++;
			dev_dbg(dev, "Deferring FW load (%s), retry %u/%u\n",
				ts->fw_name, ts->fw_retries,
				FT8201AB_BOOT_FW_MAX_RETRIES);
			schedule_delayed_work(&ts->fw_work,
					      msecs_to_jiffies(FT8201AB_BOOT_FW_RETRY_MS));
		} else {
			dev_err(dev, "Failed to request firmware %s: %d\n",
				ts->fw_name, ret);
		}
		return;
	}

	cached = kvzalloc(fw->size, GFP_KERNEL);
	if (!cached) {
		release_firmware(fw);
		return;
	}
	memcpy(cached, fw->data, fw->size);

	mutex_lock(&ts->lock);
	kvfree(ts->fw_data);
	ts->fw_data = cached;
	ts->fw_size = fw->size;
	release_firmware(fw);

	if (!ts->suspended) {
		ret = ft8201ab_download_fw_locked(ts, ts->fw_data,
						  ts->fw_size, true);
		if (ret == 0) {
			ts->fw_ready = true;
			if (!ts->irq_enabled) {
				enable_irq(ts->spi->irq);
				ts->irq_enabled = true;
			}
		} else {
			dev_err(dev, "FW download failed: %d\n", ret);
		}
	}
	mutex_unlock(&ts->lock);
}

static irqreturn_t ft8201ab_irq_handler(int irq, void *dev_id)
{
	struct ft8201ab_ts *ts = dev_id;
	struct device *dev = &ts->spi->dev;
	u8 buf[FT8201AB_TOUCH_BUF_LEN];
	u8 point_num;
	int i, ret;

	mutex_lock(&ts->lock);

	if (!ts->fw_ready || ts->suspended)
		goto out_unlock;

	memset(buf, 0xFF, sizeof(buf));
	ret = ft8201ab_spi_read(ts, FT8201AB_REG_TOUCH_DATA,
				&buf[1], FT8201AB_TOUCH_READ_LEN);

	if ((buf[2] == 0xEF && buf[3] == 0xEF && buf[4] == 0xEF) ||
	    (ret < 0 && buf[1] == 0xEF)) {
		ft8201ab_release_all_touches(ts);
		ft8201ab_recover_fw_locked(ts);
		goto out_unlock;
	}

	if (ret < 0) {
		dev_err_ratelimited(dev, "Failed to read touch data: %d\n", ret);
		goto out_unlock;
	}

	point_num = buf[2] & 0x0F;
	if (point_num == 0x0F && buf[2] == 0xFF && buf[3] == 0xFF &&
	    buf[4] == 0xFF && buf[5] == 0xFF && buf[6] == 0xFF) {
		ft8201ab_release_all_touches(ts);
		goto out_unlock;
	}

	if (point_num > FT8201AB_MAX_POINTS)
		goto out_unlock;

	for (i = 0; i < FT8201AB_MAX_POINTS; i++) {
		size_t base = i * FT8201AB_ONE_TCH_LEN;
		u8 id = buf[5 + base] >> 4;
		u8 flag = buf[3 + base] >> 6;
		u16 x = ((u16)(buf[3 + base] & 0x0F) << 8) | buf[4 + base];
		u16 y = ((u16)(buf[5 + base] & 0x0F) << 8) | buf[6 + base];
		u8 pressure = buf[7 + base] ? buf[7 + base] : 0x3F;
		u8 area = (buf[8 + base] >> 4) ? (buf[8 + base] >> 4) : 0x09;

		if (id >= FT8201AB_MAX_POINTS)
			break;

		if (flag == FT8201AB_TOUCH_DOWN ||
		    flag == FT8201AB_TOUCH_CONTACT) {
			if (point_num == 0)
				goto out_unlock;

			if (x > ts->props.max_x || y > ts->props.max_y)
				continue;

			input_mt_slot(ts->input_dev, id);
			input_mt_report_slot_state(ts->input_dev,
						   MT_TOOL_FINGER, true);
			touchscreen_report_pos(ts->input_dev, &ts->props,
					       x, y, true);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE,
					 pressure);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR,
					 area);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MINOR,
					 area >> 2);
		} else if (flag == FT8201AB_TOUCH_UP) {
			input_mt_slot(ts->input_dev, id);
			input_mt_report_slot_state(ts->input_dev,
						   MT_TOOL_FINGER, false);
		}
	}

	ft8201ab_release_all_touches(ts);

out_unlock:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static void ft8201ab_resume_work_fn(struct work_struct *work)
{
	struct ft8201ab_ts *ts = container_of(work, struct ft8201ab_ts,
					      resume_work.work);
	int ret;

	mutex_lock(&ts->lock);
	ts->suspended = false;

	if (ts->fw_data) {
		ret = ft8201ab_download_fw_locked(ts, ts->fw_data,
						  ts->fw_size, true);
		if (ret == 0) {
			ts->fw_ready = true;
			ft8201ab_release_all_touches(ts);
			if (!ts->irq_enabled) {
				enable_irq(ts->spi->irq);
				ts->irq_enabled = true;
			}
		} else {
			dev_err(&ts->spi->dev,
				"Resume FW download failed: %d\n", ret);
		}
	} else {
		ts->fw_retries = 0;
		schedule_delayed_work(&ts->fw_work, 0);
	}

	mutex_unlock(&ts->lock);
}

static void ft8201ab_cleanup(void *data)
{
	struct ft8201ab_ts *ts = data;

	cancel_delayed_work_sync(&ts->fw_work);
	cancel_delayed_work_sync(&ts->resume_work);
	kvfree(ts->fw_data);
	ts->fw_data = NULL;
}

static int ft8201ab_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft8201ab_ts *ts;
	const char *fw_name;
	unsigned long irq_flags;
	int ret;

	fw_name = ft8201ab_select_fw_name(dev);
	if (IS_ERR(fw_name))
		return PTR_ERR(fw_name);

	if (spi->controller->flags & SPI_CONTROLLER_HALF_DUPLEX) {
		dev_err(dev, "Full-duplex SPI controller required\n");
		return -EIO;
	}

	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;
	ret = spi_setup(spi);
	if (ret) {
		dev_err(dev, "spi_setup failed: %d\n", ret);
		return ret;
	}

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->fw_name = fw_name;
	mutex_init(&ts->bus_lock);
	mutex_init(&ts->lock);
	spi_set_drvdata(spi, ts);

	ts->tx_buf = devm_kmalloc(dev, FT8201AB_SPI_BUF_SZ, GFP_KERNEL);
	ts->rx_buf = devm_kmalloc(dev, FT8201AB_SPI_BUF_SZ, GFP_KERNEL);
	ts->fw_pkt_buf = devm_kmalloc(dev, FT8201AB_PRAM_CHUNK_SZ + 1,
				      GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf || !ts->fw_pkt_buf)
		return -ENOMEM;

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "Failed to get reset GPIO\n");

	ret = ft8201ab_detect(ts);
	if (ret)
		return ret;

	ts->input_dev = devm_input_allocate_device(dev);
	if (!ts->input_dev)
		return -ENOMEM;

	ts->input_dev->name = "FocalTech FT8201AB Touchscreen";
	ts->input_dev->id.bustype = BUS_SPI;

	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X,
			     0, FT8201AB_DEFAULT_MAX_X - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y,
			     0, FT8201AB_DEFAULT_MAX_Y - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);

	touchscreen_parse_properties(ts->input_dev, true, &ts->props);
	if (!ts->props.max_x)
		ts->props.max_x = input_abs_get_max(ts->input_dev,
						    ABS_MT_POSITION_X);
	if (!ts->props.max_y)
		ts->props.max_y = input_abs_get_max(ts->input_dev,
						    ABS_MT_POSITION_Y);

	ret = input_mt_init_slots(ts->input_dev, FT8201AB_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input_dev);
	if (ret)
		return ret;

	irq_flags = IRQF_ONESHOT | IRQF_NO_AUTOEN;
	if (!irq_get_trigger_type(spi->irq))
		irq_flags |= IRQF_TRIGGER_FALLING;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL,
					ft8201ab_irq_handler, irq_flags,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request IRQ %d\n",
				     spi->irq);

	INIT_DELAYED_WORK(&ts->fw_work, ft8201ab_fw_work_fn);
	INIT_DELAYED_WORK(&ts->resume_work, ft8201ab_resume_work_fn);

	ret = devm_add_action_or_reset(dev, ft8201ab_cleanup, ts);
	if (ret)
		return ret;

	schedule_delayed_work(&ts->fw_work,
			      msecs_to_jiffies(FT8201AB_BOOT_FW_DELAY_MS));

	return 0;
}

static int ft8201ab_pm_suspend(struct device *dev)
{
	struct ft8201ab_ts *ts = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&ts->fw_work);
	cancel_delayed_work_sync(&ts->resume_work);

	mutex_lock(&ts->lock);
	ts->suspended = true;
	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	ft8201ab_release_all_touches(ts);
	mutex_unlock(&ts->lock);

	return 0;
}

static void ft8201ab_pm_complete(struct device *dev)
{
	struct ft8201ab_ts *ts = dev_get_drvdata(dev);

	schedule_delayed_work(&ts->resume_work,
			      msecs_to_jiffies(FT8201AB_RESUME_DELAY_MS));
}

static const struct dev_pm_ops ft8201ab_pm_ops = {
	.suspend = pm_sleep_ptr(ft8201ab_pm_suspend),
	.complete = pm_sleep_ptr(ft8201ab_pm_complete),
};

static const struct spi_device_id ft8201ab_spi_id[] = {
	{ "ft8201ab-spi", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(spi, ft8201ab_spi_id);

static const struct of_device_id ft8201ab_of_match[] = {
	{ .compatible = "focaltech,ft8201ab-spi" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ft8201ab_of_match);

static struct spi_driver ft8201ab_spi_driver = {
	.driver = {
		.name = "focaltech-ft8201ab-spi",
		.of_match_table = ft8201ab_of_match,
		.pm = pm_sleep_ptr(&ft8201ab_pm_ops),
	},
	.id_table = ft8201ab_spi_id,
	.probe = ft8201ab_spi_probe,
};
module_spi_driver(ft8201ab_spi_driver);

MODULE_DESCRIPTION("FocalTech FT8201AB SPI Zero-Flash Touchscreen Driver");
MODULE_LICENSE("GPL");
