// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Himax HX83102E SPI Zero-Flash TDDI touchscreens
 *
 * Based on the Samsung Galaxy Tab A8 (SM-X200) downstream Himax driver.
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

#define HX_MAX_POINTS			10
#define HX_MAX_WRITE_SZ			4096
#define HX_MAX_READ_SZ			256
#define HX_BUS_RETRY_TIMES		3
#define HX_REG_RETRY_TIMES		10
#define HX_DSRAM_MAX_SZ			32768
#define HX_FW_MAX_PARTITIONS		16

#define HX_DEFAULT_MAX_X		1200
#define HX_DEFAULT_MAX_Y		1920

/* SPI protocol command prefixes */
#define HX_SPI_CMD_WRITE		0xF2
#define HX_SPI_CMD_READ			0xF3

/* AHB bridge commands */
#define HX_AHB_ADDR_BYTE_0		0x00
#define HX_AHB_ADDR_RDATA_BYTE_0	0x08
#define HX_AHB_ADDR_ACCESS_DIR		0x0C
#define HX_AHB_ADDR_INCR4		0x0D
#define HX_AHB_ADDR_CONTI		0x13
#define HX_AHB_ADDR_EVENT_STACK		0x30
#define HX_AHB_ADDR_PSW_LB		0x31
#define HX_AHB_ADDR_PSW_UB		0x32

#define HX_AHB_CMD_ACCESS_DIR_READ	0x00
#define HX_AHB_CMD_INCR4_OFF		0x10
#define HX_AHB_CMD_INCR4_ON		0x11
#define HX_AHB_CMD_CONTI		0x31
#define HX_AHB_CMD_PSW_LB		0x27
#define HX_AHB_CMD_PSW_UB		0x95

/* Chip / FW registers */
#define HX_REG_SYSTEM_RESET		0x90000018
#define HX_REG_RELOAD_TO_ACTIVE		0x90000048
#define HX_REG_CTRL_FW_ISR		0x9000005C
#define HX_REG_CS_CENTRAL_STATE		0x900000A8
#define HX_REG_ICID			0x900000D0

#define HX_REG_TCON_ON_RST		0x80020020
#define HX_REG_RELOAD_STATUS		0x80050000
#define HX_REG_RELOAD_CRC32		0x80050018
#define HX_REG_RELOAD_ADDR_FROM		0x80050020
#define HX_REG_RELOAD_CMD_BEAT		0x80050028

#define HX_REG_FW_VENDOR		0x10007000
#define HX_REG_FW_VER			0x10007004
#define HX_REG_FW_CFG			0x10007084
#define HX_REG_SET_FRAME		0x10007294
#define HX_REG_2ND_FLASH_RELOAD		0x100072C0
#define HX83102E_REG_RAW_OUT_SEL	0x100072EC
#define HX_REG_FLASH_RELOAD		0x10007F00
#define HX_REG_SORTING_MODE		0x10007F04
#define HX_REG_HAND_BLADE		0x10007F28

#define HX_VAL_SYSTEM_RESET		0x00000055
#define HX_VAL_FW_STOP			0x000000A5
#define HX_VAL_DIS_FLASH_RELOAD		0x00009AA9
#define HX_VAL_RELOAD_DONE		0x000072C0
#define HX_VAL_HAND_BLADE_EN		0xA55AA55A
#define HX_VAL_RELOAD_ACTIVE		0x000000EC

/* Firmware binary descriptor & partition table */
#define HX_BIN_DESC_PAGE_SZ		1024
#define HX_BIN_DESC_ENTRY_SZ		16
#define HX_BIN_DESC_TP_CONFIG_TABLE	0x00000A00
#define HX_FW_DEFAULT_TABLE_ADDR	0x10000

/* Event stack layout (56-byte standard + 24-byte SEC finger info = 80 bytes) */
#define HX_EVENT_BASE_LEN		56
#define HX_EVENT_SEC_INFO_LEN		24
#define HX_EVENT_READ_LEN		(HX_EVENT_BASE_LEN + HX_EVENT_SEC_INFO_LEN)
#define HX_EVENT_DRAIN_LEN		128
#define HX_EVENT_POINT_CNT_OFF		52
#define HX_INVALID_COORD		0xFFFF

#define HX_BOOT_FW_DELAY_MS		400
#define HX_BOOT_FW_RETRY_MS		2000
#define HX_BOOT_FW_MAX_RETRIES		12
#define HX_RESUME_DELAY_MS		50

struct hx83102e_fw_part {
	u32 sram_addr;
	u32 write_size;
	u32 fw_addr;
};

struct hx83102e_ts {
	struct spi_device *spi;
	struct input_dev *input_dev;
	struct touchscreen_properties props;
	struct gpio_desc *reset_gpio;

	struct mutex bus_lock;		/* serializes SPI tx_buf / rx_buf */
	struct mutex lock;		/* serializes IC/FW state and IRQ */
	u8 *tx_buf;
	u8 *rx_buf;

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

struct hx83102e_panel_fw_map {
	const char *lcd_name;
	const char *fw_name;
};

static const struct hx83102e_panel_fw_map hx83102e_panel_fw_table[] = {
	{ "lcd_hx83102e_xy_hsd_mipi_hdp", "hx83102e_xy_hsd_firmware.bin" },
	{ "lcd_hx83102e_ls_hsd_mipi_hdp", "hx83102e_ls_hsd_firmware.bin" },
	{ "lcd_hx83102e_xy_inx_mipi_hdp", "hx83102e_xy_inx_firmware.bin" },
	{ "lcd_hx83102e_inx_mipi_hdp", "hx83102e_inx_firmware.bin" },
};

static const char *hx83102e_select_fw_name(struct device *dev)
{
	const char *dt_fw;
	size_t i;

	if (saved_command_line && strstr(saved_command_line, "lcd_name=") &&
	    !strstr(saved_command_line, "hx83102e")) {
		dev_info(dev, "Non-HX83102E panel in cmdline, skipping probe\n");
		return ERR_PTR(-ENODEV);
	}

	if (device_property_read_string(dev, "firmware-name", &dt_fw) == 0 &&
	    dt_fw[0] != '\0')
		return dt_fw;

	if (saved_command_line) {
		for (i = 0; i < ARRAY_SIZE(hx83102e_panel_fw_table); i++) {
			if (strstr(saved_command_line,
				   hx83102e_panel_fw_table[i].lcd_name))
				return hx83102e_panel_fw_table[i].fw_name;
		}
	}

	return "himax_hx83102e_fw.bin";
}

static int hx83102e_bus_write(struct hx83102e_ts *ts, u8 cmd, const void *data,
			      size_t len)
{
	struct spi_transfer xfer = { 0 };
	struct spi_message msg;
	int ret;

	if (len > HX_MAX_WRITE_SZ)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);

	ts->tx_buf[0] = HX_SPI_CMD_WRITE;
	ts->tx_buf[1] = cmd;
	if (len)
		memcpy(&ts->tx_buf[2], data, len);

	xfer.tx_buf = ts->tx_buf;
	xfer.len = 2 + len;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(ts->spi, &msg);

	mutex_unlock(&ts->bus_lock);

	if (ret < 0)
		dev_err_ratelimited(&ts->spi->dev,
				    "SPI write cmd 0x%02x (%zu B) failed: %d\n",
				    cmd, len, ret);
	return ret;
}

static int hx83102e_bus_read(struct hx83102e_ts *ts, u8 cmd, void *data,
			     size_t len)
{
	struct spi_transfer xfer = { 0 };
	struct spi_message msg;
	int retry, ret = -EIO;

	if (len > HX_MAX_READ_SZ)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);

	for (retry = 0; retry < HX_BUS_RETRY_TIMES; retry++) {
		memset(ts->tx_buf, 0, 3 + len);
		ts->tx_buf[0] = HX_SPI_CMD_READ;
		ts->tx_buf[1] = cmd;
		ts->tx_buf[2] = 0x00;

		memset(&xfer, 0, sizeof(xfer));
		xfer.tx_buf = ts->tx_buf;
		xfer.rx_buf = ts->rx_buf;
		xfer.len = 3 + len;

		spi_message_init(&msg);
		spi_message_add_tail(&xfer, &msg);

		ret = spi_sync(ts->spi, &msg);
		if (ret == 0) {
			memcpy(data, &ts->rx_buf[3], len);
			break;
		}
		dev_err_ratelimited(&ts->spi->dev,
				    "SPI read cmd 0x%02x (%zu B) retry %d failed: %d\n",
				    cmd, len, retry, ret);
	}

	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int hx83102e_burst_enable(struct hx83102e_ts *ts, bool auto_inc4)
{
	u8 val;
	int ret;

	val = HX_AHB_CMD_CONTI;
	ret = hx83102e_bus_write(ts, HX_AHB_ADDR_CONTI, &val, 1);
	if (ret)
		return ret;

	val = auto_inc4 ? HX_AHB_CMD_INCR4_ON : HX_AHB_CMD_INCR4_OFF;
	return hx83102e_bus_write(ts, HX_AHB_ADDR_INCR4, &val, 1);
}

static int hx83102e_reg_read(struct hx83102e_ts *ts, u32 addr, void *buf,
			     size_t len)
{
	u8 addr_le[4];
	u8 dir = HX_AHB_CMD_ACCESS_DIR_READ;
	int ret;

	if (!len || len > HX_MAX_READ_SZ)
		return -EINVAL;

	ret = hx83102e_burst_enable(ts, len > 4);
	if (ret)
		return ret;

	put_unaligned_le32(addr, addr_le);
	ret = hx83102e_bus_write(ts, HX_AHB_ADDR_BYTE_0, addr_le, 4);
	if (ret)
		goto out_burst_off;

	ret = hx83102e_bus_write(ts, HX_AHB_ADDR_ACCESS_DIR, &dir, 1);
	if (ret)
		goto out_burst_off;

	ret = hx83102e_bus_read(ts, HX_AHB_ADDR_RDATA_BYTE_0, buf, len);

out_burst_off:
	if (len > 4)
		hx83102e_burst_enable(ts, false);

	return ret;
}

static int hx83102e_reg_write(struct hx83102e_ts *ts, u32 addr, const void *data,
			      size_t len)
{
	const u8 *src = data;
	size_t off = 0;
	int ret;

	if (!len)
		return -EINVAL;

	ret = hx83102e_burst_enable(ts, len > 4);
	if (ret)
		return ret;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, HX_MAX_WRITE_SZ);
		struct spi_transfer xfer = { 0 };
		struct spi_message msg;

		mutex_lock(&ts->bus_lock);

		ts->tx_buf[0] = HX_SPI_CMD_WRITE;
		ts->tx_buf[1] = HX_AHB_ADDR_BYTE_0;
		put_unaligned_le32(addr + off, &ts->tx_buf[2]);
		memcpy(&ts->tx_buf[6], src + off, chunk);

		xfer.tx_buf = ts->tx_buf;
		xfer.len = 6 + chunk;

		spi_message_init(&msg);
		spi_message_add_tail(&xfer, &msg);
		ret = spi_sync(ts->spi, &msg);

		mutex_unlock(&ts->bus_lock);

		if (ret) {
			dev_err(&ts->spi->dev,
				"SPI reg write 0x%08x (%zu B) failed: %d\n",
				(u32)(addr + off), chunk, ret);
			break;
		}

		off += chunk;
		if (off < len)
			udelay(100);
	}

	if (len > 4)
		hx83102e_burst_enable(ts, false);

	return ret;
}

static int hx83102e_reg_read_u32(struct hx83102e_ts *ts, u32 addr, u32 *val)
{
	__le32 raw;
	int ret;

	ret = hx83102e_reg_read(ts, addr, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = le32_to_cpu(raw);
	return 0;
}

static int hx83102e_reg_write_u32(struct hx83102e_ts *ts, u32 addr, u32 val)
{
	__le32 raw = cpu_to_le32(val);

	return hx83102e_reg_write(ts, addr, &raw, sizeof(raw));
}

static void hx83102e_pin_reset(struct hx83102e_ts *ts)
{
	if (!ts->reset_gpio)
		return;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(3000, 3500);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	usleep_range(2000, 2500);
}

static int hx83102e_sense_off(struct hx83102e_ts *ts, bool check_en)
{
	u32 val = 0;
	u8 psw;
	int cnt, ret;

	ret = hx83102e_reg_write_u32(ts, HX_REG_CTRL_FW_ISR, HX_VAL_FW_STOP);
	if (ret)
		return ret;
	usleep_range(100, 150);

	if (check_en) {
		ret = hx83102e_reg_read_u32(ts, HX_REG_CS_CENTRAL_STATE, &val);
		if (ret)
			return ret;

		if ((val & 0xFF) == 0x05) {
			for (cnt = 0; cnt < 35; cnt++) {
				usleep_range(10000, 10500);
				ret = hx83102e_reg_read_u32(ts,
							    HX_REG_CTRL_FW_ISR,
							    &val);
				if (ret)
					return ret;
				if ((val & 0xFF) == 0x87)
					break;
			}
		}
	}

	for (cnt = 0; cnt < 5; cnt++) {
		psw = HX_AHB_CMD_PSW_LB;
		ret = hx83102e_bus_write(ts, HX_AHB_ADDR_PSW_LB, &psw, 1);
		if (ret)
			return ret;

		psw = HX_AHB_CMD_PSW_UB;
		ret = hx83102e_bus_write(ts, HX_AHB_ADDR_PSW_UB, &psw, 1);
		if (ret)
			return ret;

		ret = hx83102e_reg_read_u32(ts, HX_REG_CS_CENTRAL_STATE, &val);
		if (ret)
			return ret;

		if ((val & 0xFF) == 0x0C) {
			ret = hx83102e_reg_write_u32(ts, HX_REG_TCON_ON_RST,
						     0x00000000);
			return ret;
		}

		usleep_range(5000, 5500);
		if (ts->reset_gpio) {
			gpiod_set_value_cansleep(ts->reset_gpio, 1);
			msleep(10);
			gpiod_set_value_cansleep(ts->reset_gpio, 0);
			msleep(20);
		}
	}

	dev_err(&ts->spi->dev, "Failed to enter safe mode (state=0x%08x)\n", val);
	return -EIO;
}

static int hx83102e_detect(struct hx83102e_ts *ts)
{
	u8 dummy;
	u8 id[4];
	int i, ret;

	hx83102e_pin_reset(ts);

	ret = hx83102e_bus_read(ts, HX_AHB_ADDR_CONTI, &dummy, 1);
	if (ret)
		return ret;

	ret = hx83102e_sense_off(ts, false);
	if (ret)
		return ret;

	for (i = 0; i < 5; i++) {
		ret = hx83102e_reg_read(ts, HX_REG_ICID, id, sizeof(id));
		if (ret)
			return ret;

		if (id[3] == 0x83 && id[2] == 0x10 && id[1] == 0x2E) {
			dev_info(&ts->spi->dev,
				 "Detected Himax IC ID %02X%02X%02X (rev %02X)\n",
				 id[3], id[2], id[1], id[0]);
			return 0;
		}
	}

	dev_err(&ts->spi->dev, "Unexpected Himax IC ID: %02X %02X %02X %02X\n",
		id[3], id[2], id[1], id[0]);
	return -ENODEV;
}

static u32 hx83102e_calc_crc(const u8 *data, size_t len)
{
	u32 crc = 0xFFFFFFFF;
	size_t i;
	int bit;

	for (i = 0; i < len; i += 4) {
		crc ^= get_unaligned_le32(&data[i]);
		for (bit = 0; bit < 32; bit++) {
			if (crc & 1)
				crc = (crc >> 1) ^ 0x82F63B78;
			else
				crc >>= 1;
		}
	}

	return crc;
}

static int hx83102e_hw_crc(struct hx83102e_ts *ts, u32 addr, size_t len,
			   u32 *crc_out)
{
	u32 status;
	int cnt, ret;

	ret = hx83102e_reg_write_u32(ts, HX_REG_RELOAD_ADDR_FROM, addr);
	if (ret)
		return ret;

	ret = hx83102e_reg_write_u32(ts, HX_REG_RELOAD_CMD_BEAT,
				     0x00990000 | ((len / 4) & 0xFFFF));
	if (ret)
		return ret;

	for (cnt = 0; cnt < 100; cnt++) {
		ret = hx83102e_reg_read_u32(ts, HX_REG_RELOAD_STATUS, &status);
		if (ret)
			return ret;

		if (!(status & BIT(0)))
			return hx83102e_reg_read_u32(ts, HX_REG_RELOAD_CRC32,
						     crc_out);

		usleep_range(1000, 1100);
	}

	dev_err(&ts->spi->dev, "HW CRC check timed out for 0x%08x\n", addr);
	return -ETIMEDOUT;
}

static void hx83102e_parse_fw_table(struct device *dev, const u8 *data,
				    size_t size, u32 *table_addr)
{
	size_t off;

	*table_addr = HX_FW_DEFAULT_TABLE_ADDR;

	if (size < HX_BIN_DESC_PAGE_SZ)
		return;

	if (memchr_inv(data, 0, 8) || data[14] != 0x87)
		return;

	for (off = 0; off < HX_BIN_DESC_PAGE_SZ; off += HX_BIN_DESC_ENTRY_SZ) {
		const u8 *entry = &data[off];
		u8 sum = 0;
		size_t j;

		if (!memchr_inv(entry, 0, HX_BIN_DESC_ENTRY_SZ))
			break;

		for (j = 0; j < HX_BIN_DESC_ENTRY_SZ; j++)
			sum += entry[j];
		if (sum)
			continue;

		if (get_unaligned_le32(&entry[0]) == HX_BIN_DESC_TP_CONFIG_TABLE) {
			*table_addr = get_unaligned_le32(&entry[4]);
			dev_dbg(dev, "FW descriptor config table at 0x%08x\n",
				*table_addr);
			return;
		}
	}
}

static int hx83102e_interface_on(struct hx83102e_ts *ts)
{
	u8 tmp[4];
	u8 conti, incr4;
	int cnt, ret;

	ret = hx83102e_bus_read(ts, HX_AHB_ADDR_RDATA_BYTE_0, tmp, sizeof(tmp));
	if (ret)
		return ret;

	for (cnt = 0; cnt < 10; cnt++) {
		u8 val = HX_AHB_CMD_CONTI;

		ret = hx83102e_bus_write(ts, HX_AHB_ADDR_CONTI, &val, 1);
		if (ret)
			return ret;

		val = HX_AHB_CMD_INCR4_OFF;
		ret = hx83102e_bus_write(ts, HX_AHB_ADDR_INCR4, &val, 1);
		if (ret)
			return ret;

		ret = hx83102e_bus_read(ts, HX_AHB_ADDR_CONTI, &conti, 1);
		if (ret)
			return ret;
		ret = hx83102e_bus_read(ts, HX_AHB_ADDR_INCR4, &incr4, 1);
		if (ret)
			return ret;

		if (conti == HX_AHB_CMD_CONTI && incr4 == HX_AHB_CMD_INCR4_OFF)
			return 0;

		usleep_range(1000, 1100);
	}

	dev_err(&ts->spi->dev, "Failed to turn on AHB burst interface\n");
	return -EIO;
}

static int hx83102e_reload_to_active(struct hx83102e_ts *ts)
{
	u8 buf[4];
	int retry, ret;

	for (retry = 0; retry < HX_REG_RETRY_TIMES; retry++) {
		ret = hx83102e_reg_write_u32(ts, HX_REG_RELOAD_TO_ACTIVE,
					     HX_VAL_RELOAD_ACTIVE);
		if (ret)
			return ret;

		usleep_range(1000, 1100);

		ret = hx83102e_reg_read(ts, HX_REG_RELOAD_TO_ACTIVE, buf,
					sizeof(buf));
		if (ret)
			return ret;

		if (buf[0] == 0xEC && buf[1] == 0x01)
			return 0;
	}

	dev_warn(&ts->spi->dev,
		 "reload_to_active timed out (reg=0x%02x%02x)\n",
		 buf[1], buf[0]);
	return -ETIMEDOUT;
}

static int hx83102e_download_fw_locked(struct hx83102e_ts *ts, const u8 *data,
				       size_t size)
{
	struct device *dev = &ts->spi->dev;
	struct hx83102e_fw_part parts[HX_FW_MAX_PARTITIONS];
	u32 table_addr, dsram_base = U32_MAX, dsram_end = 0;
	u32 cfg_sz, cfg_crc_sw, crc_hw = 0, val = 0;
	u32 fw_ver = 0, fw_cfg = 0, fw_vendor = 0;
	u8 *cfg_buf = NULL;
	u8 pnum;
	int i, retry, ret;

	lockdep_assert_held(&ts->lock);

	hx83102e_parse_fw_table(dev, data, size, &table_addr);
	if (table_addr > size || size - table_addr < HX_BIN_DESC_ENTRY_SZ) {
		dev_err(dev, "FW table address 0x%08x out of bounds (%zu)\n",
			table_addr, size);
		return -EINVAL;
	}

	pnum = data[table_addr + 12];
	if (pnum < 2 || pnum > HX_FW_MAX_PARTITIONS ||
	    size - table_addr < (size_t)pnum * HX_BIN_DESC_ENTRY_SZ) {
		dev_err(dev, "Invalid FW partition count %u\n", pnum);
		return -EINVAL;
	}

	for (i = 0; i < pnum; i++) {
		const u8 *ent = &data[table_addr + i * HX_BIN_DESC_ENTRY_SZ];

		parts[i].sram_addr = get_unaligned_le32(&ent[0]);
		parts[i].write_size = get_unaligned_le32(&ent[4]);
		parts[i].fw_addr = get_unaligned_le32(&ent[8]);

		if (!parts[i].write_size || (parts[i].write_size % 4) ||
		    parts[i].fw_addr > size ||
		    size - parts[i].fw_addr < parts[i].write_size) {
			dev_err(dev,
				"Invalid FW partition %d: addr=0x%08x size=%u off=0x%08x\n",
				i, parts[i].sram_addr, parts[i].write_size,
				parts[i].fw_addr);
			return -EINVAL;
		}

		if (i >= 1) {
			u32 aligned_sram = parts[i].sram_addr & ~3U;

			dsram_base = min(dsram_base, aligned_sram);
			dsram_end = max(dsram_end,
					aligned_sram + parts[i].write_size);
		}
	}

	if (dsram_end <= dsram_base)
		return -EINVAL;

	cfg_sz = ALIGN(dsram_end - dsram_base, 16);
	if (cfg_sz > HX_DSRAM_MAX_SZ) {
		dev_err(dev, "DSRAM config size %u exceeds %u\n",
			cfg_sz, HX_DSRAM_MAX_SZ);
		return -EINVAL;
	}

	cfg_buf = kzalloc(cfg_sz, GFP_KERNEL);
	if (!cfg_buf)
		return -ENOMEM;

	for (i = 1; i < pnum; i++) {
		u32 dst_off = (parts[i].sram_addr & ~3U) - dsram_base;

		memcpy(&cfg_buf[dst_off], &data[parts[i].fw_addr],
		       parts[i].write_size);
	}

	ret = hx83102e_reg_write_u32(ts, HX_REG_SYSTEM_RESET,
				     HX_VAL_SYSTEM_RESET);
	if (ret)
		goto out_free;

	ret = hx83102e_sense_off(ts, false);
	if (ret)
		goto out_free;

	for (retry = 0; retry < 3; retry++) {
		ret = hx83102e_reg_write(ts, parts[0].sram_addr,
					 &data[parts[0].fw_addr],
					 parts[0].write_size);
		if (ret)
			goto out_free;

		ret = hx83102e_hw_crc(ts, parts[0].sram_addr,
				      parts[0].write_size, &crc_hw);
		if (ret)
			goto out_free;

		if (crc_hw == 0)
			break;

		dev_warn(dev, "ISRAM HW CRC mismatch (0x%08x), retry %d\n",
			 crc_hw, retry + 1);
	}
	if (crc_hw != 0) {
		ret = -EIO;
		goto out_free;
	}

	cfg_crc_sw = hx83102e_calc_crc(cfg_buf, cfg_sz);
	for (retry = 0; retry < 3; retry++) {
		ret = hx83102e_reg_write(ts, dsram_base, cfg_buf, cfg_sz);
		if (ret)
			goto out_free;

		ret = hx83102e_hw_crc(ts, dsram_base, cfg_sz, &crc_hw);
		if (ret)
			goto out_free;

		if (crc_hw == cfg_crc_sw)
			break;

		dev_warn(dev,
			 "DSRAM CRC mismatch (hw=0x%08x sw=0x%08x), retry %d\n",
			 crc_hw, cfg_crc_sw, retry + 1);
	}
	if (crc_hw != cfg_crc_sw) {
		ret = -EIO;
		goto out_free;
	}

	kfree(cfg_buf);
	cfg_buf = NULL;

	ret = hx83102e_reg_write_u32(ts, HX_REG_FLASH_RELOAD,
				     HX_VAL_DIS_FLASH_RELOAD);
	if (ret)
		return ret;

	ret = hx83102e_reg_write_u32(ts, HX83102E_REG_RAW_OUT_SEL, 0);
	if (ret)
		return ret;

	for (retry = 0; retry < HX_REG_RETRY_TIMES; retry++) {
		ret = hx83102e_reg_write_u32(ts, HX_REG_SORTING_MODE, 0);
		if (ret)
			return ret;

		usleep_range(1000, 1100);
		ret = hx83102e_reg_read_u32(ts, HX_REG_SORTING_MODE, &val);
		if (ret)
			return ret;

		if ((val & 0xFFFF) == 0)
			break;
	}
	if ((val & 0xFFFF) != 0) {
		dev_err(dev, "Failed to clear sorting mode (0x%08x)\n", val);
		return -EIO;
	}

	ret = hx83102e_reg_write_u32(ts, HX_REG_SET_FRAME, 1);
	if (ret)
		return ret;

	ret = hx83102e_reg_write_u32(ts, HX_REG_2ND_FLASH_RELOAD, 0);
	if (ret)
		return ret;

	ret = hx83102e_reg_write_u32(ts, HX_REG_HAND_BLADE,
				     HX_VAL_HAND_BLADE_EN);
	if (ret)
		return ret;

	ret = hx83102e_interface_on(ts);
	if (ret)
		return ret;

	ret = hx83102e_reg_write_u32(ts, HX_REG_CTRL_FW_ISR, 0);
	if (ret)
		return ret;
	usleep_range(100, 150);

	hx83102e_pin_reset(ts);

	ret = hx83102e_reload_to_active(ts);
	if (ret)
		return ret;

	for (retry = 0; retry < 30; retry++) {
		ret = hx83102e_reg_read_u32(ts, HX_REG_2ND_FLASH_RELOAD, &val);
		if (ret)
			return ret;

		if (val == HX_VAL_RELOAD_DONE)
			break;

		usleep_range(5000, 5500);
	}
	if (val != HX_VAL_RELOAD_DONE)
		dev_warn(dev, "FW reload done marker not set (0x%08x)\n", val);

	hx83102e_reg_read_u32(ts, HX_REG_FW_VER, &fw_ver);
	hx83102e_reg_read_u32(ts, HX_REG_FW_CFG, &fw_cfg);
	hx83102e_reg_read_u32(ts, HX_REG_FW_VENDOR, &fw_vendor);

	dev_info(dev,
		 "HX83102E FW loaded (%s): panel=0x%02x fw=0x%04x cfg=0x%04x cid=0x%04x\n",
		 ts->fw_name, fw_ver & 0xFF,
		 ((fw_ver >> 8) & 0xFF) << 8 | ((fw_ver >> 16) & 0xFF),
		 ((fw_cfg >> 16) & 0xFF) << 8 | ((fw_cfg >> 24) & 0xFF),
		 ((fw_vendor >> 16) & 0xFF) << 8 | ((fw_vendor >> 24) & 0xFF));

	return 0;

out_free:
	kfree(cfg_buf);
	return ret;
}

static void hx83102e_fw_work_fn(struct work_struct *work)
{
	struct hx83102e_ts *ts = container_of(work, struct hx83102e_ts,
					      fw_work.work);
	struct device *dev = &ts->spi->dev;
	const struct firmware *fw;
	u8 *cached;
	int ret;

	ret = request_firmware(&fw, ts->fw_name, dev);
	if (ret < 0) {
		if (ts->fw_retries < HX_BOOT_FW_MAX_RETRIES) {
			ts->fw_retries++;
			dev_dbg(dev, "Deferring FW load (%s), retry %u/%u\n",
				ts->fw_name, ts->fw_retries,
				HX_BOOT_FW_MAX_RETRIES);
			schedule_delayed_work(&ts->fw_work,
					      msecs_to_jiffies(HX_BOOT_FW_RETRY_MS));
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
		ret = hx83102e_download_fw_locked(ts, ts->fw_data, ts->fw_size);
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

static void hx83102e_release_all_touches(struct hx83102e_ts *ts)
{
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

static bool hx83102e_buf_all_eq(const u8 *buf, size_t len, u8 val)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (buf[i] != val)
			return false;
	}
	return true;
}

static irqreturn_t hx83102e_irq_handler(int irq, void *dev_id)
{
	struct hx83102e_ts *ts = dev_id;
	struct device *dev = &ts->spi->dev;
	u8 buf[HX_EVENT_READ_LEN];
	u8 drain[HX_EVENT_DRAIN_LEN - HX_EVENT_READ_LEN];
	unsigned int sum = 0;
	unsigned int zero_cnt = 0;
	u8 raw_data_sel, num_points;
	int i, ret;

	mutex_lock(&ts->lock);

	if (!ts->fw_ready || ts->suspended)
		goto out_unlock;

	ret = hx83102e_bus_read(ts, HX_AHB_ADDR_EVENT_STACK, buf, sizeof(buf));
	if (ret) {
		dev_err_ratelimited(dev, "Failed to read event stack: %d\n", ret);
		goto out_unlock;
	}

	for (i = 0; i < HX_EVENT_BASE_LEN; i++) {
		sum += buf[i];
		if (buf[i] == 0)
			zero_cnt++;
	}

	if ((sum & 0xFF) != 0 || zero_cnt == HX_EVENT_BASE_LEN) {
		if (hx83102e_buf_all_eq(buf, HX_EVENT_BASE_LEN, 0xED)) {
			dev_info_ratelimited(dev,
					     "ED event detected, reloading active state\n");
			hx83102e_reload_to_active(ts);
		} else if (hx83102e_buf_all_eq(buf, HX_EVENT_BASE_LEN, 0xEB) ||
			   hx83102e_buf_all_eq(buf, HX_EVENT_BASE_LEN, 0xEC) ||
			   hx83102e_buf_all_eq(buf, HX_EVENT_BASE_LEN, 0xEE)) {
			dev_warn_ratelimited(dev,
					     "Exception event (0x%02x), reloading FW\n",
					     buf[0]);
			if (ts->fw_data) {
				hx83102e_download_fw_locked(ts, ts->fw_data,
							    ts->fw_size);
				hx83102e_release_all_touches(ts);
			}
		} else {
			dev_dbg_ratelimited(dev,
					    "Bad event checksum (sum=0x%02x zeros=%u)\n",
					    sum & 0xFF, zero_cnt);
		}
		goto out_unlock;
	}

	raw_data_sel = (buf[HX_EVENT_POINT_CNT_OFF] >> 4) & 0x0F;
	if (raw_data_sel != 0x0F && raw_data_sel != 0x00) {
		hx83102e_bus_read(ts, HX_AHB_ADDR_EVENT_STACK, drain,
				  sizeof(drain));
		goto out_unlock;
	}

	num_points = (buf[HX_EVENT_POINT_CNT_OFF] == 0xFF) ?
		     0 : (buf[HX_EVENT_POINT_CNT_OFF] & 0x0F);

	if (num_points > 0) {
		for (i = 0; i < HX_MAX_POINTS; i++) {
			u16 x = get_unaligned_be16(&buf[i * 4]);
			u16 y = get_unaligned_be16(&buf[i * 4 + 2]);
			u8 w = buf[40 + i];
			u8 maj = buf[HX_EVENT_BASE_LEN + i * 2];
			u8 min = buf[HX_EVENT_BASE_LEN + i * 2 + 1];

			if (x == HX_INVALID_COORD || y == HX_INVALID_COORD ||
			    x > ts->props.max_x || y > ts->props.max_y)
				continue;

			input_mt_slot(ts->input_dev, i);
			input_mt_report_slot_state(ts->input_dev,
						   MT_TOOL_FINGER, true);
			touchscreen_report_pos(ts->input_dev, &ts->props,
					       x, y, true);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR,
					 maj ? maj : w);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MINOR,
					 min ? min : w);
			input_report_abs(ts->input_dev, ABS_MT_WIDTH_MAJOR, w);
		}
	}

	hx83102e_release_all_touches(ts);

out_unlock:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static void hx83102e_resume_work_fn(struct work_struct *work)
{
	struct hx83102e_ts *ts = container_of(work, struct hx83102e_ts,
					      resume_work.work);
	int ret;

	mutex_lock(&ts->lock);
	ts->suspended = false;

	if (ts->fw_data) {
		ret = hx83102e_download_fw_locked(ts, ts->fw_data, ts->fw_size);
		if (ret == 0) {
			ts->fw_ready = true;
			hx83102e_release_all_touches(ts);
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

static void hx83102e_cleanup(void *data)
{
	struct hx83102e_ts *ts = data;

	cancel_delayed_work_sync(&ts->fw_work);
	cancel_delayed_work_sync(&ts->resume_work);
	kvfree(ts->fw_data);
	ts->fw_data = NULL;
}

static int hx83102e_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct hx83102e_ts *ts;
	const char *fw_name;
	unsigned long irq_flags;
	int ret;

	fw_name = hx83102e_select_fw_name(dev);
	if (IS_ERR(fw_name))
		return PTR_ERR(fw_name);

	if (spi->controller->flags & SPI_CONTROLLER_HALF_DUPLEX) {
		dev_err(dev, "Full-duplex SPI controller required\n");
		return -EIO;
	}

	spi->bits_per_word = 8;
	spi->mode |= SPI_MODE_3;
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

	ts->tx_buf = devm_kmalloc(dev, HX_MAX_WRITE_SZ + 6, GFP_KERNEL);
	ts->rx_buf = devm_kmalloc(dev, HX_MAX_READ_SZ + 3, GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf)
		return -ENOMEM;

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "Failed to get reset GPIO\n");

	ret = hx83102e_detect(ts);
	if (ret)
		return ret;

	ts->input_dev = devm_input_allocate_device(dev);
	if (!ts->input_dev)
		return -ENOMEM;

	ts->input_dev->name = "Himax HX83102E Touchscreen";
	ts->input_dev->id.bustype = BUS_SPI;

	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X,
			     0, HX_DEFAULT_MAX_X - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y,
			     0, HX_DEFAULT_MAX_Y - 1, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(ts->input_dev, true, &ts->props);
	if (!ts->props.max_x)
		ts->props.max_x = input_abs_get_max(ts->input_dev,
						    ABS_MT_POSITION_X);
	if (!ts->props.max_y)
		ts->props.max_y = input_abs_get_max(ts->input_dev,
						    ABS_MT_POSITION_Y);

	ret = input_mt_init_slots(ts->input_dev, HX_MAX_POINTS,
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
					hx83102e_irq_handler, irq_flags,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request IRQ %d\n",
				     spi->irq);

	INIT_DELAYED_WORK(&ts->fw_work, hx83102e_fw_work_fn);
	INIT_DELAYED_WORK(&ts->resume_work, hx83102e_resume_work_fn);

	ret = devm_add_action_or_reset(dev, hx83102e_cleanup, ts);
	if (ret)
		return ret;

	schedule_delayed_work(&ts->fw_work,
			      msecs_to_jiffies(HX_BOOT_FW_DELAY_MS));

	return 0;
}

static int hx83102e_pm_suspend(struct device *dev)
{
	struct hx83102e_ts *ts = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&ts->fw_work);
	cancel_delayed_work_sync(&ts->resume_work);

	mutex_lock(&ts->lock);
	ts->suspended = true;
	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	hx83102e_release_all_touches(ts);
	mutex_unlock(&ts->lock);

	return 0;
}

static void hx83102e_pm_complete(struct device *dev)
{
	struct hx83102e_ts *ts = dev_get_drvdata(dev);

	schedule_delayed_work(&ts->resume_work,
			      msecs_to_jiffies(HX_RESUME_DELAY_MS));
}

static const struct dev_pm_ops hx83102e_pm_ops = {
	.suspend = pm_sleep_ptr(hx83102e_pm_suspend),
	.complete = pm_sleep_ptr(hx83102e_pm_complete),
};

static const struct spi_device_id hx83102e_spi_id[] = {
	{ "hx83102e-spi", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(spi, hx83102e_spi_id);

static const struct of_device_id hx83102e_of_match[] = {
	{ .compatible = "himax,hx83102e-spi" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, hx83102e_of_match);

static struct spi_driver hx83102e_spi_driver = {
	.driver = {
		.name = "himax-hx83102e-spi",
		.of_match_table = hx83102e_of_match,
		.pm = pm_sleep_ptr(&hx83102e_pm_ops),
	},
	.id_table = hx83102e_spi_id,
	.probe = hx83102e_spi_probe,
};
module_spi_driver(hx83102e_spi_driver);

MODULE_DESCRIPTION("Himax HX83102E SPI Zero-Flash Touchscreen Driver");
MODULE_LICENSE("GPL");
