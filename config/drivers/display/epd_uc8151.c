/*
 * Copyright (c) 2023 XiNGRZ
 * SPDX-License-Identifier: MIT
 *
 * UC8151 系列电子纸控制器驱动（C 屏专用）
 *
 * 适用面板：SE0290NQP35-MNG-A0（128 x 296，四线 SPI）
 * 寄存器与时序完全对齐厂家示例（墨水屏_HW/ink.txt）：
 *   0x00 面板设置(0xF7,0x09) / 0x01 / 0x03 / 0x06 / 0x30 / 0x60 /
 *   0x82 VCOM / 0xE3 / 0x41 / 0x61 分辨率(0x80,0x01,0x28=128x296) /
 *   0x65 / 0x50(0xB7 首帧, 0xD7 后续)
 *   数据写 0x13，波形写 0x20~0x24(各 56 字节)，刷新 0x17/0xA5
 *
 * 关键差异（相对原 SSD1680）：
 *   - BUSY 忙电平为低电平（厂家 while(BUSY==0) 表示忙），DT 中应配 ACTIVE_LOW；
 *   - 波形不是片内 OTP，而是每帧刷新前显式上传 5 组 56 字节 LUT；
 *   - 数据流为“行优先”：每行 128 像素 = 16 字节，共 296 行，1=白 0=黑；
 *   - 无 RAM 窗口寻址，每次刷新整帧传输 4736 字节。
 */

#define DT_DRV_COMPAT zmk_epd_uc8151

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>

#ifdef CONFIG_HW75_EPD_UC8151_DIAG
#include <zephyr/drivers/led_strip_remap.h>
#endif

#include <zephyr/devicetree.h>

/*
 * 整个驱动以“设备树中是否存在 zmk,epd-uc8151 节点”为编译条件：
 * A/B 版本没有该节点，本文件编译为空，产物完全不受影响。
 */
#if DT_HAS_COMPAT_STATUS_OKAY(zmk_epd_uc8151)

LOG_MODULE_REGISTER(epd_uc8151);

#define UC8151_LUT_LEN		56
#define UC8151_BUSY_TIMEOUT_MS	6000

/* 面板数据流大小：width(296 行) * height/8(每行 16 字节) = 4736 字节 */
#define UC8151_FB_SIZE(n)	(DT_INST_PROP(n, width) * (DT_INST_PROP(n, height) / 8))

/* ---------------- 全刷（GC）波形，来自厂家示例 ---------------- */
static const uint8_t lut_r20_gc[UC8151_LUT_LEN] = {
	0x01, 0x00, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r21_gc[UC8151_LUT_LEN] = {
	0x01, 0x60, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r22_gc[UC8151_LUT_LEN] = {
	0x01, 0x60, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r23_gc[UC8151_LUT_LEN] = {
	0x01, 0x50, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r24_gc[UC8151_LUT_LEN] = {
	0x01, 0x90, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

/* ---------------- 局刷（DU）波形，来自厂家示例 ---------------- */
static const uint8_t lut_r20_du[UC8151_LUT_LEN] = {
	0x01, 0x00, 0x14, 0x01, 0x01, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r21_du[UC8151_LUT_LEN] = {
	0x01, 0x20, 0x14, 0x01, 0x01, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r22_du[UC8151_LUT_LEN] = {
	0x01, 0x80, 0x14, 0x01, 0x01, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r23_du[UC8151_LUT_LEN] = {
	0x01, 0x40, 0x14, 0x01, 0x01, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t lut_r24_du[UC8151_LUT_LEN] = {
	0x01, 0x40, 0x14, 0x01, 0x01, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

struct uc8151_config {
	struct spi_dt_spec bus;
	struct gpio_dt_spec dc_gpio;
	struct gpio_dt_spec busy_gpio;
	struct gpio_dt_spec reset_gpio;
	uint16_t width;	 /* 296：面板行数 */
	uint16_t height; /* 128：每行像素数 */
};

struct uc8151_data {
	uint8_t *fb;
	uint8_t lut_flag;	/* 0/1：交替使用 R22/R23 抑制残影（与厂家一致） */
	bool first_refresh_done;/* false 时首帧用 0xB7（上电首刷） */
	bool blanking;
	int init_result;	/* 上电初始化结果，供 STATUS 灯诊断使用 */
};

/* ---------------- 底层 SPI 读写 ---------------- */

static int uc8151_write_cmd(const struct device *dev, uint8_t cmd,
			    const uint8_t *data, size_t len)
{
	const struct uc8151_config *config = dev->config;
	struct spi_buf buf = {.buf = &cmd, .len = sizeof(cmd)};
	struct spi_buf_set buf_set = {.buffers = &buf, .count = 1};
	int err;

	/* D/C 为 ACTIVE_LOW：逻辑 1 = 物理低 = 命令 */
	err = gpio_pin_set_dt(&config->dc_gpio, 1);
	if (err < 0) {
		return err;
	}

	err = spi_write_dt(&config->bus, &buf_set);
	if (err < 0) {
		return err;
	}

	if (data != NULL && len > 0U) {
		buf.buf = (void *)data;
		buf.len = len;

		err = gpio_pin_set_dt(&config->dc_gpio, 0);
		if (err < 0) {
			return err;
		}

		err = spi_write_dt(&config->bus, &buf_set);
		if (err < 0) {
			return err;
		}
	}

	return 0;
}

static int uc8151_write_u8(const struct device *dev, uint8_t cmd, uint8_t data)
{
	return uc8151_write_cmd(dev, cmd, &data, 1);
}

/* BUSY 忙电平为低：DT 使用 ACTIVE_LOW，故逻辑 1 表示忙 */
static int uc8151_busy_wait(const struct device *dev, int32_t timeout_ms)
{
	const struct uc8151_config *config = dev->config;
	const int64_t deadline = k_uptime_get() + timeout_ms;

	while (gpio_pin_get_dt(&config->busy_gpio) == 1) {
		if (k_uptime_get() > deadline) {
			LOG_ERR("uc8151: BUSY 等待超时（%d ms）", timeout_ms);
			return -EIO;
		}
		k_msleep(10);
	}

	return 0;
}

static int uc8151_reset(const struct device *dev)
{
	const struct uc8151_config *config = dev->config;
	int err;

	/* 厂家时序（物理电平）：高 10ms -> 低 100ms(复位有效) -> 高 100ms(释放)。
	 * RESET 为 ACTIVE_LOW：逻辑 0=物理高(释放)、逻辑 1=物理低(复位有效)，
	 * 故逻辑序列为 0 -> 1 -> 0，结束时必须停在释放态(物理高)。 */
	err = gpio_pin_set_dt(&config->reset_gpio, 0);
	if (err < 0) {
		return err;
	}
	k_msleep(10);

	err = gpio_pin_set_dt(&config->reset_gpio, 1);
	if (err < 0) {
		return err;
	}
	k_msleep(100);

	err = gpio_pin_set_dt(&config->reset_gpio, 0);
	if (err < 0) {
		return err;
	}
	k_msleep(100);

	return 0;
}

/* ---------------- 波形上传（0x20~0x24，各 56 字节） ---------------- */

static void uc8151_lut_upload(const struct device *dev, bool full)
{
	const uint8_t *r20 = full ? lut_r20_gc : lut_r20_du;
	const uint8_t *r21 = full ? lut_r21_gc : lut_r21_du;
	const uint8_t *r22 = full ? lut_r22_gc : lut_r22_du;
	const uint8_t *r23 = full ? lut_r23_gc : lut_r23_du;
	const uint8_t *r24 = full ? lut_r24_gc : lut_r24_du;
	struct uc8151_data *data = dev->data;

	uc8151_write_cmd(dev, 0x20, r20, UC8151_LUT_LEN);
	uc8151_write_cmd(dev, 0x21, r21, UC8151_LUT_LEN);
	uc8151_write_cmd(dev, 0x24, r24, UC8151_LUT_LEN);

	/* 厂家每帧在 R22/R23 之间交替，抑制电泳残影 */
	if (data->lut_flag == 0U) {
		uc8151_write_cmd(dev, 0x22, r22, UC8151_LUT_LEN);
		uc8151_write_cmd(dev, 0x23, r23, UC8151_LUT_LEN);
		data->lut_flag = 1U;
	} else {
		uc8151_write_cmd(dev, 0x22, r23, UC8151_LUT_LEN);
		uc8151_write_cmd(dev, 0x23, r22, UC8151_LUT_LEN);
		data->lut_flag = 0U;
	}
}

/* ---------------- 初始化 + 刷新 ---------------- */

static int uc8151_init_sequence(const struct device *dev)
{
	/* 以下寄存器值与顺序完全取自厂家 EPD_init() */
	static const uint8_t ps0[2] = {0xF7, 0x09};
	static const uint8_t d01[5] = {0x03, 0x00, 0x3F, 0x3F, 0x03};
	static const uint8_t d06[3] = {0x27, 0x27, 0x2F};
	static const uint8_t d61[3] = {0x80, 0x01, 0x28}; /* 128 x 296 */
	static const uint8_t d65[3] = {0x00, 0x00, 0x00};
	int err;

	err = uc8151_write_cmd(dev, 0x00, ps0, sizeof(ps0));
	if (err < 0) {
		return err;
	}

	err = uc8151_write_cmd(dev, 0x01, d01, sizeof(d01));
	if (err < 0) {
		return err;
	}

	err = uc8151_write_u8(dev, 0x03, 0x00);
	if (err < 0) {
		return err;
	}

	err = uc8151_write_cmd(dev, 0x06, d06, sizeof(d06));
	if (err < 0) {
		return err;
	}

	err = uc8151_write_u8(dev, 0x30, 0x0C);
	if (err < 0) {
		return err;
	}

	err = uc8151_write_u8(dev, 0x60, 0x22);
	if (err < 0) {
		return err;
	}

	err = uc8151_write_u8(dev, 0x82, 0x00); /* VCOM */
	if (err < 0) {
		return err;
	}

	err = uc8151_write_u8(dev, 0xE3, 0x00);
	if (err < 0) {
		return err;
	}

	err = uc8151_write_u8(dev, 0x41, 0x00);
	if (err < 0) {
		return err;
	}

	err = uc8151_write_cmd(dev, 0x61, d61, sizeof(d61));
	if (err < 0) {
		return err;
	}

	err = uc8151_write_cmd(dev, 0x65, d65, sizeof(d65));
	if (err < 0) {
		return err;
	}

	/* 上电首帧标志 0xB7 */
	return uc8151_write_u8(dev, 0x50, 0xB7);
}

/*
 * 整帧刷新：发送 4736 字节数据 -> 上传波形 -> 0x17/0xA5 触发 -> 等待 BUSY 释放
 */
static int uc8151_refresh(const struct device *dev, bool full)
{
	const struct uc8151_config *config = dev->config;
	struct uc8151_data *data = dev->data;
	int err;

	/* 非首帧统一使用 0xD7（与厂家 PIC_display_* 一致） */
	if (data->first_refresh_done) {
		err = uc8151_write_u8(dev, 0x50, 0xD7);
		if (err < 0) {
			return err;
		}
	}

	err = uc8151_write_cmd(dev, 0x13, data->fb,
			       (size_t)config->width * (config->height / 8));
	if (err < 0) {
		return err;
	}

	uc8151_lut_upload(dev, full);

	err = uc8151_write_u8(dev, 0x17, 0xA5);
	if (err < 0) {
		return err;
	}

	err = uc8151_busy_wait(dev, UC8151_BUSY_TIMEOUT_MS);
	if (err < 0) {
		return err;
	}

	data->first_refresh_done = true;

	return 0;
}

static void uc8151_fill(struct uc8151_data *data, uint16_t width, uint16_t height,
			uint8_t value)
{
	memset(data->fb, value, (size_t)width * (height / 8));
}

/*
 * 刷图前置全白：把帧缓存清成全白(0xFF)并做一次 GC 全刷。
 * 用于“每次上位机刷图前先刷全白、再刷目标图”的逻辑。
 * 注意：本函数会覆盖帧缓存——
 *   全刷路径：随后的 display_write 会重新写入整帧目标图；
 *   局刷路径：随后只写入目标区域，其余像素保持全白。
 */
static int uc8151_white_prepass(const struct device *dev)
{
	const struct uc8151_config *config = dev->config;
	struct uc8151_data *data = dev->data;

	uc8151_fill(data, config->width, config->height, 0xFF);
	return uc8151_refresh(dev, true);
}

/* ---------------- display API ---------------- */

static int uc8151_blanking_on(const struct device *dev)
{
	struct uc8151_data *data = dev->data;

	data->blanking = true;

	/* 全刷路径：上位机刷图前先刷一帧全白，目标图在 blanking_off 时刷新 */
	return uc8151_white_prepass(dev);
}

static int uc8151_blanking_off(const struct device *dev)
{
	struct uc8151_data *data = dev->data;

	if (!data->blanking) {
		return 0;
	}

	data->blanking = false;
	return uc8151_refresh(dev, true);
}

static int uc8151_write(const struct device *dev, const uint16_t x, const uint16_t y,
			const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct uc8151_config *config = dev->config;
	struct uc8151_data *data = dev->data;
	const uint8_t *src = buf;
	const uint16_t bpl = config->height / 8; /* 每行字节数：128/8 = 16 */
	const uint16_t cols = desc->height / 8;	 /* 本次写入覆盖的字节列数 */
	int err;

	if (desc->pitch != desc->width) {
		LOG_ERR("不支持非紧凑 pitch");
		return -ENOTSUP;
	}

	if ((y % 8U) != 0U) {
		LOG_ERR("y 坐标必须是 8 的倍数");
		return -EINVAL;
	}

	if ((x + desc->width) > config->width ||
	    (y + desc->height) > config->height) {
		LOG_ERR("写入区域越界");
		return -EINVAL;
	}

	if (!data->blanking) {
		/* 局刷路径：上位机刷图前先刷一帧全白，再 DU 刷目标区域。
		 * 全刷路径的前置全白已在 blanking_on 中完成，这里不重复。 */
		err = uc8151_white_prepass(dev);
		if (err < 0) {
			return err;
		}
	}

	/*
	 * 上游 eink-sw-rotate 包装输出的缓冲为“字节列优先”：
	 *   index = line_off + width * byte_off
	 * 而本面板数据流为“行优先”：
	 *   index = line * bpl + byte
	 * 此处做一次转置写入内部帧缓存。
	 */
	for (uint16_t b = 0; b < cols; b++) {
		for (uint16_t i = 0; i < desc->width; i++) {
			const uint16_t line = x + i;
			const uint16_t byte = (y / 8U) + b;

			data->fb[(size_t)line * bpl + byte] =
				src[i + (size_t)desc->width * b];
		}
	}

	if (data->blanking) {
		/* 全刷路径：等 blanking_off 时统一刷新 */
		return 0;
	}

	/* 局刷路径（partial）：写入后立即用 DU 波形刷新 */
	err = uc8151_refresh(dev, false);
	return err;
}

static int uc8151_read(const struct device *dev, const uint16_t x, const uint16_t y,
		       const struct display_buffer_descriptor *desc, void *buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(x);
	ARG_UNUSED(y);
	ARG_UNUSED(desc);
	ARG_UNUSED(buf);
	return -ENOTSUP;
}

static void *uc8151_get_framebuffer(const struct device *dev)
{
	return dev->data ? ((struct uc8151_data *)dev->data)->fb : NULL;
}

static int uc8151_set_brightness(const struct device *dev, const uint8_t brightness)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(brightness);
	return -ENOTSUP;
}

static int uc8151_set_contrast(const struct device *dev, const uint8_t contrast)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(contrast);
	return -ENOTSUP;
}

static void uc8151_get_capabilities(const struct device *dev,
				    struct display_capabilities *caps)
{
	const struct uc8151_config *config = dev->config;

	memset(caps, 0, sizeof(*caps));
	caps->x_resolution = config->width;
	caps->y_resolution = config->height;
	caps->supported_pixel_formats = PIXEL_FORMAT_MONO10;
	caps->current_pixel_format = PIXEL_FORMAT_MONO10;
	caps->screen_info = SCREEN_INFO_MONO_VTILED | SCREEN_INFO_MONO_MSB_FIRST |
			    SCREEN_INFO_EPD;
}

static int uc8151_set_pixel_format(const struct device *dev,
				   const enum display_pixel_format pixel_format)
{
	ARG_UNUSED(dev);
	return (pixel_format == PIXEL_FORMAT_MONO10) ? 0 : -ENOTSUP;
}

static int uc8151_set_orientation(const struct device *dev,
				  const enum display_orientation orientation)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(orientation);
	return -ENOTSUP;
}

static const struct display_driver_api uc8151_api = {
	.blanking_on = uc8151_blanking_on,
	.blanking_off = uc8151_blanking_off,
	.write = uc8151_write,
	.read = uc8151_read,
	.get_framebuffer = uc8151_get_framebuffer,
	.set_brightness = uc8151_set_brightness,
	.set_contrast = uc8151_set_contrast,
	.get_capabilities = uc8151_get_capabilities,
	.set_pixel_format = uc8151_set_pixel_format,
	.set_orientation = uc8151_set_orientation,
};

static int uc8151_init(const struct device *dev)
{
	const struct uc8151_config *config = dev->config;
	struct uc8151_data *data = dev->data;
	int err;

	if (!spi_is_ready(&config->bus)) {
		LOG_ERR("SPI 总线未就绪");
		data->init_result = -ENODEV;
		return -ENODEV;
	}

	if (!device_is_ready(config->reset_gpio.port) ||
	    !device_is_ready(config->dc_gpio.port) ||
	    !device_is_ready(config->busy_gpio.port)) {
		LOG_ERR("GPIO 设备未就绪");
		data->init_result = -ENODEV;
		return -ENODEV;
	}

	/* 与 ssd16xx 一致：显式配置引脚方向。RESET/DC 为 ACTIVE_LOW，
	 * GPIO_OUTPUT_INACTIVE = 物理高电平（复位释放 / 数据态空闲）；BUSY 为输入。 */
	err = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_INACTIVE);
	if (err < 0) {
		data->init_result = err;
		return err;
	}

	err = gpio_pin_configure_dt(&config->dc_gpio, GPIO_OUTPUT_INACTIVE);
	if (err < 0) {
		data->init_result = err;
		return err;
	}

	err = gpio_pin_configure_dt(&config->busy_gpio, GPIO_INPUT);
	if (err < 0) {
		data->init_result = err;
		return err;
	}

	data->blanking = false;
	data->lut_flag = 0;
	data->first_refresh_done = false;

	/* 上电：复位 -> 初始化 -> 全白全刷，保证开机即白屏 */
	err = uc8151_reset(dev);
	if (err < 0) {
		data->init_result = err;
		return err;
	}

	err = uc8151_init_sequence(dev);
	if (err < 0) {
		data->init_result = err;
		return err;
	}

	uc8151_fill(data, config->width, config->height, 0xFF);

	err = uc8151_refresh(dev, true);
	if (err < 0) {
		LOG_ERR("上电全白刷新失败：%d", err);
		data->init_result = err;
		return err;
	}

	data->init_result = 0;
	LOG_INF("uc8151 初始化完成，上电全白");

	return 0;
}

#ifdef CONFIG_HW75_EPD_UC8151_DIAG
/*
 * 无串口诊断：STATUS 指示灯闪烁编码
 *   1 闪 = BUSY 等待超时（面板无响应/升压异常）
 *   2 闪 = SPI/GPIO 初始化失败
 *   3 闪 = 全刷完成（正常，屏幕应为全白）
 */
static int uc8151_diag_blinks = 3;
static int uc8151_diag_step;

static const struct device *uc8151_diag_strip =
	DEVICE_DT_GET(DT_CHOSEN(zmk_underglow));

static void uc8151_diag_work_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(uc8151_diag_work, uc8151_diag_work_fn);

static void uc8151_diag_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	const int cycle = 2 * uc8151_diag_blinks + 2;
	const int pos = uc8151_diag_step % cycle;
	struct led_rgb color = {0};
	bool lit = false;

	if (pos < 2 * uc8151_diag_blinks) {
		if ((pos % 2) == 0) {
			color.r = 48;
			lit = true;
		}
	} else {
		color.g = 48;
		lit = true;
	}

	unsigned int key = irq_lock();
	if (lit) {
		led_strip_remap_set(uc8151_diag_strip, "STATUS", &color);
	} else {
		led_strip_remap_clear(uc8151_diag_strip, "STATUS");
	}
	irq_unlock(key);

	uc8151_diag_step++;
	k_work_reschedule(&uc8151_diag_work, K_MSEC(1000));
}

static int uc8151_diag_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	const struct device *eink = DEVICE_DT_GET(DT_DRV_INST(0));
	struct uc8151_data *data = eink->data;

	if (data->init_result == -EIO) {
		uc8151_diag_blinks = 1; /* BUSY 等待超时 */
	} else if (data->init_result < 0) {
		uc8151_diag_blinks = 2; /* SPI/GPIO 初始化失败 */
	} else {
		uc8151_diag_blinks = 3; /* 全刷完成 */
	}

	k_work_reschedule(&uc8151_diag_work, K_MSEC(500));
	return 0;
}

/* 在 indicator_init（APPLICATION，默认 90）之后启动 */
SYS_INIT(uc8151_diag_init, APPLICATION, 91);
#endif /* CONFIG_HW75_EPD_UC8151_DIAG */

#define UC8151_INIT(n)                                                              \
	static uint8_t uc8151_fb_##n[UC8151_FB_SIZE(n)];                            \
                                                                                    \
	static struct uc8151_data uc8151_data_##n = {                               \
		.fb = uc8151_fb_##n,                                                \
	};                                                                          \
                                                                                    \
	static const struct uc8151_config uc8151_config_##n = {                      \
		.bus = SPI_DT_SPEC_INST_GET(n, SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | \
						   SPI_TRANSFER_MSB, 0),            \
		.dc_gpio = GPIO_DT_SPEC_INST_GET(n, dc_gpios),                      \
		.busy_gpio = GPIO_DT_SPEC_INST_GET(n, busy_gpios),                  \
		.reset_gpio = GPIO_DT_SPEC_INST_GET(n, reset_gpios),                \
		.width = DT_INST_PROP(n, width),                                    \
		.height = DT_INST_PROP(n, height),                                  \
	};                                                                          \
                                                                                    \
	DEVICE_DT_INST_DEFINE(n, uc8151_init, NULL, &uc8151_data_##n,               \
			      &uc8151_config_##n, POST_KERNEL,                       \
			      CONFIG_DISPLAY_INIT_PRIORITY, &uc8151_api);

DT_INST_FOREACH_STATUS_OKAY(UC8151_INIT)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(zmk_epd_uc8151) */
