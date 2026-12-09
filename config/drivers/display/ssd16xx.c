/*
 * Copyright (c) 2022-2023 XiNGRZ
 * Copyright (c) 2022 Andreas Sandberg
 * Copyright (c) 2018-2020 PHYTEC Messtechnik GmbH
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_LEVEL CONFIG_DISPLAY_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ssd16xx);

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/init.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/byteorder.h>

#include <zephyr/display/ssd16xx.h>
#include "ssd16xx_regs.h"

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
#include <zephyr/sys/util.h>
#include <zephyr/drivers/led_strip_remap.h>
#endif

/**
 * SSD16xx compatible EPD controller driver.
 */

#define EPD_PANEL_NUMOF_ROWS_PER_PAGE	8
#define SSD16XX_PANEL_FIRST_PAGE	0
#define SSD16XX_PANEL_FIRST_GATE	0
#define SSD16XX_PIXELS_PER_BYTE		8
#define SSD16XX_DEFAULT_TR_VALUE	25U
#define SSD16XX_TR_SCALE_FACTOR		256U


enum ssd16xx_profile_type {
	SSD16XX_PROFILE_FULL = 0,
	SSD16XX_PROFILE_PARTIAL,
	SSD16XX_NUM_PROFILES,
	SSD16XX_PROFILE_INVALID = SSD16XX_NUM_PROFILES,
};

struct ssd16xx_quirks {
	/* Gates */
	uint16_t max_width;
	/* Sources */
	uint16_t max_height;
	/* Width (bits) of integer type representing an x coordinate */
	uint8_t pp_width_bits;
	/* Width (bits) of integer type representing a y coordinate */
	uint8_t pp_height_bits;

	/*
	 * Device specific flags to be included in
	 * SSD16XX_CMD_UPDATE_CTRL2 for a full refresh.
	 */
	uint8_t ctrl2_full;
	/*
	 * Device specific flags to be included in
	 * SSD16XX_CMD_UPDATE_CTRL2 for a partial refresh.
	 */
	uint8_t ctrl2_partial;
};

struct ssd16xx_data {
#ifdef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
	bool controller_inited;
#endif
#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	/* 调试熔断标志：BUSY 超时后置位，后续命令直接失败，避免启动被永久阻塞 */
	bool bus_fault;
#endif
#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* 无串口诊断：上电全刷结果，由 STATUS 指示灯闪烁编码报告（见文件尾） */
	int diag_init_result;
	bool diag_busy_floating;
	bool diag_refresh_busy;
	/* 全刷触发后等待 BUSY 回低（刷新完成）是否成功：true=刷新完整跑完 */
	bool diag_refresh_completed;
	/* 复位保持/释放窗口内 BUSY 是否曾为高：高=面板对复位有响应（已供电、活着） */
	bool diag_reset_busy_high;
#endif
	bool read_supported;
	uint8_t scan_mode;
	bool blanking_on;
	enum ssd16xx_profile_type profile;
};

struct ssd16xx_dt_array {
	uint8_t *data;
	uint8_t len;
};

struct ssd16xx_profile {
	struct ssd16xx_dt_array lut;
	struct ssd16xx_dt_array gdv;
	struct ssd16xx_dt_array sdv;
	uint8_t vcom;
	uint8_t bwf;
	uint8_t dummy_line;
	uint8_t gate_line_width;

	bool override_vcom;
	bool override_bwf;
	bool override_dummy_line;
	bool override_gate_line_width;
};

struct ssd16xx_config {
	struct spi_dt_spec bus;
	struct gpio_dt_spec dc_gpio;
	struct gpio_dt_spec busy_gpio;
	struct gpio_dt_spec reset_gpio;

	const struct ssd16xx_quirks *quirks;

	struct ssd16xx_dt_array softstart;

	const struct ssd16xx_profile *profiles[SSD16XX_NUM_PROFILES];

	bool orientation;
	uint16_t height;
	uint16_t width;
	uint8_t tssv;
};

#ifdef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
static int ssd16xx_controller_init(const struct device *dev);
#endif

static int ssd16xx_set_profile(const struct device *dev,
			       enum ssd16xx_profile_type type);

static inline void ssd16xx_busy_wait(const struct device *dev)
{
	const struct ssd16xx_config *config = dev->config;
	int pin = gpio_pin_get_dt(&config->busy_gpio);

#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	struct ssd16xx_data *data = dev->data;
	/* GDEY029T94 手册电气特性：Full update time 典型 3s(25°C)。熔断阈值
	 * 必须明显大于全刷耗时，否则刷新即将完成时误熔断(1闪)。取 2× 典型=6s，
	 * 留温度/电压裕量。仅 @C（BUSY_TIMEOUT 仅 C 启用），A/B 无超时不受影响。 */
	const int64_t deadline = k_uptime_get() + 6000;

	/* 熔断已置位则立即返回，避免后续上千条命令每条都等 3 秒 */
	if (data->bus_fault) {
		return;
	}
#endif

	while (pin > 0) {
		__ASSERT(pin >= 0, "Failed to get pin level");
#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
		if (k_uptime_get() > deadline) {
			data->bus_fault = true;
			LOG_ERR("eink diag: BUSY timeout, raw=%d logical=%d, fault latched",
				gpio_pin_get(config->busy_gpio.port,
					     config->busy_gpio.pin), pin);
			return;
		}
#endif
		k_msleep(SSD16XX_BUSY_DELAY);
		pin = gpio_pin_get_dt(&config->busy_gpio);
	}
}

static inline int ssd16xx_write_cmd(const struct device *dev, uint8_t cmd,
				    const uint8_t *data, size_t len)
{
	const struct ssd16xx_config *config = dev->config;
	struct spi_buf buf = {.buf = &cmd, .len = sizeof(cmd)};
	struct spi_buf_set buf_set = {.buffers = &buf, .count = 1};
	int err = 0;

	ssd16xx_busy_wait(dev);

#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	{
		struct ssd16xx_data *data = dev->data;

		if (data->bus_fault) {
			return -EIO;
		}
	}
#endif

	err = gpio_pin_set_dt(&config->dc_gpio, 1);
	if (err < 0) {
		return err;
	}

	err = spi_write_dt(&config->bus, &buf_set);
	if (err < 0) {
		goto spi_out;
	}

	if (data != NULL) {
		buf.buf = (void *)data;
		buf.len = len;

		err = gpio_pin_set_dt(&config->dc_gpio, 0);
		if (err < 0) {
			goto spi_out;
		}

		err = spi_write_dt(&config->bus, &buf_set);
		if (err < 0) {
			goto spi_out;
		}
	}

spi_out:
	spi_release_dt(&config->bus);
	return err;
}

static inline int ssd16xx_write_uint8(const struct device *dev, uint8_t cmd,
				      uint8_t data)
{
	return ssd16xx_write_cmd(dev, cmd, &data, 1);
}

static inline int ssd16xx_read_cmd(const struct device *dev, uint8_t cmd,
				    uint8_t *data, size_t len)
{
	const struct ssd16xx_config *config = dev->config;
	const struct ssd16xx_data *dev_data = dev->data;
	struct spi_buf buf = {.buf = &cmd, .len = sizeof(cmd)};
	struct spi_buf_set buf_set = {.buffers = &buf, .count = 1};
	int err = 0;

	if (!dev_data->read_supported) {
		return -ENOTSUP;
	}

	ssd16xx_busy_wait(dev);

#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	if (dev_data->bus_fault) {
		return -EIO;
	}
#endif

	err = gpio_pin_set_dt(&config->dc_gpio, 1);
	if (err < 0) {
		return err;
	}

	err = spi_write_dt(&config->bus, &buf_set);
	if (err < 0) {
		goto spi_out;
	}

	if (data != NULL) {
		buf.buf = data;
		buf.len = len;

		err = gpio_pin_set_dt(&config->dc_gpio, 0);
		if (err < 0) {
			goto spi_out;
		}

		err = spi_read_dt(&config->bus, &buf_set);
		if (err < 0) {
			goto spi_out;
		}
	}

spi_out:
	spi_release_dt(&config->bus);
	return err;
}

static inline size_t push_x_param(const struct device *dev,
				  uint8_t *data, uint16_t x)
{
	const struct ssd16xx_config *config = dev->config;

	if (config->quirks->pp_width_bits == 8) {
		data[0] = (uint8_t)x;
		return 1;
	}

	if (config->quirks->pp_width_bits == 16) {
		sys_put_le16(sys_cpu_to_le16(x), data);
		return 2;
	}

	LOG_ERR("Unsupported pp_width_bits %u",
		config->quirks->pp_width_bits);
	return 0;
}

static inline size_t push_y_param(const struct device *dev,
				  uint8_t *data, uint16_t y)
{
	const struct ssd16xx_config *config = dev->config;

	if (config->quirks->pp_height_bits == 8) {
		data[0] = (uint8_t)y;
		return 1;
	}

	if (config->quirks->pp_height_bits == 16) {
		sys_put_le16(sys_cpu_to_le16(y), data);
		return 2;
	}

	LOG_ERR("Unsupported pp_height_bitsa %u",
		config->quirks->pp_height_bits);
	return 0;
}



static inline int ssd16xx_set_ram_param(const struct device *dev,
					uint16_t sx, uint16_t ex,
					uint16_t sy, uint16_t ey)
{
	int err;
	uint8_t tmp[4];
	size_t len;

	len  = push_x_param(dev, tmp, sx);
	len += push_x_param(dev, tmp + len, ex);
	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_RAM_XPOS_CTRL, tmp, len);
	if (err < 0) {
		return err;
	}

	len  = push_y_param(dev, tmp, sy);
	len += push_y_param(dev, tmp + len, ey);
	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_RAM_YPOS_CTRL, tmp,	len);
	if (err < 0) {
		return err;
	}

	return 0;
}

static inline int ssd16xx_set_ram_ptr(const struct device *dev, uint16_t x,
				      uint16_t y)
{
	int err;
	uint8_t tmp[2];
	size_t len;

	len = push_x_param(dev, tmp, x);
	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_RAM_XPOS_CNTR, tmp, len);
	if (err < 0) {
		return err;
	}

	len = push_y_param(dev, tmp, y);
	return ssd16xx_write_cmd(dev, SSD16XX_CMD_RAM_YPOS_CNTR, tmp, len);
}

static int ssd16xx_activate(const struct device *dev, uint8_t ctrl2)
{
	int err;

	err = ssd16xx_write_uint8(dev, SSD16XX_CMD_UPDATE_CTRL2, ctrl2);
	if (err < 0) {
		return err;
	}

	return ssd16xx_write_cmd(dev, SSD16XX_CMD_MASTER_ACTIVATION, NULL, 0);
}

static int ssd16xx_update_display(const struct device *dev)
{
	const struct ssd16xx_config *config = dev->config;
	const struct ssd16xx_data *data = dev->data;
	const struct ssd16xx_profile *p = config->profiles[data->profile];
	const struct ssd16xx_quirks *quirks = config->quirks;
	const bool load_lut = !p || p->lut.len == 0;
	const bool load_temp = load_lut && config->tssv;
	const bool partial = data->profile == SSD16XX_PROFILE_PARTIAL;
	const uint8_t update_cmd =
		SSD16XX_CTRL2_ENABLE_CLK |
		SSD16XX_CTRL2_ENABLE_ANALOG |
		(load_lut ? SSD16XX_CTRL2_LOAD_LUT : 0) |
		(load_temp ? SSD16XX_CTRL2_LOAD_TEMPERATURE : 0) |
		(partial ? quirks->ctrl2_partial : quirks->ctrl2_full) |
		SSD16XX_CTRL2_DISABLE_ANALOG |
		SSD16XX_CTRL2_DISABLE_CLK;

	return ssd16xx_activate(dev, update_cmd);
}

static int ssd16xx_blanking_off(const struct device *dev)
{
	struct ssd16xx_data *data = dev->data;

	if (data->blanking_on) {
		data->blanking_on = false;
		return ssd16xx_update_display(dev);
	}

	return 0;
}

static int ssd16xx_blanking_on(const struct device *dev)
{
	struct ssd16xx_data *data = dev->data;

	if (!data->blanking_on) {
		if (ssd16xx_set_profile(dev, SSD16XX_PROFILE_FULL)) {
			return -EIO;
		}
	}

	data->blanking_on = true;

	return 0;
}

static int ssd16xx_set_window(const struct device *dev,
			      const uint16_t x, const uint16_t y,
			      const struct display_buffer_descriptor *desc)
{
	const struct ssd16xx_config *config = dev->config;
	const struct ssd16xx_data *data = dev->data;
	int err;
	uint16_t x_start;
	uint16_t x_end;
	uint16_t y_start;
	uint16_t y_end;
	uint16_t panel_h = config->height -
			   config->height % EPD_PANEL_NUMOF_ROWS_PER_PAGE;

	if (desc->pitch < desc->width) {
		LOG_ERR("Pitch is smaller than width");
		return -EINVAL;
	}

	if (desc->pitch > desc->width) {
		LOG_ERR("Unsupported mode");
		return -ENOTSUP;
	}

	if ((y + desc->height) > panel_h) {
		LOG_ERR("Buffer out of bounds (height)");
		return -EINVAL;
	}

	if ((x + desc->width) > config->width) {
		LOG_ERR("Buffer out of bounds (width)");
		return -EINVAL;
	}

	if ((desc->height % EPD_PANEL_NUMOF_ROWS_PER_PAGE) != 0U) {
		LOG_ERR("Buffer height not multiple of %d",
				EPD_PANEL_NUMOF_ROWS_PER_PAGE);
		return -EINVAL;
	}

	if ((y % EPD_PANEL_NUMOF_ROWS_PER_PAGE) != 0U) {
		LOG_ERR("Y coordinate not multiple of %d",
				EPD_PANEL_NUMOF_ROWS_PER_PAGE);
		return -EINVAL;
	}

	switch (data->scan_mode) {
	case SSD16XX_DATA_ENTRY_XIYDY:
		x_start = y / SSD16XX_PIXELS_PER_BYTE;
		x_end = (y + desc->height - 1) / SSD16XX_PIXELS_PER_BYTE;
		y_start = (x + desc->width - 1);
		y_end = x;
		break;

	case SSD16XX_DATA_ENTRY_XDYIY:
		x_start = (panel_h - 1 - y) / SSD16XX_PIXELS_PER_BYTE;
		x_end = (panel_h - 1 - (y + desc->height - 1)) /
			SSD16XX_PIXELS_PER_BYTE;
		y_start = x;
		y_end = (x + desc->width - 1);
		break;
	default:
		return -EINVAL;
	}

	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_ENTRY_MODE,
				&data->scan_mode, sizeof(data->scan_mode));
	if (err < 0) {
		return err;
	}

	err = ssd16xx_set_ram_param(dev, x_start, x_end, y_start, y_end);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_set_ram_ptr(dev, x_start, y_start);
	if (err < 0) {
		return err;
	}

	return 0;
}

static int ssd16xx_write(const struct device *dev, const uint16_t x,
			 const uint16_t y,
			 const struct display_buffer_descriptor *desc,
			 const void *buf)
{
	const struct ssd16xx_config *config = dev->config;
	const struct ssd16xx_data *data = dev->data;
	const bool have_partial_refresh =
		config->profiles[SSD16XX_PROFILE_PARTIAL] != NULL;
#ifdef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
	const bool partial_refresh = data->controller_inited &&
				     !data->blanking_on && have_partial_refresh;
#else
	const bool partial_refresh = !data->blanking_on && have_partial_refresh;
#endif
	const size_t buf_len = MIN(desc->buf_size,
				   desc->height * desc->width / 8);
	int err;

	if (buf == NULL || buf_len == 0U) {
		LOG_ERR("Display buffer is not available");
		return -EINVAL;
	}

#ifdef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
	if (!data->controller_inited) {
		ssd16xx_controller_init(dev);
	}
#endif

	if (partial_refresh) {
		/*
		 * Request the partial profile. This operation becomes
		 * a no-op if the profile is already active.
		 */
		err = ssd16xx_set_profile(dev, SSD16XX_PROFILE_PARTIAL);
		if (err < 0) {
			return -EIO;
		}
	}

	err = ssd16xx_set_window(dev, x, y, desc);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_WRITE_RAM, (uint8_t *)buf,
				buf_len);
	if (err < 0) {
		return err;
	}

	if (!data->blanking_on) {
		err = ssd16xx_update_display(dev);
		if (err < 0) {
			return err;
		}
	}

	if (data->blanking_on && have_partial_refresh) {
		/*
		 * We will trigger a full refresh when blanking is
		 * turned off. The controller won't keep track of the
		 * old frame buffer, which is needed to perform a
		 * partial update, when this happens. Maintain the old
		 * frame buffer manually here to make sure future
		 * partial updates will work as expected.
		 */
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_WRITE_RED_RAM,
					(uint8_t *)buf, buf_len);
		if (err < 0) {
			return err;
		}
	} else if (partial_refresh) {
		/*
		 * We just performed a partial refresh. After the
		 * refresh, the controller swaps the black/red buffers
		 * containing the current and new image. We need to
		 * perform a second write here to ensure that future
		 * updates work on an up-to-date framebuffer.
		 */
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_WRITE_RAM,
					(uint8_t *)buf, buf_len);
		if (err < 0) {
			return err;
		}
	}

	return 0;
}

int ssd16xx_read_ram(const struct device *dev, enum ssd16xx_ram ram_type,
		     const uint16_t x, const uint16_t y,
		     const struct display_buffer_descriptor *desc,
		     void *buf)
{
	const struct ssd16xx_data *data = dev->data;
	const size_t buf_len = MIN(desc->buf_size,
				   desc->height * desc->width / 8);
	int err;
	uint8_t ram_ctrl;

	if (!data->read_supported) {
		return -ENOTSUP;
	}

	switch (ram_type) {
	case SSD16XX_RAM_BLACK:
		ram_ctrl = SSD16XX_RAM_READ_CTRL_BLACK;
		break;

	case SSD16XX_RAM_RED:
		ram_ctrl = SSD16XX_RAM_READ_CTRL_RED;
		break;

	default:
		return -EINVAL;
	}

	if (buf == NULL || buf_len == 0U) {
		LOG_ERR("Display buffer is not available");
		return -EINVAL;
	}

	err = ssd16xx_set_window(dev, x, y, desc);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_RAM_READ_CTRL,
				&ram_ctrl, sizeof(ram_ctrl));
	if (err < 0) {
		return err;
	}

	err = ssd16xx_read_cmd(dev, SSD16XX_CMD_READ_RAM, (uint8_t *)buf,
			       buf_len);
	if (err < 0) {
		return err;
	}

	return 0;
}

static int ssd16xx_read(const struct device *dev,
			const uint16_t x, const uint16_t y,
			const struct display_buffer_descriptor *desc,
			void *buf)
{
#ifdef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
	const struct ssd16xx_data *data = dev->data;
	if (!data->controller_inited) {
		ssd16xx_controller_init(dev);
	}
#endif

	return ssd16xx_read_ram(dev, SSD16XX_RAM_BLACK, x, y, desc, buf);
}

static void *ssd16xx_get_framebuffer(const struct device *dev)
{
	LOG_ERR("not supported");
	return NULL;
}

static int ssd16xx_set_brightness(const struct device *dev,
				  const uint8_t brightness)
{
	LOG_WRN("not supported");
	return -ENOTSUP;
}

static int ssd16xx_set_contrast(const struct device *dev, uint8_t contrast)
{
	LOG_WRN("not supported");
	return -ENOTSUP;
}

static void ssd16xx_get_capabilities(const struct device *dev,
				     struct display_capabilities *caps)
{
	const struct ssd16xx_config *config = dev->config;

	memset(caps, 0, sizeof(struct display_capabilities));
	caps->x_resolution = config->width;
	caps->y_resolution = config->height -
			     config->height % EPD_PANEL_NUMOF_ROWS_PER_PAGE;
	caps->supported_pixel_formats = PIXEL_FORMAT_MONO10;
	caps->current_pixel_format = PIXEL_FORMAT_MONO10;
	caps->screen_info = SCREEN_INFO_MONO_VTILED |
			    SCREEN_INFO_MONO_MSB_FIRST |
			    SCREEN_INFO_EPD;
}

static int ssd16xx_set_orientation(const struct device *dev,
				   const enum display_orientation
				   orientation)
{
	LOG_ERR("Unsupported");
	return -ENOTSUP;
}

static int ssd16xx_set_pixel_format(const struct device *dev,
				    const enum display_pixel_format pf)
{
	if (pf == PIXEL_FORMAT_MONO10) {
		return 0;
	}

	LOG_ERR("not supported");
	return -ENOTSUP;
}

static int ssd16xx_clear_cntlr_mem(const struct device *dev, uint8_t ram_cmd)
{
	const struct ssd16xx_config *config = dev->config;
	uint16_t panel_h = config->height / EPD_PANEL_NUMOF_ROWS_PER_PAGE;
	uint16_t last_gate = config->width - 1;
	uint8_t clear_page[64];
	int err;

	/*
	 * Clear unusable memory area when the resolution of the panel is not
	 * multiple of an octet.
	 */
	if (config->height % EPD_PANEL_NUMOF_ROWS_PER_PAGE) {
		panel_h += 1;
	}

	err = ssd16xx_write_uint8(dev, SSD16XX_CMD_ENTRY_MODE,
				  SSD16XX_DATA_ENTRY_XIYDY);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_set_ram_param(dev, SSD16XX_PANEL_FIRST_PAGE,
				    panel_h - 1, last_gate,
				    SSD16XX_PANEL_FIRST_GATE);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_set_ram_ptr(dev, SSD16XX_PANEL_FIRST_PAGE, last_gate);
	if (err < 0) {
		return err;
	}

	memset(clear_page, 0xff, sizeof(clear_page));
	for (int h = 0; h < panel_h; h++) {
		size_t x = config->width;

		while (x) {
			size_t l = MIN(x, sizeof(clear_page));

			x -= l;
			err = ssd16xx_write_cmd(dev, ram_cmd, clear_page, l);
			if (err < 0) {
				return err;
			}
		}
	}

	return 0;
}

static inline int ssd16xx_load_ws_from_otp_tssv(const struct device *dev)
{
	const struct ssd16xx_config *config = dev->config;

	/*
	 * Controller has an integrated temperature sensor or external
	 * temperature sensor is connected to the controller.
	 */
	LOG_INF("Select and load WS from OTP");
	return ssd16xx_write_uint8(dev, SSD16XX_CMD_TSENSOR_SELECTION,
				   config->tssv);
}

static inline int ssd16xx_load_ws_from_otp(const struct device *dev)
{
	int16_t t = (SSD16XX_DEFAULT_TR_VALUE * SSD16XX_TR_SCALE_FACTOR);
	uint8_t tmp[2];
	int err;

	LOG_INF("Load default WS (25 degrees Celsius) from OTP");

	err = ssd16xx_activate(dev, SSD16XX_CTRL2_ENABLE_CLK);
	if (err < 0) {
		return err;
	}

	/* Load temperature value */
	sys_put_be16(t, tmp);
	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_TSENS_CTRL, tmp, 2);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_activate(dev, SSD16XX_CTRL2_DISABLE_CLK);
	if (err < 0) {
		return err;
	}

	return 0;
}


static int ssd16xx_load_lut(const struct device *dev,
			    const struct ssd16xx_dt_array *lut)
{
	const struct ssd16xx_config *config = dev->config;

	if (lut && lut->len) {
		LOG_DBG("Using user-provided LUT");
		return ssd16xx_write_cmd(dev, SSD16XX_CMD_UPDATE_LUT,
					 lut->data, lut->len);
	} else {
		if (config->tssv) {
			return ssd16xx_load_ws_from_otp_tssv(dev);
		} else {
			return ssd16xx_load_ws_from_otp(dev);
		}
	}
}

static int ssd16xx_set_profile(const struct device *dev,
			       enum ssd16xx_profile_type type)
{
	const struct ssd16xx_config *config = dev->config;
	struct ssd16xx_data *data = dev->data;
	const struct ssd16xx_profile *p;
	const uint16_t last_gate = config->width - 1;
	uint8_t gdo[3];
	size_t gdo_len;
	int err = 0;

	if (type >= SSD16XX_NUM_PROFILES) {
		return -EINVAL;
	}

	p = config->profiles[type];

	/*
	 * The full profile is the only one that always exists. If it
	 * hasn't been specified, we use the defaults.
	 */
	if (!p && type != SSD16XX_PROFILE_FULL) {
		return -ENOENT;
	}

	if (type == data->profile) {
		return 0;
	}

	/*
	 * Perform a soft reset to make sure registers are reset. This
	 * will leave the RAM contents intact.
	 */
	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_SW_RESET, NULL, 0);
	if (err < 0) {
		return err;
	}

	gdo_len = push_y_param(dev, gdo, last_gate);
	gdo[gdo_len++] = 0U;
	err = ssd16xx_write_cmd(dev, SSD16XX_CMD_GDO_CTRL, gdo, gdo_len);
	if (err < 0) {
		return err;
	}

	if (config->softstart.len) {
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_SOFTSTART,
					config->softstart.data,
					config->softstart.len);
		if (err < 0) {
			return err;
		}
	}

	err = ssd16xx_load_lut(dev, p ? &p->lut : NULL);
	if (err < 0) {
		return err;
	}

	if (p && p->override_dummy_line) {
		err = ssd16xx_write_uint8(dev, SSD16XX_CMD_DUMMY_LINE,
					  p->dummy_line);
		if (err < 0) {
			return err;
		}
	}

	if (p && p->override_gate_line_width) {
		err = ssd16xx_write_uint8(dev, SSD16XX_CMD_GATE_LINE_WIDTH,
					  p->override_gate_line_width);
		if (err < 0) {
			return err;
		}
	}

	if (p && p->gdv.len) {
		LOG_DBG("Setting GDV");
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_GDV_CTRL,
					p->gdv.data, p->gdv.len);
		if (err < 0) {
			return err;
		}
	}

	if (p && p->sdv.len) {
		LOG_DBG("Setting SDV");
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_SDV_CTRL,
					p->sdv.data, p->sdv.len);
		if (err < 0) {
			return err;
		}
	}

	if (p && p->override_vcom) {
		LOG_DBG("Setting VCOM");
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_VCOM_VOLTAGE,
					&p->vcom, 1);
		if (err < 0) {
			return err;
		}
	}

	if (p && p->override_bwf) {
		LOG_DBG("Setting BWF");
		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_BWF_CTRL,
					&p->bwf, 1);
		if (err < 0) {
			return err;
		}
	}

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* GDEY029T94/SSD1680：厂家 EPD_HW_Init 在 border(0x3C) 之后写
	 * Display update control 1 (0x21)=0x00,0x80，而驱动默认不写此寄存器，
	 * 导致 SSD1680 刷新序列不完整、面板不启动电泳刷新（诊断仍 2 闪）。
	 * 补上以与厂家初始化序列对齐。仅 @C 启用此宏，A/B 不受影响。 */
	{
		const uint8_t upd_ctrl1[2] = { 0x00, 0x80 };

		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_UPDATE_CTRL1,
					upd_ctrl1, sizeof(upd_ctrl1));
		if (err < 0) {
			return err;
		}
	}
#endif

	data->profile = type;

	return 0;
}

static int ssd16xx_controller_init(const struct device *dev)
{
	const struct ssd16xx_config *config = dev->config;
	struct ssd16xx_data *data = dev->data;
	int err;

	LOG_DBG("");

#ifdef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
	data->controller_inited = true;
#endif

	data->blanking_on = false;
	data->profile = SSD16XX_PROFILE_INVALID;

#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	/* 上电诊断：记录复位前 BUSY 原始物理电平（0=低，1=高）与逻辑电平 */
	LOG_ERR("eink diag: BUSY raw=%d logical=%d (pre-reset)",
		gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin),
		gpio_pin_get_dt(&config->busy_gpio));
#endif

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* 复位前采样 BUSY 原始电平 8 次（间隔 10ms）：不一致判为悬空（排线未接通/接触不良） */
	{
		int first = gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin);
		bool mixed = false;

		for (int i = 0; i < 8; i++) {
			int raw = gpio_pin_get(config->busy_gpio.port,
					       config->busy_gpio.pin);
			if (raw != first) {
				mixed = true;
			}
			k_msleep(10);
		}
		data->diag_busy_floating = mixed;
	}
#endif

	/* @C 诊断变体：复位低/高各 200ms（Waveshare epd2in9 时序），排除复位
	 * 脉宽/恢复时间不足；A/B 仍为 SSD16XX_RESET_DELAY(1ms)，产物不变 */
	err = gpio_pin_set_dt(&config->reset_gpio, 1);
	if (err < 0) {
		return err;
	}

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* 复位保持/释放期间密集采样 BUSY（每 20ms×10=200ms）：活面板在复位
	 * 或释放后初始化时会驱动 BUSY 为高（忙）。任一次为高即判定面板对复位
	 * 有响应（已供电、排线接通）；全程低则面板对复位无响应。仅 @C，
	 * A/B 仍为 SSD16XX_RESET_DELAY，时序与产物不变。 */
	for (int i = 0; i < 10; i++) {
		if (gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin) == 1) {
			data->diag_reset_busy_high = true;
		}
		k_msleep(20);
	}
#else
	k_msleep(SSD16XX_RESET_DELAY);
#endif
#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	LOG_ERR("eink diag: BUSY raw=%d (reset asserted)",
		gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin));
#endif
	err = gpio_pin_set_dt(&config->reset_gpio, 0);
	if (err < 0) {
		return err;
	}

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* 复位保持/释放期间密集采样 BUSY（每 20ms×10=200ms）：活面板在复位
	 * 或释放后初始化时会驱动 BUSY 为高（忙）。任一次为高即判定面板对复位
	 * 有响应（已供电、排线接通）；全程低则面板对复位无响应。仅 @C，
	 * A/B 仍为 SSD16XX_RESET_DELAY，时序与产物不变。 */
	for (int i = 0; i < 10; i++) {
		if (gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin) == 1) {
			data->diag_reset_busy_high = true;
		}
		k_msleep(20);
	}
#else
	k_msleep(SSD16XX_RESET_DELAY);
#endif
#ifdef CONFIG_HW75_SSD16XX_BUSY_TIMEOUT
	{
		int busy_raw = gpio_pin_get(config->busy_gpio.port,
					    config->busy_gpio.pin);

		LOG_ERR("eink diag: BUSY raw=%d (post-reset)", busy_raw);
		if (busy_raw == 0) {
			/* 标准 1ms 复位未释放 BUSY：用 GxEPD2_290 的 10ms 复位时序再探一次，
			 * 区分“复位脉冲过短”(H5) 与“复位/供电/排线故障”(H2/H3/H4) */
			gpio_pin_set_dt(&config->reset_gpio, 1);
			k_msleep(10);
			gpio_pin_set_dt(&config->reset_gpio, 0);
			k_msleep(10);
			LOG_ERR("eink diag: BUSY raw=%d (post-reset 10ms probe)",
				gpio_pin_get(config->busy_gpio.port,
					     config->busy_gpio.pin));
		}
	}
#endif

	if (config->orientation == 1) {
		data->scan_mode = SSD16XX_DATA_ENTRY_XIYDY;
	} else {
		data->scan_mode = SSD16XX_DATA_ENTRY_XDYIY;
	}

	err = ssd16xx_set_profile(dev, SSD16XX_PROFILE_FULL);
	if (err < 0) {
		return err;
	}

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* 【datasheet §9.1 步骤4】独立从 OTP 加载波形 LUT，先于写 RAM 与驱动。
	 * 厂家精简版把载波形捆绑进最终 0xF7（载温度+载LUT+高电流驱动一次跑），
	 * 在排线/升压裕量偏紧的板子上易出现模拟轨未稳或波形未载即驱动，表现为
	 * BUSY 有响应、升压嘶嘶、border 黑框、像素不驱动（出厂图案残留）。
	 * 此处按 §9.1 先单独 0x22=ENABLE_CLK|ENABLE_ANALOG|LOAD_TEMPERATURE|
	 * LOAD_LUT(0xF0) + 0x20 触发载波形，等 BUSY 低确保 LUT 就绪，再写 RAM 驱动。
	 * build-37 曾用 0xB0(不开模拟/升压)，实测内部温度传感器/OTP 载波形需模拟
	 * 供电，0xB0 下 BUSY 死等(1闪、无嘶嘶声、黑框为上一版残留)，故补
	 * ENABLE_ANALOG 成 0xF0。仅 @C（RGB_DIAG），A/B 仍走原捆绑路径，产物不变。 */
	err = ssd16xx_activate(dev, SSD16XX_CTRL2_ENABLE_CLK |
					    SSD16XX_CTRL2_ENABLE_ANALOG |
					    SSD16XX_CTRL2_LOAD_TEMPERATURE |
					    SSD16XX_CTRL2_LOAD_LUT);
	if (err < 0) {
		return err;
	}
	ssd16xx_busy_wait(dev);
	if (data->bus_fault) {
		return -EIO;
	}
#endif

	err = ssd16xx_clear_cntlr_mem(dev, SSD16XX_CMD_WRITE_RAM);
	if (err < 0) {
		return err;
	}

	err = ssd16xx_clear_cntlr_mem(dev, SSD16XX_CMD_WRITE_RED_RAM);
	if (err < 0) {
		return err;
	}

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	/* 【datasheet §9.1 步骤5】驱动前写 Booster Soft start (0x0C)，按标称
	 * 相位强度/时长 {8B,9C,96,0F} 建立升压软启动，确保 VGH/VGL/VSH/VSL/VCOM
	 * 在驱动阶段前稳定。仅 @C，A/B 不受影响。 */
	{
		const uint8_t softstart[4] = { 0x8B, 0x9C, 0x96, 0x0F };

		err = ssd16xx_write_cmd(dev, SSD16XX_CMD_SOFTSTART, softstart,
					sizeof(softstart));
		if (err < 0) {
			return err;
		}
	}
#endif

	err = ssd16xx_update_display(dev);
#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	if (err == 0) {
		/* 全刷已触发：100ms/500ms 后采样 BUSY，判断面板是否真正进入刷新（忙电平） */
		const int busy_active =
			(config->busy_gpio.dt_flags & GPIO_ACTIVE_LOW) ? 0 : 1;
		int raw1, raw2;

		k_msleep(100);
		raw1 = gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin);
		k_msleep(400);
		raw2 = gpio_pin_get(config->busy_gpio.port, config->busy_gpio.pin);
		data->diag_refresh_busy = (raw1 == busy_active) || (raw2 == busy_active);

		/* 【datasheet §9.1 步骤5】等待刷新完成（BUSY 回低），对齐厂家
		 * EPD_Update 末尾的 READBUSY。此前驱动触发 0x20 后立即返回、不等待
		 * 完成，无法区分“刷新跑完但像素没驱动”与“刷新中途卡死”。现等待：
		 * 3 秒内 BUSY 回低 = 刷新完整跑完（diag_refresh_completed，7 闪）；
		 * 超时熔断 = 刷新卡死（bus_fault，1 闪）。仅 @C。 */
		ssd16xx_busy_wait(dev);
		data->diag_refresh_completed = !data->bus_fault;
		if (data->bus_fault) {
			err = -EIO;
		}
	}
#endif
	if (err < 0) {
		return err;
	}

	return 0;
}

static int ssd16xx_init(const struct device *dev)
{
	const struct ssd16xx_config *config = dev->config;
	struct ssd16xx_data *data = dev->data;
	int err;

	LOG_DBG("");

	if (!spi_is_ready(&config->bus)) {
		LOG_ERR("SPI bus %s not ready", config->bus.bus->name);
		return -ENODEV;
	}

	data->read_supported =
		(config->bus.config.operation & SPI_HALF_DUPLEX) != 0;

	if (!device_is_ready(config->reset_gpio.port)) {
		LOG_ERR("Reset GPIO device not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_INACTIVE);
	if (err < 0) {
		LOG_ERR("Failed to configure reset GPIO");
		return err;
	}

	if (!device_is_ready(config->dc_gpio.port)) {
		LOG_ERR("DC GPIO device not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&config->dc_gpio, GPIO_OUTPUT_INACTIVE);
	if (err < 0) {
		LOG_ERR("Failed to configure DC GPIO");
		return err;
	}

	if (!device_is_ready(config->busy_gpio.port)) {
		LOG_ERR("Busy GPIO device not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&config->busy_gpio, GPIO_INPUT);
	if (err < 0) {
		LOG_ERR("Failed to configure busy GPIO");
		return err;
	}

	if (config->width > config->quirks->max_width ||
	    config->height > config->quirks->max_height) {
		LOG_ERR("Display size out of range.");
		return -EINVAL;
	}

#ifndef CONFIG_HW75_SSD16XX_NO_BLANK_ON_INIT
	err = ssd16xx_controller_init(dev);
#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
	data->diag_init_result = err;
#endif
	return err;
#else
	return 0;
#endif
}

static struct display_driver_api ssd16xx_driver_api = {
	.blanking_on = ssd16xx_blanking_on,
	.blanking_off = ssd16xx_blanking_off,
	.write = ssd16xx_write,
	.read = ssd16xx_read,
	.get_framebuffer = ssd16xx_get_framebuffer,
	.set_brightness = ssd16xx_set_brightness,
	.set_contrast = ssd16xx_set_contrast,
	.get_capabilities = ssd16xx_get_capabilities,
	.set_pixel_format = ssd16xx_set_pixel_format,
	.set_orientation = ssd16xx_set_orientation,
};

#if DT_HAS_COMPAT_STATUS_OKAY(solomon_ssd1608)
static struct ssd16xx_quirks quirks_solomon_ssd1608 = {
	.max_width = 320,
	.max_height = 240,
	.pp_width_bits = 16,
	.pp_height_bits = 16,
	.ctrl2_full = SSD16XX_GEN1_CTRL2_TO_PATTERN,
	.ctrl2_partial = SSD16XX_GEN1_CTRL2_TO_PATTERN,
};
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(solomon_ssd1673)
static struct ssd16xx_quirks quirks_solomon_ssd1673 = {
	.max_width = 250,
	.max_height = 150,
	.pp_width_bits = 8,
	.pp_height_bits = 8,
	.ctrl2_full = SSD16XX_GEN1_CTRL2_TO_PATTERN,
	.ctrl2_partial = SSD16XX_GEN1_CTRL2_TO_PATTERN,
};
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(solomon_ssd1675a)
static struct ssd16xx_quirks quirks_solomon_ssd1675a = {
	.max_width = 296,
	.max_height = 160,
	.pp_width_bits = 8,
	.pp_height_bits = 16,
	.ctrl2_full = SSD16XX_GEN1_CTRL2_TO_PATTERN,
	.ctrl2_partial = SSD16XX_GEN1_CTRL2_TO_PATTERN,
};
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(solomon_ssd1680)
static const struct ssd16xx_quirks quirks_solomon_ssd1680 = {
	.max_width = 296,
	.max_height = 176,
	.pp_width_bits = 8,
	.pp_height_bits = 16,
	.ctrl2_full = SSD16XX_GEN2_CTRL2_DISPLAY,
	.ctrl2_partial = SSD16XX_GEN2_CTRL2_DISPLAY | SSD16XX_GEN2_CTRL2_MODE2,
};
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(solomon_ssd1681)
static struct ssd16xx_quirks quirks_solomon_ssd1681 = {
	.max_width = 200,
	.max_height = 200,
	.pp_width_bits = 8,
	.pp_height_bits = 16,
	.ctrl2_full = SSD16XX_GEN2_CTRL2_DISPLAY,
	.ctrl2_partial = SSD16XX_GEN2_CTRL2_DISPLAY | SSD16XX_GEN2_CTRL2_MODE2,
};
#endif

#define SOFTSTART_ASSIGN(n)						\
		.softstart = {						\
			.data = softstart_##n,				\
			.len = sizeof(softstart_##n),			\
		},

#define SSD16XX_MAKE_ARRAY_OPT(n, p)					\
	static uint8_t data_ ## n ## _ ## p[] = DT_PROP_OR(n, p, {})

#define SSD16XX_ASSIGN_ARRAY(n, p)					\
	{								\
		.data = data_ ## n ## _ ## p,				\
		.len = sizeof(data_ ## n ## _ ## p),			\
	}

#define SSD16XX_PROFILE(n)						\
	SSD16XX_MAKE_ARRAY_OPT(n, lut);					\
	SSD16XX_MAKE_ARRAY_OPT(n, gdv);					\
	SSD16XX_MAKE_ARRAY_OPT(n, sdv);					\
									\
	static const struct ssd16xx_profile ssd16xx_profile_ ## n = {	\
		.lut = SSD16XX_ASSIGN_ARRAY(n, lut),			\
		.gdv = SSD16XX_ASSIGN_ARRAY(n, gdv),			\
		.sdv = SSD16XX_ASSIGN_ARRAY(n, sdv),			\
		.vcom = DT_PROP_OR(n, vcom, 0),				\
		.override_vcom = DT_NODE_HAS_PROP(n, vcom),		\
		.bwf = DT_PROP_OR(n, border_waveform, 0),		\
		.override_bwf = DT_NODE_HAS_PROP(n, border_waveform),	\
		.dummy_line = DT_PROP_OR(n, dummy_line, 0),		\
		.override_dummy_line = DT_NODE_HAS_PROP(n, dummy_line),	\
		.gate_line_width = DT_PROP_OR(n, gate_line_width, 0),	\
		.override_gate_line_width = DT_NODE_HAS_PROP(		\
			n, gate_line_width),				\
	};


#define _SSD16XX_PROFILE_PTR(n) &ssd16xx_profile_ ## n

#define SSD16XX_PROFILE_PTR(n)						\
	COND_CODE_1(DT_NODE_EXISTS(n),					\
		    (_SSD16XX_PROFILE_PTR(n)),				\
		    NULL)

#define SSD16XX_DEFINE(n, quirks_ptr)					\
	SSD16XX_MAKE_ARRAY_OPT(n, softstart);				\
									\
	DT_FOREACH_CHILD(n, SSD16XX_PROFILE);				\
									\
	static const struct ssd16xx_config ssd16xx_cfg_ ## n = {	\
		.bus = SPI_DT_SPEC_GET(n,				\
			SPI_OP_MODE_MASTER | SPI_WORD_SET(8) |		\
			SPI_HOLD_ON_CS | SPI_LOCK_ON,			\
			0),						\
		.reset_gpio = GPIO_DT_SPEC_GET(n, reset_gpios),		\
		.dc_gpio = GPIO_DT_SPEC_GET(n, dc_gpios),		\
		.busy_gpio = GPIO_DT_SPEC_GET(n, busy_gpios),		\
		.quirks = quirks_ptr,					\
		.height = DT_PROP(n, height),				\
		.width = DT_PROP(n, width),				\
		.orientation = DT_PROP(n, orientation_flipped),		\
		.tssv = DT_PROP_OR(n, tssv, 0),				\
		.softstart = SSD16XX_ASSIGN_ARRAY(n, softstart),	\
		.profiles = {						\
			[SSD16XX_PROFILE_FULL] =			\
				SSD16XX_PROFILE_PTR(DT_CHILD(n, full)),	\
			[SSD16XX_PROFILE_PARTIAL] =			\
				SSD16XX_PROFILE_PTR(DT_CHILD(n, partial)),\
		},							\
	};								\
									\
	static struct ssd16xx_data ssd16xx_data_ ## n;			\
									\
	DEVICE_DT_DEFINE(n,						\
			 ssd16xx_init, NULL,				\
			 &ssd16xx_data_ ## n,				\
			 &ssd16xx_cfg_ ## n,				\
			 POST_KERNEL,					\
			 CONFIG_DISPLAY_INIT_PRIORITY,			\
			 &ssd16xx_driver_api)

DT_FOREACH_STATUS_OKAY_VARGS(solomon_ssd1608, SSD16XX_DEFINE,
			     &quirks_solomon_ssd1608);
DT_FOREACH_STATUS_OKAY_VARGS(solomon_ssd1673, SSD16XX_DEFINE,
			     &quirks_solomon_ssd1673);
DT_FOREACH_STATUS_OKAY_VARGS(solomon_ssd1675a, SSD16XX_DEFINE,
			     &quirks_solomon_ssd1675a);
DT_FOREACH_STATUS_OKAY_VARGS(solomon_ssd1680, SSD16XX_DEFINE,
			     &quirks_solomon_ssd1680);
DT_FOREACH_STATUS_OKAY_VARGS(solomon_ssd1681, SSD16XX_DEFINE,
			     &quirks_solomon_ssd1681);

#ifdef CONFIG_HW75_SSD16XX_RGB_DIAG
/*
 * 无串口诊断：STATUS 指示灯（WS2812 灯 3/2/1）闪烁编码，循环播放。
 * 每个周期：N 次红闪（亮 1000ms / 灭 1000ms）+ 2 秒绿色停顿。
 *   1 闪 = BUSY 熔断锁存（当前极性下 BUSY 被判为忙，首条命令即 3 秒超时）
 *   2 闪 = 复位全程 BUSY 均低 + 刷新无动作（面板对复位无响应：未供电/排线未接通/损坏）
 *   3 闪 = 刷新后 BUSY 进入忙电平（面板有响应；若仍不闪白则是波形/电压问题）
 *   4 闪 = controller_init 失败但非熔断（SPI/GPIO 错误）
 *   5 闪 = 复位前 BUSY 原始电平采样不一致（BUSY 悬空/排线接触不良）
 *   6 闪 = 复位期间 BUSY 曾为高（面板已供电、对复位有响应），但刷新无动作（SPI 命令路径/DC/CS 问题）
 *   7 闪 = 刷新完整跑完（BUSY 已回低）但屏未变白（波形/电压/像素驱动问题：升压硬件或 LUT）
 * 诊断直接驱动 STATUS 灯，亮度固定，不受休眠/旋钮校准状态位影响。
 * 当前极性 ACTIVE_HIGH 下：1 闪即原始空闲=高，2/3/6 闪即原始空闲=低。
 * 若灯常红或常绿、始终没有“红闪 + 绿停顿”循环，说明诊断循环未运行。
 */
static int ssd16xx_diag_blinks;
static int ssd16xx_diag_step;

/*
 * 直接驱动 STATUS 灯，绕过 indicator 的状态位掩码：
 * indicator.c 中只要 state != 0 就渲染红色，而开机时旋钮校准会置位
 * BIT(0)（校准失败则永久锁存），会把仅翻转 BIT(1) 的诊断闪烁完全掩盖
 * 成“长红不闪”。故诊断周期直接操作 led_strip_remap，与旋钮/墨水屏
 * 状态位无关，确保闪烁编码可见。仅 @C 诊断开关下编译，A/B 不受影响。
 */
static const struct device *ssd16xx_diag_strip =
	DEVICE_DT_GET(DT_CHOSEN(zmk_underglow));

static void ssd16xx_diag_work_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(ssd16xx_diag_work, ssd16xx_diag_work_fn);

static void ssd16xx_diag_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	/* 2*blinks 步红闪 + 2 步绿停顿；每步 1000ms，故绿停顿为 2 秒 */
	int cycle = 2 * ssd16xx_diag_blinks + 2;
	int pos = ssd16xx_diag_step % cycle;
	struct led_rgb color = {0};
	bool lit = false;

	if (pos < 2 * ssd16xx_diag_blinks) {
		/* 红闪阶段：偶数步亮红，奇数步熄灭 */
		if ((pos % 2) == 0) {
			color.r = 48;
			lit = true;
		}
	} else {
		/* 2 秒绿色停顿：表示诊断循环正在运行 */
		color.g = 48;
		lit = true;
	}

	unsigned int key = irq_lock();
	if (lit) {
		led_strip_remap_set(ssd16xx_diag_strip, "STATUS", &color);
	} else {
		led_strip_remap_clear(ssd16xx_diag_strip, "STATUS");
	}
	irq_unlock(key);

	ssd16xx_diag_step++;
	k_work_reschedule(&ssd16xx_diag_work, K_MSEC(1000));
}

static int ssd16xx_diag_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	/* 注意：alias eink 指向 eink-sw-rotate 包装设备，其 data 不是
	 * ssd16xx_data；必须直接取 ssd16xx 控制器节点才能读到诊断字段 */
	const struct device *eink = DEVICE_DT_GET(DT_NODELABEL(ssd16xx));
	struct ssd16xx_data *data = eink->data;

	if (data->diag_busy_floating) {
		ssd16xx_diag_blinks = 5;
	} else if (data->bus_fault) {
		ssd16xx_diag_blinks = 1;
	} else if (data->diag_init_result < 0) {
		ssd16xx_diag_blinks = 4;
	} else if (data->diag_refresh_busy) {
		/* 7=刷新完整跑完(BUSY已回低)但屏未白；3=进忙但未确认完成 */
		ssd16xx_diag_blinks = data->diag_refresh_completed ? 7 : 3;
	} else if (data->diag_reset_busy_high) {
		/* 面板对复位有响应（活着），但刷新无动作：SPI 命令路径/DC/CS 问题 */
		ssd16xx_diag_blinks = 6;
	} else {
		/* 复位全程 BUSY 均低 + 刷新无动作：面板对复位无响应（未供电/排线/损坏） */
		ssd16xx_diag_blinks = 2;
	}

	k_work_reschedule(&ssd16xx_diag_work, K_MSEC(500));
	return 0;
}

/* 在 indicator_init（APPLICATION，默认优先级 90）之后启动，确保 STATUS 灯已就绪。
 * 注意：Zephyr 会把 SYS_INIT 优先级字符串化拼进 section 名，禁止使用
 * CONFIG_X + 1 这类表达式（run#27 链接错误根因），必须用十进制字面量 */
SYS_INIT(ssd16xx_diag_init, APPLICATION, 91);
#endif
