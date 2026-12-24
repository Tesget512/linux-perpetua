// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Synaptics TouchComm v1 I2C touchscreen driver (S3908)
 *
 * Adapted from synaptics_tcm_spi.c for I2C-attached TouchComm v1 controllers
 * such as the Synaptics S3908 on Realme GT2 Pro (RMX3301 / ferrari).
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define SYNA_TCM_INPUT_NAME			"synaptics_tcm_touch"

#define SYNA_TCM_MESSAGE_MARKER			0xa5
#define SYNA_TCM_MESSAGE_PADDING		0x5a
#define SYNA_TCM_HEADER_SIZE			4
#define SYNA_TCM_MIN_READ_LENGTH		9
#define SYNA_TCM_RD_CHUNK_SIZE			256

#define SYNA_TCM_CMD_NONE			0x00
#define SYNA_TCM_CMD_CONTINUE_WRITE		0x01
#define SYNA_TCM_CMD_RESET			0x04
#define SYNA_TCM_CMD_RUN_APPLICATION_FIRMWARE	0x14
#define SYNA_TCM_CMD_GET_APPLICATION_INFO	0x20
#define SYNA_TCM_CMD_GET_TOUCH_REPORT_CONFIG	0x25
#define SYNA_TCM_CMD_SET_TOUCH_REPORT_CONFIG	0x26
#define SYNA_TCM_CMD_ENTER_DEEP_SLEEP		0x2c

#define SYNA_TCM_STATUS_IDLE			0x00
#define SYNA_TCM_STATUS_OK			0x01
#define SYNA_TCM_STATUS_BUSY			0x02
#define SYNA_TCM_STATUS_CONTINUED_READ		0x03
#define SYNA_TCM_STATUS_ERROR			0x0f
#define SYNA_TCM_STATUS_INVALID			0xff

#define SYNA_TCM_REPORT_IDENTIFY		0x10
#define SYNA_TCM_REPORT_TOUCH			0x11

#define SYNA_TCM_MODE_APPLICATION		0x01
#define SYNA_TCM_MODE_HOST_DOWNLOAD		0x02

#define SYNA_TCM_APP_STATUS_OK			0x00
#define SYNA_TCM_APP_STATUS_BOOTING		0x01
#define SYNA_TCM_APP_STATUS_UPDATING		0x02

#define SYNA_TCM_OBJECT_FINGER			1
#define SYNA_TCM_OBJECT_GLOVED_FINGER		2

#define SYNA_TCM_TOUCH_REPORT_CONFIG_SIZE	128

#define SYNA_TCM_POWER_DELAY_MS			200
#define SYNA_TCM_RESET_ACTIVE_MS		20
#define SYNA_TCM_RESET_DELAY_MS			200
#define SYNA_TCM_IRQ_ENABLE_DELAY_MS		20
#define SYNA_TCM_RESPONSE_TIMEOUT_MS		3000
#define SYNA_TCM_APP_STATUS_POLL_MS		100
#define SYNA_TCM_APP_STATUS_TIMEOUT_MS		1000
#define SYNA_TCM_RESUME_DELAY_MS		100
#define SYNA_TCM_READ_RETRY_US			5000
#define SYNA_TCM_WRITE_DELAY_US			500

/* Opcodes of a TouchComm v1 touch report layout. */
enum syna_tcm_touch_code {
	SYNA_TCM_TOUCH_END = 0x00,
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT = 0x01,
	SYNA_TCM_TOUCH_FOREACH_OBJECT = 0x02,
	SYNA_TCM_TOUCH_FOREACH_END = 0x03,
	SYNA_TCM_TOUCH_PAD_TO_NEXT_BYTE = 0x04,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX = 0x06,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION = 0x07,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION = 0x08,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION = 0x09,
	SYNA_TCM_TOUCH_NUM_OF_ACTIVE_OBJECTS = 0x18,
	SYNA_TCM_TOUCH_TUNING_GAUSSIAN_WIDTHS = 0x80,
};

enum syna_tcm_command_state {
	SYNA_TCM_CMD_IDLE,
	SYNA_TCM_CMD_BUSY,
	SYNA_TCM_CMD_ERROR,
};

struct syna_tcm_identification {
	u8 version;
	u8 mode;
	char part_number[16];
	__le32 build_id;
	__le16 max_write_size;
} __packed;

struct syna_tcm_app_info {
	__le16 version;
	__le16 status;
	__le16 static_config_size;
	__le16 dynamic_config_size;
	__le16 app_config_start_write_block;
	__le16 app_config_size;
	__le16 max_touch_report_config_size;
	__le16 max_touch_report_payload_size;
	u8 customer_config_id[16];
	__le16 max_x;
	__le16 max_y;
	__le16 max_objects;
	__le16 num_of_buttons;
	__le16 num_of_image_rows;
	__le16 num_of_image_cols;
	__le16 has_hybrid_data;
} __packed;

struct syna_tcm_object {
	u8 status;
	unsigned int x;
	unsigned int y;
};

struct syna_tcm_i2c {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd;
	struct regulator *avdd;

	struct work_struct reinit_work;
	struct delayed_work resume_work;

	struct mutex reset_lock;
	struct mutex cmd_lock;
	struct completion cmd_done;

	struct mutex io_lock;
	struct completion reset_done;
	bool ready;
	bool suspended;
	bool resetting;
	bool report_touch;

	u8 command;
	enum syna_tcm_command_state command_state;
	u8 response_code;

	u8 *in;
	unsigned int in_size;
	u8 *temp;
	unsigned int temp_size;
	u8 *out;
	unsigned int out_size;
	u8 *resp;
	unsigned int resp_size;
	unsigned int resp_length;
	u8 *config;
	unsigned int config_size;
	unsigned int config_length;

	unsigned int read_length;
	unsigned int payload_length;
	u8 code;

	struct syna_tcm_identification id_info;
	struct syna_tcm_app_info app_info;
	unsigned int wr_chunk_size;

	unsigned int max_x;
	unsigned int max_y;
	unsigned int max_objects;
	struct syna_tcm_object *objects;

	ktime_t irq_time;
};

static const u8 syna_tcm_touch_config[] = {
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX, 4,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION, 4,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION, 16,
	SYNA_TCM_TOUCH_FOREACH_END,
	SYNA_TCM_TOUCH_END,
};

static int syna_tcm_grow(u8 **buf, unsigned int *size, unsigned int need)
{
	u8 *p;

	if (need <= *size)
		return 0;

	p = krealloc(*buf, need, GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	*buf = p;
	*size = need;

	return 0;
}

static int syna_tcm_i2c_read(struct syna_tcm_i2c *ts, u8 *data,
			     unsigned int length)
{
	int ret;

	ret = i2c_master_recv(ts->client, data, length);
	if (ret < 0) {
		dev_err_ratelimited(&ts->client->dev, "I2C read(%u) failed: %d\n",
				    length, ret);
		return ret;
	}
	if (ret != length) {
		dev_err_ratelimited(&ts->client->dev, "I2C short read: %d/%u\n",
				    ret, length);
		return -EIO;
	}

	return 0;
}

static int syna_tcm_i2c_write(struct syna_tcm_i2c *ts, const u8 *data,
			      unsigned int length)
{
	int ret;

	ret = i2c_master_send(ts->client, data, length);
	if (ret < 0) {
		dev_err_ratelimited(&ts->client->dev, "I2C write(%u) failed: %d\n",
				    length, ret);
		return ret;
	}
	if (ret != length) {
		dev_err_ratelimited(&ts->client->dev, "I2C short write: %d/%u\n",
				    ret, length);
		return -EIO;
	}

	return 0;
}

static int syna_tcm_i2c_continued_read(struct syna_tcm_i2c *ts,
				       unsigned int total_length)
{
	struct device *dev = &ts->client->dev;
	unsigned int remaining = total_length - ts->read_length;
	unsigned int offset = ts->read_length;
	unsigned int chunk;
	int error;

	error = syna_tcm_grow(&ts->in, &ts->in_size, total_length + 1);
	if (error)
		return error;

	while (remaining) {
		chunk = min_t(unsigned int, remaining, SYNA_TCM_RD_CHUNK_SIZE);

		error = syna_tcm_grow(&ts->temp, &ts->temp_size, chunk + 2);
		if (error)
			return error;

		error = syna_tcm_i2c_read(ts, ts->temp, chunk + 2);
		if (error)
			return error;

		if (ts->temp[0] != SYNA_TCM_MESSAGE_MARKER) {
			dev_err_ratelimited(dev, "incorrect continued read marker 0x%02x\n",
					    ts->temp[0]);
			return -EIO;
		}
		if (ts->temp[1] != SYNA_TCM_STATUS_CONTINUED_READ) {
			dev_err_ratelimited(dev, "incorrect continued read code 0x%02x\n",
					    ts->temp[1]);
			return -EIO;
		}

		memcpy(&ts->in[offset], &ts->temp[2], chunk);
		offset += chunk;
		remaining -= chunk;
	}

	return 0;
}

static int syna_tcm_read_message(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	unsigned int total_length;
	bool retry = true;
	int error;

	lockdep_assert_held(&ts->io_lock);

	error = syna_tcm_grow(&ts->in, &ts->in_size, ts->read_length + 1);
	if (error)
		return error;

again:
	error = syna_tcm_i2c_read(ts, ts->in, ts->read_length);
	if (error)
		goto retry_read;

	if (ts->in[0] != SYNA_TCM_MESSAGE_MARKER) {
		dev_err_ratelimited(dev, "incorrect header marker 0x%02x\n",
				    ts->in[0]);
		error = -ENXIO;
		goto retry_read;
	}

	ts->code = ts->in[1];
	ts->payload_length = get_unaligned_le16(&ts->in[2]);

	if (ts->code <= SYNA_TCM_STATUS_ERROR ||
	    ts->code == SYNA_TCM_STATUS_INVALID) {
		switch (ts->code) {
		case SYNA_TCM_STATUS_OK:
			break;
		case SYNA_TCM_STATUS_CONTINUED_READ:
			dev_dbg(dev, "out-of-sync continued read\n");
			fallthrough;
		case SYNA_TCM_STATUS_IDLE:
		case SYNA_TCM_STATUS_BUSY:
			ts->payload_length = 0;
			return 1;
		default:
			dev_err_ratelimited(dev, "incorrect header code 0x%02x\n",
					    ts->code);
			if (ts->code == SYNA_TCM_STATUS_INVALID) {
				if (retry) {
					error = -EIO;
					goto retry_read;
				}
				ts->payload_length = 0;
			}
			break;
		}
	}

	total_length = SYNA_TCM_HEADER_SIZE + ts->payload_length + 1;

	if (total_length - 1 == ts->read_length) {
		ts->in[total_length - 1] = SYNA_TCM_MESSAGE_PADDING;
	} else if (total_length > ts->read_length) {
		error = syna_tcm_i2c_continued_read(ts, total_length);
		if (error)
			return error;
	}

	if (ts->in[total_length - 1] != SYNA_TCM_MESSAGE_PADDING) {
		dev_err_ratelimited(dev, "incorrect message padding byte 0x%02x\n",
				    ts->in[total_length - 1]);
		return -EIO;
	}

	ts->read_length = clamp(total_length, SYNA_TCM_MIN_READ_LENGTH,
				SYNA_TCM_RD_CHUNK_SIZE);

	return 0;

retry_read:
	if (!retry)
		return error;

	retry = false;
	usleep_range(SYNA_TCM_READ_RETRY_US, 2 * SYNA_TCM_READ_RETRY_US);
	goto again;
}

static void syna_tcm_release_contacts(struct syna_tcm_i2c *ts)
{
	lockdep_assert_held(&ts->io_lock);

	if (!ts->ready)
		return;

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static bool syna_tcm_code_has_width(u8 code)
{
	return (code >= 0x05 && code <= 0x1f) ||
	       (code >= 0x80 && code <= 0x8f) ||
	       (code >= 0xc0 && code <= 0xcf);
}

static unsigned int syna_tcm_skip_foreach(const u8 *config,
					  unsigned int length,
					  unsigned int idx)
{
	while (idx < length) {
		u8 code = config[idx++];

		if (code == SYNA_TCM_TOUCH_END)
			return idx - 1;
		if (code == SYNA_TCM_TOUCH_FOREACH_END)
			return idx;
		if (syna_tcm_code_has_width(code))
			idx++;
	}

	return idx;
}

static int syna_tcm_get_report_data(struct syna_tcm_i2c *ts,
				    unsigned int offset,
				    unsigned int bits,
				    unsigned int *data)
{
	const u8 *report = &ts->in[SYNA_TCM_HEADER_SIZE];
	unsigned int byte_offset = offset / 8;
	unsigned int bit_offset = offset % 8;
	unsigned int remaining = bits;
	unsigned int output = 0;
	unsigned int count;
	u8 value;

	if (bits == 0 || bits > 32)
		return -EINVAL;

	if (offset + bits > ts->payload_length * 8) {
		*data = 0;
		return 0;
	}

	while (remaining) {
		count = min(8 - bit_offset, remaining);
		value = report[byte_offset] >> bit_offset;
		value &= 0xff >> (8 - count);
		output |= (unsigned int)value << (bits - remaining);

		bit_offset = 0;
		byte_offset++;
		remaining -= count;
	}

	*data = output;

	return 0;
}

static int syna_tcm_parse_touch_report(struct syna_tcm_i2c *ts)
{
	const u8 *config = ts->config;
	unsigned int length = ts->config_length;
	unsigned int report_bits = ts->payload_length * 8;
	unsigned int idx = 0, next = 0, obj = 0, objects = 0;
	unsigned int offset = 0, loop_offset = 0;
	unsigned int active_objects = 0;
	bool active_only = false, have_count = false;
	struct syna_tcm_object *object;
	unsigned int bits, data;
	int error;
	u8 code;

	memset(ts->objects, 0, ts->max_objects * sizeof(*ts->objects));

	while (idx < length) {
		code = config[idx++];

		switch (code) {
		case SYNA_TCM_TOUCH_END:
			return 0;

		case SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT:
		case SYNA_TCM_TOUCH_FOREACH_OBJECT:
			active_only = code == SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT;
			obj = 0;
			next = idx;
			loop_offset = offset;
			continue;

		case SYNA_TCM_TOUCH_FOREACH_END:
			if (!active_only) {
				if (++obj < ts->max_objects)
					idx = next;
			} else if (have_count) {
				if (++objects < active_objects &&
				    objects < ts->max_objects)
					idx = next;
			} else if (offset < report_bits && offset != loop_offset) {
				idx = next;
			}
			loop_offset = offset;
			continue;

		case SYNA_TCM_TOUCH_PAD_TO_NEXT_BYTE:
			offset = round_up(offset, 8);
			continue;
		}

		if (!syna_tcm_code_has_width(code))
			continue;

		if (idx >= length)
			return -EINVAL;

		bits = config[idx++];

		if (code >= SYNA_TCM_TOUCH_TUNING_GAUSSIAN_WIDTHS) {
			offset += bits;
			continue;
		}

		error = syna_tcm_get_report_data(ts, offset, bits, &data);
		if (error)
			return error;

		offset += bits;

		object = obj < ts->max_objects ? &ts->objects[obj] : NULL;

		switch (code) {
		case SYNA_TCM_TOUCH_OBJECT_N_INDEX:
			obj = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION:
			if (object)
				object->status = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_X_POSITION:
			if (object)
				object->x = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION:
			if (object)
				object->y = data;
			break;
		case SYNA_TCM_TOUCH_NUM_OF_ACTIVE_OBJECTS:
			active_objects = data;
			have_count = true;
			if (!active_objects)
				idx = syna_tcm_skip_foreach(config, length, idx);
			break;
		default:
			break;
		}
	}

	return 0;
}

static void syna_tcm_report_touch(struct syna_tcm_i2c *ts)
{
	struct syna_tcm_object *object;
	unsigned int i;
	int error;

	if (!ts->report_touch)
		return;

	error = syna_tcm_parse_touch_report(ts);
	if (error) {
		dev_err_ratelimited(&ts->client->dev,
				    "failed to parse touch report: %d\n", error);
		return;
	}

	input_set_timestamp(ts->input, ts->irq_time);
	for (i = 0; i < ts->max_objects; i++) {
		object = &ts->objects[i];

		if (object->status != SYNA_TCM_OBJECT_FINGER &&
		    object->status != SYNA_TCM_OBJECT_GLOVED_FINGER)
			continue;

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       object->x, object->y, true);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void syna_tcm_handle_identify(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	bool expected = ts->resetting;

	memcpy(&ts->id_info, &ts->in[SYNA_TCM_HEADER_SIZE],
	       min_t(unsigned int, sizeof(ts->id_info), ts->payload_length));
	ts->wr_chunk_size = le16_to_cpu(ts->id_info.max_write_size);

	if (ts->command_state == SYNA_TCM_CMD_BUSY) {
		if (ts->command == SYNA_TCM_CMD_RESET ||
		    ts->command == SYNA_TCM_CMD_RUN_APPLICATION_FIRMWARE) {
			ts->response_code = SYNA_TCM_STATUS_OK;
			ts->command_state = SYNA_TCM_CMD_IDLE;
			expected = true;
		} else {
			dev_notice(dev, "controller was reset\n");
			ts->command_state = SYNA_TCM_CMD_ERROR;
		}
		complete(&ts->cmd_done);
	}

	if (ts->resetting)
		complete(&ts->reset_done);

	if (ts->id_info.mode == SYNA_TCM_MODE_HOST_DOWNLOAD) {
		dev_err(dev, "controller waits for firmware download, not supported\n");
		return;
	}

	syna_tcm_release_contacts(ts);

	if (!expected && ts->ready && !ts->suspended &&
	    ts->id_info.mode == SYNA_TCM_MODE_APPLICATION) {
		ts->report_touch = false;
		schedule_work(&ts->reinit_work);
	}
}

static void syna_tcm_handle_response(struct syna_tcm_i2c *ts)
{
	int error;

	if (ts->command_state != SYNA_TCM_CMD_BUSY)
		return;

	ts->response_code = ts->code;
	ts->resp_length = 0;

	if (ts->payload_length) {
		error = syna_tcm_grow(&ts->resp, &ts->resp_size,
				      ts->payload_length);
		if (error) {
			ts->command_state = SYNA_TCM_CMD_ERROR;
			complete(&ts->cmd_done);
			return;
		}

		memcpy(ts->resp, &ts->in[SYNA_TCM_HEADER_SIZE],
		       ts->payload_length);
		ts->resp_length = ts->payload_length;
	}

	ts->command_state = SYNA_TCM_CMD_IDLE;
	complete(&ts->cmd_done);
}

static irqreturn_t syna_tcm_hardirq(int irq, void *data)
{
	struct syna_tcm_i2c *ts = data;

	ts->irq_time = ktime_get();

	return IRQ_WAKE_THREAD;
}

static irqreturn_t syna_tcm_irq(int irq, void *data)
{
	struct syna_tcm_i2c *ts = data;
	int ret;

	guard(mutex)(&ts->io_lock);

	ret = syna_tcm_read_message(ts);
	if (ret < 0) {
		dev_err_ratelimited(&ts->client->dev,
				    "failed to read message: %d\n", ret);
		if (ts->command_state == SYNA_TCM_CMD_BUSY) {
			ts->command_state = SYNA_TCM_CMD_ERROR;
			complete(&ts->cmd_done);
		}
		return IRQ_HANDLED;
	}

	if (ret > 0)
		return IRQ_HANDLED;

	if (ts->code < SYNA_TCM_REPORT_IDENTIFY)
		syna_tcm_handle_response(ts);
	else if (ts->code == SYNA_TCM_REPORT_IDENTIFY)
		syna_tcm_handle_identify(ts);
	else if (ts->code == SYNA_TCM_REPORT_TOUCH)
		syna_tcm_report_touch(ts);
	else
		dev_dbg(&ts->client->dev, "report %#x of %u bytes\n",
			ts->code, ts->payload_length);

	return IRQ_HANDLED;
}

static int syna_tcm_write_command(struct syna_tcm_i2c *ts, u8 command,
				  const u8 *payload, unsigned int length)
{
	unsigned int remaining = length + 2;
	unsigned int chunk_space, chunks, xfer_length, idx;
	int error;

	lockdep_assert_held(&ts->io_lock);

	chunk_space = ts->wr_chunk_size > 2 ? ts->wr_chunk_size - 1 : remaining;
	chunks = DIV_ROUND_UP(remaining, chunk_space);

	for (idx = 0; idx < chunks; idx++) {
		xfer_length = min(remaining, chunk_space);

		error = syna_tcm_grow(&ts->out, &ts->out_size, xfer_length + 1);
		if (error)
			return error;

		if (idx == 0) {
			ts->out[0] = command;
			put_unaligned_le16(length, &ts->out[1]);
			if (xfer_length > 2)
				memcpy(&ts->out[3], payload, xfer_length - 2);
		} else {
			ts->out[0] = SYNA_TCM_CMD_CONTINUE_WRITE;
			memcpy(&ts->out[1], &payload[idx * chunk_space - 2],
			       xfer_length);
		}

		error = syna_tcm_i2c_write(ts, ts->out, xfer_length + 1);
		if (error)
			return error;

		remaining -= xfer_length;

		if (chunks > 1)
			usleep_range(SYNA_TCM_WRITE_DELAY_US,
				     2 * SYNA_TCM_WRITE_DELAY_US);
	}

	return 0;
}

static int __syna_tcm_command(struct syna_tcm_i2c *ts, u8 command,
			      const u8 *payload, unsigned int length)
{
	struct device *dev = &ts->client->dev;
	unsigned long timeout = msecs_to_jiffies(SYNA_TCM_RESPONSE_TIMEOUT_MS);
	int error;

	lockdep_assert_held(&ts->cmd_lock);

	scoped_guard(mutex, &ts->io_lock) {
		ts->command = command;
		ts->command_state = SYNA_TCM_CMD_BUSY;
		ts->resp_length = 0;
		reinit_completion(&ts->cmd_done);

		error = syna_tcm_write_command(ts, command, payload, length);
		if (error)
			dev_err(dev, "failed to write command 0x%02x: %d\n",
				command, error);
	}

	if (!error && !wait_for_completion_timeout(&ts->cmd_done, timeout)) {
		dev_err(dev, "timed out waiting for response to command 0x%02x\n",
			command);
		error = -ETIMEDOUT;
	}

	guard(mutex)(&ts->io_lock);

	if (!error && ts->command_state != SYNA_TCM_CMD_IDLE) {
		dev_err(dev, "no valid response to command 0x%02x\n", command);
		error = -EIO;
	} else if (!error && ts->response_code != SYNA_TCM_STATUS_OK) {
		if (ts->resp_length)
			dev_err(dev, "command 0x%02x failed: status 0x%02x, error 0x%02x\n",
				command, ts->response_code, ts->resp[0]);
		else
			dev_err(dev, "command 0x%02x failed: status 0x%02x\n",
				command, ts->response_code);
		error = -EIO;
	}

	ts->command = SYNA_TCM_CMD_NONE;
	ts->command_state = SYNA_TCM_CMD_IDLE;

	return error;
}

static int syna_tcm_command(struct syna_tcm_i2c *ts, u8 command,
			    const u8 *payload, unsigned int length)
{
	guard(mutex)(&ts->cmd_lock);

	return __syna_tcm_command(ts, command, payload, length);
}

static u8 syna_tcm_mode(struct syna_tcm_i2c *ts)
{
	guard(mutex)(&ts->io_lock);

	return ts->id_info.mode;
}

static int syna_tcm_get_app_info(struct syna_tcm_i2c *ts)
{
	unsigned int timeout = SYNA_TCM_APP_STATUS_TIMEOUT_MS;
	unsigned int status;
	int error;

	guard(mutex)(&ts->cmd_lock);

	for (;;) {
		error = __syna_tcm_command(ts, SYNA_TCM_CMD_GET_APPLICATION_INFO,
					   NULL, 0);
		if (error)
			return error;

		if (ts->resp_length)
			memcpy(&ts->app_info, ts->resp,
			       min_t(unsigned int, sizeof(ts->app_info),
				     ts->resp_length));

		status = le16_to_cpu(ts->app_info.status);
		if ((status != SYNA_TCM_APP_STATUS_BOOTING &&
		     status != SYNA_TCM_APP_STATUS_UPDATING) || !timeout)
			return 0;

		msleep(SYNA_TCM_APP_STATUS_POLL_MS);
		timeout -= SYNA_TCM_APP_STATUS_POLL_MS;
	}
}

static int syna_tcm_check_application(struct syna_tcm_i2c *ts)
{
	unsigned int status = le16_to_cpu(ts->app_info.status);

	if (status != SYNA_TCM_APP_STATUS_OK) {
		dev_err(&ts->client->dev, "application firmware status 0x%02x\n",
			status);
		return -ENODEV;
	}

	return 0;
}

static int syna_tcm_start_application(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	u8 mode;
	int error;

	if (syna_tcm_mode(ts) != SYNA_TCM_MODE_APPLICATION) {
		error = syna_tcm_command(ts, SYNA_TCM_CMD_RUN_APPLICATION_FIRMWARE,
					 NULL, 0);
		if (error)
			dev_notice(dev, "failed to run application firmware: %d\n",
				   error);
	}

	mode = syna_tcm_mode(ts);
	if (mode != SYNA_TCM_MODE_APPLICATION) {
		dev_err(dev, "controller is in firmware mode 0x%02x\n", mode);
		return -ENODEV;
	}

	error = syna_tcm_get_app_info(ts);
	if (error)
		return error;

	return syna_tcm_check_application(ts);
}

static int syna_tcm_set_report_config(struct syna_tcm_i2c *ts)
{
	unsigned int length =
		le16_to_cpu(ts->app_info.max_touch_report_config_size);
	u8 *config;
	int error;

	if (length < SYNA_TCM_TOUCH_REPORT_CONFIG_SIZE)
		return -EINVAL;

	config = kzalloc(length, GFP_KERNEL);
	if (!config)
		return -ENOMEM;

	memcpy(config, syna_tcm_touch_config, sizeof(syna_tcm_touch_config));

	error = syna_tcm_command(ts, SYNA_TCM_CMD_SET_TOUCH_REPORT_CONFIG,
				 config, length);
	kfree(config);

	return error;
}

static int syna_tcm_get_report_config(struct syna_tcm_i2c *ts)
{
	int error;

	guard(mutex)(&ts->cmd_lock);

	error = __syna_tcm_command(ts, SYNA_TCM_CMD_GET_TOUCH_REPORT_CONFIG,
				   NULL, 0);
	if (error)
		return error;

	guard(mutex)(&ts->io_lock);

	error = syna_tcm_grow(&ts->config, &ts->config_size, ts->resp_length);
	if (error)
		return error;

	if (ts->resp_length)
		memcpy(ts->config, ts->resp, ts->resp_length);
	ts->config_length = ts->resp_length;

	dev_dbg(&ts->client->dev, "touch report config (%u bytes): %*ph\n",
		ts->config_length, min(ts->config_length, 32U), ts->config);

	return 0;
}

static int syna_tcm_configure(struct syna_tcm_i2c *ts)
{
	int error;

	scoped_guard(mutex, &ts->io_lock) {
		ts->report_touch = false;
		syna_tcm_release_contacts(ts);
	}

	error = syna_tcm_set_report_config(ts);
	if (error)
		dev_warn(&ts->client->dev,
			 "failed to set compact report config (%d); keeping firmware layout\n",
			 error);

	return syna_tcm_get_report_config(ts);
}

static void syna_tcm_start_reporting(struct syna_tcm_i2c *ts)
{
	guard(mutex)(&ts->io_lock);

	if (!ts->suspended)
		ts->report_touch = true;
}

static void syna_tcm_reset_pulse(struct syna_tcm_i2c *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(SYNA_TCM_RESET_ACTIVE_MS);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(SYNA_TCM_RESET_DELAY_MS);
}

static int syna_tcm_hw_reset(struct syna_tcm_i2c *ts)
{
	unsigned long timeout = msecs_to_jiffies(SYNA_TCM_RESPONSE_TIMEOUT_MS);
	int error = 0;

	scoped_guard(mutex, &ts->io_lock) {
		ts->resetting = true;
		reinit_completion(&ts->reset_done);
	}

	syna_tcm_reset_pulse(ts);

	if (!wait_for_completion_timeout(&ts->reset_done, timeout)) {
		dev_err(&ts->client->dev, "no identify report after reset\n");
		error = -ETIMEDOUT;
	}

	scoped_guard(mutex, &ts->io_lock)
		ts->resetting = false;

	return error;
}

static int syna_tcm_reinit(struct syna_tcm_i2c *ts)
{
	int error;

	guard(mutex)(&ts->reset_lock);

	scoped_guard(mutex, &ts->io_lock) {
		if (ts->suspended)
			return 0;
	}

	if (syna_tcm_mode(ts) != SYNA_TCM_MODE_APPLICATION)
		return 0;

	error = syna_tcm_get_app_info(ts);
	if (error)
		return error;

	error = syna_tcm_check_application(ts);
	if (error)
		return error;

	error = syna_tcm_configure(ts);
	if (error)
		return error;

	syna_tcm_start_reporting(ts);
	return 0;
}

static void syna_tcm_reinit_work(struct work_struct *work)
{
	struct syna_tcm_i2c *ts = container_of(work, struct syna_tcm_i2c,
					       reinit_work);
	int error;

	error = syna_tcm_reinit(ts);
	if (error)
		dev_err(&ts->client->dev,
			"failed to reconfigure after controller reset: %d\n",
			error);
}

static int syna_tcm_wake(struct syna_tcm_i2c *ts)
{
	int error;

	guard(mutex)(&ts->reset_lock);

	enable_irq(ts->client->irq);
	msleep(SYNA_TCM_IRQ_ENABLE_DELAY_MS);

	scoped_guard(mutex, &ts->io_lock)
		ts->suspended = false;

	error = syna_tcm_hw_reset(ts);
	if (error)
		return error;

	error = syna_tcm_start_application(ts);
	if (error)
		return error;

	error = syna_tcm_configure(ts);
	if (error)
		return error;

	syna_tcm_start_reporting(ts);
	return 0;
}

static void syna_tcm_resume_work(struct work_struct *work)
{
	struct syna_tcm_i2c *ts = container_of(to_delayed_work(work),
					       struct syna_tcm_i2c,
					       resume_work);
	int error;

	error = syna_tcm_wake(ts);
	if (error)
		dev_err(&ts->client->dev, "failed to reinitialize after resume: %d\n",
			error);
}

static int syna_tcm_power_on(struct syna_tcm_i2c *ts)
{
	int error;

	error = regulator_enable(ts->vdd);
	if (error)
		return error;

	error = regulator_enable(ts->avdd);
	if (error) {
		regulator_disable(ts->vdd);
		return error;
	}

	msleep(SYNA_TCM_POWER_DELAY_MS);
	syna_tcm_reset_pulse(ts);

	return 0;
}

static void syna_tcm_power_off(void *data)
{
	struct syna_tcm_i2c *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	regulator_disable(ts->avdd);
	regulator_disable(ts->vdd);
}

static void syna_tcm_free_buffers(void *data)
{
	struct syna_tcm_i2c *ts = data;

	kfree(ts->in);
	kfree(ts->temp);
	kfree(ts->out);
	kfree(ts->resp);
	kfree(ts->config);
}

static void syna_tcm_stop(void *data)
{
	struct syna_tcm_i2c *ts = data;

	scoped_guard(mutex, &ts->io_lock) {
		ts->ready = false;
		ts->report_touch = false;
	}

	cancel_work_sync(&ts->reinit_work);
	cancel_delayed_work_sync(&ts->resume_work);
}

#define SYNA_TCM_MAX_OBJECTS	10

static int syna_tcm_setup_input(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	struct input_dev *input = ts->input;
	int error;

	ts->max_x = le16_to_cpu(ts->app_info.max_x);
	ts->max_y = le16_to_cpu(ts->app_info.max_y);
	ts->max_objects = min_t(unsigned int,
				le16_to_cpu(ts->app_info.max_objects),
				SYNA_TCM_MAX_OBJECTS);

	if (!ts->max_x || !ts->max_y || !ts->max_objects)
		return dev_err_probe(dev, -EINVAL,
				     "invalid touch geometry %ux%u, %u objects\n",
				     ts->max_x, ts->max_y, ts->max_objects);

	ts->objects = devm_kcalloc(dev, ts->max_objects, sizeof(*ts->objects),
				   GFP_KERNEL);
	if (!ts->objects)
		return -ENOMEM;

	input->name = SYNA_TCM_INPUT_NAME;
	input->id.bustype = BUS_I2C;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	error = input_mt_init_slots(input, ts->max_objects,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return dev_err_probe(dev, error, "failed to init MT slots\n");

	error = input_register_device(input);
	if (error)
		return dev_err_probe(dev, error,
				     "failed to register input device\n");

	return 0;
}

static int syna_tcm_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct syna_tcm_i2c *ts;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -ENODEV, "I2C functionality missing\n");

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	i2c_set_clientdata(client, ts);

	error = devm_mutex_init(dev, &ts->reset_lock);
	if (error)
		return error;

	error = devm_mutex_init(dev, &ts->cmd_lock);
	if (error)
		return error;

	error = devm_mutex_init(dev, &ts->io_lock);
	if (error)
		return error;

	init_completion(&ts->cmd_done);
	init_completion(&ts->reset_done);
	INIT_WORK(&ts->reinit_work, syna_tcm_reinit_work);
	INIT_DELAYED_WORK(&ts->resume_work, syna_tcm_resume_work);

	error = devm_add_action_or_reset(dev, syna_tcm_free_buffers, ts);
	if (error)
		return error;

	ts->read_length = SYNA_TCM_MIN_READ_LENGTH;

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd),
				     "failed to get vdd supply\n");

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd),
				     "failed to get avdd supply\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset GPIO\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	error = syna_tcm_power_on(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to power on\n");

	error = devm_add_action_or_reset(dev, syna_tcm_power_off, ts);
	if (error)
		return error;

	error = devm_request_threaded_irq(dev, client->irq, syna_tcm_hardirq,
					  syna_tcm_irq, IRQF_ONESHOT,
					  dev_name(dev), ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request IRQ\n");

	msleep(SYNA_TCM_IRQ_ENABLE_DELAY_MS);

	error = syna_tcm_command(ts, SYNA_TCM_CMD_RESET, NULL, 0);
	if (error)
		return dev_err_probe(dev, error, "failed to reset controller\n");

	msleep(80);

	error = syna_tcm_start_application(ts);
	if (error)
		return error;

	error = syna_tcm_configure(ts);
	if (error)
		return dev_err_probe(dev, error,
				     "failed to set up touch reports\n");

	error = syna_tcm_setup_input(ts);
	if (error)
		return error;

	error = devm_add_action_or_reset(dev, syna_tcm_stop, ts);
	if (error)
		return error;

	scoped_guard(mutex, &ts->io_lock) {
		ts->ready = true;
		ts->report_touch = true;
	}

	dev_info(dev, "TouchComm v%u, %.*s, build %u: %ux%u, %u objects\n",
		 ts->id_info.version,
		 (int)strnlen(ts->id_info.part_number,
			      sizeof(ts->id_info.part_number)),
		 ts->id_info.part_number, le32_to_cpu(ts->id_info.build_id),
		 ts->max_x, ts->max_y, ts->max_objects);

	return 0;
}

static int syna_tcm_suspend(struct device *dev)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);
	int error;

	cancel_delayed_work_sync(&ts->resume_work);
	cancel_work_sync(&ts->reinit_work);

	scoped_guard(mutex, &ts->io_lock) {
		if (ts->suspended)
			return 0;

		ts->suspended = true;
		ts->report_touch = false;
		syna_tcm_release_contacts(ts);
	}

	cancel_work_sync(&ts->reinit_work);

	if (syna_tcm_mode(ts) == SYNA_TCM_MODE_APPLICATION &&
	    le16_to_cpu(ts->app_info.status) == SYNA_TCM_APP_STATUS_OK) {
		error = syna_tcm_command(ts, SYNA_TCM_CMD_ENTER_DEEP_SLEEP,
					 NULL, 0);
		if (error)
			dev_err(dev, "failed to enter deep sleep: %d\n", error);
	}

	disable_irq(ts->client->irq);

	return 0;
}

static int syna_tcm_resume(struct device *dev)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);

	scoped_guard(mutex, &ts->io_lock) {
		if (!ts->suspended)
			return 0;
	}

	mod_delayed_work(system_dfl_wq, &ts->resume_work,
			 msecs_to_jiffies(SYNA_TCM_RESUME_DELAY_MS));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(syna_tcm_pm_ops,
				syna_tcm_suspend, syna_tcm_resume);

static const struct i2c_device_id syna_tcm_i2c_ids[] = {
	{ "s3908" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, syna_tcm_i2c_ids);

static const struct of_device_id syna_tcm_of_match[] = {
	{ .compatible = "syna,s3908" },
	{ }
};
MODULE_DEVICE_TABLE(of, syna_tcm_of_match);

static struct i2c_driver syna_tcm_i2c_driver = {
	.driver = {
		.name = "synaptics_tcm_i2c",
		.of_match_table = syna_tcm_of_match,
		.pm = pm_sleep_ptr(&syna_tcm_pm_ops),
	},
	.probe = syna_tcm_i2c_probe,
	.id_table = syna_tcm_i2c_ids,
};
module_i2c_driver(syna_tcm_i2c_driver);

MODULE_DESCRIPTION("Synaptics TouchComm v1 I2C touchscreen driver");
MODULE_LICENSE("GPL");
