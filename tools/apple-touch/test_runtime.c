// SPDX-License-Identifier: GPL-2.0
/* Host-side input and SPI fixtures; tested functions come from apple_z2.c. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
#include <errno.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int16_t s16;
typedef int64_t s64;
typedef uint16_t __le16;
typedef uint32_t __le32;

#define __packed __attribute__((packed))
#define BIT(n) (1U << (n))
#define BIT_ULL(n) (UINT64_C(1) << (n))
#define GENMASK(h, l) ((UINT32_MAX >> (31 - (h))) & (UINT32_MAX << (l)))
#define S32_MAX INT32_MAX
#define U16_MAX UINT16_MAX
#define DIV_ROUND_CLOSEST_ULL(n, d) (((u64)(n) + (d) / 2) / (d))
#define DIV_ROUND_CLOSEST(n, d) (((n) + (d) / 2) / (d))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define swap(a, b) do { __typeof__(a) temporary = (a); (a) = (b); (b) = temporary; } while (0)
#define dev_warn(...) do { } while (0)
#define dev_warn_ratelimited(...) do { } while (0)
#define dev_err(...) do { } while (0)
#define dev_dbg(...) do { } while (0)
#define dev_info(...) do { } while (0)
#define SPI_DELAY_UNIT_USECS 1
#define MT_TOOL_FINGER 0

enum {
	ABS_MT_POSITION_X, ABS_MT_POSITION_Y, ABS_MT_WIDTH_MAJOR,
	ABS_MT_WIDTH_MINOR, ABS_MT_ORIENTATION, ABS_MT_TOUCH_MAJOR,
	ABS_MT_TOUCH_MINOR, ABS_X, ABS_Y, AXES,
};

struct completion { int unused; };
struct mutex { int unused; };
struct spi_delay { unsigned int value, unit; };
struct spi_device { struct spi_delay cs_setup, cs_hold, cs_inactive; };
struct spi_transfer { const void *tx_buf; void *rx_buf; size_t len; };
struct touchscreen_properties {
	unsigned int max_x, max_y;
	bool invert_x, invert_y, swap_x_y;
};
struct test_slot { int key; bool active; unsigned int frame, x, y; };
struct input_dev {
	struct test_slot slots[32];
	unsigned int slot, frame, state_updates, syncs, positions;
	bool drop_unused, touching;
	int minimum[AXES], maximum[AXES], resolution[AXES];
	unsigned long absbit[1];
};

static u16 get_unaligned_le16(const void *data)
{
	const u8 *bytes = data;

	return bytes[0] | (u16)bytes[1] << 8;
}

static u32 get_unaligned_le32(const void *data)
{
	const u8 *bytes = data;

	return get_unaligned_le16(bytes) | (u32)get_unaligned_le16(bytes + 2) << 16;
}

static void put_unaligned_le16(u16 value, void *data)
{
	u8 *bytes = data;

	bytes[0] = value;
	bytes[1] = value >> 8;
}

static void put_unaligned_le32(u32 value, void *data)
{
	put_unaligned_le16(value, data);
	put_unaligned_le16(value >> 16, (u8 *)data + 2);
}

#define le16_to_cpu(value) get_unaligned_le16(&(value))
#define input_abs_get_max(dev, axis) ((dev)->maximum[axis])
#define input_abs_get_min(dev, axis) ((dev)->minimum[axis])
#define input_abs_set_res(dev, axis, value) ((dev)->resolution[axis] = (value))
#define test_bit(bit, data) (((data)[0] >> (bit)) & 1)

/* Mirror key reuse/frame semantics from drivers/input/input-mt.c. */
static int input_mt_get_slot_by_key(struct input_dev *dev, int key)
{
	unsigned int i;

	for (i = 0; i < 32; i++)
		if (dev->slots[i].active && dev->slots[i].key == key)
			return i;
	for (i = 0; i < 32; i++)
		if (!dev->slots[i].active && dev->slots[i].frame != dev->frame) {
			dev->slots[i].key = key;
			return i;
		}
	return -1;
}

static void input_mt_slot(struct input_dev *dev, unsigned int slot)
{
	dev->slot = slot;
}

static bool input_mt_report_slot_state(struct input_dev *dev, int tool, bool active)
{
	dev->state_updates++;
	dev->slots[dev->slot].active = active;
	dev->slots[dev->slot].frame = dev->frame;
	return active;
}

static void touchscreen_report_pos(struct input_dev *dev,
		const struct touchscreen_properties *props,
		unsigned int x, unsigned int y, bool multitouch)
{
	if (props->invert_x)
		x = props->max_x - x;
	if (props->invert_y)
		y = props->max_y - y;
	if (props->swap_x_y)
		swap(x, y);
	dev->slots[dev->slot].x = x;
	dev->slots[dev->slot].y = y;
	dev->positions++;
}

static void input_report_abs(struct input_dev *dev, int axis, int value) { }

static void input_mt_sync_frame(struct input_dev *dev)
{
	unsigned int i;

	dev->touching = false;
	for (i = 0; i < 32; i++) {
		if (dev->drop_unused && dev->slots[i].frame != dev->frame)
			dev->slots[i].active = false;
		dev->touching |= dev->slots[i].active;
	}
	dev->frame++;
}

static void input_sync(struct input_dev *dev) { dev->syncs++; }

static u8 spi_header[16], spi_payload[4000];
static unsigned int spi_calls, delay_calls;
static void usleep_range(unsigned int minimum, unsigned int maximum)
{
	delay_calls++;
}

static int spi_sync_transfer(struct spi_device *spi,
		struct spi_transfer *xfers, unsigned int count)
{
	if (count != 1 || spi_calls > 1)
		return -EINVAL;
	memcpy(xfers[0].rx_buf, spi_calls++ ? spi_payload : spi_header, xfers[0].len);
	return 0;
}

static int spi_read(struct spi_device *spi, void *data, size_t len)
{
	struct spi_transfer xfer = { .rx_buf = data, .len = len };

	return spi_sync_transfer(spi, &xfer, 1);
}

#include "apple_z2_runtime.h"

#define CHECK(condition) do { if (!(condition)) { \
	fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #condition); \
	return false; \
} } while (0)

static struct input_dev input;
static struct spi_device spi;
static struct apple_z2 z2;
static u8 rx[APPLE_Z2_RX_BUF_SIZE], tx[APPLE_Z2_CMD_SIZE];

static void reset(enum apple_z2_variant variant)
{
	memset(&input, 0, sizeof(input));
	memset(&spi, 0, sizeof(spi));
	memset(&z2, 0, sizeof(z2));
	memset(rx, 0, sizeof(rx));
	memset(tx, 0, sizeof(tx));
	input.frame = 1;
	input.maximum[ABS_MT_POSITION_X] = 999;
	input.maximum[ABS_MT_POSITION_Y] = 1999;
	input.absbit[0] = BIT(ABS_X) | BIT(ABS_Y);
	z2.input_dev = &input;
	z2.spidev = &spi;
	z2.rx_buf = rx;
	z2.tx_buf = tx;
	z2.variant = variant;
	z2.props.max_x = 999;
	z2.props.max_y = 1999;
	z2.sensor_max_x = 10000;
	z2.sensor_max_y = 20000;
	z2.surface_descriptor_valid = true;
	spi_calls = delay_calls = 0;
}

static void j172_report(u8 *report, u32 x_bits, u32 y_bits, u8 state)
{
	memset(report, 0, APPLE_Z2_J172_HEADER_SIZE + APPLE_Z2_J172_CONTACT_SIZE);
	report[0] = APPLE_Z2_HID_REPORT_ID;
	report[2] = APPLE_Z2_J172_HEADER_SIZE;
	report[3] = 4;
	put_unaligned_le16(APPLE_Z2_J172_FLOAT_FORMAT, report + 12);
	put_unaligned_le16(APPLE_Z2_J172_CONTACT_SIZE, report + 16);
	report[22] = 1;
	report[32] = 7;
	report[33] = state;
	put_unaligned_le32(x_bits, report + 36);
	put_unaligned_le32(y_bits, report + 40);
}

static bool invalid_float_cannot_press(void)
{
	u8 report[80];
	u32 invalid[] = { 0x7fc00000, 0x7f800000, 0xff800000, 0x4f000000 };
	unsigned int i;

	for (i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		reset(APPLE_Z2_VARIANT_J172);
		j172_report(report, invalid[i], 0, APPLE_Z2_TOUCH_STARTED);
		apple_z2_parse_touches(&z2, report, sizeof(report));
		CHECK(!input.state_updates && !input.touching && !input.positions);
		j172_report(report, 0, invalid[i], APPLE_Z2_TOUCH_STARTED);
		apple_z2_parse_touches(&z2, report, sizeof(report));
		CHECK(!input.state_updates && !input.touching && !input.positions);
	}
	return true;
}

static bool valid_touch_and_release(void)
{
	u8 report[80];

	reset(APPLE_Z2_VARIANT_J207);
	/* 50000 and 100000 micrometres are the centre of the descriptor. */
	j172_report(report, 0x47435000, 0x47c35000, APPLE_Z2_TOUCH_STARTED);
	apple_z2_parse_touches(&z2, report, sizeof(report));
	CHECK(input.touching && input.positions == 1);
	CHECK(input.slots[0].x == 500 && input.slots[0].y == 999);
	/* A release need not carry finite coordinates. */
	j172_report(report, 0x7fc00000, 0x7fc00000, 0);
	apple_z2_parse_touches(&z2, report, sizeof(report));
	CHECK(!input.touching && !input.slots[0].active);
	return true;
}

static bool unknown_ipad_format_is_ignored(void)
{
	u8 report[80];

	reset(APPLE_Z2_VARIANT_J207);
	memset(report, 0, sizeof(report));
	report[0] = APPLE_Z2_HID_REPORT_ID;
	report[3] = 5;
	report[16] = 1;
	report[24] = 7;
	report[25] = APPLE_Z2_TOUCH_STARTED;
	apple_z2_parse_touches(&z2, report, sizeof(report));
	CHECK(!input.state_updates && !input.syncs && !input.touching);
	return true;
}

static bool truncated_ipad_header_is_ignored(void)
{
	u8 report[24] = { APPLE_Z2_HID_REPORT_ID, 0, 32, 4 };

	reset(APPLE_Z2_VARIANT_J172);
	apple_z2_parse_touches(&z2, report, sizeof(report));
	CHECK(!input.syncs);
	return true;
}

static bool d11_status_preserves_touches(void)
{
	u8 report[24] = { APPLE_Z2_D11_STATUS_REPORT };

	reset(APPLE_Z2_VARIANT_D11);
	input.drop_unused = true;
	input.slots[0].active = true;
	input.touching = true;
	apple_z2_dispatch_frame(&z2, report, sizeof(report));
	CHECK(input.slots[0].active && input.touching && !input.syncs);
	return true;
}

static bool iphone_legacy_touch_is_preserved(void)
{
	u8 report[24 + sizeof(struct apple_z2_finger)] = { 0 };

	reset(APPLE_Z2_VARIANT_D111);
	report[0] = APPLE_Z2_D111_TOUCH_REPORT;
	report[16] = 1;
	report[24] = 9;
	report[25] = APPLE_Z2_TOUCH_STARTED;
	put_unaligned_le16(5000, report + 28);
	put_unaligned_le16(10000, report + 30);
	apple_z2_dispatch_frame(&z2, report, sizeof(report));
	CHECK(input.touching && input.positions == 1);
	CHECK(input.slots[0].x == 500 && input.slots[0].y == 999);
	return true;
}

static void descriptor(void)
{
	rx[0] = APPLE_Z2_CMD_CTRL_READ_LONG;
	rx[1] = APPLE_Z2_REPORT_SURFACE;
	put_unaligned_le32(10000, rx + 3);
	put_unaligned_le32(40000, rx + 7);
	put_unaligned_le16(10000, rx + 15);
	put_unaligned_le16(20000, rx + 17);
	apple_z2_z2_checksum(rx, 21);
}

static bool swapped_axes_resolution(void)
{
	reset(APPLE_Z2_VARIANT_J207);
	z2.props.swap_x_y = true;
	swap(input.maximum[ABS_MT_POSITION_X], input.maximum[ABS_MT_POSITION_Y]);
	descriptor();
	CHECK(!apple_z2_store_surface_descriptor(&z2, 16));
	CHECK(input.resolution[ABS_MT_POSITION_X] == 5);
	CHECK(input.resolution[ABS_MT_POSITION_Y] == 10);
	CHECK(input.resolution[ABS_X] == 5 && input.resolution[ABS_Y] == 10);
	return true;
}

static bool descriptor_checksum_is_checked(void)
{
	reset(APPLE_Z2_VARIANT_J172);
	descriptor();
	rx[5] ^= 1;
	CHECK(apple_z2_store_surface_descriptor(&z2, 16) == -EPROTO);
	return true;
}

static bool ipad_payload_honors_delay(void)
{
	reset(APPLE_Z2_VARIANT_J207);
	z2.z2_inter_packet_delay_us = 1000;
	memset(spi_header, 0, sizeof(spi_header));
	memset(spi_payload, 0, sizeof(spi_payload));
	spi_header[0] = APPLE_Z2_REPLY_INTERRUPT_DATA;
	put_unaligned_le16(2, spi_header + 1);
	spi_payload[0] = 0xea;
	spi_payload[1] = 1;
	spi_payload[2] = 2;
	spi_payload[4] = (u8)-(0xea + 1 + 2);
	CHECK(!apple_z2_read_packet(&z2));
	CHECK(z2.runtime_frame_valid && spi_calls == 2 && delay_calls == 2);
	return true;
}

static bool zero_delay_clears_previous_setting(void)
{
	reset(APPLE_Z2_VARIANT_D111);
	z2.z2_cs_delay_us = 1000;
	z2.z2_inter_packet_delay_us = 2000;
	apple_z2_apply_z2_delays(&z2);
	CHECK(spi.cs_setup.value == 1000 && spi.cs_inactive.value == 2000);
	z2.z2_cs_delay_us = z2.z2_inter_packet_delay_us = 0;
	apple_z2_apply_z2_delays(&z2);
	CHECK(!spi.cs_setup.value && !spi.cs_hold.value && !spi.cs_inactive.value);
	return true;
}

int main(void)
{
	static const struct { const char *name; bool (*run)(void); } tests[] = {
		{ "invalid float cannot press", invalid_float_cannot_press },
		{ "valid iPad touch and release", valid_touch_and_release },
		{ "unknown iPad format", unknown_ipad_format_is_ignored },
		{ "truncated iPad header", truncated_ipad_header_is_ignored },
		{ "D11 status preserves touches", d11_status_preserves_touches },
		{ "iPhone legacy touch", iphone_legacy_touch_is_preserved },
		{ "swapped axes resolution", swapped_axes_resolution },
		{ "surface checksum", descriptor_checksum_is_checked },
		{ "iPad payload delay", ipad_payload_honors_delay },
		{ "zero delay clears setting", zero_delay_clears_previous_setting },
	};
	unsigned int i, failed = 0;

	for (i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
		bool passed = tests[i].run();

		printf("%s: %s\n", passed ? "PASS" : "FAIL", tests[i].name);
		failed += !passed;
	}
	return failed ? 1 : 0;
}
