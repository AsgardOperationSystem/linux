// SPDX-License-Identifier: GPL-2.0-only
/*
 * RSInput Gamepad Driver
 *
 * Copyright (C) 2024 Teguh Sobirin <teguh@sobir.in>
 *
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/minmax.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/platform_device.h>
#include <uapi/linux/sched/types.h>

static int update_params=0;

static int trigger_left_max=0x610;
static int trigger_left_deadzone=0x0;
static int trigger_left_antideadzone=0x0;

static int trigger_right_max=0x610;
static int trigger_right_deadzone=0x0;
static int trigger_right_antideadzone=0x0;

static int axis_leftx_min=-0x580;
static int axis_leftx_center=0x0;
static int axis_leftx_max=0x580;
static int axis_leftx_deadzone=0x0;
static int axis_leftx_antideadzone=0x0;

static int axis_lefty_min=-0x580;
static int axis_lefty_center=0x0;
static int axis_lefty_max=0x580;
static int axis_lefty_deadzone=0x0;
static int axis_lefty_antideadzone=0x0;

static int axis_rightx_min=-0x580;
static int axis_rightx_center=0x0;
static int axis_rightx_max=0x580;
static int axis_rightx_deadzone=0x0;
static int axis_rightx_antideadzone=0x0;

static int axis_righty_min=-0x580;
static int axis_righty_center=0x0;
static int axis_righty_max=0x580;
static int axis_righty_deadzone=0x0;
static int axis_righty_antideadzone=0x0;

module_param(update_params,int,0660);

module_param(trigger_left_max,int,0660);
module_param(trigger_left_deadzone,int,0660);
module_param(trigger_left_antideadzone,int,0660);

module_param(trigger_right_max,int,0660);
module_param(trigger_right_deadzone,int,0660);
module_param(trigger_right_antideadzone,int,0660);

module_param(axis_leftx_min,int,0660);
module_param(axis_leftx_center,int,0660);
module_param(axis_leftx_max,int,0660);
module_param(axis_leftx_deadzone,int,0660);
module_param(axis_leftx_antideadzone,int,0660);

module_param(axis_lefty_min,int,0660);
module_param(axis_lefty_center,int,0660);
module_param(axis_lefty_max,int,0660);
module_param(axis_lefty_deadzone,int,0660);
module_param(axis_lefty_antideadzone,int,0660);

module_param(axis_rightx_min,int,0660);
module_param(axis_rightx_center,int,0660);
module_param(axis_rightx_max,int,0660);
module_param(axis_rightx_deadzone,int,0660);
module_param(axis_rightx_antideadzone,int,0660);

module_param(axis_righty_min,int,0660);
module_param(axis_righty_center,int,0660);
module_param(axis_righty_max,int,0660);
module_param(axis_righty_deadzone,int,0660);
module_param(axis_righty_antideadzone,int,0660);

#define INT_SIGN(X) ((X > 0) - (X < 0))

#define FRAME_HEAD_1              0xA5
#define FRAME_HEAD_2              0xD3
#define FRAME_HEAD_3              0x5A
#define FRAME_HEAD_4              0x3D

#define CMD_COMMOD                0x01
#define CMD_STATUS                0x02

#define DATA_COMMOD_VERSION       0x02
#define DATA_COMMOD_SET_PAR       0x05

#define FRAME_POS_SEQ             4
#define FRAME_POS_CMD             5
#define FRAME_POS_LEN_L           6
#define FRAME_POS_LEN_H           7
#define FRAME_POS_DATA_1          8
#define FRAME_POS_DATA_2          9
#define FRAME_POS_DATA_3          10
#define FRAME_POS_DATA_4          11
#define FRAME_POS_DATA_5          12
#define FRAME_POS_DATA_6          13
#define FRAME_POS_DATA_7          14
#define FRAME_POS_DATA_8          15
#define FRAME_POS_DATA_9          16
#define FRAME_POS_DATA_10         17
#define FRAME_POS_DATA_11         18
#define FRAME_POS_DATA_12         19
#define FRAME_POS_DATA_13         20
#define FRAME_POS_DATA_14         21

#define MCU_PKT_SIZE_MIN          9

#define MCU_VERSION_MAX_LEN       64

/*
 * MCU power-on handshake tuning. After the enable rail is raised the MCU
 * firmware needs a variable amount of time to boot before it can parse
 * commands. Rather than blindly sleeping, we send a version request and wait
 * for the asynchronous version reply before sending the parameter command that
 * selects framed-report mode, and for that command's acknowledgement. Each
 * reply is waited for up to MCU_ACK_TIMEOUT_MS; if one does not come we redo
 * the power-cycle/version/params sequence up to MCU_INIT_MAX_ATTEMPTS times.
 */
#define MCU_ACK_TIMEOUT_MS          500
#define MCU_INIT_MAX_ATTEMPTS       3

/* A failed resume init is retried from a work this often, this many times. */
#define MCU_RESUME_RETRY_MS         2000
#define MCU_RESUME_MAX_RETRIES      5

struct rsinput_driver {
    struct serdev_device *serdev;
    struct input_dev *input;
    struct platform_device *platform_dev;
    struct regulator *vdd;
    bool vdd_off;
    struct gpio_desc *boot_gpio;
    struct gpio_desc *enable_gpio;
    struct gpio_desc *reset_gpio;
    bool invert_x;
    bool invert_y;
    bool invert_rx;
    bool invert_ry;
    uint8_t rx_buf[1024];
    size_t rx_len;
    uint8_t sequence_number;
    struct completion ack;
    /*
     * The CMD_COMMOD reply the init path is waiting for (DATA_COMMOD_VERSION or
     * DATA_COMMOD_SET_PAR), 0 for none. Set by the init path (probe, resume
     * work) before it sends the request; the rx callback completes ack only for
     * that reply. ack_lock makes the check and the complete() one step against
     * the init path rearming for its next request, so a late reply to one
     * request cannot complete the next, and one outside a handshake completes
     * nothing.
     */
    spinlock_t ack_lock;
    uint8_t ack_pending;
    struct delayed_work resume_work;
    unsigned int resume_retries;
    /* The UART is closed: a reopen for a retry failed (the work tries again). */
    bool port_closed;
};

static bool rumble_enable = true;
module_param(rumble_enable, bool, 0660);

static const unsigned int keymap[] = {
    BTN_DPAD_UP, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT,
    BTN_NORTH,   BTN_WEST,	    BTN_EAST,	   BTN_SOUTH,
    BTN_TL,	     BTN_TR,	    BTN_SELECT,	   BTN_START,
    BTN_THUMBL,  BTN_THUMBR,    BTN_MODE,	   BTN_BACK
};

static uint8_t compute_checksum(const uint8_t *data, size_t len) {
    uint8_t checksum = 0;

    for (size_t i = FRAME_POS_SEQ; i < len - 1; i++) {
        checksum ^= data[i];
    }

    return checksum;
}

static int rsinput_send_command(struct rsinput_driver *drv, uint8_t cmd, const uint8_t *data, size_t len) {
    uint8_t frame[256];
    uint8_t checksum = 0;
    size_t frame_len = 0;

    frame[frame_len++] = FRAME_HEAD_1;
    frame[frame_len++] = FRAME_HEAD_2;
    frame[frame_len++] = FRAME_HEAD_3;
    frame[frame_len++] = FRAME_HEAD_4;

    /* Stamp the current sequence number into the frame, then advance it. */
    frame[frame_len++] = drv->sequence_number;
    drv->sequence_number++;

    frame[frame_len++] = cmd;

    frame[frame_len++] = len & 0xFF;
    frame[frame_len++] = (len >> 8) & 0xFF;

    if (data && len) {
        memcpy(&frame[frame_len], data, len);
        frame_len += len;
    }

    checksum = compute_checksum(frame, frame_len + 1);
    frame[frame_len++] = checksum;

    return serdev_device_write_buf(drv->serdev, frame, frame_len);
}

/*
 * Power-cycle the MCU: hold it off (enable low, in reset) for a moment, then
 * bring it up. The AYN boards have no reset line, so dropping enable is what
 * actually resets a wedged MCU on a retry. The fixed delay only bounds the
 * GPIO/rail settling, not the MCU firmware boot time -- readiness is
 * established afterwards by the version handshake, not by a blind sleep.
 */
static void rsinput_power_on_mcu(struct rsinput_driver *drv) {
    if (drv->boot_gpio)
        gpiod_set_value_cansleep(drv->boot_gpio, 0);

    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    msleep(100);

    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 1);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 1);
}

static void rsinput_set_ack_pending(struct rsinput_driver *drv, uint8_t sub) {
    unsigned long flags;

    spin_lock_irqsave(&drv->ack_lock, flags);
    reinit_completion(&drv->ack);
    drv->ack_pending = sub;
    spin_unlock_irqrestore(&drv->ack_lock, flags);
}

/* From the rx callback: sub is a reply the MCU sent. */
static void rsinput_ack(struct rsinput_driver *drv, uint8_t sub) {
    unsigned long flags;

    spin_lock_irqsave(&drv->ack_lock, flags);
    if (drv->ack_pending == sub)
        complete(&drv->ack);
    spin_unlock_irqrestore(&drv->ack_lock, flags);
}

/*
 * Send a CMD_COMMOD request and wait for the MCU's reply to it. The window is
 * armed before the write so a fast reply landing between the write and the
 * wait is not missed. The MCU does not echo the request's sequence byte, so
 * any reply of the awaited kind inside the window counts.
 */
static int rsinput_request(struct rsinput_driver *drv, const uint8_t *data, size_t len) {
    int error;

    rsinput_set_ack_pending(drv, data[0]);

    error = rsinput_send_command(drv, CMD_COMMOD, data, len);
    if (error >= 0 && error < len + MCU_PKT_SIZE_MIN)
        error = -EIO;
    if (error >= 0 &&
        !wait_for_completion_timeout(&drv->ack, msecs_to_jiffies(MCU_ACK_TIMEOUT_MS)))
        error = -ETIMEDOUT;

    rsinput_set_ack_pending(drv, 0);
    return error < 0 ? error : 0;
}

static int rsinput_init_commands(struct rsinput_driver *drv) {
    static const uint8_t version_request[] = {DATA_COMMOD_VERSION};
    static const uint8_t mcu_params[] = {
        DATA_COMMOD_SET_PAR,
        0x01,
        0x00, 0x00, 0x00, 0x28,
        0x00, 0x00, 0x00, 0x07
    };
    int attempt;
    int error = 0;

    /*
     * The MCU's post-power boot time varies. Power it up, ask for its version,
     * and only send the parameter command (which selects framed-report mode)
     * once the version reply has arrived; then wait for the parameters to be
     * acknowledged too. A params command lost on an unlucky boot leaves the MCU
     * in its default free-running stream with no usable reports, so either
     * reply missing means power-cycle and start over. A status report counts
     * as the params' acknowledgement too: the reports are what the params are
     * for, so once one arrives the pad works, whatever an MCU firmware that
     * does not ack them would have answered.
     */
    for (attempt = 1; attempt <= MCU_INIT_MAX_ATTEMPTS; attempt++) {
        rsinput_power_on_mcu(drv);

        error = rsinput_request(drv, version_request, sizeof(version_request));
        if (!error)
            error = rsinput_request(drv, mcu_params, sizeof(mcu_params));
        if (!error)
            return 0;

        dev_warn(&drv->serdev->dev, "MCU init attempt %d/%d failed: %d\n",
                 attempt, MCU_INIT_MAX_ATTEMPTS, error);
    }

    dev_err(&drv->serdev->dev, "MCU init failed: %d\n", error);
    return error;
}

static void handle_cmd_commod(struct rsinput_driver *drv, const uint8_t *data, size_t payload_length) {
    uint8_t sub;

    /* Without a payload, the byte after the length is the checksum. */
    if (payload_length < 1) {
        dev_warn_ratelimited(&drv->serdev->dev, "Empty CMD_COMMOD frame\n");
        return;
    }
    sub = data[FRAME_POS_DATA_1];

    switch (sub) {
        case DATA_COMMOD_VERSION:
            {
                char mcu_version[MCU_VERSION_MAX_LEN] = {0};
                size_t version_length = payload_length;
                if (version_length > MCU_VERSION_MAX_LEN - 1) {
                    version_length = MCU_VERSION_MAX_LEN - 1;
                }
                memcpy(mcu_version, &data[FRAME_POS_DATA_1], version_length);
                mcu_version[version_length] = '\0';
                dev_info(&drv->serdev->dev, "MCU Version: %s\n", mcu_version);
            }
            break;
        case DATA_COMMOD_SET_PAR:
            dev_info(&drv->serdev->dev, "MCU parameters set successfully\n");
            break;
        default:
            dev_warn(&drv->serdev->dev, "Unhandled CMD_COMMOD sub-command: 0x%02x\n", sub);
            return;
    }

    rsinput_ack(drv, sub);
}

static void rsinput_set_abs_ranges(struct input_dev *input) {
    input_set_abs_params(input, ABS_X,
        INT_SIGN(axis_leftx_min) * ( abs(axis_leftx_min) - axis_leftx_antideadzone ),
        INT_SIGN(axis_leftx_max) * ( abs(axis_leftx_max) - axis_leftx_antideadzone ),
        0, 0);
    input_set_abs_params(input, ABS_Y,
        INT_SIGN(axis_lefty_min) * ( abs(axis_lefty_min) - axis_lefty_antideadzone ),
        INT_SIGN(axis_lefty_max) * ( abs(axis_lefty_max) - axis_lefty_antideadzone ),
        0, 0);
    input_set_abs_params(input, ABS_RX,
        INT_SIGN(axis_rightx_min) * ( abs(axis_rightx_min) - axis_rightx_antideadzone ),
        INT_SIGN(axis_rightx_max) * ( abs(axis_rightx_max) - axis_rightx_antideadzone ),
        0, 0);
    input_set_abs_params(input, ABS_RY,
        INT_SIGN(axis_righty_min) * ( abs(axis_righty_min) - axis_righty_antideadzone ),
        INT_SIGN(axis_righty_max) * ( abs(axis_righty_max) - axis_righty_antideadzone ),
        0, 0);
    input_set_abs_params(input, ABS_Z, 0, trigger_left_max - trigger_left_antideadzone, 0, 30);
    input_set_abs_params(input, ABS_RZ, 0, trigger_right_max - trigger_right_antideadzone, 0, 30);
}

/* A trigger's travel from its rest reading, within the range reported for it. */
static int rsinput_trigger(const uint8_t *raw, int max, int deadzone, int antideadzone) {
    int value = max - (raw[0] | (raw[1] << 8));

    if (value < deadzone)
        return 0;
    return clamp(value - antideadzone, 0, max - antideadzone);
}

static void handle_cmd_status(struct rsinput_driver *drv, const uint8_t *data, size_t payload_length) {
    unsigned long keys;
    int i;

    if (payload_length < 14) {
        dev_warn_ratelimited(&drv->serdev->dev, "Invalid CMD_STATUS response length\n");
        return;
    }

    /* A report: the params took (see init). */
    rsinput_ack(drv, DATA_COMMOD_SET_PAR);

    if (update_params) {
        rsinput_set_abs_ranges(drv->input);
        update_params = 0;
    }

    /*
     * Every report holds the whole button state: report all of it, and let
     * the input core pass on only the changes. No state of our own to go stale
     * when the core releases the keys across suspend.
     */
    keys = data[FRAME_POS_DATA_1] | (data[FRAME_POS_DATA_2] << 8);
    for (i = 0; i < ARRAY_SIZE(keymap); i++)
        input_report_key(drv->input, keymap[i], keys & BIT(i));

    int z = rsinput_trigger(&data[FRAME_POS_DATA_3], trigger_left_max,
                            trigger_left_deadzone, trigger_left_antideadzone);
    int rz = rsinput_trigger(&data[FRAME_POS_DATA_5], trigger_right_max,
                             trigger_right_deadzone, trigger_right_antideadzone);

    int16_t raw_x = -(int16_t)(data[FRAME_POS_DATA_7] | (data[FRAME_POS_DATA_8] << 8));
    int16_t x = raw_x + axis_leftx_center;
    x = ( abs(x) < axis_leftx_deadzone ) ? 0 : INT_SIGN(x) * ( abs(x) - axis_leftx_antideadzone );

    int16_t raw_y = -(int16_t)(data[FRAME_POS_DATA_9] | (data[FRAME_POS_DATA_10] << 8));
    int16_t y = raw_y + axis_lefty_center;
    y = ( abs(y) < axis_lefty_deadzone ) ? 0 : INT_SIGN(y) * ( abs(y) - axis_lefty_antideadzone );

    int16_t raw_rx = -(int16_t)(data[FRAME_POS_DATA_11] | (data[FRAME_POS_DATA_12] << 8));
    int16_t rx = raw_rx + axis_rightx_center;
    rx = ( abs(rx) < axis_rightx_deadzone ) ? 0 : INT_SIGN(rx) * ( abs(rx) - axis_rightx_antideadzone );

    int16_t raw_ry = -(int16_t)(data[FRAME_POS_DATA_13] | (data[FRAME_POS_DATA_14] << 8));
    int16_t ry = raw_ry + axis_righty_center;
    ry = ( abs(ry) < axis_righty_deadzone ) ? 0 : INT_SIGN(ry) * ( abs(ry) - axis_righty_antideadzone );

    input_report_abs(drv->input, ABS_Z, z);
    input_report_abs(drv->input, ABS_RZ, rz);
    input_report_abs(drv->input, ABS_X, drv->invert_x ? x * (-1) : x);
    input_report_abs(drv->input, ABS_Y, drv->invert_y ? y * (-1) : y);
    input_report_abs(drv->input, ABS_RX, drv->invert_rx ? rx * (-1) : rx);
    input_report_abs(drv->input, ABS_RY, drv->invert_ry ? ry * (-1) : ry);

    input_sync(drv->input);
}

/* A whole frame whose header, length and checksum rsinput_rx() has checked. */
static void rsinput_handle_frame(struct rsinput_driver *drv, const uint8_t *frame, size_t payload_length) {
    switch (frame[FRAME_POS_CMD]) {
        case CMD_COMMOD:
            handle_cmd_commod(drv, frame, payload_length);
            break;
        case CMD_STATUS:
            handle_cmd_status(drv, frame, payload_length);
            break;
        default:
            dev_warn_ratelimited(&drv->serdev->dev, "Unhandled command: 0x%02X\n", frame[FRAME_POS_CMD]);
            break;
    }
}

/*
 * serdev makes no framing guarantee: a callback may contain part of a
 * frame or multiple frames.
 */
static size_t rsinput_rx(struct serdev_device *serdev, const u8 *data, size_t count) {
    struct rsinput_driver *drv = serdev_device_get_drvdata(serdev);
    size_t consumed = 0, avail;

    if (!drv || !data || count == 0) {
        dev_warn_ratelimited(&serdev->dev, "Invalid RX data\n");
        return count;
    }

    /*
     * Asgard 1023: after power-up the MCU free-runs at a high rate, and during
     * resume the tty flush work can fall behind and hand us more than rx_buf
     * holds in a single call. Dropping the whole chunk also dropped the reply
     * buried in it, so the init handshake timed out. Parse it in slices
     * instead; each slice fits rx_buf alongside a partial frame.
     */
    if (count > sizeof(drv->rx_buf) / 2) {
        size_t off = 0;

        while (off < count) {
            size_t n = min(count - off, sizeof(drv->rx_buf) / 2);

            rsinput_rx(serdev, data + off, n);
            off += n;
        }
        return count;
    }

    /*
     * If the buffered partial frame plus the new bytes would overflow the
     * buffer, discard the partial frame and resynchronise on the new bytes.
     */
    if (drv->rx_len + count > sizeof(drv->rx_buf))
        drv->rx_len = 0;

    memcpy(drv->rx_buf + drv->rx_len, data, count);
    drv->rx_len += count;
    avail = drv->rx_len;

    while (avail >= MCU_PKT_SIZE_MIN) {
        const uint8_t *frame = drv->rx_buf + consumed;
        uint16_t payload_length;
        size_t frame_length;

        if (frame[0] != FRAME_HEAD_1 || frame[1] != FRAME_HEAD_2 ||
            frame[2] != FRAME_HEAD_3 || frame[3] != FRAME_HEAD_4) {
            consumed++;
            avail--;
            continue;
        }

        payload_length = frame[FRAME_POS_LEN_L] |
                         (frame[FRAME_POS_LEN_H] << 8);
        frame_length = MCU_PKT_SIZE_MIN + payload_length;

        if (frame_length > sizeof(drv->rx_buf)) {
            consumed++;
            avail--;
            continue;
        }

        if (avail < frame_length)
            break;

        /*
         * A header match can be a false one inside other data; its length
         * then spans real frames, so resync a byte later, not past it.
         */
        if (compute_checksum(frame, frame_length) != frame[frame_length - 1]) {
            dev_warn_ratelimited(&serdev->dev, "Checksum mismatch\n");
            consumed++;
            avail--;
            continue;
        }

        rsinput_handle_frame(drv, frame, payload_length);
        consumed += frame_length;
        avail -= frame_length;
    }

    if (consumed) {
        memmove(drv->rx_buf, drv->rx_buf + consumed, avail);
        drv->rx_len = avail;
    }

    return count;
}

static const struct serdev_device_ops rsinput_rx_ops = {
    .receive_buf = rsinput_rx,
};

extern int qcom_spmi_haptics_global_upload(struct ff_effect *effect);
extern int qcom_spmi_haptics_global_playback(int effect_id, int val);

static int rsinput_rumble_upload(struct input_dev *dev, struct ff_effect *effect, struct ff_effect *old) {
	if (!rumble_enable)
		return 0;

	return qcom_spmi_haptics_global_upload(effect);
}
static int rsinput_rumble_play(struct input_dev *dev, int effect_id, int val) {
	/* A stop always goes through: rumble may have been disabled mid-effect. */
	if (!rumble_enable && val)
		return 0;

	return qcom_spmi_haptics_global_playback(effect_id, val);
}

static void rsinput_vdd_disable(void *data)
{
    struct rsinput_driver *drv = data;

    /* Balanced against suspend, which may have dropped it already. */
    if (!drv->vdd_off)
        regulator_disable(drv->vdd);
}

static void rsinput_resume_work(struct work_struct *work);

static int rsinput_probe(struct serdev_device *serdev) {
    struct rsinput_driver *drv;
    u32 gamepad_bus = 0;
    u32 gamepad_vid = 0;
    u32 gamepad_pid = 0;
    u32 gamepad_rev = 0;
    int error;

    drv = devm_kzalloc(&serdev->dev, sizeof(*drv), GFP_KERNEL);
    if (!drv)
    return -ENOMEM;

    init_completion(&drv->ack);
    spin_lock_init(&drv->ack_lock);

    drv->invert_x = device_property_present(&serdev->dev, "invert-x");
    drv->invert_y = device_property_present(&serdev->dev, "invert-y");
    drv->invert_rx = device_property_present(&serdev->dev, "invert-rx");
    drv->invert_ry = device_property_present(&serdev->dev, "invert-ry");

    {
        u32 range;
        if (!device_property_read_u32(&serdev->dev, "axis-range", &range)) {
            axis_leftx_min  = -range;
            axis_leftx_max  =  range;
            axis_lefty_min  = -range;
            axis_lefty_max  =  range;
            axis_rightx_min = -range;
            axis_rightx_max =  range;
            axis_righty_min = -range;
            axis_righty_max =  range;

            dev_info(&serdev->dev, "DT axis-range override applied: ±%u\n", range);
        }
    }

    {
        u32 deadzone;

        if (!device_property_read_u32(&serdev->dev, "trigger-left-deadzone", &deadzone)) {
            trigger_left_deadzone = deadzone;
            dev_info(&serdev->dev, "DT trigger-left-deadzone override applied: %u\n", deadzone);
        }

        if (!device_property_read_u32(&serdev->dev, "trigger-right-deadzone", &deadzone)) {
            trigger_right_deadzone = deadzone;
            dev_info(&serdev->dev, "DT trigger-right-deadzone override applied: %u\n", deadzone);
        }
    }

    drv->vdd = devm_regulator_get(&serdev->dev, "vdd");
    if (IS_ERR(drv->vdd)) {
        error = PTR_ERR(drv->vdd);
        return error;
    }

    error = regulator_enable(drv->vdd);
        if (error < 0) {
        return error;
    }

    error = devm_add_action_or_reset(&serdev->dev, rsinput_vdd_disable, drv);
    if (error)
        return error;

    INIT_DELAYED_WORK(&drv->resume_work, rsinput_resume_work);

    drv->boot_gpio =
        devm_gpiod_get_optional(&serdev->dev, "boot", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->boot_gpio))
        return dev_err_probe(&serdev->dev, PTR_ERR(drv->boot_gpio),
                             "Unable to get boot gpio\n");

    drv->enable_gpio =
        devm_gpiod_get_optional(&serdev->dev, "enable", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->enable_gpio))
        return dev_err_probe(&serdev->dev, PTR_ERR(drv->enable_gpio),
                             "Unable to get enable gpio\n");

    drv->reset_gpio =
        devm_gpiod_get_optional(&serdev->dev, "reset", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->reset_gpio))
        return dev_err_probe(&serdev->dev, PTR_ERR(drv->reset_gpio),
                             "Unable to get reset gpio\n");

    drv->serdev = serdev;
    drv->sequence_number = 0;

    drv->input = devm_input_allocate_device(&serdev->dev);
    if (!drv->input)
        return -ENOMEM;

    drv->input->phys = "rsinput-gamepad/input0";

    error = device_property_read_string(&serdev->dev, "gamepad-name", &drv->input->name);
    if (error) {
        drv->input->name = "RSInput Gamepad";
    }

    device_property_read_u32(&serdev->dev, "gamepad-bus", &gamepad_bus);
    device_property_read_u32(&serdev->dev, "gamepad-vid", &gamepad_vid);
    device_property_read_u32(&serdev->dev, "gamepad-pid", &gamepad_pid);
    device_property_read_u32(&serdev->dev, "gamepad-rev", &gamepad_rev);

    drv->input->id.bustype = (u16)gamepad_bus;
    drv->input->id.vendor  = (u16)gamepad_vid;
    drv->input->id.product = (u16)gamepad_pid;
    drv->input->id.version = (u16)gamepad_rev;

    __set_bit(EV_KEY, drv->input->evbit);
    for (int i = 0; i < ARRAY_SIZE(keymap); i++)
        input_set_capability(drv->input, EV_KEY, keymap[i]);

    __set_bit(EV_ABS, drv->input->evbit);
    rsinput_set_abs_ranges(drv->input);

    input_set_capability(drv->input, EV_FF, FF_PERIODIC);

    error = input_ff_create(drv->input, 1);
    if (error) {
        pr_err("Unable to create force feedback dev!\n");
        return error;
    }

    drv->input->ff->upload = rsinput_rumble_upload;
    drv->input->ff->playback = rsinput_rumble_play;

    error = input_register_device(drv->input);
    if (error)
        return error;

    /* Set up before opening: the MCU may already be sending. */
    serdev_device_set_drvdata(serdev, drv);
    serdev_device_set_client_ops(serdev, &rsinput_rx_ops);

    error = serdev_device_open(serdev);
    if (error)
        return dev_err_probe(&serdev->dev, error, "Unable to open UART device\n");

    error = serdev_device_set_baudrate(serdev, 115200);
    if (error < 0) {
        dev_err_probe(&serdev->dev, error, "Failed to set up host baud rate\n");
        goto err_close;
    }

    serdev_device_set_flow_control(serdev, false);

    /* An MCU slow to come up gets the resume path's retries, not a dead pad. */
    if (rsinput_init_commands(drv) < 0) {
        drv->resume_retries = 0;
        schedule_delayed_work(&drv->resume_work,
                              msecs_to_jiffies(MCU_RESUME_RETRY_MS));
    }

    return 0;

err_close:
    serdev_device_close(serdev);
    return error;
}

static void rsinput_remove(struct serdev_device *serdev) {
    struct rsinput_driver *drv = serdev_device_get_drvdata(serdev);

    cancel_delayed_work_sync(&drv->resume_work);
    if (!drv->port_closed)
        serdev_device_close(serdev);
    input_unregister_device(drv->input);
    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    /* rsinput_vdd_disable() drops the supply. */
}

static int rsinput_suspend(struct device *dev)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);
    int error;

    cancel_delayed_work_sync(&drv->resume_work);

    /*
     * The MCU streams gamepad reports continuously over the UART. If it keeps
     * sending across the system-suspend teardown, the geni-serial RX interrupt
     * storms while the port is being stopped, the primary handler returns
     * IRQ_NONE, and the kernel's spurious-IRQ detector permanently disables the
     * UART IRQ -- leaving the gamepad dead after resume until the IRQ is
     * re-requested. Quiesce the MCU (drop its enable rail and hold it in reset,
     * mirroring rsinput_remove) so the line goes silent before the UART
     * suspends; rsinput_resume() re-powers and re-initialises it.
     */
    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    if (!drv->vdd_off) {
        error = regulator_disable(drv->vdd);
        if (error) {
            dev_err(dev, "Failed to disable MCU supply: %d\n", error);
            rsinput_init_commands(drv);
            return error;
        }
        drv->vdd_off = true;
    }

    /* Drop any partial frame from before the MCU went quiet. */
    drv->rx_len = 0;

    return 0;
}

static int rsinput_power_up(struct rsinput_driver *drv)
{
    int error;

    if (drv->vdd_off) {
        error = regulator_enable(drv->vdd);
        if (error) {
            dev_err(&drv->serdev->dev, "Failed to enable MCU supply: %d\n", error);
            return error;
        }
        drv->vdd_off = false;
    }

    return rsinput_init_commands(drv);
}

/*
 * Close and reopen the UART, as probe opens it. On the Portal one resume in
 * 14 left the MCU's replies unheard through every power-cycle (all 15 init
 * attempts timed out, the line silent) while a driver rebind, which reopens
 * the port, brought the pad straight back.
 */
static int rsinput_reopen_port(struct rsinput_driver *drv)
{
    struct serdev_device *serdev = drv->serdev;
    int error;

    if (!drv->port_closed)
        serdev_device_close(serdev);
    drv->port_closed = true;
    drv->rx_len = 0;

    error = serdev_device_open(serdev);
    if (error) {
        dev_err(&serdev->dev, "Unable to reopen UART device: %d\n", error);
        return error;
    }
    drv->port_closed = false;

    serdev_device_set_baudrate(serdev, 115200);
    serdev_device_set_flow_control(serdev, false);
    return 0;
}

static void rsinput_resume_work(struct work_struct *work)
{
    struct rsinput_driver *drv = container_of(to_delayed_work(work),
                                              struct rsinput_driver, resume_work);
    int error = 0;

    /* A retry starts from a freshly opened UART, as probe does. */
    if (drv->resume_retries || drv->port_closed)
        error = rsinput_reopen_port(drv);
    if (!error && !rsinput_power_up(drv))
        return;

    if (++drv->resume_retries < MCU_RESUME_MAX_RETRIES)
        schedule_delayed_work(&drv->resume_work,
                              msecs_to_jiffies(MCU_RESUME_RETRY_MS));
    else
        dev_err(&drv->serdev->dev, "MCU init failed, giving up\n");
}

static int rsinput_resume(struct device *dev)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);

    drv->rx_len = 0;

    /*
     * Powering the MCU up takes 100 ms and its boot at the least: do it from
     * the work, which retries a failure (a pad left dead until the next
     * suspend is worse than a late one), instead of holding up resume.
     */
    drv->resume_retries = 0;
    schedule_delayed_work(&drv->resume_work, 0);

    return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(rsinput_pm_ops, rsinput_suspend, rsinput_resume);

static const struct of_device_id rsinput_of_match[] = {
    { .compatible = "gamepad,rsinput" },
    { /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rsinput_of_match);

static struct serdev_device_driver rsinput_driver = {
    .probe = rsinput_probe,
    .remove = rsinput_remove,
    .driver = {
        .name = "rsinput",
        .of_match_table = rsinput_of_match,
        .pm = pm_sleep_ptr(&rsinput_pm_ops),
    },
};

module_serdev_device_driver(rsinput_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("RSInput Gamepad Driver");
