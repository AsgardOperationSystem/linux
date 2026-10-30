// SPDX-License-Identifier: GPL-2.0-only
/*
 * RSInput Gamepad Driver
 *
 * Copyright (C) 2024 Teguh Sobirin <teguh@sobir.in>
 *
 */

#include <linux/atomic.h>
#include <linux/completion.h>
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
 * selects framed-report mode. Each attempt waits up to MCU_VERSION_ACK_TIMEOUT
 * for the reply; if the MCU is slow to boot or missed the request we redo the
 * reset/power/version sequence up to MCU_INIT_MAX_ATTEMPTS times.
 */
#define MCU_VERSION_ACK_TIMEOUT_MS  500
#define MCU_INIT_MAX_ATTEMPTS       3
/*
 * After the params command the MCU streams status frames at ~90/s even when idle.
 * An unlucky resume (a late version reply to a timed-out attempt arriving during
 * the retry, AYN Thor 2026-10-10) left it at ~1 frame/s: presses only seen once a
 * second, so held and auto-repeated. The stream is checked, and the whole init
 * redone, rather than trusting the params ack.
 */
#define MCU_STREAM_SETTLE_MS        50
#define MCU_STREAM_WINDOW_MS        100
#define MCU_STREAM_MIN_FRAMES       3
#define MCU_STREAM_MAX_ATTEMPTS     3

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
    struct completion version_ack;
    /*
     * Flag marking the window during which a version reply should satisfy
     * version_ack. It is written only from the single-threaded init path
     * (probe/resume), published before the request is sent, and read from the
     * serdev rx callback so that an unsolicited version frame arriving outside a
     * handshake cannot falsely complete the wait.
     */
    bool version_ack_pending;
    atomic_t status_frames;   /* CMD_STATUS frames received, for the stream check */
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
 * Drive the reset/enable GPIOs to power-cycle the MCU and bring it out of
 * reset. The fixed delays here only bound the GPIO/rail settling, not the MCU
 * firmware boot time -- readiness is established afterwards by the version
 * handshake, not by a blind sleep.
 */
static void rsinput_power_on_mcu(struct rsinput_driver *drv) {
    if (drv->boot_gpio)
        gpiod_set_value_cansleep(drv->boot_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    msleep(100);

    /*
     * Drop any partial frame left from before the MCU lost power, so the
     * first reply after power-on is not parsed as the tail of a stale
     * frame. Only ever zeroed here, and rsinput_rx() bounds every access
     * by the buffer size, so racing a late callback costs at most one
     * frame, which the header resync recovers.
     */
    drv->rx_len = 0;

    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 1);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 1);
}

static int rsinput_init_once(struct rsinput_driver *drv) {
    static const uint8_t version_request[] = {DATA_COMMOD_VERSION};
    static const uint8_t mcu_params[] = {
        DATA_COMMOD_SET_PAR,
        0x01,
        0x00, 0x00, 0x00, 0x28,
        0x00, 0x00, 0x00, 0x07
    };
    unsigned long timeout = msecs_to_jiffies(MCU_VERSION_ACK_TIMEOUT_MS);
    int attempt;
    int error;

    /*
     * The MCU's post-power boot time varies. Power it up, ask for its version,
     * and only proceed to the parameter command (which selects framed-report
     * mode) once *this attempt's* version reply has actually arrived. If the
     * reply does not come in time the MCU may still be booting or may have
     * missed the request, so power-cycle and try again. Without this handshake
     * a blind sleep can lose the params command on an unlucky boot, leaving the
     * MCU in its default free-running stream and overflowing the RX buffer.
     *
     * version_ack_pending marks the window in which a version reply counts as
     * the ack. The MCU answers a version request once and quickly (well within
     * the wait), and an attempt only retries when the MCU is genuinely
     * unresponsive -- in which case there is no reply to be stale -- so any
     * version reply seen while the window is open proves the MCU is up, which is
     * exactly the readiness we need before sending params. We therefore accept
     * any in-window reply rather than matching its sequence byte: the MCU does
     * not echo the request's sequence in its version reply, so a seq match would
     * reject every valid reply.
     */
    for (attempt = 1; attempt <= MCU_INIT_MAX_ATTEMPTS; attempt++) {
        rsinput_power_on_mcu(drv);

        /*
         * Arm the ack window before sending the request so a fast reply that
         * lands between the write and the wait is not missed:
         *  1. reinit_completion() clears any leftover completion from an
         *     earlier attempt or a stray complete().
         *  2. Mark the window open so the rx callback knows a version reply is
         *     now expected.
         *  3. Order the store ahead of the write (and thus ahead of any reply
         *     the rx callback could observe) with smp_wmb(); the rx callback
         *     pairs this with smp_rmb() before reading the flag.
         * The MCU cannot emit a reply until it has received the request, which
         * is strictly after the write below, so the open window is always
         * visible by the time a reply can exist.
         */
        reinit_completion(&drv->version_ack);
        drv->version_ack_pending = true;
        smp_wmb();

        error = rsinput_send_command(drv, CMD_COMMOD, version_request,
                                     sizeof(version_request));
        if (error < 0) {
            drv->version_ack_pending = false;
            dev_err(&drv->serdev->dev,
                    "Failed to request MCU version: %d\n", error);
            return error;
        }

        if (wait_for_completion_timeout(&drv->version_ack, timeout)) {
            drv->version_ack_pending = false;
            break;
        }

        /* Close the window so a now-stale reply is rejected before the retry. */
        drv->version_ack_pending = false;
        dev_warn(&drv->serdev->dev,
                 "MCU version handshake timed out (attempt %d/%d)\n",
                 attempt, MCU_INIT_MAX_ATTEMPTS);
    }

    if (attempt > MCU_INIT_MAX_ATTEMPTS) {
        dev_err(&drv->serdev->dev,
                "MCU did not acknowledge version request; not sending params\n");
        return -ETIMEDOUT;
    }

    error = rsinput_send_command(drv, CMD_COMMOD, mcu_params, sizeof(mcu_params));
    if (error < 0) {
        dev_err(&drv->serdev->dev, "Failed to set MCU parameters: %d\n", error);
        return error;
    }

    return 0;
}

/*
 * Bring the MCU up and confirm it is streaming status frames; redo the whole
 * power-on, handshake and params sequence when the stream stays (nearly) silent.
 */
static int rsinput_init_commands(struct rsinput_driver *drv) {
    int attempt, frames = 0, error = 0;

    for (attempt = 1; attempt <= MCU_STREAM_MAX_ATTEMPTS; attempt++) {
        error = rsinput_init_once(drv);
        if (error < 0)
            return error;
        msleep(MCU_STREAM_SETTLE_MS);
        atomic_set(&drv->status_frames, 0);
        msleep(MCU_STREAM_WINDOW_MS);
        frames = atomic_read(&drv->status_frames);
        if (frames >= MCU_STREAM_MIN_FRAMES)
            return 0;
        dev_warn(&drv->serdev->dev,
                 "MCU status stream stalled (%d frames in %d ms), reinitialising (attempt %d/%d)\n",
                 frames, MCU_STREAM_WINDOW_MS, attempt, MCU_STREAM_MAX_ATTEMPTS);
    }
    /* Keep the device: a later resume can still recover it. */
    dev_err(&drv->serdev->dev, "MCU status stream still stalled after %d attempts\n",
            MCU_STREAM_MAX_ATTEMPTS);
    return 0;
}

static void handle_cmd_commod(struct rsinput_driver *drv, const uint8_t *data, size_t payload_length) {
    switch (data[FRAME_POS_DATA_1]) {
        case DATA_COMMOD_VERSION:
            if (payload_length >= 1) {
                char mcu_version[MCU_VERSION_MAX_LEN] = {0};
                size_t version_length = payload_length;
                if (version_length > MCU_VERSION_MAX_LEN - 1) {
                    version_length = MCU_VERSION_MAX_LEN - 1;
                }
                memcpy(mcu_version, &data[FRAME_POS_DATA_1], version_length);
                mcu_version[version_length] = '\0';
                dev_info(&drv->serdev->dev, "MCU Version: %s\n", mcu_version);
            } else {
                dev_err(&drv->serdev->dev, "Invalid MCU version response length\n");
            }
            /*
             * Complete version_ack only if the init path currently has the ack
             * window open. The MCU does not echo the request's sequence byte in
             * its version reply, so we cannot match on it; instead the window
             * guard alone rejects an unsolicited version frame that arrives
             * outside a handshake. Any version reply seen while the window is
             * open proves the MCU is up, which is exactly what the init path
             * needs before sending params. smp_rmb() pairs with the smp_wmb() in
             * rsinput_init_commands() so the pending flag is observed
             * consistently. complete() is irq-safe, and a spurious extra
             * completion is harmless because reinit_completion() resets the
             * count before each request.
             */
            smp_rmb();
            if (READ_ONCE(drv->version_ack_pending)) {
                complete(&drv->version_ack);
            } else {
                dev_dbg(&drv->serdev->dev,
                        "Ignoring unsolicited MCU version reply (seq 0x%02x)\n",
                        data[FRAME_POS_SEQ]);
            }
            break;
        case DATA_COMMOD_SET_PAR:
            dev_info(&drv->serdev->dev, "MCU parameters set successfully\n");
            break;
        default:
            dev_warn(&drv->serdev->dev, "Unhandled CMD_COMMOD sub-command: 0x%02x\n", data[FRAME_POS_DATA_1]);
            break;
    }
}

static void handle_cmd_status(struct rsinput_driver *drv, const uint8_t *data, size_t payload_length) {
    if (payload_length >= 6) {
    static unsigned long prev_states;
    unsigned long keys = data[FRAME_POS_DATA_1] | (data[FRAME_POS_DATA_2] << 8);
    unsigned long current_states = keys, changes;
    int i;

    if (update_params) {
        input_set_abs_params(drv->input, ABS_X,
            INT_SIGN(axis_leftx_min) * ( abs(axis_leftx_min) - axis_leftx_antideadzone ),
            INT_SIGN(axis_leftx_max) * ( abs(axis_leftx_max) - axis_leftx_antideadzone ),
            0, 0);
        input_set_abs_params(drv->input, ABS_Y,
            INT_SIGN(axis_lefty_min) * ( abs(axis_lefty_min) - axis_lefty_antideadzone ),
            INT_SIGN(axis_lefty_max) * ( abs(axis_lefty_max) - axis_lefty_antideadzone ),
             0, 0);
        input_set_abs_params(drv->input, ABS_RX,
            INT_SIGN(axis_rightx_min) * ( abs(axis_rightx_min) - axis_rightx_antideadzone ),
            INT_SIGN(axis_rightx_max) * ( abs(axis_rightx_max) - axis_rightx_antideadzone ),
            0, 0);
        input_set_abs_params(drv->input, ABS_RY,
            INT_SIGN(axis_righty_min) * ( abs(axis_righty_min) - axis_righty_antideadzone ),
            INT_SIGN(axis_righty_max) * ( abs(axis_righty_max) - axis_righty_antideadzone ),
             0, 0);
        input_set_abs_params(drv->input, ABS_Z, 0, trigger_left_max - trigger_left_antideadzone, 0, 30);
        input_set_abs_params(drv->input, ABS_RZ, 0, trigger_right_max - trigger_right_antideadzone, 0, 30);
        update_params = 0;
    }

    bitmap_xor(&changes, &current_states, &prev_states, ARRAY_SIZE(keymap));

    for_each_set_bit(i, &changes, ARRAY_SIZE(keymap)) {
        input_report_key(drv->input, keymap[i], (current_states & BIT(i)));
    }

    int16_t raw_trig_l = (data[FRAME_POS_DATA_3] | (data[FRAME_POS_DATA_4] << 8));
    int16_t z = trigger_left_max - raw_trig_l;
    z = ( z < trigger_left_deadzone ) ? 0 : z - trigger_left_antideadzone;

    int16_t raw_trig_r = (data[FRAME_POS_DATA_5] | (data[FRAME_POS_DATA_6] << 8));
    int16_t rz = trigger_right_max - raw_trig_r;
    rz = ( rz < trigger_right_deadzone ) ? 0 : rz - trigger_right_antideadzone;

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
    prev_states = keys;

    } else {
        dev_warn(&drv->serdev->dev, "Invalid CMD_STATUS response length\n");
    }
}

static void rsinput_process_data(struct rsinput_driver *drv, const uint8_t *data, size_t len) {
    while (len >= MCU_PKT_SIZE_MIN) {
        uint16_t payload_length = data[FRAME_POS_LEN_L] | (data[FRAME_POS_LEN_H] << 8);
        size_t frame_length = MCU_PKT_SIZE_MIN + payload_length;

        if (len < frame_length) {
            return;
        }

        uint8_t received_checksum = data[frame_length - 1];
        uint8_t computed_checksum = compute_checksum(data, frame_length);
        if (computed_checksum != received_checksum) {
            data += frame_length;
            len -= frame_length;
            continue;
        }

        switch (data[FRAME_POS_CMD]) {
            case CMD_COMMOD:
                handle_cmd_commod(drv, data, payload_length);
                break;
            case CMD_STATUS:
                atomic_inc(&drv->status_frames);
                handle_cmd_status(drv, data, payload_length);
                break;
            default:
                dev_warn(&drv->serdev->dev, "Unhandled command: 0x%02X\n", data[FRAME_POS_CMD]);
                break;
        }

        data += frame_length;
        len -= frame_length;
    }

    if (len > 0) {
        dev_warn(&drv->serdev->dev, "Trailing bytes after processing: %zu\n", len);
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
     * The client ops outlive an unbind, so on a rebind bytes can arrive
     * after probe set drvdata but before the input device exists. Drop
     * them; the MCU is re-initialised by probe anyway.
     */
    if (!READ_ONCE(drv->input))
        return count;

    /*
     * After power-up the MCU free-runs at a high rate, and during resume the
     * tty flush work can fall behind and hand us more than rx_buf holds in a
     * single call. Dropping the whole chunk also dropped the version reply
     * buried in it, so the resume handshake timed out. Parse it in slices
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

        if (compute_checksum(frame, frame_length) == frame[frame_length - 1])
            rsinput_process_data(drv, frame, frame_length);
        else
            dev_warn_ratelimited(&serdev->dev, "Checksum mismatch\n");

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
	if (!rumble_enable)
		return 0;

	return qcom_spmi_haptics_global_playback(effect_id, val);
}

//Show and store for rumble_enable
static ssize_t rumble_enable_show(struct device *dev, struct device_attribute *attr,
				  char *buf)
{
	return sprintf(buf, "%d\n", rumble_enable);
}

static ssize_t rumble_enable_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int ret;
	bool val;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	rumble_enable = val;
	return count;
}

static DEVICE_ATTR_RW(rumble_enable);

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

    init_completion(&drv->version_ack);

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

    drv->boot_gpio =
        devm_gpiod_get_optional(&serdev->dev, "boot", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->boot_gpio)) {
        error = PTR_ERR(drv->boot_gpio);
        dev_warn(&serdev->dev, "Unable to get boot gpio: %d\n", error);
    }

    drv->enable_gpio =
        devm_gpiod_get_optional(&serdev->dev, "enable", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->enable_gpio)) {
        error = PTR_ERR(drv->enable_gpio);
        dev_warn(&serdev->dev, "Unable to get enable gpio: %d\n", error);
    }

    drv->reset_gpio =
        devm_gpiod_get_optional(&serdev->dev, "reset", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->reset_gpio)) {
        error = PTR_ERR(drv->reset_gpio);
        dev_warn(&serdev->dev, "Unable to get reset gpio: %d\n", error);
    }

    error = serdev_device_open(serdev);
    if (error)
        return dev_err_probe(&serdev->dev, error, "Unable to open UART device\n");

    drv->serdev = serdev;
    drv->sequence_number = 0;

    serdev_device_set_drvdata(serdev, drv);

    error = serdev_device_set_baudrate(serdev, 115200);
    if (error < 0)
        return dev_err_probe(&serdev->dev, error, "Failed to set up host baud rate\n");

    serdev_device_set_flow_control(serdev, false);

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
    input_set_abs_params(drv->input, ABS_X,
        INT_SIGN(axis_leftx_min) * ( abs(axis_leftx_min) - axis_leftx_antideadzone ),
        INT_SIGN(axis_leftx_max) * ( abs(axis_leftx_max) - axis_leftx_antideadzone ),
        0, 0);
    input_set_abs_params(drv->input, ABS_Y,
        INT_SIGN(axis_lefty_min) * ( abs(axis_lefty_min) - axis_lefty_antideadzone ),
        INT_SIGN(axis_lefty_max) * ( abs(axis_lefty_max) - axis_lefty_antideadzone ),
        0, 0);
    input_set_abs_params(drv->input, ABS_RX,
        INT_SIGN(axis_rightx_min) * ( abs(axis_rightx_min) - axis_rightx_antideadzone ),
        INT_SIGN(axis_rightx_max) * ( abs(axis_rightx_max) - axis_rightx_antideadzone ),
        0, 0);
    input_set_abs_params(drv->input, ABS_RY,
        INT_SIGN(axis_righty_min) * ( abs(axis_righty_min) - axis_righty_antideadzone ),
        INT_SIGN(axis_righty_max) * ( abs(axis_righty_max) - axis_righty_antideadzone ),
        0, 0);

    input_set_abs_params(drv->input, ABS_Z, 0, trigger_left_max - trigger_left_antideadzone, 0, 30);
    input_set_abs_params(drv->input, ABS_RZ, 0, trigger_right_max - trigger_right_antideadzone, 0, 30);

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

    serdev_device_set_client_ops(serdev, &rsinput_rx_ops);

    error = rsinput_init_commands(drv);
    if (error < 0) {
        serdev_device_close(serdev);
        return error;
    }

    return 0;
}

static void rsinput_remove(struct serdev_device *serdev) {
    struct rsinput_driver *drv = serdev_device_get_drvdata(serdev);

    serdev_device_close(serdev);
    input_unregister_device(drv->input);
    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    if (!drv->vdd_off)
        regulator_disable(drv->vdd);
}

static int rsinput_suspend(struct device *dev)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);
    int error;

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

    return 0;
}

static int rsinput_resume(struct device *dev)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);
    int error;

    if (drv->vdd_off) {
        error = regulator_enable(drv->vdd);
        if (error) {
            dev_err(dev, "Failed to enable MCU supply: %d\n", error);
            return error;
        }
        drv->vdd_off = false;
    }

    return rsinput_init_commands(drv);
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
