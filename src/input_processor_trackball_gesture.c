/*
 * トラックボールのジェスチャー入力プロセッサ
 *
 * 移動量を積算し、しきい値を超えた方向（右/左/上/下）のビヘイビアを1回タップする。
 * 発火後はボールが idle-ms 止まるまで次の発火をしない。
 * X/Y の移動イベントは常に消費するので、カーソルは動かない。
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_trackball_gesture

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/input_processor.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#include <zmk/keymap.h>
#include <zmk/behavior.h>
#include <zmk/behavior_queue.h>

enum gesture_dir {
    GESTURE_RIGHT = 0,
    GESTURE_LEFT = 1,
    GESTURE_UP = 2,
    GESTURE_DOWN = 3,
    GESTURE_DIR_COUNT,
};

struct gesture_config {
    uint8_t index;
    int32_t threshold;
    int32_t idle_ms;
    uint32_t tap_ms;
    const struct zmk_behavior_binding *bindings;
};

struct gesture_data {
    const struct device *dev;
    struct k_work fire_work;
    atomic_t pending_dir;
    int32_t acc_x;
    int32_t acc_y;
    int64_t last_event_ms;
    bool fired;
};

/*
 * ビヘイビアの実行はシステムワークキューで行う。
 * 入力スレッド (スタック 512B) の中で直接 &kp を実行するとスタックが溢れ、
 * キーが押しっぱなしになったりキーボード全体が固まったりする。
 */
static void gesture_fire_work_cb(struct k_work *work) {
    struct gesture_data *data = CONTAINER_OF(work, struct gesture_data, fire_work);
    const struct device *dev = data->dev;
    const struct gesture_config *cfg = dev->config;
    int dir = (int)atomic_set(&data->pending_dir, -1);

    if (dir < 0 || dir >= GESTURE_DIR_COUNT) {
        return;
    }

    struct zmk_behavior_binding_event ev = {
        /* 実キーと重ならない仮想ポジション */
        .position = INT32_MAX - cfg->index,
        .timestamp = k_uptime_get(),
#if IS_ENABLED(CONFIG_ZMK_SPLIT)
        .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
#endif
    };

    LOG_DBG("trackball gesture: dir %d -> %s", dir, cfg->bindings[dir].behavior_dev);

    zmk_behavior_queue_add(&ev, cfg->bindings[dir], true, cfg->tap_ms);
    zmk_behavior_queue_add(&ev, cfg->bindings[dir], false, 0);
}

static int gesture_handle_event(const struct device *dev, struct input_event *event,
                                uint32_t param1, uint32_t param2,
                                struct zmk_input_processor_state *state) {
    const struct gesture_config *cfg = dev->config;
    struct gesture_data *data = dev->data;

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int64_t now = k_uptime_get();
    if (now - data->last_event_ms > cfg->idle_ms) {
        /* しばらく止まっていたら新しいジェスチャーとして扱う */
        data->acc_x = 0;
        data->acc_y = 0;
        data->fired = false;
    }
    data->last_event_ms = now;

    if (!data->fired) {
        if (event->code == INPUT_REL_X) {
            data->acc_x += event->value;
        } else {
            data->acc_y += event->value;
        }

        int32_t ax = abs(data->acc_x);
        int32_t ay = abs(data->acc_y);

        if (ax >= cfg->threshold || ay >= cfg->threshold) {
            enum gesture_dir dir;
            if (ax >= ay) {
                dir = data->acc_x > 0 ? GESTURE_RIGHT : GESTURE_LEFT;
            } else {
                /* HID では Y がプラスで下方向 */
                dir = data->acc_y > 0 ? GESTURE_DOWN : GESTURE_UP;
            }
            data->fired = true;
            data->acc_x = 0;
            data->acc_y = 0;
            atomic_set(&data->pending_dir, dir);
            k_work_submit(&data->fire_work);
        }
    }

    /* カーソル移動を無効化 */
    event->value = 0;
    return ZMK_INPUT_PROC_STOP;
}

static struct zmk_input_processor_driver_api gesture_driver_api = {
    .handle_event = gesture_handle_event,
};

static int gesture_init(const struct device *dev) {
    struct gesture_data *data = dev->data;
    data->dev = dev;
    atomic_set(&data->pending_dir, -1);
    k_work_init(&data->fire_work, gesture_fire_work_cb);
    return 0;
}

#define GESTURE_INST(n)                                                                            \
    BUILD_ASSERT(DT_INST_PROP_LEN(n, bindings) == GESTURE_DIR_COUNT,                               \
                 "trackball gesture needs 4 bindings: right, left, up, down");                     \
    static const struct zmk_behavior_binding gesture_bindings_##n[] = {                            \
        LISTIFY(DT_INST_PROP_LEN(n, bindings), ZMK_KEYMAP_EXTRACT_BINDING, (, ), DT_DRV_INST(n))}; \
    static const struct gesture_config gesture_config_##n = {                                      \
        .index = n,                                                                                \
        .threshold = DT_INST_PROP(n, threshold),                                                   \
        .idle_ms = DT_INST_PROP(n, idle_ms),                                                       \
        .tap_ms = DT_INST_PROP(n, tap_ms),                                                         \
        .bindings = gesture_bindings_##n,                                                          \
    };                                                                                             \
    static struct gesture_data gesture_data_##n;                                                   \
    DEVICE_DT_INST_DEFINE(n, &gesture_init, NULL, &gesture_data_##n, &gesture_config_##n,          \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &gesture_driver_api);

DT_INST_FOREACH_STATUS_OKAY(GESTURE_INST)
