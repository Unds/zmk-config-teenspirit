/*
 * Typing totals for the Teenspirit, kept on the keyboard.
 *
 * Only totals are kept: how often and how long each key is pressed, how often holds and chords
 * happen, and which key came just before a Backspace. No text and no order of keys is stored.
 * Keys used to move the mouse are counted apart, because those long holds say nothing about typing.
 *
 * The two __wrap_ functions see every key press and every action, count, and hand over to ZMK
 * unchanged. Everything here runs on the system work queue, like ZMK's own key handling.
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT teenspirit_behavior_typing_counter

#include <stdio.h>
#include <string.h>

#include <drivers/behavior.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/fs/nvs.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>

#include <dt-bindings/zmk/keys.h>
#include <zmk/behavior.h>
#include <zmk/endpoints.h>
#include <zmk/event_manager.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/hid.h>
#include <zmk/keymap.h>
#include <zmk/virtual_key_position.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define KEYS ZMK_KEYMAP_LEN
#define BINS 8
#define NONE -1
#define LATE_MS 60        /* how far outside a chord's window still counts as a near miss */
#define ACTIVE_GAP_MS 5000 /* longer pauses than this don't count as typing time */
#define REPORT_HOLD_MS 1000
#define RESET_HOLD_MS 6000
#define REPORT_STEP_MS 10
#define RETRY_MS 5
#define MAX_RETRIES 100 /* in a row */
#define MOUSE_LAYER CONFIG_TEENSPIRIT_TYPING_COUNTER_MOUSE_LAYER
#define LAYOUT_VERSION 2

static const uint16_t bin_top[BINS - 1] = {80, 120, 160, 200, 250, 350, 600};

struct key_totals {
    uint32_t bins[BINS]; /* presses by time held */
    uint32_t held_ms;
    uint32_t undone;    /* Backspace came straight after this key */
    uint32_t rolls;     /* next key on the same hand went down before this one came up */
    uint32_t hold_used; /* became a hold, then a key on the other hand, a thumb or a chord */
    uint32_t hold_same; /* became a hold, then a key on the same hand: often an accident */
    uint32_t hold_lone; /* became a hold and nothing else was pressed */
};

struct chord_totals {
    uint8_t a, b;
    uint32_t fired;
    uint32_t fired_undone;
    uint32_t late; /* both keys down, but just too far apart */
    uint32_t late_undone;
};

struct general {
    uint32_t version;
    uint32_t active_s;
    uint32_t starts;
    uint32_t saves;
    uint32_t mouse_presses;
    uint32_t mouse_s;
};

struct chord_info {
    uint8_t a, b;
    uint16_t window_ms;
};

#define CHORD_INFO(n)                                                                              \
    {                                                                                              \
        .a = DT_PROP_BY_IDX(n, key_positions, 0),                                                  \
        .b = DT_PROP_BY_IDX(n, key_positions, 1),                                                  \
        .window_ms = DT_PROP(n, timeout_ms),                                                       \
    },
/* Same order as ZMK's own chord list, so a chord's virtual position gives the index here. */
static const struct chord_info chords[] = {
    DT_FOREACH_CHILD(DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_combos), CHORD_INFO)};
#define CHORDS ARRAY_SIZE(chords)
BUILD_ASSERT(CHORDS == ZMK_COMBOS_LEN, "chord list does not match ZMK's");
#define TWO_KEYS(n) BUILD_ASSERT(DT_PROP_LEN(n, key_positions) == 2, "only two-key chords");
DT_FOREACH_CHILD(DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_combos), TWO_KEYS)

static struct general general;
static struct key_totals keys[KEYS];
static struct chord_totals chord_totals[CHORDS];

/* ---- what is happening right now; never saved ---- */

static int64_t down_at[KEYS]; /* 0 when up */
static int64_t last_event_at;
static int last_pressed = NONE; /* last physical key down */
static int pending_roll = NONE; /* waits for the next event, so that chords aren't counted */
static uint32_t active_ms;
static uint32_t mouse_ms;
static int64_t mouse_since; /* 0 when the mouse layer is off */
static bool is_mouse[KEYS]; /* this press belongs to the mouse, not to typing */
static uint32_t failed_saves;  /* since plugged in */
static uint32_t report_retries; /* since plugged in */
enum hold_state { HOLD_NO, HOLD_LONE, HOLD_USED, HOLD_SAME };
static uint8_t hold_state[KEYS];
static bool is_hold_tap[KEYS];
/* The last thing typed: a key, or KEYS + chord index. Only used to blame a Backspace. */
static int last_typed = NONE;
/* A chord that was pressed too slowly, until something else is typed. */
static int last_late = NONE;

static bool dirty;
static int64_t saved_at;

static int hand(int pos) {
    if (pos <= 3 || (pos >= 8 && pos <= 10)) {
        return 0;
    }
    return pos <= 13 ? 1 : 2; /* 2: thumbs */
}

static bool any_down(void) {
    for (int i = 0; i < KEYS; i++) {
        if (down_at[i]) {
            return true;
        }
    }
    return false;
}

/* ---- saving ---- */

enum { ID_GENERAL = 1, ID_KEYS, ID_CHORDS };

#define PARTITION storage_partition
#define SECTORS 8

static struct nvs_fs fs;
static bool fs_ok;

static void mount(void) {
    struct flash_pages_info page;

    fs.flash_device = FIXED_PARTITION_DEVICE(PARTITION);
    fs.offset = FIXED_PARTITION_OFFSET(PARTITION);
    if (!device_is_ready(fs.flash_device) ||
        flash_get_page_info_by_offs(fs.flash_device, fs.offset, &page) != 0) {
        return;
    }
    fs.sector_size = page.size;
    fs.sector_count = MIN(SECTORS, FIXED_PARTITION_SIZE(PARTITION) / page.size);

    int err = nvs_mount(&fs);
    if (err) {
        /* Left-over data from something else: clear our sectors and try once more. */
        LOG_WRN("typing counter: mount failed (%d), clearing", err);
        if (flash_erase(fs.flash_device, fs.offset, fs.sector_size * fs.sector_count) == 0) {
            err = nvs_mount(&fs);
        }
    }
    fs_ok = err == 0;
}

static void clear_totals(void) {
    memset(&general, 0, sizeof(general));
    general.version = LAYOUT_VERSION;
    memset(keys, 0, sizeof(keys));
    memset(chord_totals, 0, sizeof(chord_totals));
    for (int i = 0; i < CHORDS; i++) {
        chord_totals[i].a = chords[i].a;
        chord_totals[i].b = chords[i].b;
    }
}

static void load(void) {
    static struct chord_totals stored[CHORDS + 16];

    clear_totals();
    if (!fs_ok) {
        return;
    }
    struct general g;
    if (nvs_read(&fs, ID_GENERAL, &g, sizeof(g)) != sizeof(g) || g.version != LAYOUT_VERSION) {
        return;
    }
    general = g;
    if (nvs_read(&fs, ID_KEYS, keys, sizeof(keys)) != sizeof(keys)) {
        memset(keys, 0, sizeof(keys));
    }
    /* Matched by position, so totals survive a keymap that adds, moves or drops chords. */
    ssize_t len = nvs_read(&fs, ID_CHORDS, stored, sizeof(stored));
    for (int s = 0; len > 0 && s < MIN(len, sizeof(stored)) / sizeof(stored[0]); s++) {
        for (int i = 0; i < CHORDS; i++) {
            if (stored[s].a == chords[i].a && stored[s].b == chords[i].b) {
                chord_totals[i] = stored[s];
            }
        }
    }
}

static void save(void) {
    if (!dirty) {
        return;
    }
    if (!fs_ok) {
        failed_saves++;
        return;
    }
    general.active_s += active_ms / 1000;
    active_ms %= 1000;
    general.mouse_s += mouse_ms / 1000;
    mouse_ms %= 1000;
    general.saves++;
    int a = nvs_write(&fs, ID_KEYS, keys, sizeof(keys));
    int b = nvs_write(&fs, ID_CHORDS, chord_totals, sizeof(chord_totals));
    int c = nvs_write(&fs, ID_GENERAL, &general, sizeof(general));
    LOG_DBG("typing counter: saved (%d %d %d)", a, b, c);
    struct general check;
    dirty = a < 0 || b < 0 || c < 0 ||
            nvs_read(&fs, ID_GENERAL, &check, sizeof(check)) != sizeof(check) ||
            memcmp(&check, &general, sizeof(check)) != 0;
    if (dirty) {
        general.saves--;
        failed_saves++;
    }
    saved_at = k_uptime_get();
}

static void save_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(save_work, save_work_cb);

static void plan_save(void) {
    int64_t now = k_uptime_get();
    int64_t at = MAX(now + CONFIG_TEENSPIRIT_TYPING_COUNTER_SAVE_IDLE_SECONDS * MSEC_PER_SEC,
                     saved_at + CONFIG_TEENSPIRIT_TYPING_COUNTER_SAVE_MINUTES * 60 * MSEC_PER_SEC);
    k_work_reschedule(&save_work, K_MSEC(at - now));
}

/* Erasing flash stops the processor for a moment, so only save while nobody is typing. */
static void save_work_cb(struct k_work *work) {
    if (any_down()) {
        plan_save();
        return;
    }
    save();
}

/* ---- counting ---- */

static void commit_roll(void) {
    if (pending_roll != NONE) {
        keys[pending_roll].rolls++;
        pending_roll = NONE;
    }
}

/* When the mouse layer comes on, the keys already down (its thumbs) are mouse keys too. */
static int layer_listener(const zmk_event_t *eh) {
    bool on = zmk_keymap_highest_layer_active() >= MOUSE_LAYER;
    int64_t now = k_uptime_get();

    if (on && !mouse_since) {
        mouse_since = now;
        for (int i = 0; i < KEYS; i++) {
            if (down_at[i] && !is_mouse[i]) {
                is_mouse[i] = true;
                general.mouse_presses++;
            }
        }
        /* A Backspace after this may be for text picked with the mouse. */
        last_typed = NONE;
        last_late = NONE;
        pending_roll = NONE;
    } else if (!on && mouse_since) {
        mouse_ms += now - mouse_since;
        mouse_since = 0;
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(typing_counter, layer_listener);
ZMK_SUBSCRIPTION(typing_counter, zmk_layer_state_changed);

static void count_time(int64_t t) {
    if (last_event_at && !mouse_since) {
        active_ms += CLAMP(t - last_event_at, 0, ACTIVE_GAP_MS);
    }
}

static void count_press(int pos, int64_t t) {
    commit_roll();

    is_mouse[pos] = mouse_since != 0;
    if (is_mouse[pos]) {
        general.mouse_presses++;
        down_at[pos] = MAX(t, 1);
        last_pressed = NONE;
        return;
    }

    if (last_pressed != NONE && last_pressed != pos && down_at[last_pressed]) {
        int64_t gap = t - down_at[last_pressed];

        if (hand(last_pressed) == hand(pos) && hand(pos) != 2 && gap < 250) {
            pending_roll = last_pressed;
        }
        uint8_t layer = zmk_keymap_highest_layer_active();
        for (int i = 0; layer == 0 && i < CHORDS; i++) {
            bool match = (chords[i].a == pos && chords[i].b == last_pressed) ||
                         (chords[i].b == pos && chords[i].a == last_pressed);
            if (match && gap >= chords[i].window_ms && gap < chords[i].window_ms + LATE_MS) {
                chord_totals[i].late++;
                last_late = i;
            }
        }
    }
    last_pressed = pos;
    down_at[pos] = MAX(t, 1);
}

static void count_release(int pos, int64_t t) {
    commit_roll();
    if (!down_at[pos]) {
        return;
    }
    if (is_mouse[pos]) {
        down_at[pos] = 0;
        return;
    }
    uint32_t ms = CLAMP(t - down_at[pos], 0, 60000);
    int bin = 0;
    while (bin < BINS - 1 && ms >= bin_top[bin]) {
        bin++;
    }
    keys[pos].bins[bin]++;
    keys[pos].held_ms += ms;
    down_at[pos] = 0;
}

static void cancel_report(void);

int __real_raise_zmk_position_state_changed(struct zmk_position_state_changed ev);

int __wrap_raise_zmk_position_state_changed(struct zmk_position_state_changed ev) {
    if (ev.position < KEYS) {
        count_time(ev.timestamp);
        if (ev.state) {
            cancel_report();
            count_press(ev.position, ev.timestamp);
        } else {
            count_release(ev.position, ev.timestamp);
        }
        last_event_at = ev.timestamp;
        dirty = true;
        plan_save();
    }
    return __real_raise_zmk_position_state_changed(ev);
}

#define NAME_MATCHES(n) || strcmp(name, DEVICE_DT_NAME(n)) == 0
static bool is_hold_tap_dev(const char *name) {
    return false DT_FOREACH_STATUS_OKAY(zmk_behavior_hold_tap, NAME_MATCHES);
}

static bool is_mod_param(uint32_t param) {
    uint32_t id = ZMK_HID_USAGE_ID(param);
    return ZMK_HID_USAGE_PAGE(param) == HID_USAGE_KEY && id >= 0xE0 && id <= 0xE7;
}

static void count_undo(void) {
    if (last_typed >= KEYS) {
        chord_totals[last_typed - KEYS].fired_undone++;
    } else if (last_typed != NONE) {
        keys[last_typed].undone++;
    }
    last_typed = NONE;
}

static void count_action(const struct zmk_behavior_binding *binding, uint32_t pos, bool pressed) {
    const char *name = binding->behavior_dev;
    bool key_press = strcmp(name, DEVICE_DT_NAME(DT_NODELABEL(kp))) == 0;
    bool chord = pos >= ZMK_VIRTUAL_KEY_POSITION_COMBO(0) &&
                 pos < ZMK_VIRTUAL_KEY_POSITION_COMBO(CHORDS);

    if (!chord && pos >= KEYS) {
        return;
    }

    if (!pressed) {
        if (!chord && hold_state[pos] != HOLD_NO &&
            (key_press || strcmp(name, DEVICE_DT_NAME(DT_NODELABEL(mo))) == 0)) {
            switch (is_mouse[pos] ? HOLD_NO : hold_state[pos]) {
            case HOLD_NO:
                break;
            case HOLD_LONE:
                keys[pos].hold_lone++;
                break;
            case HOLD_SAME:
                keys[pos].hold_same++;
                break;
            default:
                keys[pos].hold_used++;
            }
            hold_state[pos] = HOLD_NO;
            is_hold_tap[pos] = false;
        }
        return;
    }

    if (!chord && is_hold_tap_dev(name)) {
        is_hold_tap[pos] = true;
    } else if (!chord && is_hold_tap[pos]) {
        is_hold_tap[pos] = false;
        if ((key_press && is_mod_param(binding->param1)) ||
            strcmp(name, DEVICE_DT_NAME(DT_NODELABEL(mo))) == 0) {
            hold_state[pos] = HOLD_LONE;
            return;
        }
    }

    for (int i = 0; i < KEYS; i++) {
        if (i != pos && hold_state[i] == HOLD_LONE) {
            bool same = !chord && hand(i) != 2 && hand(i) == hand(pos);
            hold_state[i] = same ? HOLD_SAME : HOLD_USED;
        }
    }

    if (chord) {
        pending_roll = NONE;
        chord_totals[pos - ZMK_VIRTUAL_KEY_POSITION_COMBO(0)].fired++;
    }

    if (key_press && binding->param1 == BSPC) {
        if (last_late != NONE) {
            chord_totals[last_late].late_undone++;
            last_late = NONE;
        }
        count_undo();
    } else if (chord) {
        last_late = NONE;
        last_typed = KEYS + pos - ZMK_VIRTUAL_KEY_POSITION_COMBO(0);
    } else if (key_press && !is_mod_param(binding->param1)) {
        last_typed = pos;
        if (last_late != NONE && chords[last_late].a != pos && chords[last_late].b != pos) {
            last_late = NONE;
        }
    }
}

int __real_zmk_behavior_invoke_binding(const struct zmk_behavior_binding *binding,
                                       struct zmk_behavior_binding_event event, bool pressed);

int __wrap_zmk_behavior_invoke_binding(const struct zmk_behavior_binding *binding,
                                       struct zmk_behavior_binding_event event, bool pressed) {
    /* Some chords run a behavior that runs another one; count those once. */
    static int depth;
    bool nested_chord = depth > 0 && event.position >= KEYS;

    if (binding->behavior_dev && !nested_chord) {
        count_action(binding, event.position, pressed);
#if DT_NODE_HAS_STATUS(DT_NODELABEL(bootloader), okay)
        if (pressed &&
            strcmp(binding->behavior_dev, DEVICE_DT_NAME(DT_NODELABEL(bootloader))) == 0) {
            save(); /* the board is about to restart for flashing */
        }
#endif
    }
    depth++;
    int ret = __real_zmk_behavior_invoke_binding(binding, event, pressed);
    depth--;
    return ret;
}

/* ---- typing the report ---- */

/* Only keys that need no Shift, and no Enter, so it can't send a message or click a button. */
static char report[4096];
static int report_len, report_at = NONE;
static bool report_key_down;
static bool key_sent; /* the PC has the press of the current character, not its release yet */
static int retries_in_a_row;
static enum { NOTHING, REPORT, RESET } request;

static void report_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(report_work, report_work_cb);

static uint32_t encode(char c) {
    if (c >= 'a' && c <= 'z') {
        return A + (c - 'a');
    }
    if (c >= '1' && c <= '9') {
        return N1 + (c - '1');
    }
    switch (c) {
    case '0':
        return N0;
    case '.':
        return DOT;
    case ',':
        return COMMA;
    case ';':
        return SEMI;
    case '=':
        return EQUAL;
    case '-':
        return MINUS;
    default:
        return SPACE;
    }
}

/*
 * Changes the key and sends it straight to the PC, instead of raising an event, because only this
 * way tells whether USB took it. USB refuses when the last report hasn't been collected yet, and a
 * refused press would be a missing character.
 */
static int send(bool down) {
    uint32_t usage = encode(report[report_at]);

    if (down != report_key_down) {
        if (down) {
            zmk_hid_press(usage);
        } else {
            zmk_hid_release(usage);
        }
        report_key_down = down;
    }
    return zmk_endpoint_send_report(HID_USAGE_KEY);
}

static void cancel_report(void) {
    if (report_at == NONE) {
        return;
    }
    k_work_cancel_delayable(&report_work);
    if (report_key_down) {
        send(false); /* if this one is refused, the key that stopped us sends the same news */
    }
    report_at = NONE;
}

#define ADD(...)                                                                                   \
    do {                                                                                           \
        int n_ = snprintf(report + report_len, sizeof(report) - report_len, __VA_ARGS__);          \
        report_len = MIN(report_len + n_, (int)sizeof(report) - 1);                                \
    } while (0)

static void build_report(void) {
    report_len = 0;
    uint32_t s = general.active_s + active_ms / 1000;
    ADD("ts1;f=%s;m=%u;s=%u;w=%u.%u;u=%u;x=%u.%u;k=", CONFIG_TEENSPIRIT_TYPING_COUNTER_NAME, s / 60,
        general.starts, general.saves, failed_saves, report_retries, general.mouse_presses,
        general.mouse_s + mouse_ms / 1000);
    for (int i = 0; i < KEYS; i++) {
        const struct key_totals *k = &keys[i];
        uint32_t presses = 0;
        ADD("%s", i ? "," : "");
        for (int b = 0; b < BINS; b++) {
            ADD("%u.", k->bins[b]);
            presses += k->bins[b];
        }
        ADD("%u.%u.%u.%u.%u.%u", presses ? k->held_ms / presses : 0, k->undone, k->rolls,
            k->hold_used, k->hold_same, k->hold_lone);
    }
    ADD(";c=");
    const char *comma = "";
    for (int i = 0; i < CHORDS; i++) {
        const struct chord_totals *c = &chord_totals[i];
        if (c->fired || c->late) { /* leaving out the unused ones makes it much shorter */
            ADD("%s%u-%u.%u.%u.%u.%u", comma, c->a, c->b, c->fired, c->fired_undone, c->late,
                c->late_undone);
            comma = ",";
        }
    }
    uint32_t sum = 0;
    for (int i = 0; i < report_len; i++) {
        sum = (sum * 31 + report[i]) % 65521;
    }
    ADD(";z=%u ", sum);
}

static void reset_totals(void) {
    clear_totals();
    general.starts = 1;
    active_ms = 0;
    mouse_ms = 0;
    dirty = true;
    save();
    report_len = 0;
    ADD("ts1;reset ");
}

static void report_work_cb(struct k_work *work) {
    if (report_at == NONE) {
        return;
    }
    if (report_at == 0 && !key_sent && any_down()) {
        k_work_reschedule(&report_work, K_MSEC(300));
        return;
    }
    if (request != NOTHING) {
        if (request == RESET) {
            reset_totals();
        } else {
            save();
            build_report();
        }
        request = NOTHING;
    }
    if (send(!key_sent) != 0) {
        report_retries++;
        if (++retries_in_a_row > MAX_RETRIES) {
            cancel_report();
            return;
        }
        k_work_reschedule(&report_work, K_MSEC(RETRY_MS));
        return;
    }
    retries_in_a_row = 0;
    key_sent = !key_sent;
    if (!key_sent && ++report_at >= report_len) {
        report_at = NONE;
        return;
    }
    k_work_reschedule(&report_work, K_MSEC(REPORT_STEP_MS));
}

static int64_t button_at;

static int on_pressed(struct zmk_behavior_binding *binding,
                      struct zmk_behavior_binding_event event) {
    button_at = k_uptime_get();
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_released(struct zmk_behavior_binding *binding,
                       struct zmk_behavior_binding_event event) {
    int64_t held = k_uptime_get() - button_at;
    if (held >= REPORT_HOLD_MS) {
        request = held >= RESET_HOLD_MS ? RESET : REPORT;
        report_at = 0;
        key_sent = false;
        retries_in_a_row = 0;
        k_work_reschedule(&report_work, K_MSEC(300));
    }
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api api = {
    .binding_pressed = on_pressed,
    .binding_released = on_released,
};

/* Application level: the flash driver has to be up first. */
static int init(void) {
    mount();
    load();
    general.starts++;
    return 0;
}

SYS_INIT(init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL,
                        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &api);
