/*
 * Keyboard status over raw HID (for the Logi "Keyboard" plugin on the PC).
 *
 * Sends 32-byte reports through the zmk-raw-hid module (usage page 0xFF60,
 * usage 0x61) over USB and over BLE to the active profile's host:
 *
 *   STATUS  (byte 0 = 0x01)
 *     1      protocol version (1)
 *     2      central (left) battery %
 *     3      peripheral (right) battery %, 0xFF = not known yet
 *     4      flags: bit0 USB powered, bit1 USB HID ready, bit2 output is BLE,
 *                   bit3 active profile connected, bit4 active profile open
 *                   (not paired)
 *     5      active BLE profile index
 *     6      highest active layer index
 *     7      number of layers
 *     8..11  active layers bitmask (by index, little endian)
 *     12..31 name of the highest active layer (NUL padded, may be cut)
 *
 *   PROFILE (byte 0 = 0x02), one report per BLE profile
 *     1      protocol version (1)
 *     2      profile index
 *     3      number of profiles
 *     4      flags: bit0 open (not paired), bit1 connected, bit2 active
 *     5      address type
 *     6..11  address, little endian (byte 11 is the first byte of AA:BB:...)
 *
 *   LIGHTS  (byte 0 = 0x03)
 *     1      protocol version (1)
 *     2      backlight: bit0 present, bit1 on
 *     3      backlight brightness %
 *     4      underglow: bit0 present, bit1 on, bit2 keyboard idle (ZMK turns the
 *            underglow off while idle), bit3 on as set (what it returns to on waking)
 *     5..6   underglow hue (0..359, little endian)
 *     7      underglow saturation %
 *     8      underglow brightness %
 *     9      underglow effect index
 *   (lighting state is the left half's; the right half follows the same commands)
 *
 * Commands from the host (byte 0):
 *   0x01                 send everything again
 *   0x10 index           select BLE profile (0-based)
 *   0x11 what            output: 0 USB, 1 BLE, 2 toggle
 *   0x12 op index        layer: op 0 = go to (only this one on top of base),
 *                        1 toggle, 2 on, 3 off
 *   0x13                 clear the active BLE profile's pairing (BT_CLR)
 *   0x20 cmd param       backlight: &bl command (BL_ON_CMD..BL_SET_CMD), param
 *   0x21 cmd p0 p1 p2 p3 underglow: &rgb_ug command (RGB_TOG_CMD..), param LE
 * Lighting commands run the &bl / &rgb_ug behaviors, so both halves change.
 * Underglow set from the host while the keyboard is idle would be undone by
 * ZMK's idle auto-off when the keyboard wakes: the setting is put back then.
 * Changes are sent on their own after a short debounce.
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>

#include <raw_hid/events.h>

#include <zmk/event_manager.h>
#include <zmk/battery.h>
#include <zmk/ble.h>
#include <zmk/endpoints.h>
#include <zmk/keymap.h>
#include <zmk/usb.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/ble_active_profile_changed.h>
#include <zmk/events/endpoint_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/activity.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/behavior.h>
#include <zmk/events/position_state_changed.h>
#include <dt-bindings/zmk/backlight.h>
#include <dt-bindings/zmk/rgb.h>
#if IS_ENABLED(CONFIG_ZMK_BACKLIGHT)
#include <zmk/backlight.h>
#endif
#if IS_ENABLED(CONFIG_ZMK_RGB_UNDERGLOW)
#include <zmk/rgb_underglow.h>
#endif

#define HAS_BL (IS_ENABLED(CONFIG_ZMK_BACKLIGHT) && DT_NODE_HAS_STATUS(DT_NODELABEL(bl), okay))
#define HAS_UG (IS_ENABLED(CONFIG_ZMK_RGB_UNDERGLOW) && DT_NODE_HAS_STATUS(DT_NODELABEL(rgb_ug), okay))

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define STATUS_HID_VERSION 1
#define MSG_STATUS 0x01
#define MSG_PROFILE 0x02
#define MSG_LIGHTS 0x03
#define REQ_ALL 0x01
#define CMD_BT_SELECT 0x10
#define CMD_OUTPUT 0x11
#define CMD_LAYER 0x12
#define CMD_BT_CLEAR 0x13
#define CMD_BACKLIGHT 0x20
#define CMD_UNDERGLOW 0x21
#define LAYER_NAME_OFFSET 12

static uint8_t peripheral_battery = 0xFF;
static bool send_profiles;
static bool send_lights;
static bool queue_started;
#if HAS_UG
/* Underglow on/off as last set (-1 = not known yet). */
static int8_t ug_wanted = -1;
#endif

/* Own queue: a USB send can wait up to 30 ms for the previous transfer. */
K_THREAD_STACK_DEFINE(status_hid_stack, 1536);
static struct k_work_q status_hid_q;

static uint8_t report[CONFIG_RAW_HID_REPORT_SIZE];

static void send(void) {
    raise_raw_hid_sent_event(
        (struct raw_hid_sent_event){.data = report, .length = sizeof(report)});
}

static void send_status(void) {
    memset(report, 0, sizeof(report));
    report[0] = MSG_STATUS;
    report[1] = STATUS_HID_VERSION;
    report[2] = zmk_battery_state_of_charge();
    report[3] = peripheral_battery;

    uint8_t flags = 0;
#if IS_ENABLED(CONFIG_ZMK_USB)
    if (zmk_usb_is_powered()) {
        flags |= BIT(0);
    }
    if (zmk_usb_is_hid_ready()) {
        flags |= BIT(1);
    }
#endif
    if (zmk_endpoints_selected().transport == ZMK_TRANSPORT_BLE) {
        flags |= BIT(2);
    }
#if IS_ENABLED(CONFIG_ZMK_BLE)
    if (zmk_ble_active_profile_is_connected()) {
        flags |= BIT(3);
    }
    if (zmk_ble_active_profile_is_open()) {
        flags |= BIT(4);
    }
    report[5] = zmk_ble_active_profile_index();
#endif
    report[4] = flags;

    zmk_keymap_layer_index_t top = zmk_keymap_highest_layer_active();
    report[6] = top;
    report[7] = ZMK_KEYMAP_LAYERS_LEN;

    uint32_t mask = 0;
    for (int i = 0; i < ZMK_KEYMAP_LAYERS_LEN && i < 32; i++) {
        zmk_keymap_layer_id_t id = zmk_keymap_layer_index_to_id(i);
        if (id != ZMK_KEYMAP_LAYER_ID_INVAL && zmk_keymap_layer_active(id)) {
            mask |= BIT(i);
        }
    }
    sys_put_le32(mask, &report[8]);

    const char *name = zmk_keymap_layer_name(zmk_keymap_layer_index_to_id(top));
    if (name != NULL) {
        strncpy((char *)&report[LAYER_NAME_OFFSET], name,
                sizeof(report) - LAYER_NAME_OFFSET);
    }

    send();
}

#if IS_ENABLED(CONFIG_ZMK_BLE)
static void send_profile(uint8_t index) {
    memset(report, 0, sizeof(report));
    report[0] = MSG_PROFILE;
    report[1] = STATUS_HID_VERSION;
    report[2] = index;
    report[3] = ZMK_BLE_PROFILE_COUNT;

    uint8_t flags = 0;
    if (zmk_ble_profile_is_open(index)) {
        flags |= BIT(0);
    }
    if (zmk_ble_profile_is_connected(index)) {
        flags |= BIT(1);
    }
    if (index == zmk_ble_active_profile_index()) {
        flags |= BIT(2);
    }
    report[4] = flags;

    bt_addr_le_t *addr = zmk_ble_profile_address(index);
    if (addr != NULL) {
        report[5] = addr->type;
        memcpy(&report[6], addr->a.val, sizeof(addr->a.val));
    }

    send();
}
#endif

static void send_lights_report(void) {
    memset(report, 0, sizeof(report));
    report[0] = MSG_LIGHTS;
    report[1] = STATUS_HID_VERSION;
#if HAS_BL
    report[2] = BIT(0) | (zmk_backlight_is_on() ? BIT(1) : 0);
    report[3] = zmk_backlight_get_brt();
#endif
#if HAS_UG
    bool on = false;
    zmk_rgb_underglow_get_state(&on);
    struct zmk_led_hsb c = zmk_rgb_underglow_calc_brt(0);
    bool idle = zmk_activity_get_state() != ZMK_ACTIVITY_ACTIVE;
    if (ug_wanted < 0 && !idle) {
        ug_wanted = on;
    }
    bool wanted = ug_wanted < 0 ? on : ug_wanted;
    report[4] = BIT(0) | (on ? BIT(1) : 0) | (idle ? BIT(2) : 0) | (wanted ? BIT(3) : 0);
    sys_put_le16(c.h, &report[5]);
    report[7] = c.s;
    report[8] = c.b;
    report[9] = (uint8_t)zmk_rgb_underglow_calc_effect(0);
#endif
    send();
}

static void status_work_handler(struct k_work *work) {
    send_status();
    if (send_lights) {
        send_lights = false;
        send_lights_report();
    }
#if IS_ENABLED(CONFIG_ZMK_BLE)
    if (send_profiles) {
        send_profiles = false;
        for (uint8_t i = 0; i < ZMK_BLE_PROFILE_COUNT; i++) {
            send_profile(i);
        }
    }
#endif
}

static K_WORK_DELAYABLE_DEFINE(status_work, status_work_handler);

static void schedule_after(bool profiles, bool lights, k_timeout_t delay) {
    if (profiles) {
        send_profiles = true;
    }
    if (lights) {
        send_lights = true;
    }
    if (!queue_started) {
        return;
    }
    k_work_reschedule_for_queue(&status_hid_q, &status_work, delay);
}

static void schedule(bool profiles) { schedule_after(profiles, false, K_MSEC(40)); }

/* Host commands: copied out of the HID callback, run on the system work queue
 * like the keymap's own behaviors. */
#define CMD_LEN 8
K_MSGQ_DEFINE(status_hid_cmds, CMD_LEN, 16, 4);

static void press_release(const char *behavior, uint32_t param1, uint32_t param2) {
    struct zmk_behavior_binding binding = {
        .behavior_dev = behavior, .param1 = param1, .param2 = param2};
    struct zmk_behavior_binding_event event = {
        .layer = 0,
        .position = 0,
        .timestamp = k_uptime_get(),
#if IS_ENABLED(CONFIG_ZMK_SPLIT)
        .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
#endif
    };
    zmk_behavior_invoke_binding(&binding, event, true);
    zmk_behavior_invoke_binding(&binding, event, false);
}

static void run_command(const uint8_t *c) {
    switch (c[0]) {
#if IS_ENABLED(CONFIG_ZMK_BLE)
    case CMD_BT_SELECT:
        if (c[1] < ZMK_BLE_PROFILE_COUNT) {
            zmk_ble_prof_select(c[1]);
        }
        break;
    case CMD_BT_CLEAR:
        zmk_ble_clear_bonds();
        schedule_after(true, false, K_MSEC(300));
        break;
#endif
    case CMD_OUTPUT:
        if (c[1] == 0) {
            zmk_endpoints_select_transport(ZMK_TRANSPORT_USB);
        } else if (c[1] == 1) {
            zmk_endpoints_select_transport(ZMK_TRANSPORT_BLE);
        } else {
            zmk_endpoints_toggle_transport();
        }
        break;
    case CMD_LAYER: {
        if (c[2] >= ZMK_KEYMAP_LAYERS_LEN) {
            break;
        }
        zmk_keymap_layer_id_t id = zmk_keymap_layer_index_to_id(c[2]);
        if (id == ZMK_KEYMAP_LAYER_ID_INVAL) {
            break;
        }
        switch (c[1]) {
        case 0:
            zmk_keymap_layer_to(id);
            break;
        case 1:
            zmk_keymap_layer_toggle(id);
            break;
        case 2:
            zmk_keymap_layer_activate(id);
            break;
        case 3:
            zmk_keymap_layer_deactivate(id);
            break;
        }
        break;
    }
#if HAS_BL
    case CMD_BACKLIGHT:
        if (c[1] <= BL_SET_CMD) {
            press_release(DEVICE_DT_NAME(DT_NODELABEL(bl)), c[1], c[2]);
        }
        schedule_after(false, true, K_MSEC(150));
        break;
#endif
#if HAS_UG
    case CMD_UNDERGLOW:
        if (c[1] <= RGB_COLOR_HSB_CMD) {
            press_release(DEVICE_DT_NAME(DT_NODELABEL(rgb_ug)), c[1], sys_get_le32(&c[2]));
            if (c[1] == RGB_TOG_CMD || c[1] == RGB_ON_CMD || c[1] == RGB_OFF_CMD) {
                bool on = false;
                zmk_rgb_underglow_get_state(&on);
                ug_wanted = on;
            }
        }
        schedule_after(false, true, K_MSEC(150));
        break;
#endif
    default:
        break;
    }
}

static void cmd_work_handler(struct k_work *work) {
    uint8_t c[CMD_LEN];
    while (k_msgq_get(&status_hid_cmds, c, K_NO_WAIT) == 0) {
        run_command(c);
    }
}

static K_WORK_DEFINE(cmd_work, cmd_work_handler);

/* After the keyboard wakes or goes idle (ZMK's own listener has run by then). */
static void activity_work_handler(struct k_work *work) {
#if HAS_UG
    bool usb_ok = !IS_ENABLED(CONFIG_ZMK_RGB_UNDERGLOW_AUTO_OFF_USB) || zmk_usb_is_powered();
    if (zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE && ug_wanted >= 0 && usb_ok) {
        bool on = false;
        zmk_rgb_underglow_get_state(&on);
        if (on != (bool)ug_wanted) {
            press_release(DEVICE_DT_NAME(DT_NODELABEL(rgb_ug)), ug_wanted ? RGB_ON_CMD : RGB_OFF_CMD, 0);
        }
    }
#endif
    schedule_after(false, true, K_MSEC(100));
}

static K_WORK_DELAYABLE_DEFINE(activity_work, activity_work_handler);

static int status_hid_listener(const zmk_event_t *eh) {
    const struct raw_hid_received_event *rx = as_raw_hid_received_event(eh);
    if (rx != NULL) {
        if (rx->length == 0) {
            return ZMK_EV_EVENT_BUBBLE;
        }
        if (rx->data[0] == REQ_ALL) {
            schedule_after(true, true, K_MSEC(40));
        } else if (rx->data[0] >= CMD_BT_SELECT) {
            uint8_t c[CMD_LEN] = {0};
            memcpy(c, rx->data, MIN(rx->length, CMD_LEN));
            if (k_msgq_put(&status_hid_cmds, c, K_NO_WAIT) == 0) {
                k_work_submit(&cmd_work);
            }
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
    const struct zmk_peripheral_battery_state_changed *pb =
        as_zmk_peripheral_battery_state_changed(eh);
    if (pb != NULL) {
        if (pb->source == 0) {
            peripheral_battery = pb->state_of_charge;
        }
        schedule(false);
        return ZMK_EV_EVENT_BUBBLE;
    }
#endif

    if (as_zmk_activity_state_changed(eh) != NULL) {
        k_work_reschedule(&activity_work, K_MSEC(150));
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (as_zmk_usb_conn_state_changed(eh) != NULL) {
        /* USB power can switch the underglow off/on (AUTO_OFF_USB). */
        k_work_reschedule(&activity_work, K_MSEC(150));
    }

    bool profiles = as_zmk_ble_active_profile_changed(eh) != NULL ||
                    as_zmk_endpoint_changed(eh) != NULL;
    schedule(profiles);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(status_hid, status_hid_listener);
ZMK_SUBSCRIPTION(status_hid, raw_hid_received_event);
ZMK_SUBSCRIPTION(status_hid, zmk_layer_state_changed);
ZMK_SUBSCRIPTION(status_hid, zmk_battery_state_changed);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
ZMK_SUBSCRIPTION(status_hid, zmk_peripheral_battery_state_changed);
#endif
#if IS_ENABLED(CONFIG_ZMK_BLE)
ZMK_SUBSCRIPTION(status_hid, zmk_ble_active_profile_changed);
#endif
ZMK_SUBSCRIPTION(status_hid, zmk_endpoint_changed);
ZMK_SUBSCRIPTION(status_hid, zmk_activity_state_changed);
#if IS_ENABLED(CONFIG_ZMK_USB)
ZMK_SUBSCRIPTION(status_hid, zmk_usb_conn_state_changed);
#endif

static int status_hid_init(void) {
    static const struct k_work_queue_config cfg = {.name = "status_hid"};
    k_work_queue_start(&status_hid_q, status_hid_stack, K_THREAD_STACK_SIZEOF(status_hid_stack),
                       K_LOWEST_APPLICATION_THREAD_PRIO, &cfg);
    queue_started = true;
    return 0;
}

SYS_INIT(status_hid_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
