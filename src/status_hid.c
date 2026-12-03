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
 * A report from the host whose first byte is 0x01 asks for everything again.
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

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define STATUS_HID_VERSION 1
#define MSG_STATUS 0x01
#define MSG_PROFILE 0x02
#define REQ_ALL 0x01
#define LAYER_NAME_OFFSET 12

static uint8_t peripheral_battery = 0xFF;
static bool send_profiles;
static bool queue_started;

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

static void status_work_handler(struct k_work *work) {
    send_status();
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

static void schedule(bool profiles) {
    if (profiles) {
        send_profiles = true;
    }
    if (!queue_started) {
        return;
    }
    k_work_reschedule_for_queue(&status_hid_q, &status_work, K_MSEC(40));
}

static int status_hid_listener(const zmk_event_t *eh) {
    const struct raw_hid_received_event *rx = as_raw_hid_received_event(eh);
    if (rx != NULL) {
        if (rx->length > 0 && rx->data[0] == REQ_ALL) {
            schedule(true);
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
