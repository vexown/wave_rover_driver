/******************************************************************************
 * @file robot_status.c
 * @brief Tracks which controllers of the robot are alive and pushes their
 *        status to the web page once per second. See robot_status.h.
 ******************************************************************************/

/*******************************************************************************/
/*                                INCLUDES                                     */
/*******************************************************************************/
#include "robot_status.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "web_server.h"
#include "ups_battery.h"

/*******************************************************************************/
/*                                  MACROS                                     */
/*******************************************************************************/
#define TAG "ROBOT_STATUS"

#define ROBOT_STATUS_OFFLINE_AFTER_MS   (3000)  // A node is offline when not heard from for this long (3 missed heartbeats)
#define ROBOT_STATUS_TASK_STACK_SIZE    (4096)
#define ROBOT_STATUS_TASK_PRIORITY      (tskIDLE_PRIORITY + 2)
/* Status JSON buffer: 1536 bytes. Calculated worst case 1152 bytes: 5 nodes with every field at its
 * longest (info 95 characters, numbers 11 digits) = 1036, plus the opening 26 and the battery part 89,
 * plus the terminator. The rest is margin for about one more node. */
#define ROBOT_STATUS_JSON_MAX_LEN       (1536)
#define ROBOT_STATUS_INFO_MAX_LEN       (96)

/*******************************************************************************/
/*                                DATA TYPES                                   */
/*******************************************************************************/
typedef struct
{
    const char *name;               // Shown on the web page
    const char *seen_info;          // Shown for nodes without a heartbeat: what marks them as seen
    bool seen;                      // Heard from at least once since boot
    int64_t last_seen_us;           // esp_timer time when last heard from
    bool has_heartbeat;             // heartbeat below is valid
    robot_status_msg_t heartbeat;   // Last heartbeat received
} robot_node_entry_t;

/* Name of one flag bit, for showing flags as text */
typedef struct
{
    uint16_t bit;
    const char *name;
} flag_name_t;

/*******************************************************************************/
/*                             STATIC VARIABLES                                */
/*******************************************************************************/
static robot_node_entry_t nodes[ROBOT_NODE_COUNT] =
{
    [ROBOT_NODE_DRIVER] = { .name = "Driver (this board)" },
    [ROBOT_NODE_ARM]    = { .name = "RoArm-M3" },
    [ROBOT_NODE_MOTOR]  = { .name = "Motor controller" },
    [ROBOT_NODE_PI]     = { .name = "Raspberry Pi",     .seen_info = "Xbox frames received over UART, no status line" },
};

static const flag_name_t arm_flag_names[] =
{
    { ROBOT_ARM_FLAG_INIT_OK,            "init OK" },
    { ROBOT_ARM_FLAG_CALIBRATION_FAILED, "CALIBRATION FAILED" },
    { ROBOT_ARM_FLAG_JOGGING,            "jogging" },
    { ROBOT_ARM_FLAG_TIMEOUT_STOP,       "timeout stop occurred" },
    { 0, NULL }
};

static const flag_name_t motor_flag_names[] =
{
    { ROBOT_MOTOR_FLAG_MOVING, "moving" },
    { 0, NULL }
};

/* Services of the Raspberry Pi, named when they are NOT running */
static const flag_name_t pi_service_names[] =
{
    { ROBOT_PI_FLAG_SERIAL_NODES, "serial nodes" },
    { ROBOT_PI_FLAG_IMU_PARSER,   "IMU parser" },
    { ROBOT_PI_FLAG_GPS_PARSER,   "GPS parser" },
    { 0, NULL }
};

/* Protects nodes[]: written from the WiFi task (ESP-NOW receive) and motor_task, read by the status task */
static portMUX_TYPE nodes_lock = portMUX_INITIALIZER_UNLOCKED;

static const char *driver_fw = "?";

/*******************************************************************************/
/*                     STATIC FUNCTION DECLARATIONS                            */
/*******************************************************************************/
static void robot_status_task(void *pvParameters);
static int build_status_json(char *json, size_t json_size);
static void build_heartbeat_info(const robot_status_msg_t *heartbeat, char *info, size_t info_size);
static void build_pi_info(uint16_t flags, char *info, size_t info_size);
static void copy_json_safe(char *dst, size_t dst_size, const char *src, size_t src_max_len);

/*******************************************************************************/
/*                     GLOBAL FUNCTION DEFINITIONS                             */
/*******************************************************************************/
esp_err_t robot_status_init(const char *driver_fw_version)
{
    if (driver_fw_version != NULL)
    {
        driver_fw = driver_fw_version;
    }

    BaseType_t task_created = xTaskCreate(robot_status_task, "robot_status", ROBOT_STATUS_TASK_STACK_SIZE,
                                          NULL, ROBOT_STATUS_TASK_PRIORITY, NULL);
    if (task_created != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create robot status task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

void robot_status_mark_seen(robot_node_t node)
{
    if (node >= ROBOT_NODE_COUNT)
    {
        return;
    }

    portENTER_CRITICAL(&nodes_lock);
    nodes[node].seen = true;
    nodes[node].last_seen_us = esp_timer_get_time();
    portEXIT_CRITICAL(&nodes_lock);
}

bool robot_status_handle_heartbeat(const uint8_t *data, int len)
{
    /* A heartbeat has both the exact length and the two magic bytes. Anything else is left to
     * the normal routing: other packets have no header, so their first two bytes can match by chance. */
    robot_status_msg_t heartbeat;
    if (data == NULL || len != (int)sizeof(heartbeat) ||
        data[0] != ROBOT_STATUS_MAGIC_0 || data[1] != ROBOT_STATUS_MAGIC_1)
    {
        return false;
    }

    /* It is a heartbeat, so it is consumed here even if it can't be used */
    memcpy(&heartbeat, data, sizeof(heartbeat));

    if (heartbeat.proto_version != ROBOT_STATUS_PROTO_VERSION)
    {
        ESP_LOGW(TAG, "Heartbeat from node %d has protocol version %d (expected %d), ignored",
                 heartbeat.node_id, heartbeat.proto_version, ROBOT_STATUS_PROTO_VERSION);
        return true;
    }
    if (heartbeat.node_id == ROBOT_NODE_DRIVER || heartbeat.node_id >= ROBOT_NODE_COUNT)
    {
        ESP_LOGW(TAG, "Heartbeat with unknown node id %d ignored", heartbeat.node_id);
        return true;
    }

    portENTER_CRITICAL(&nodes_lock);
    nodes[heartbeat.node_id].seen = true;
    nodes[heartbeat.node_id].last_seen_us = esp_timer_get_time();
    nodes[heartbeat.node_id].has_heartbeat = true;
    nodes[heartbeat.node_id].heartbeat = heartbeat;
    portEXIT_CRITICAL(&nodes_lock);

    return true;
}

bool robot_status_handle_pi_line(const char *text)
{
    if (text == NULL) return false;

    const char *line = strstr(text, "$PI,");
    if (line == NULL) return false;

    /* Read the line's parts with sscanf. It walks the format from left to right:
     *  - plain characters ("$PI," "," "*") must match the same characters in the line and use them up
     *  - %lu and %u read digits and stop at the first character that is not one
     *  - %2x reads up to 2 hex digits
     *  - %n reads nothing: it stores how many characters were read so far, here in line_len
     *
     * Example "$PI,1234,13*1F\n":
     *
     *    $ P I , 1 2 3 4 , 1  3  *  1  F  \n
     *    0 1 2 3 4 5 6 7 8 9 10 11 12 13 14    <- index in line
     *            └─────┘   └──┘     └──┘
     *              %lu      %u       %2x       uptime_s = 1234, flags = 13, received_checksum = 0x1F
     *                                          %n: 14 characters read, so line_len = 14
     *
     * Two checks:
     *  1. sscanf returns how many values it filled. %n does not count (C17 N2176, 7.21.6.2,
     *     conversion specifier n), so a whole line gives 3. If something before %n does not
     *     match, it returns less and the || below stops there.
     *  2. line[line_len] is the character right after the checksum and must be the line feed.
     *     sscanf does not care what follows the format, so a line cut off by the end of a read,
     *     "$PI,1234,13*1", still gives 3 (%2x reads only the "1"). Then line[13] is the '\0' at
     *     the end of the read and the line is refused. The checksum alone would not always catch
     *     it: a real checksum "00" cut to "0" still reads as 0. */
    unsigned long uptime_s = 0;
    unsigned int flags = 0;
    unsigned int received_checksum = 0;
    int line_len = 0;
    if (sscanf(line, "$PI,%lu,%u*%2x%n", &uptime_s, &flags, &received_checksum, &line_len) != 3 || line[line_len] != '\n') return false;

    /* The checksum covers everything between '$' and '*' */
    uint8_t checksum = 0;
    for (const char *c = line + 1; *c != '*'; c++)
    {
        checksum ^= (uint8_t)*c;
    }
    if (checksum != received_checksum) return false;

    /* Kept as a heartbeat so the Pi's row is filled in the same way as the ESP-NOW nodes' rows.
     * The Pi reports no firmware version, so that stays empty. */
    robot_status_msg_t heartbeat =
    {
        .magic         = { ROBOT_STATUS_MAGIC_0, ROBOT_STATUS_MAGIC_1 },
        .proto_version = ROBOT_STATUS_PROTO_VERSION,
        .node_id       = ROBOT_NODE_PI,
        .uptime_s      = (uint32_t)uptime_s,
        .flags         = (uint16_t)flags,
    };

    portENTER_CRITICAL(&nodes_lock);
    nodes[ROBOT_NODE_PI].seen = true;
    nodes[ROBOT_NODE_PI].last_seen_us = esp_timer_get_time();
    nodes[ROBOT_NODE_PI].has_heartbeat = true;
    nodes[ROBOT_NODE_PI].heartbeat = heartbeat;
    portEXIT_CRITICAL(&nodes_lock);

    return true;
}

/*******************************************************************************/
/*                     STATIC FUNCTION DEFINITIONS                             */
/*******************************************************************************/
static void robot_status_task(void *pvParameters)
{
    static char json[ROBOT_STATUS_JSON_MAX_LEN];

    while (1)
    {
        /* This board is alive by definition: it is the one reporting */
        robot_status_mark_seen(ROBOT_NODE_DRIVER);

        if (build_status_json(json, sizeof(json)) > 0)
        {
            web_server_ws_broadcast_text(json);
        }

        vTaskDelay(pdMS_TO_TICKS(ROBOT_STATUS_PERIOD_MS));
    }
}

/**
 * @brief Build the status of all nodes as JSON for the web page.
 *
 * Format: {"type":"status","nodes":[{"name":"..","state":"online|offline|never",
 *          "age":seconds since last heard,"fw":"..","uptime":seconds,"info":".."}, ...],
 *          "battery":{"ok":true,"mv":..,"ma":..,"mw":..,"limit":true|false}}
 * "fw" is "" and "uptime" is -1 for nodes that send no heartbeat.
 * "battery" is the UPS module's battery (see ups_battery.h): voltage in mV, current in mA
 * (positive = discharging) and power in mW. It is {"ok":false} when it could not be read.
 *
 * @return Length of the JSON, or 0 if it did not fit in the buffer.
 */
static int build_status_json(char *json, size_t json_size)
{
    /* Work on a copy so the lock is held only for the copy */
    robot_node_entry_t snapshot[ROBOT_NODE_COUNT];
    portENTER_CRITICAL(&nodes_lock);
    memcpy(snapshot, nodes, sizeof(snapshot));
    portEXIT_CRITICAL(&nodes_lock);

    int64_t now_us = esp_timer_get_time();
    int used = snprintf(json, json_size, "{\"type\":\"status\",\"nodes\":[");

    for (int i = 0; i < ROBOT_NODE_COUNT; i++)
    {
        const robot_node_entry_t *node = &snapshot[i];
        int age_s = (int)((now_us - node->last_seen_us) / 1000000);
        const char *state = "never";
        if (node->seen)
        {
            state = ((now_us - node->last_seen_us) / 1000 <= ROBOT_STATUS_OFFLINE_AFTER_MS) ? "online" : "offline";
        }

        char fw[ROBOT_STATUS_FW_VERSION_LEN + 1] = "";
        char info[ROBOT_STATUS_INFO_MAX_LEN] = "";
        long uptime_s = -1;

        if (i == ROBOT_NODE_DRIVER)
        {
            copy_json_safe(fw, sizeof(fw), driver_fw, ROBOT_STATUS_FW_VERSION_LEN);
            uptime_s = (long)(now_us / 1000000);

            /* WiFi signal strength. The call fails when not connected to an access point.
             * snprintf results discarded here and below: these short texts always fit in info. */
            wifi_ap_record_t ap_info;
            if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK)
            {
                (void)snprintf(info, sizeof(info), "WiFi signal %d dBm", ap_info.rssi);
            }
            else
            {
                (void)snprintf(info, sizeof(info), "WiFi not connected");
            }
        }
        else if (node->has_heartbeat)
        {
            copy_json_safe(fw, sizeof(fw), node->heartbeat.fw_version, ROBOT_STATUS_FW_VERSION_LEN);
            uptime_s = (long)node->heartbeat.uptime_s;
            build_heartbeat_info(&node->heartbeat, info, sizeof(info));
        }
        else if (node->seen && node->seen_info != NULL)
        {
            (void)snprintf(info, sizeof(info), "%s", node->seen_info);
        }

        if (used < (int)json_size)
        {
            used += snprintf(json + used, json_size - used,
                             "%s{\"name\":\"%s\",\"state\":\"%s\",\"age\":%d,\"fw\":\"%s\",\"uptime\":%ld,\"info\":\"%s\"}",
                             (i == 0) ? "" : ",", node->name, state, node->seen ? age_s : -1, fw, uptime_s, info);
        }
    }

    /* Battery of the UPS module. Read here, once per status message: no task of its own needed. */
    ups_battery_reading_t battery;
    if (used < (int)json_size)
    {
        if (ups_battery_read(&battery) == ESP_OK)
        {
            used += snprintf(json + used, json_size - used,
                             "],\"battery\":{\"ok\":true,\"mv\":%" PRId32 ",\"ma\":%" PRId32 ",\"mw\":%" PRId32 ",\"limit\":%s}}",
                             battery.voltage_mv, battery.current_ma, battery.power_mw, battery.at_limit ? "true" : "false");
        }
        else
        {
            used += snprintf(json + used, json_size - used, "],\"battery\":{\"ok\":false}}");
        }
    }

    if (used >= (int)json_size)
    {
        ESP_LOGE(TAG, "Status JSON does not fit in %d bytes", (int)json_size);
        return 0;
    }
    return used;
}

/**
 * @brief Turn a heartbeat's flags and last error into text for the web page.
 */
static void build_heartbeat_info(const robot_status_msg_t *heartbeat, char *info, size_t info_size)
{
    if (heartbeat->node_id == ROBOT_NODE_PI)
    {
        build_pi_info(heartbeat->flags, info, info_size);
        return;
    }

    const flag_name_t *names = NULL;
    if (heartbeat->node_id == ROBOT_NODE_ARM)   names = arm_flag_names;
    if (heartbeat->node_id == ROBOT_NODE_MOTOR) names = motor_flag_names;

    int used = 0;
    info[0] = '\0';

    for (int i = 0; names != NULL && names[i].name != NULL; i++)
    {
        if ((heartbeat->flags & names[i].bit) && used < (int)info_size)
        {
            used += snprintf(info + used, info_size - used, "%s%s", (used == 0) ? "" : ", ", names[i].name);
        }
    }

    if (heartbeat->last_error != 0 && used < (int)info_size)
    {
        /* Result not needed: a truncated text is acceptable here, info is always terminated */
        (void)snprintf(info + used, info_size - used, "%slast error %u", (used == 0) ? "" : ", ", heartbeat->last_error);
    }
}

/**
 * @brief Turn the flags of the Raspberry Pi's status line into text for the web page.
 *
 * Says whether a controller is active and names the services that are not running, e.g.
 * "no controller, not running: IMU parser, GPS parser". A missing service is the thing
 * to notice, so those are named and not the running ones.
 */
static void build_pi_info(uint16_t flags, char *info, size_t info_size)
{
    int used = snprintf(info, info_size, "%s",
                        (flags & ROBOT_PI_FLAG_CONTROLLER_ACTIVE) ? "controller active" : "no controller");
    bool first = true;

    for (int i = 0; pi_service_names[i].name != NULL; i++)
    {
        if (!(flags & pi_service_names[i].bit) && used < (int)info_size)
        {
            used += snprintf(info + used, info_size - used, "%s%s", first ? ", not running: " : ", ", pi_service_names[i].name);
            first = false;
        }
    }
}

/**
 * @brief Copy text that goes inside a JSON string, keeping only characters that are safe there.
 *
 * The firmware version of a heartbeat comes from another device, so it is not trusted to be
 * terminated or printable.
 */
static void copy_json_safe(char *dst, size_t dst_size, const char *src, size_t src_max_len)
{
    size_t out = 0;
    for (size_t i = 0; i < src_max_len && src[i] != '\0' && out + 1 < dst_size; i++)
    {
        char c = src[i];
        if (c >= ' ' && c <= '~' && c != '"' && c != '\\')
        {
            dst[out++] = c;
        }
    }
    dst[out] = '\0';
}
