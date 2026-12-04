/**
 * @file    telemetry_task.c
 * @brief   Sends the telemetry TX stream to the radio bridge on CAN, and
 *          acknowledges commands received from it and passes their IDs to
 *          telemetry_cmd_buffer_handle. See telemetry_task.h.
 */

#include "telemetry_task.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "port.h"
#include "packet_encode.h"
#include "protocol.h"

#define POLL_MS  2u   // RX FIFO poll period; the 64-deep FIFO holds well over 100 ms of radio traffic

/* Longest packet process_incoming_byte can build: a 255-byte payload plus the
 * 5 overhead bytes. It does no bounds check of its own, so the buffer must
 * hold this much even though the bridge never sends more than 64 bytes. */
#define RX_PACKET_MAX  (255u + 5u)

/* Longest packet the bridge accepts on 0x123. */
#define TX_PACKET_MAX  64u

/* Command and ack packets: 0x00, message ID, COBS byte, payload size,
 * command ID, command counter, CRC. */
#define COMMAND_PACKET_LEN  7u

/* Acks waiting to be sent. Commands are rare, so a few is plenty. */
#define ACK_QUEUE_LEN  4u

static telemetry_stats_t stats;

/* Packet being assembled from the received bytes. */
static uint8_t rx_packet[RX_PACKET_MAX];
static int rx_packet_len;

static uint8_t ack_queue[ACK_QUEUE_LEN][COMMAND_PACKET_LEN];
static size_t ack_head, ack_count;

/* CAN frame lengths and their DLC codes. Uses the HAL macros because some
 * HAL versions shift the DLC field. */
static const struct {
    uint8_t  bytes;
    uint32_t dlc;
} dlc_table[] = {
    { 0, FDCAN_DLC_BYTES_0 },   { 1, FDCAN_DLC_BYTES_1 },   { 2, FDCAN_DLC_BYTES_2 },
    { 3, FDCAN_DLC_BYTES_3 },   { 4, FDCAN_DLC_BYTES_4 },   { 5, FDCAN_DLC_BYTES_5 },
    { 6, FDCAN_DLC_BYTES_6 },   { 7, FDCAN_DLC_BYTES_7 },   { 8, FDCAN_DLC_BYTES_8 },
    { 12, FDCAN_DLC_BYTES_12 }, { 16, FDCAN_DLC_BYTES_16 }, { 20, FDCAN_DLC_BYTES_20 },
    { 24, FDCAN_DLC_BYTES_24 }, { 32, FDCAN_DLC_BYTES_32 }, { 48, FDCAN_DLC_BYTES_48 },
    { 64, FDCAN_DLC_BYTES_64 },
};
#define DLC_TABLE_LEN (sizeof dlc_table / sizeof dlc_table[0])

/* Largest valid frame length <= len and <= the TX element size; sets its DLC code. */
static size_t frame_len_at_most(size_t len, uint32_t *dlc)
{
    if (len > TELEMETRY_CAN_MAX_FRAME) { len = TELEMETRY_CAN_MAX_FRAME; }
    size_t i = DLC_TABLE_LEN - 1u;
    while (dlc_table[i].bytes > len) { i--; }  // dlc_table[0] is 0 bytes, so this stops
    *dlc = dlc_table[i].dlc;
    return dlc_table[i].bytes;
}

static size_t dlc_to_bytes(uint32_t dlc)
{
    for (size_t i = 0; i < DLC_TABLE_LEN; i++) {
        if (dlc_table[i].dlc == dlc) { return dlc_table[i].bytes; }
    }
    return 0u;
}

const char *telemetry_can_init(void)
{
    /* Bit timing, FD mode and element sizes come from CubeMX (main.c). */
    const FDCAN_FilterTypeDef f = {
        .IdType       = FDCAN_STANDARD_ID,
        .FilterIndex  = 0,
        .FilterType   = FDCAN_FILTER_DUAL,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1    = TELEMETRY_CAN_RX_ID,
        .FilterID2    = TELEMETRY_CAN_RX_ID,
    };
    if (HAL_FDCAN_ConfigFilter(&mfc_can, &f) != HAL_OK
        || HAL_FDCAN_ConfigGlobalFilter(&mfc_can, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return "CAN: filter configuration failed.\r\n";
    }

    if (HAL_FDCAN_Start(&mfc_can) != HAL_OK) { return "CAN: start failed.\r\n"; }
    return NULL;
}

void telemetry_get_stats(telemetry_stats_t *out)
{
    taskENTER_CRITICAL();
    *out = stats;
    taskEXIT_CRITICAL();
}

/* Automatic retransmission is off, so an unplugged bus can drive the
 * controller bus-off, which stops it for good. Restart it. */
static void recover_bus_off(void)
{
    FDCAN_ProtocolStatusTypeDef ps;
    if (HAL_FDCAN_GetProtocolStatus(&mfc_can, &ps) != HAL_OK) { return; }
    if (ps.BusOff && READ_BIT(mfc_can.Instance->CCCR, FDCAN_CCCR_INIT)) {
        CLEAR_BIT(mfc_can.Instance->CCCR, FDCAN_CCCR_INIT);
        stats.bus_off_recoveries++;
    }
}

/* A command packet arrived: verify it, pass its ID on and queue its ack. */
static void handle_command(uint8_t *packet)
{
    uint8_t ack[COMMAND_PACKET_LEN];
    const int ack_len = generate_ack_packet(packet, COMMAND_PACKET_LEN, ack);  // verifies the packet
    if (ack_len == -2) { stats.rx_bad_packets++; return; }
    if (ack_len != (int)COMMAND_PACKET_LEN) { stats.rx_unknown_commands++; return; }
    stats.rx_packets++;

    const int command_id = is_command_packet(packet, COMMAND_PACKET_LEN);
    if (command_id < 1 || command_id > NUM_COMMAND_TYPES) {
        stats.rx_unknown_commands++;
        return;
    }

    /* Not acked if it can't be passed on, so the ground sends it again. */
    const uint8_t id = (uint8_t)command_id;
    if (xStreamBufferSend(telemetry_cmd_buffer_handle, &id, 1u, 0) != 1u) {
        stats.cmds_dropped++;
        return;
    }
    stats.rx_commands++;

    if (ack_count < ACK_QUEUE_LEN) {
        memcpy(ack_queue[(ack_head + ack_count) % ACK_QUEUE_LEN], ack, sizeof ack);
        ack_count++;
    } else {
        stats.acks_dropped++;
    }
}

/* A complete packet arrived. Commands are handled; other packets only counted. */
static void handle_packet(uint8_t *packet, size_t len)
{
    if (len == COMMAND_PACKET_LEN && packet[1] == COMMAND_MSG_ID) {
        handle_command(packet);
    } else if (verify_packet(packet, len)) {
        stats.rx_packets++;
    } else {
        stats.rx_bad_packets++;
    }
}

/* Feed the received bytes to the packet parser. Bytes outside a packet,
 * such as the bridge's 0xFF padding, are dropped until the next 0x00. */
static void parse_bytes(const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        const int r = process_incoming_byte(data[i], rx_packet, rx_packet_len);
        if (r < 0) {
            handle_packet(rx_packet, (size_t)-r);
            rx_packet_len = 0;
        } else {
            rx_packet_len = r;
        }
    }
}

static void drain_rx(void)
{
    FDCAN_RxHeaderTypeDef h;
    uint8_t data[64];

    while (HAL_FDCAN_GetRxFifoFillLevel(&mfc_can, FDCAN_RX_FIFO0) > 0u) {
        if (HAL_FDCAN_GetRxMessage(&mfc_can, FDCAN_RX_FIFO0, &h, data) != HAL_OK) { return; }
        if (h.IdType != FDCAN_STANDARD_ID || h.Identifier != TELEMETRY_CAN_RX_ID
            || h.RxFrameType != FDCAN_DATA_FRAME) {
            continue;
        }
        stats.rx_frames++;
        parse_bytes(data, dlc_to_bytes(h.DataLength));
    }
}

/* Send the first bytes of data as one frame, as many as make a valid frame
 * length without padding. Returns how many bytes were sent (0 on failure). */
static size_t send_frame(const uint8_t *data, size_t len)
{
    uint32_t dlc;
    const size_t frame_len = frame_len_at_most(len, &dlc);

    const FDCAN_TxHeaderTypeDef h = {
        .Identifier          = TELEMETRY_CAN_TX_ID,
        .IdType              = FDCAN_STANDARD_ID,
        .TxFrameType         = FDCAN_DATA_FRAME,
        .DataLength          = dlc,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch       = FDCAN_BRS_OFF,
        .FDFormat            = (frame_len <= 8u) ? FDCAN_CLASSIC_CAN : FDCAN_FD_CAN,
        .TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
        .MessageMarker       = 0,
    };

    if (HAL_FDCAN_AddMessageToTxFifoQ(&mfc_can, &h, data) != HAL_OK) {
        stats.tx_errors++;
        return 0u;
    }
    stats.tx_frames++;
    stats.tx_bytes += frame_len;
    return frame_len;
}

/* Total length of the packet that starts at p, from its header (the same
 * rule as process_incoming_byte). n must be at least 4. */
static size_t packet_len(const uint8_t *p)
{
    return (p[2] == 1u) ? 5u : (size_t)p[3] + 5u;
}

/* Outgoing packet assembly. The bridge reads 0x123 as one byte stream, so
 * frames of one packet must not have an ack between them: a packet is sent
 * only once it is complete, and acks go out only between packets. */
static uint8_t pending[TX_PACKET_MAX];
static size_t pending_len;  // bytes taken from the TX stream
static size_t pending_sent; // bytes of the packet at pending[0] already sent

static void drop_pending(size_t n)
{
    pending_len -= n;
    memmove(pending, &pending[n], pending_len);
    stats.tx_dropped_bytes += n;
}

/* Length of the complete packet at pending[0], or 0 if there is none yet.
 * Drops bytes that cannot be sent: anything before a packet start, and
 * packets too long for the bridge. */
static size_t pending_packet(void)
{
    for (;;) {
        if (pending_len == 0u) { return 0u; }
        if (pending[0] != 0x00u) {        // not a packet start: skip to the next 0x00
            const uint8_t *z = memchr(pending, 0x00, pending_len);
            drop_pending(z != NULL ? (size_t)(z - pending) : pending_len);
            continue;
        }
        if (pending_len < 4u) { return 0u; }
        const size_t len = packet_len(pending);
        if (len > TX_PACKET_MAX) {        // the rest of it is skipped up to the next 0x00
            drop_pending(1u);
            continue;
        }
        if (pending_len < len) { return 0u; }
        /* 0x00 only ever starts a packet: one inside means this packet was
         * cut short (a partial write) and a new one starts there. */
        const uint8_t *z = memchr(&pending[1], 0x00, len - 1u);
        if (z != NULL) {
            drop_pending((size_t)(z - pending));
            continue;
        }
        return len;
    }
}

void telemetry_task(void *params)
{
    UNUSED(params);

    const TickType_t interval = pdMS_TO_TICKS(TELEMETRY_TX_INTERVAL_MS);
    const TickType_t poll     = pdMS_TO_TICKS(POLL_MS);
    TickType_t last_tx = xTaskGetTickCount() - interval;

    for (;;) {
        recover_bus_off();
        drain_rx();

        /* Pace TX so the bridge's 16-frame queue never overflows. */
        const TickType_t since = xTaskGetTickCount() - last_tx;
        if (since < interval) {
            const TickType_t wait = interval - since;
            vTaskDelay(wait < poll ? wait : poll);
            continue;
        }
        if (HAL_FDCAN_GetTxFifoFreeLevel(&mfc_can) == 0u) {
            vTaskDelay(poll);
            continue;
        }

        /* Acks first, but never in the middle of a packet. */
        if (pending_sent == 0u && ack_count > 0u) {
            if (send_frame(ack_queue[ack_head], COMMAND_PACKET_LEN) == 0u) {
                vTaskDelay(poll);
                continue;
            }
            ack_head = (ack_head + 1u) % ACK_QUEUE_LEN;
            ack_count--;
            last_tx = xTaskGetTickCount();
            continue;
        }

        /* Top up from the stream. Blocks for at most one poll period, and
         * only when no complete packet is waiting, so RX keeps being serviced. */
        size_t len = pending_packet();
        if (len == 0u) {
            pending_len += xStreamBufferReceive(telemetry_tx_buffer_handle, &pending[pending_len],
                                                sizeof pending - pending_len, poll);
            len = pending_packet();
            if (len == 0u) { continue; }
        }

        /* Exact valid lengths only: e.g. 27 bytes go out as 24, then 3. */
        const size_t sent = send_frame(&pending[pending_sent], len - pending_sent);
        if (sent == 0u) {               // HAL refused it: keep the bytes and retry
            vTaskDelay(poll);
            continue;
        }
        last_tx = xTaskGetTickCount();
        pending_sent += sent;
        if (pending_sent == len) {
            pending_len -= len;
            memmove(pending, &pending[len], pending_len);
            pending_sent = 0;
        }
    }
}
