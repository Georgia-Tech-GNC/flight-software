/**
 * @file    telemetry_task.h
 * @brief   Link to the LR2021 radio bridge board over CAN.
 *
 * Write packets to telemetry_tx_buffer_handle and they go out over the radio.
 * Commands the radio receives are acknowledged by the telemetry task and their
 * IDs written to telemetry_cmd_buffer_handle.
 *
 * Bridge protocol: CAN FD without bit rate switching (bit timing set in
 * CubeMX on both boards). We send on ID 0x123 and receive on ID 0x124.
 *
 * TX: the bridge reads the data bytes of all 0x123 frames as one continuous
 * stream and finds packets in it itself: [0x00][any][any][L][L + 1 bytes],
 * L + 5 bytes in all, at most 64, with no 0x00 from index 3 on. So this layer
 * adds no header and no padding. Whatever is written to the TX buffer must be
 * whole packets from generate_packet. Each packet is sent once it is complete,
 * in frames of exactly valid CAN lengths (e.g. 27 bytes as 24 + 3), and acks
 * are sent only between packets. Bytes that are not part of a whole packet of
 * at most 64 bytes are dropped. FreeRTOS stream buffers allow only one writer
 * at a time: if more than one task writes the TX buffer, guard the writes
 * with a mutex. Write a packet only when it fits whole
 * (xStreamBufferSpacesAvailable), or the rest of it is dropped.
 *
 * RX: the bridge sends one frame per radio packet (classic up to 8 bytes,
 * otherwise CAN FD without BRS up to 64), padded after the data with 0xFF.
 * The telemetry task parses the frames into packets and checks their CRC.
 * For each valid command packet (COMMAND_MSG_ID) with a known command ID
 * (1 to NUM_COMMAND_TYPES in protocol.h) it writes the command ID, one byte,
 * to telemetry_cmd_buffer_handle and sends a COMMAND_ACK_MSG_ID packet back
 * straight away (ahead of any queued telemetry). If the command buffer is
 * full the command is not acked, so the ground sends it again. A repeated
 * command (the ground resending after a lost ack) is written and acked again.
 * Other packets are ignored. The telemetry task is the only writer of the
 * command buffer; only one task may read it.
 */

#ifndef TELEMETRY_TASK_H
#define TELEMETRY_TASK_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "stream_buffer.h"

#define TELEMETRY_CAN_TX_ID       0x123u  // to the radio
#define TELEMETRY_CAN_RX_ID       0x124u  // from the radio
#define TELEMETRY_CAN_MAX_FRAME   32u     // TX element size set in CubeMX
#define TELEMETRY_TX_INTERVAL_MS  5u      // bridge takes 2–5 ms per packet and queues 16 frames

extern StreamBufferHandle_t telemetry_tx_buffer_handle;
extern StreamBufferHandle_t telemetry_cmd_buffer_handle;  // command IDs received, one byte each

typedef struct {
    uint32_t tx_frames;
    uint32_t tx_bytes;
    uint32_t tx_errors;            // HAL refused the frame
    uint32_t tx_dropped_bytes;     // TX stream bytes that were not part of a whole packet
    uint32_t rx_frames;
    uint32_t rx_packets;           // complete packets with a valid CRC
    uint32_t rx_bad_packets;       // complete packets with a bad CRC or COBS chain
    uint32_t rx_commands;          // command IDs written to the command buffer and acked
    uint32_t cmds_dropped;         // command buffer full (not acked)
    uint32_t rx_unknown_commands;  // command packets with an unknown command ID (not acked)
    uint32_t acks_dropped;         // ack queue full
    uint32_t bus_off_recoveries;
} telemetry_stats_t;

/**
 * Set up the RX filter for TELEMETRY_CAN_RX_ID and start the controller.
 * Call once before resuming the telemetry task.
 * @return NULL on success, otherwise a reason string ending in "\r\n".
 */
const char *telemetry_can_init(void);

void telemetry_get_stats(telemetry_stats_t *out);

void telemetry_task(void *params);

#endif
