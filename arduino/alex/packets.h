/*
 * packets.h
 * TPacket protocol: enums, struct, and framing constants.
 * Keep in sync with pi/packets.py and operator_client/second_terminal/packets.py.
 */

#pragma once

#include <stdint.h>

// =============================================================
// TPacket protocol
// =============================================================

typedef enum {
    PACKET_TYPE_COMMAND  = 0,
    PACKET_TYPE_RESPONSE = 1,
    PACKET_TYPE_MESSAGE  = 2,
} TPacketType;

typedef enum {
    COMMAND_ESTOP = 0,
    COMMAND_COLOR = 1,
    COMMAND_BOT_FORWARD = 2,
    COMMAND_BOT_BACKWARD = 3,
    COMMAND_BOT_LEFT = 4,
    COMMAND_BOT_RIGHT = 5,
    COMMAND_CHANGE_MOTOR_SPEED_INCREASE = 6, 
    COMMAND_CHANGE_MOTOR_SPEED_DECREASE = 7,
    COMMAND_STOP = 8,
    COMMAND_ARM = 9
} TCommandType;

typedef enum {
    RESP_OK     = 0,
    RESP_STATUS = 1,
    RESP_COLOR = 2,
} TResponseType;

typedef enum {
    STATE_RUNNING = 0,
    STATE_STOPPED = 1,
} TState;

typedef struct {
    uint8_t  packetType;
    uint8_t  command;
    uint8_t  dummy[2];
    char     data[32];
    uint32_t params[16];
} TPacket;

// =============================================================
// Framing constants
// =============================================================
#define COMMAND_CUSTOM 10
#define MAGIC_HI        0xDE
#define MAGIC_LO        0xAD
#define TPACKET_SIZE    ((uint8_t)sizeof(TPacket))   // 100 bytes
#define FRAME_SIZE      (2 + TPACKET_SIZE + 1)       // 103 bytes
