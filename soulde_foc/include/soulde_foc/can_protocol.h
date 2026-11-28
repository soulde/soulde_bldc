#ifndef SOULDE_FOC_CAN_PROTOCOL_H
#define SOULDE_FOC_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "types.h"

#define CAN_CLASSIC_MAX_DATA_LENGTH 8U
#define CAN_FD_MAX_DATA_LENGTH 64U
#define CAN_BROADCAST_NODE_ID 63U
#define CAN_MAX_NODE_ID 62U

typedef enum {
	CAN_COMMAND_SET_DUTY = 0,
	CAN_COMMAND_SET_CURRENT = 1,
	CAN_COMMAND_SET_BRAKE_CURRENT = 2,
	CAN_COMMAND_SET_SPEED = 3,
	CAN_COMMAND_SET_POSITION = 4,
	CAN_COMMAND_SET_MIT_CONTROL = 5,
	CAN_COMMAND_SET_HANDBRAKE_CURRENT = 6,
	CAN_COMMAND_SET_OPENLOOP_CURRENT = 7,
	CAN_COMMAND_SET_OPENLOOP_PHASE = 8,
	CAN_COMMAND_RELEASE_MOTOR = 9,
	CAN_COMMAND_STOP_MOTOR = 10,
	CAN_COMMAND_SET_CURRENT_LIMIT = 11,
	CAN_COMMAND_GET_STATUS = 12,
	CAN_COMMAND_STATUS = 13,
	CAN_COMMAND_PING = 14,
	CAN_COMMAND_PONG = 15,
	CAN_COMMAND_GET_PARAMETERS = 16,
	CAN_COMMAND_SET_PARAMETERS = 17,
	CAN_COMMAND_STORE_PARAMETERS = 18,
	CAN_COMMAND_DETECT_PARAMETERS = 19,
	CAN_COMMAND_DETECTION_RESULT = 20,
	CAN_COMMAND_ENTER_BOOTLOADER = 21,
	CAN_COMMAND_RESET = 22
} can_command_t;

typedef enum {
	CAN_ID_STANDARD = 0,
	CAN_ID_EXTENDED
} can_id_format_t;

typedef enum {
	CAN_FRAME_CLASSIC = 0,
	CAN_FRAME_FD
} can_frame_format_t;

/* Filled by the platform CAN/FDCAN receive path before protocol parsing. */
typedef struct {
	uint32_t id;
	can_id_format_t id_format;
	can_frame_format_t frame_format;
	bool bit_rate_switch;
	size_t data_length;
	uint8_t data[CAN_FD_MAX_DATA_LENGTH];
} can_frame_t;

/* Payload points into the source frame and remains valid as long as it does. */
typedef struct {
	can_command_t command;
	uint8_t destination_id;
	bool broadcast;
	bool fd_frame;
	bool bit_rate_switch;
	const uint8_t *payload;
	size_t payload_length;
} can_packet_t;

#ifdef __cplusplus
extern "C" {
#endif

bool can_baud_rate_valid(can_baud_rate_t baud_rate, bool data_phase);
bool can_config_valid(const can_config_t *config);
bool can_unpack_frame(const can_frame_t *frame, uint8_t local_node_id,
		can_packet_t *packet);

#ifdef __cplusplus
}
#endif

#endif
