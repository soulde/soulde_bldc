#include "soulde_foc/can_protocol.h"

#include <stddef.h>

#define CAN_DESTINATION_MASK 0x3FU
#define CAN_COMMAND_SHIFT 6U
#define CAN_PROTOCOL_ID_MASK 0x7FFU

bool can_baud_rate_valid(can_baud_rate_t baud_rate, bool data_phase) {
	switch (baud_rate) {
	case CAN_BAUD_RATE_125K:
	case CAN_BAUD_RATE_250K:
	case CAN_BAUD_RATE_500K:
	case CAN_BAUD_RATE_1M:
		return true;
	case CAN_BAUD_RATE_2M:
	case CAN_BAUD_RATE_4M:
	case CAN_BAUD_RATE_5M:
	case CAN_BAUD_RATE_8M:
		return data_phase;
	default:
		return false;
	}
}

bool can_config_valid(const can_config_t *config) {
	return config != NULL &&
			config->node_id <= CAN_MAX_NODE_ID &&
			can_baud_rate_valid(config->nominal_baud_rate, false) &&
			(!config->fd_enabled ||
			can_baud_rate_valid(config->data_baud_rate, true)) &&
			(config->fd_enabled || !config->bit_rate_switch);
}

bool can_unpack_frame(const can_frame_t *frame, uint8_t local_node_id,
		can_packet_t *packet) {
	if (frame == NULL || packet == NULL ||
			frame->id_format != CAN_ID_STANDARD ||
			(frame->id & ~CAN_PROTOCOL_ID_MASK) != 0U ||
			frame->frame_format < CAN_FRAME_CLASSIC ||
			frame->frame_format > CAN_FRAME_FD ||
			(frame->frame_format == CAN_FRAME_CLASSIC &&
			(frame->bit_rate_switch ||
			frame->data_length > CAN_CLASSIC_MAX_DATA_LENGTH)) ||
			frame->data_length > CAN_FD_MAX_DATA_LENGTH) {
		return false;
	}

	uint8_t destination = (uint8_t)(frame->id & CAN_DESTINATION_MASK);
	if (destination != local_node_id && destination != CAN_BROADCAST_NODE_ID) {
		return false;
	}

	uint8_t command = (uint8_t)(frame->id >> CAN_COMMAND_SHIFT);
	if (command > CAN_COMMAND_RESET) {
		return false;
	}

	packet->command = (can_command_t)command;
	packet->destination_id = destination;
	packet->broadcast = destination == CAN_BROADCAST_NODE_ID;
	packet->fd_frame = frame->frame_format == CAN_FRAME_FD;
	packet->bit_rate_switch = frame->bit_rate_switch;
	packet->payload = frame->data;
	packet->payload_length = frame->data_length;
	return true;
}
