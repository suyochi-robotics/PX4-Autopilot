/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used
 *    to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 ****************************************************************************/

#ifndef FOLDABLE_ARM_STATUS_HPP
#define FOLDABLE_ARM_STATUS_HPP

#include <uORB/Subscription.hpp>
#include <uORB/topics/foldable_arm_status.h>

class MavlinkStreamFoldableArmStatus : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamFoldableArmStatus(mavlink); }

	static constexpr const char *get_name_static() { return "FOLDABLE_ARM_STATUS"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_NAMED_VALUE_INT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _foldable_arm_status_sub.advertised()
		       ? MAVLINK_MSG_ID_NAMED_VALUE_INT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES
		       : 0;
	}

private:
	explicit MavlinkStreamFoldableArmStatus(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _foldable_arm_status_sub{ORB_ID(foldable_arm_status)};

	bool send() override
	{
		foldable_arm_status_s status{};

		if (!_foldable_arm_status_sub.update(&status)) {
			return false;
		}

		mavlink_named_value_int_t msg{};
		msg.time_boot_ms = status.timestamp / 1000ULL;
		memcpy(msg.name, "ARM_STATUS", sizeof(msg.name));

		const uint32_t packed_status =
			(static_cast<uint32_t>(status.deployed_mask) & 0x0f)
			| ((static_cast<uint32_t>(status.valid_mask) & 0x0f) << 4)
			| ((static_cast<uint32_t>(status.input_state) & 0x07) << 8)
			| ((status.sequence & 0xffff) << 16);

		msg.value = static_cast<int32_t>(packed_status);
		mavlink_msg_named_value_int_send_struct(_mavlink->get_channel(), &msg);
		return true;
	}
};

#endif // FOLDABLE_ARM_STATUS_HPP
