/*
 * WiVRn VR streaming
 * Copyright (C) 2024  Guillaume Meunier <guillaume.meunier@centraliens.net>
 * Copyright (C) 2024  Patrick Nicolas <patricknicolas@laposte.net>
 * Copyright (C) 2024  galister <galister@librevr.org>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "wivrn_eye_tracker.h"

#include "wivrn_packets.h"
#include "wivrn_session.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_device.h"

#include "util/u_device_id.h"
#include "util/u_logging.h"
#include "utils/method.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <os/os_time.h>
#include <openxr/openxr.h>

namespace wivrn
{
namespace
{
constexpr int64_t osc_gaze_freshness_ns = 500'000'000;

XrVector2f foveation_angles(const xrt_quat & q)
{
	const float sine_theta = std::clamp(-2.0f * (q.y * q.z - q.w * q.x), -1.0f, 1.0f);
	const float pitch = std::asin(sine_theta);
	float yaw;
	if (std::abs(sine_theta) > 0.99999f)
	{
		const float scale = std::copysign(2.0f, sine_theta);
		yaw = scale * std::atan2(-q.z, q.w);
	}
	else
	{
		yaw = std::atan2(2.0f * (q.x * q.z + q.w * q.y),
		                 q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z);
	}

	// Match the headset foveation convention: positive yaw points right, positive pitch points up.
	return {.x = -yaw, .y = pitch};
}
} // namespace

wivrn_eye_tracker::wivrn_eye_tracker(wivrn_session & cnx, int osc_port, std::string osc_address, std::string osc_path) :
        xrt_device{
                .id = u_device_id_generate(),
                .name = XRT_DEVICE_EYE_GAZE_INTERACTION,
                .device_type = XRT_DEVICE_TYPE_EYE_TRACKER,
                .str = "WiVRn Eye Tracker",
                .serial = "WiVRn Eye Tracker",
                .tracking_origin = &origin,
                .input_count = 1,
                .inputs = &gaze_input,
                .supported = {
                        .eye_gaze = true,
                },
                .update_inputs = method_pointer<&wivrn_eye_tracker::update_inputs>,
                .get_tracked_pose = method_pointer<&wivrn_eye_tracker::get_tracked_pose>,
                .destroy = [](xrt_device *) {},
        },
        origin{
                .type = XRT_TRACKING_TYPE_ATTACHABLE,
                .initial_offset = XRT_POSE_IDENTITY,
        },
        gaze_input{
                .active = true,
                .name = XRT_INPUT_GENERIC_EYE_GAZE_POSE,
        },
        gaze(device_id::EYE_GAZE),
        cnx(cnx)
{
	if (osc_port > 0)
	{
		osc_listener = std::make_unique<osc_eye_gaze>(
		        static_cast<uint16_t>(osc_port),
		        std::move(osc_address),
		        std::move(osc_path),
		        [this](const xrt_space_relation & relation) {
			        std::lock_guard lock(mutex);
			        osc_gaze = std::pair{os_monotonic_get_ns(), relation};
		        });
	}
}

xrt_result_t wivrn_eye_tracker::update_inputs()
{
	return XRT_SUCCESS;
}

xrt_result_t wivrn_eye_tracker::get_tracked_pose(xrt_input_name name, int64_t at_timestamp_ns, xrt_space_relation * out_relation)
{
	if (name == XRT_INPUT_GENERIC_EYE_GAZE_POSE)
	{
		int64_t production_timestamp = 0;
		{
			std::lock_guard lock(mutex);
			if (osc_gaze and os_monotonic_get_ns() - osc_gaze->first <= 10'000'000'000)
			{
				production_timestamp = osc_gaze->first;
				*out_relation = osc_gaze->second;
			}
		}

		if (not production_timestamp)
		{
			if (auto [min, max] = gaze.get_bounds(); min <= max)
				at_timestamp_ns = std::clamp(at_timestamp_ns, min, max);
			auto [timestamp, relation] = gaze.get_at(at_timestamp_ns);
			production_timestamp = timestamp;
			*out_relation = relation;
			if (cnx.get_info().eye_gaze)
				cnx.add_tracking_request(device_id::EYE_GAZE, at_timestamp_ns, production_timestamp);
		}
		return XRT_SUCCESS;
	}

	U_LOG_XDEV_UNSUPPORTED_INPUT(this, u_log_get_global_level(), name);
	return XRT_ERROR_INPUT_UNSUPPORTED;
}

std::optional<xrt_space_relation> wivrn_eye_tracker::get_recent_osc_gaze() const
{
	std::lock_guard lock(mutex);
	if (not osc_gaze or os_monotonic_get_ns() - osc_gaze->first > osc_gaze_freshness_ns)
		return {};
	return osc_gaze->second;
}

std::optional<std::array<XrVector2f, 2>> wivrn_eye_tracker::get_osc_foveation_angles() const
{
	auto relation = get_recent_osc_gaze();
	if (not relation)
		return {};
	const auto angle = foveation_angles(relation->pose.orientation);
	return std::array{angle, angle};
}

void wivrn_eye_tracker::log_current_osc_gaze() const
{
	auto relation = get_recent_osc_gaze();
	if (not relation)
	{
		U_LOG_W("No fresh OSC eye-gaze sample is available");
		return;
	}

	const auto angle = foveation_angles(relation->pose.orientation);
	constexpr float radians_to_degrees = 180.0f / 3.14159265358979323846f;
	U_LOG_I("OSC eye gaze: yaw=%+.2f deg, pitch=%+.2f deg (head-relative)",
	        angle.x * radians_to_degrees,
	        angle.y * radians_to_degrees);
}

void wivrn_eye_tracker::update_tracking(const from_headset::tracking & tracking, const clock_offset & offset)
{
	gaze.update_tracking(tracking, offset);
}
} // namespace wivrn
