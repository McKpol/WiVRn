/*
 * WiVRn VR streaming
 * Copyright (C) 2026  WiVRn contributors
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

#include "osc_eye_gaze.h"

#include "util/u_logging.h"
#include <arpa/inet.h>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <format>
#include <netinet/in.h>
#include <numbers>
#include <optional>
#include <poll.h>
#include <span>
#include <stdexcept>
#include <string_view>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>
#include <vector>

namespace
{
struct vec3
{
	float x, y, z;
};

std::optional<std::string_view> read_string(std::span<const uint8_t> data, size_t & offset)
{
	if (offset >= data.size())
		return {};

	size_t end = offset;
	while (end < data.size() && data[end] != 0)
		++end;
	if (end == data.size())
		return {};

	std::string_view result(reinterpret_cast<const char *>(data.data() + offset), end - offset);
	offset = (end + 4) & ~size_t(3);
	if (offset > data.size())
		return {};
	return result;
}

uint32_t read_u32(const uint8_t * data)
{
	return (uint32_t(data[0]) << 24) |
	       (uint32_t(data[1]) << 16) |
	       (uint32_t(data[2]) << 8) |
	       uint32_t(data[3]);
}

bool valid(const vec3 & v)
{
	return std::isfinite(v.x) and std::isfinite(v.y) and std::isfinite(v.z);
}

std::optional<vec3> normalized(vec3 v)
{
	if (not valid(v))
		return {};

	const float length = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
	if (not std::isfinite(length) or length < 1e-6f)
		return {};
	return vec3{v.x / length, v.y / length, v.z / length};
}

std::optional<vec3> vector_from_osc(std::span<const float> args, size_t offset)
{
	if (args.size() < offset + 3)
		return {};

	// VRChat uses Unity coordinates (+Z forward); OpenXR gaze points along -Z.
	return normalized({args[offset], args[offset + 1], -args[offset + 2]});
}

std::optional<vec3> direction_from_pitch_yaw(float pitch_degrees, float yaw_degrees)
{
	if (not std::isfinite(pitch_degrees) or not std::isfinite(yaw_degrees) or
	    std::abs(pitch_degrees) > 90.f or std::abs(yaw_degrees) > 180.f)
		return {};

	constexpr float degrees_to_radians = std::numbers::pi_v<float> / 180.f;
	const float pitch = pitch_degrees * degrees_to_radians;
	const float yaw = yaw_degrees * degrees_to_radians;
	return normalized({
	        std::sin(yaw) * std::cos(pitch),
	        -std::sin(pitch),
	        -std::cos(yaw) * std::cos(pitch),
	});
}

std::optional<vec3> average_directions(const vec3 & a, const vec3 & b)
{
	return normalized({a.x + b.x, a.y + b.y, a.z + b.z});
}

std::optional<xrt_space_relation> to_relation(const vec3 & direction)
{
	auto dir = normalized(direction);
	if (not dir)
		return {};

	// Find the shortest rotation from OpenXR forward (-Z) to the gaze ray.
	const float dot = -dir->z;
	float qw = 1.f + dot;
	float qx = dir->y;
	float qy = -dir->x;
	float qz = 0.f;
	if (qw < 1e-6f)
	{
		qw = 0.f;
		qx = 0.f;
		qy = 1.f;
	}
	else
	{
		const float norm = std::sqrt(qw * qw + qx * qx + qy * qy);
		qw /= norm;
		qx /= norm;
		qy /= norm;
	}

	return xrt_space_relation{
	        .relation_flags = static_cast<xrt_space_relation_flags>(
	                XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
	                XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
	                XRT_SPACE_RELATION_POSITION_VALID_BIT |
	                XRT_SPACE_RELATION_POSITION_TRACKED_BIT),
	        .pose = {
	                .orientation = {qx, qy, qz, qw},
	                .position = {0, 0, 0},
	        },
	};
}

std::optional<xrt_space_relation> decode_eye_message(std::span<const uint8_t> packet, std::string_view path)
{
	size_t offset = 0;
	auto address = read_string(packet, offset);
	auto types = read_string(packet, offset);
	if (not address or not types or (not path.empty() and *address != path) or types->empty() or types->front() != ',')
		return {};

	std::vector<float> args;
	args.reserve(types->size() - 1);
	for (size_t i = 1; i < types->size(); ++i)
	{
		if ((*types)[i] != 'f' or offset + 4 > packet.size())
			return {};
		args.push_back(std::bit_cast<float>(read_u32(packet.data() + offset)));
		offset += 4;
	}
	if (offset != packet.size())
		return {};

	std::optional<vec3> direction;
	if (*address == "/tracking/eye/CenterPitchYaw" and args.size() == 2)
		direction = direction_from_pitch_yaw(args[0], args[1]);
	else if (*address == "/tracking/eye/CenterPitchYawDist" and args.size() == 3 and std::isfinite(args[2]))
		direction = direction_from_pitch_yaw(args[0], args[1]);
	else if ((*address == "/tracking/eye/CenterVec" or *address == "/tracking/eye/CenterVecFull") and args.size() == 3)
		direction = vector_from_osc(args, 0);
	else if (*address == "/tracking/eye/LeftRightPitchYaw" and args.size() == 4)
	{
		auto left = direction_from_pitch_yaw(args[0], args[1]);
		auto right = direction_from_pitch_yaw(args[2], args[3]);
		if (left and right)
			direction = average_directions(*left, *right);
	}
	else if (*address == "/tracking/eye/LeftRightVec" and args.size() == 6)
	{
		auto left = vector_from_osc(args, 0);
		auto right = vector_from_osc(args, 3);
		if (left and right)
			direction = average_directions(*left, *right);
	}

	if (direction)
		return to_relation(*direction);
	return {};
}

void decode_packet(
        std::span<const uint8_t> packet,
        std::string_view path,
        const std::function<void(const xrt_space_relation &)> & update,
        unsigned int depth = 0)
{
	if (packet.size() >= 16 and std::memcmp(packet.data(), "#bundle\0", 8) == 0)
	{
		if (depth >= 4)
			return;

		size_t offset = 16;
		while (offset + 4 <= packet.size())
		{
			const uint32_t size = read_u32(packet.data() + offset);
			offset += 4;
			if (size == 0 or size > packet.size() - offset)
				return;
			decode_packet(packet.subspan(offset, size), path, update, depth + 1);
			offset += size;
		}
		return;
	}

	if (auto gaze = decode_eye_message(packet, path))
		update(*gaze);
}
} // namespace

namespace wivrn
{
osc_eye_gaze::osc_eye_gaze(uint16_t port, std::string bind_ip, std::string path, std::function<void(const xrt_space_relation &)> update)
{
	socket_fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	if (socket_fd < 0)
		throw std::system_error(errno, std::generic_category(), "Failed to create OSC eye-gaze socket");

	sockaddr_in socket_address{};
	socket_address.sin_family = AF_INET;
	socket_address.sin_port = htons(port);
	if (::inet_pton(AF_INET, bind_ip.c_str(), &socket_address.sin_addr) != 1)
	{
		::close(socket_fd);
		socket_fd = -1;
		throw std::invalid_argument("OSC eye-gaze address must be an IPv4 address");
	}
	if (::bind(socket_fd, reinterpret_cast<sockaddr *>(&socket_address), sizeof(socket_address)) < 0)
	{
		const auto error = std::system_error(errno, std::generic_category(), std::format("Failed to bind OSC eye-gaze port {}", port));
		::close(socket_fd);
		socket_fd = -1;
		throw error;
	}

	const std::string path_description = path.empty() ? " (auto address)" : std::format(" ({})", path);
	U_LOG_I("Listening for OSC eye gaze on %s:%u/UDP%s", bind_ip.c_str(), static_cast<unsigned>(port), path_description.c_str());
	worker = std::jthread([this, update = std::move(update), path = std::move(path)](std::stop_token stop) {
		run(stop, update, path);
	});
}

osc_eye_gaze::~osc_eye_gaze()
{
	worker.request_stop();
	if (worker.joinable())
		worker.join();
	if (socket_fd >= 0)
		::close(socket_fd);
}

void osc_eye_gaze::run(std::stop_token stop, std::function<void(const xrt_space_relation &)> update, std::string_view path)
{
	std::array<uint8_t, 4096> buffer{};
	while (not stop.stop_requested())
	{
		pollfd fd{.fd = socket_fd, .events = POLLIN};
		const int result = ::poll(&fd, 1, 100);
		if (result < 0)
		{
			if (errno == EINTR)
				continue;
			U_LOG_E("OSC eye-gaze socket poll failed: %s", std::system_error(errno, std::generic_category()).what());
			return;
		}
		if (fd.revents & (POLLERR | POLLHUP | POLLNVAL))
		{
			U_LOG_E("OSC eye-gaze socket reported an error");
			return;
		}
		if (result == 0 or not(fd.revents & POLLIN))
			continue;

		const ssize_t size = ::recvfrom(socket_fd, buffer.data(), buffer.size(), MSG_TRUNC, nullptr, nullptr);
		if (size < 0)
		{
			if (errno == EINTR)
				continue;
			U_LOG_E("OSC eye-gaze socket receive failed: %s", std::system_error(errno, std::generic_category()).what());
			return;
		}
		if (size > static_cast<ssize_t>(buffer.size()))
			continue;

		decode_packet(std::span(buffer.data(), static_cast<size_t>(size)), path, update);
	}
}
} // namespace wivrn
