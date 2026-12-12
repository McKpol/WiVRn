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

#pragma once

#include "xrt/xrt_defines.h"

#include <cstdint>
#include <functional>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>

namespace wivrn
{
class osc_eye_gaze
{
	int socket_fd = -1;
	std::jthread worker;

	void run(std::stop_token stop, std::function<void(const xrt_space_relation &)> update, std::string_view path);

public:
	osc_eye_gaze(uint16_t port, std::string address, std::string path, std::function<void(const xrt_space_relation &)> update);
	osc_eye_gaze(const osc_eye_gaze &) = delete;
	osc_eye_gaze & operator=(const osc_eye_gaze &) = delete;
	~osc_eye_gaze();
};
} // namespace wivrn
