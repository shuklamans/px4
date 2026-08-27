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
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file rato_cmd.cpp
 * Command-line tool to issue operator authorization/safety commands to the RATO
 * (rocket-assisted takeoff) launch state machine running in fw_pos_control.
 */

#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>

#include <string.h>

#include <drivers/drv_hrt.h>

#include <uORB/Publication.hpp>
#include <uORB/topics/rato_launch_command.h>

static void usage();

extern "C" {
	__EXPORT int rato_cmd_main(int argc, char *argv[]);
}

int
rato_cmd_main(int argc, char *argv[])
{
	if (argc < 2) {
		usage();
		return 1;
	}

	rato_launch_command_s cmd{};

	if (!strcmp(argv[1], "go")) {
		cmd.command = rato_launch_command_s::CMD_GO;

	} else if (!strcmp(argv[1], "safe")) {
		cmd.command = rato_launch_command_s::CMD_SAFE;

	} else if (!strcmp(argv[1], "abort")) {
		cmd.command = rato_launch_command_s::CMD_ABORT;

	} else {
		usage();
		return 1;
	}

	cmd.timestamp = hrt_absolute_time();

	uORB::Publication<rato_launch_command_s> pub{ORB_ID(rato_launch_command)};
	pub.publish(cmd);

	PX4_INFO("rato_cmd: sent '%s'", argv[1]);

	return 0;
}

static void
usage()
{
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Command-line tool to issue operator authorization/safety commands to the RATO
(rocket-assisted takeoff) launch state machine running in fw_pos_control.

`go` authorizes the state machine to proceed out of PRE_LAUNCH_CHECK toward RATO ignition;
without it the sequence times out (FW_LAUN_AUTH_T) and aborts. `safe` commands the state
machine back to the safe/idle state. `abort` commands an immediate launch abort.

### Examples
$ rato_cmd go
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rato_cmd", "command");
	PRINT_MODULE_USAGE_COMMAND_DESCR("go", "Authorize the RATO launch sequence to proceed");
	PRINT_MODULE_USAGE_COMMAND_DESCR("safe", "Command the RATO state machine to the safe state");
	PRINT_MODULE_USAGE_COMMAND_DESCR("abort", "Command an immediate RATO launch abort");
}
