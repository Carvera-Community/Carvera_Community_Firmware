#ifndef ATCHANDLERPUBLICACCESS_H
#define ATCHANDLERPUBLICACCESS_H

#include "checksumm.h"
#include <string>

#define atc_handler_checksum   		CHECKSUM("atc_handler")
#define get_tool_status_checksum    CHECKSUM("get_tool_status")
#define set_target_collet_size_checksum CHECKSUM("set_target_collet_size")
#define get_machine_offsets_checksum CHECKSUM("get_machine_offsets")
#define get_atc_pin_status_checksum	CHECKSUM("get_atc_pin_status")
#define set_job_complete_checksum	CHECKSUM("set_job_complete")

#define set_serial_rx_irq_checksum	CHECKSUM("set_serial_rx_irq")

#define set_wp_laser_checksum	CHECKSUM("set_wp_laser")
#define get_wp_voltage_checksum	CHECKSUM("get_wp_voltage")
#if !defined(NO_WIRELESS_PROBE)
#define get_wp_voltage_status_checksum CHECKSUM("get_wp_voltage_status")
#endif
#define show_wp_state_checksum  CHECKSUM("show_wp_state")
#define get_atc_clamped_status_checksum CHECKSUM("atc_clamp_status")

#if !defined(NO_WIRELESS_PROBE)
struct wp_voltage_status {
	float voltage;
	float min_probe_move_voltage;
	uint32_t age_sec;
	uint32_t max_voltage_age_sec;
	bool has_reading;
};
#endif

struct tool_status {
	int active_tool;
	int target_tool;
	float cur_tool_mz;
	float ref_tool_mz;
	float tool_offset;
    float target_collet_size;
};

struct machine_offsets {
	float anchor1_x;
    float anchor1_y;
    float anchor2_offset_x;
    float anchor2_offset_y;
    float anchor_width;

    float rotation_offset_x;
    float rotation_offset_y;
    float rotation_offset_z;
    float rotation_width;

	float clearance_z;
};

#endif
