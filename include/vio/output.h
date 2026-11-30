// Output of the pipeline (vio/pipeline.h): the CSV row of vio_replay / vio_live and the MAVLink
// ODOMETRY message for one OutputRecord. The CSV columns are described in src/tools/vio_replay.cpp.
#pragma once

#include "vio/mavlink_odometry.h"
#include "vio/pipeline.h"

#include <ostream>
#include <string>

namespace vio {

std::string vio_csv_header(bool quality, bool fault_column);

// One CSV row including the line end.
void write_vio_csv_row(std::ostream& out, const OutputRecord& r, bool fault_column);

// ODOMETRY for this record (docs/ARDUPILOT_SETUP.md sections 3 and 5, vio/mavlink_odometry.h):
// LOST or no valid position: NaN position and quality -1. gyro_noise_density and rate_window_s give
// the white-noise part of the body-rate covariance.
OdometryMessage make_odometry(const OutputRecord& r, double gyro_noise_density, double rate_window_s,
                              uint8_t reset_counter = 0);

}  // namespace vio
