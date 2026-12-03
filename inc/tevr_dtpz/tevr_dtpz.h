/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <stdint.h>
#include <string>
#include <vector>

namespace tevr::dtp {

/*
 * Read a DTPZ container from a TEVR NVMEM file, validate its header, exact
 * lengths and CRC32, and decompress the calibration payload.
 * Returns 0 on success or a negative errno value. Output is cleared before
 * loading and remains empty on failure. The caller owns the decoded bytes.
 * This function does not select a sensor or access I2C directly.
 */
int loadNvmem(const std::string &path, std::vector<uint8_t> &output);

} /* namespace tevr::dtp */
