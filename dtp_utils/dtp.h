/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Copyright (C) 2024-2026 NXP
 *
 * Calibration Binary Data Wrapper
 *
 * Copyright (C) 2021, Google Inc.
 *
 * This is derived work of the BinaryData class implementation from
 * libcamera IPU3 project hosted on:
 * https://git.libcamera.org/libcamera/ipu3-ipa.git/
 */

#include <stdint.h>
#include <string>
#include <vector>

#ifndef __IPA_NEO_DTP__
#define __IPA_NEO_DTP__

namespace libcamera::ipa::nxpneo {

class DTP
{
public:
	enum class Format {
		Raw,
		Compressed,
	};

	DTP();

	DTP(const DTP &) = delete;
	DTP &operator=(const DTP &) = delete;
	DTP(DTP &&) = delete;
	DTP &operator=(DTP &&) = delete;

	int load(const std::string &filename, Format format = Format::Raw);
	void *data() { return dataBuff_.empty() ? nullptr : dataBuff_.data(); }
	std::size_t size() { return dataBuff_.size(); }

private:
	std::vector<uint8_t> dataBuff_;
};

} /* namespace libcamera::ipa::nxpneo */

#endif
