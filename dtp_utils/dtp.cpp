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

#include <dtp.h>

#include <tevr_dtpz/tevr_dtpz.h>

#include <cerrno>
#include <new>
#include <utility>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>
#include <libcamera/logging.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(NxpNeoUguzziDTP)

namespace ipa::nxpneo {

DTP::DTP()
	: dataBuff_{}
{
}

/* Clear old data first; publish only after the complete load succeeds. */
int DTP::load(const std::string &filename, Format format)
{
	dataBuff_.clear();
	if (format == Format::Compressed) {
		int ret = tevr::dtp::loadNvmem(filename, dataBuff_);
		if (ret) {
			LOG(NxpNeoUguzziDTP, Error)
				<< "Failed to load TEVR DTPZ " << filename
				<< " (error " << ret << ")";
			return ret;
		}
		LOG(NxpNeoUguzziDTP, Info)
			<< "DTPZ CRC and decompression OK: " << filename
			<< " (" << dataBuff_.size() << " decoded bytes)";
		return 0;
	}

	File dtpBinary(filename);

	if (!dtpBinary.exists()) {
		LOG(NxpNeoUguzziDTP, Error) << "Failed to find DTP file " << filename;
		return -ENOENT;
	}

	if (!dtpBinary.open(File::OpenModeFlag::ReadOnly)) {
		LOG(NxpNeoUguzziDTP, Error) << "Failed to open DTP file" << filename;
		return -EINVAL;
	}

	ssize_t fileSize = dtpBinary.size();
	if (fileSize < 0) {
		LOG(NxpNeoUguzziDTP, Error) << "Failed to determine the size of DTP file " << filename;
		return -ENODATA;
	}

	std::vector<uint8_t> dataBuffTemp;
	try {
		dataBuffTemp.resize(fileSize);
	} catch (const std::bad_alloc &) {
		return -ENOMEM;
	}

	if (dtpBinary.read(dataBuffTemp) != fileSize) {
		LOG(NxpNeoUguzziDTP, Error) << "Failed to read DTP file " << filename;
		return -EIO;
	}

	dataBuff_ = std::move(dataBuffTemp);

	LOG(NxpNeoUguzziDTP, Debug) << "DTP file successfully loaded " << filename;

	return 0;
}

} /* namespace ipa::nxpneo */

} /* namespace libcamera */
