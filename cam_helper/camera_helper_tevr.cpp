/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright 2026 TechNexion Inc.
 *
 * Helper class that performs sensor-specific parameter computations
 * for technexion tevr module
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include "camera_helper.h"
#include "tevr_gain_tables.h"

#define V4L2_CID_USER_TEVR_BASE				(V4L2_CID_USER_BASE + 0x2000)
#define V4L2_CID_TEVR_SENSOR_ID				(V4L2_CID_USER_TEVR_BASE + 2)

#define SENSOR_CHIP_ID_ONSEMI_AR0235		0x1850U
#define SENSOR_CHIP_ID_ONSEMI_AR0246		0x1F56U
#define SENSOR_CHIP_ID_ONSEMI_AR0544		0x0453U
#define SENSOR_CHIP_ID_ONSEMI_AR0830		0x0553U
#define SENSOR_CHIP_ID_ONSEMI_AR1223		0x2F56U

using namespace std::literals::chrono_literals;

namespace libcamera {

LOG_DECLARE_CATEGORY(NxpCameraHelper)

namespace nxp {

class CameraHelperTEVR : public CameraHelper
{
public:
	CameraHelperTEVR();

	uint32_t gainCode(double realGain) const override;
	double gain(uint32_t gainCode) const override;

	void controlListSetAGC(
				ControlList *ctrls,
				Span<const Duration> exposures, Span<const double> gains) override;

	int sensorControlsToMetaData(
		const ControlList *sensorCtrls, ControlList *mdCtrls) const override;

	virtual void controlInfoMapGetExposureRange(
		const ControlInfoMap *ctrls, std::vector<Duration> *minExposure,
		std::vector<Duration> *maxExposure, std::vector<Duration> *defExposure) const;

	virtual void controlInfoMapGetAnalogGainRange(
		const ControlInfoMap *ctrls, std::vector<double> *minGain,
		std::vector<double> *maxGain, std::vector<double> *defGain) const;

	void setControlInfoMap(const ControlInfoMap *ctrls) override;

private:
	//  std::unique_ptr<MdParser> parser_;

	void queryGainCodeRange(const ControlInfoMap *ctrls) const;

	const uint16_t *gainMilliDb_ = nullptr;
	size_t gainCount_ = 0;
	mutable bool gainRangeQueried_ = false;

	mutable bool gainRangeValid_ = false;
	mutable uint32_t minGainCode_ = 0;
	mutable uint32_t maxGainCode_ = 0;
};

CameraHelperTEVR::CameraHelperTEVR() = default;

uint32_t CameraHelperTEVR::gainCode(double realGain) const
{
	if (!gainRangeValid_)
		return 0;

	if (!std::isfinite(realGain) || realGain <= 0.0)
		return minGainCode_;
	realGain = std::clamp(realGain, gain(minGainCode_), gain(maxGainCode_));
	double target = 20000.0 * std::log10(realGain);
	const uint16_t *first = gainMilliDb_ + minGainCode_;
	const uint16_t *last = gainMilliDb_ + maxGainCode_ + 1;
	auto upper = std::lower_bound(first, last, target);
	if (upper == last)
		return maxGainCode_;
	uint32_t code = upper - gainMilliDb_;
	if (upper != first && target - *(upper - 1) <= *upper - target)
		--code;
	return code;
}

double CameraHelperTEVR::gain(uint32_t code) const
{
	if (!gainRangeValid_)
		return std::numeric_limits<double>::quiet_NaN();

	code = std::clamp(code, minGainCode_, maxGainCode_);
	return std::pow(10.0, gainMilliDb_[code] / 20000.0);
}

void CameraHelperTEVR::controlListSetAGC(
	ControlList *ctrls,
	Span<const Duration> exposures, Span<const double> gains)
{
	if (exposures.empty() || gains.empty())
		return;

	const Duration exposure = exposures[0];
	const double gain = gains[0];
	LOG(NxpCameraHelper, Debug)
		<< "set Gain value: " << gain << ", gainCode: " << gainCode(gain);
	ctrls->set(V4L2_CID_ANALOGUE_GAIN, static_cast<int32_t>(gainCode(gain)));

	/* TEVR MCU exposes the host exposure control in microseconds. */
	int32_t exposureUs =
		static_cast<int32_t>(exposure / 1.0us);

	LOG(NxpCameraHelper, Debug)
		<< "set Exposure value: " << exposure << ", microseconds: " << exposureUs;
	ctrls->set(V4L2_CID_EXPOSURE, exposureUs);
}

int CameraHelperTEVR::sensorControlsToMetaData(const ControlList *sensorCtrls,
							ControlList *mdCtrls) const
{
	int ret = 0;

	/* Analog gain, consider single capture */
	const ControlValue &aGainCtrl = sensorCtrls->get(V4L2_CID_ANALOGUE_GAIN);
	std::array<float, 1> aGainsArray = { 1.0f };
	if (!aGainCtrl.isNone()) {
		uint32_t aGainCode = aGainCtrl.get<int32_t>();
		aGainsArray[0] = gain(aGainCode);
	} else {
		LOG(NxpCameraHelper, Warning) << "Invalid analogue gain control";
		ret = -1;
	}
	mdCtrls->set(md::AnalogueGain, Span<float>(aGainsArray));

	/* Unitary gain for digital gain */
	std::array<float, 1> dGainsArray = { 1.0f };
	mdCtrls->set(md::DigitalGain, Span<float>(dGainsArray));

	/* Exposure, consider single capture */
	const ControlValue &exposureCtrl = sensorCtrls->get(V4L2_CID_EXPOSURE);
	std::array<float, 1> exposuresArray = { 0.0f };
	if (!exposureCtrl.isNone()) {
		int32_t exposureLines = exposureCtrl.get<int32_t>();
		exposuresArray[0] = static_cast<float>(exposureLines) / 1000000;
	} else {
		LOG(NxpCameraHelper, Warning) << "Invalid exposure control";
		ret = -1;
	}
	mdCtrls->set(md::Exposure, Span<float>(exposuresArray));

	/* Unitary gains for white balance */
	std::array<float, 4> wbGains = { 1.0f, 1.0f, 1.0f, 1.0f };
	mdCtrls->set(md::WhiteBalanceGain, Span<float>(wbGains));

	/* Arbitrary temperature value */
	mdCtrls->set(md::Temperature, 25.0);

	return ret;
}

void CameraHelperTEVR::controlInfoMapGetExposureRange(
	const ControlInfoMap *ctrls, std::vector<Duration> *minExposure,
	std::vector<Duration> *maxExposure, std::vector<Duration> *defExposure) const
{
	int32_t minExposureUs = 0;
	int32_t maxExposureUs = 0;
	int32_t defExposureUs = 0;
	const auto it = ctrls->find(V4L2_CID_EXPOSURE);

	if (it != ctrls->end()) {
		minExposureUs = it->second.min().get<int32_t>();
		maxExposureUs = it->second.max().get<int32_t>();
		defExposureUs = it->second.def().get<int32_t>();
		if (minExposureUs < 0 || maxExposureUs < minExposureUs ||
			defExposureUs < minExposureUs || defExposureUs > maxExposureUs) {
			LOG(NxpCameraHelper, Error)
				<< "Invalid V4L2 exposure range: min=" << minExposureUs
				<< " max=" << maxExposureUs << " default=" << defExposureUs;
			minExposureUs = maxExposureUs = defExposureUs = 0;
		}
	} else {
		LOG(NxpCameraHelper, Error)
			<< "V4L2_CID_EXPOSURE not supported";
	}

	minExposure->clear();
	minExposure->push_back(minExposureUs * 1.0us);

	maxExposure->clear();
	maxExposure->push_back(maxExposureUs * 1.0us);

	defExposure->clear();
	defExposure->push_back(defExposureUs * 1.0us);
}

void CameraHelperTEVR::queryGainCodeRange(const ControlInfoMap *ctrls) const
{
	if (gainRangeQueried_)
		return;

	gainRangeQueried_ = true;
	gainRangeValid_ = false;

	if (!gainMilliDb_ || !gainCount_)
		return;

	const auto it = ctrls->find(V4L2_CID_ANALOGUE_GAIN);
	if (it == ctrls->end()) {
		LOG(NxpCameraHelper, Error) << "TEVR analogue gain control is missing";
		return;
	}
	int32_t min = it->second.min().get<int32_t>();
	int32_t max = it->second.max().get<int32_t>();
	int32_t def = it->second.def().get<int32_t>();
	if (min < 0 || max < min || static_cast<size_t>(max) >= gainCount_ ||
	    def < min || def > max) {
		LOG(NxpCameraHelper, Error)
			<< "TEVR gain codes do not fit selected chip table: "
			<< min << ", " << max << ", " << def;
		return;
	}
	minGainCode_ = min;
	maxGainCode_ = max;
	gainRangeValid_ = true;
}

void CameraHelperTEVR::setControlInfoMap(const ControlInfoMap *ctrls)
{
	/* Do not keep a previous sensor's table after a failed reconfiguration. */
	gainMilliDb_ = nullptr;
	gainCount_ = 0;
	minGainCode_ = maxGainCode_ = 0;
	gainRangeQueried_ = false;
	gainRangeValid_ = false;

	const auto sensor = ctrls->find(V4L2_CID_TEVR_SENSOR_ID);
	if (sensor == ctrls->end() || sensor->second.def().isNone()) {
		LOG(NxpCameraHelper, Error) << "TEVR Sensor ID control is missing";
		return;
	}
	/* The driver exposes a read-only, constant min=max=default identity. */
	int32_t sensorId = sensor->second.def().get<int32_t>();
	if (sensor->second.min().isNone() || sensor->second.max().isNone() ||
	    sensor->second.min().get<int32_t>() != sensorId ||
	    sensor->second.max().get<int32_t>() != sensorId) {
		LOG(NxpCameraHelper, Error) << "Invalid constant TEVR Sensor ID control";
		return;
	}

	switch (sensorId) {
	case SENSOR_CHIP_ID_ONSEMI_AR0830:
		gainMilliDb_ = kAR0830GainMilliDb;
		gainCount_ = sizeof(kAR0830GainMilliDb) / sizeof(kAR0830GainMilliDb[0]);
		break;
	case SENSOR_CHIP_ID_ONSEMI_AR0544:
		gainMilliDb_ = kAR0544GainMilliDb;
		gainCount_ = sizeof(kAR0544GainMilliDb) / sizeof(kAR0544GainMilliDb[0]);
		break;
	default:
		LOG(NxpCameraHelper, Error)
			<< "No TEVR gain table for Sensor ID " << utils::hex(sensorId);
		return;
	}
	LOG(NxpCameraHelper, Info)
		<< "TEVR Sensor ID " << utils::hex(sensorId)
		<< ": gain table entries=" << gainCount_;
	queryGainCodeRange(ctrls);
}

void CameraHelperTEVR::controlInfoMapGetAnalogGainRange(
	const ControlInfoMap *ctrls, std::vector<double> *minGain,
	std::vector<double> *maxGain, std::vector<double> *defGain) const
{
	minGain->clear();
	maxGain->clear();
	defGain->clear();
	queryGainCodeRange(ctrls);
	if (!gainRangeValid_)
		return;
	CameraHelper::controlInfoMapGetAnalogGainRange(ctrls, minGain, maxGain, defGain);
}

REGISTER_CAMERA_HELPER("tevr", CameraHelperTEVR)

} /* namespace nxp */

} /* namespace libcamera */
