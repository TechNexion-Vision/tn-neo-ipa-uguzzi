/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * camera_helper_tevr.c
 * Helper class that performs sensor-specific parameter computations
 * for tevr module
 */

 #include <algorithm>
 #include <cmath>

 //#include <linux/tevr.h>
 #include <linux/v4l2-controls.h>

 #include <libcamera/base/log.h>

 #include "camera_helper.h"
//  #include "md_parser_ox.h"

//  #define Q8_1 (0x100U)
//  #define Q10_1 (0x400U)
//  #define Q16_1 (0x10000U)
//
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

	/* Query the driver-reported max gain code once; subsequent calls are no-ops. */
	void queryMaxGainCode(const ControlInfoMap *ctrls) const;

	mutable bool gainRangeQueried_ = false;

	/*
	 * AR0830 GLOBAL_GAIN_CODE step. Not derivable from any V4L2/CCS control
	 * exposed by the tevr driver (no gain-model coefficient control is
	 * implemented), so this is fixed from AND90140-D Table 3.
	 */
	static constexpr double kGainStepDb = 0.375;

	/* Default/fallback max gain code, used if V4L2_CID_ANALOGUE_GAIN range can't be queried. */
	static constexpr uint32_t kMaxGainCode = 127;  /* AR0830 gain table defined range: 0..127 */

	/* Actual max gain code in use, updated from the sensor's control info when available. */
	mutable uint32_t maxGainCode_ = kMaxGainCode;
 };

 CameraHelperTEVR::CameraHelperTEVR()
 {
	 /* Adapt the default delayedControls for the tevr custom controls */
	//  attributes_.delayedControlParams = {
	// 	 { V4L2_CID_ANALOGUE_GAIN, { 3, false } },
	// 	 { V4L2_CID_DIGITAL_GAIN, { 3, false } },
	// 	 { V4L2_CID_EXPOSURE, { 3, false } },
	// 	 { V4L2_CID_OX03C10_ANALOGUE_GAIN, { 3, false } },
	// 	 { V4L2_CID_OX03C10_DIGITAL_GAIN, { 3, false } },
	// 	 { V4L2_CID_OX03C10_EXPOSURE, { 3, false } },
	// 	 { V4L2_CID_OX03C10_WB_GAIN, { 2, false } },
	//  };
	// attributes_.rgbIr = false;

	 /*
	  * Setup embedded data params
	  * \todo setup actual min/max values
	  */


	//  parser_ = std::make_unique<MdParserOmniOx>(registerList);

	 /* Note: gainType / gainConstants_ are unused */
 }

 uint32_t CameraHelperTEVR::gainCode(double realGain) const
 {
	 /* AR0830 GLOBAL_GAIN_CODE: 0.375 dB/code (AND90140-D Table 3) */
	 realGain = std::clamp(realGain, gain(0), gain(maxGainCode_));
	 uint32_t code = static_cast<uint32_t>(std::lround(20.0 * std::log10(realGain) / kGainStepDb));
	 return std::min(code, maxGainCode_);
 }

 double CameraHelperTEVR::gain(uint32_t gainCode) const
 {
	 /* AR0830 GLOBAL_GAIN_CODE: 0.375 dB/code (AND90140-D Table 3) */
	 gainCode = std::min(gainCode, maxGainCode_);
	 return std::pow(10.0, gainCode * kGainStepDb / 20.0);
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

 void CameraHelperTEVR::queryMaxGainCode(const ControlInfoMap *ctrls) const
 {
	if (gainRangeQueried_)
		return;
	gainRangeQueried_ = true;

	/*
	 * Prefer the max gain code reported by the driver over the compile-time
	 * default, following the same pattern as CameraHelper's base
	 * implementation (see camera_helper.cpp).
	 */
	const auto it = ctrls->find(V4L2_CID_ANALOGUE_GAIN);
	if (it != ctrls->end()) {
		maxGainCode_ = it->second.max().get<int32_t>();
		LOG(NxpCameraHelper, Info)
			<< "V4L2_CID_ANALOGUE_GAIN queried from sensor, max gain code: "
			<< maxGainCode_;
	} else {
		LOG(NxpCameraHelper, Error)
			<< "V4L2_CID_ANALOGUE_GAIN not supported, using default max gain code "
			<< kMaxGainCode;
	}
 }

 void CameraHelperTEVR::setControlInfoMap(const ControlInfoMap *ctrls)
 {
	 queryMaxGainCode(ctrls);
 }

 void CameraHelperTEVR::controlInfoMapGetAnalogGainRange(
	 const ControlInfoMap *ctrls, std::vector<double> *minGain,
	 std::vector<double> *maxGain, std::vector<double> *defGain) const
 {
	queryMaxGainCode(ctrls);

	//  /* Fixup HCG gain with conversion ratio */
	//  const uint32_t sensorConversionRatioQ16 = calcConvRatio(kConvGainQ16);
	//  double convGain = static_cast<double>(sensorConversionRatioQ16) / Q16_1;

	//  /* \todo Append short and very short analog gain values */
	 minGain->clear();
	 minGain->push_back(gain(0));
	//  minGain->push_back(kMinAnalogGain * convGain);

	 maxGain->clear();
	 maxGain->push_back(gain(maxGainCode_));
	//  maxGain->push_back(kMaxAnalogGain * convGain);

	 defGain->clear();
	 defGain->push_back(gain(0));
	//  defGain->push_back(kDefAnalogGain * convGain);
 }


 REGISTER_CAMERA_HELPER("tevr", CameraHelperTEVR)

 } /* namespace nxp */

 } /* namespace libcamera */
