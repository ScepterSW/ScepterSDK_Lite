#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

#include "Scepter_api.h"
#include "rgbd_align_api.h"
#include "rk_mpi_decoder.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

using namespace std;

// Ctrl-C stops the capture loop and lets the shutdown path run.
static volatile sig_atomic_t g_stop = 0;

static void onSigInt(int)
{
	g_stop = 1;
}

// Directory holding this executable, so outputs land next to the binary
// regardless of the current working directory.
static string exeDir()
{
	char buf[4096];
	ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
	if (n <= 0)
	{
		return string(".");
	}
	buf[n] = '\0';
	string path(buf);
	size_t slash = path.find_last_of('/');
	return (slash == string::npos) ? string(".") : path.substr(0, slash);
}

static bool saveDepthPng(const string& path, const uint16_t* depth, int w, int h)
{
	const size_t count = (size_t)w * (size_t)h;
	uint16_t minV = 0, maxV = 0;
	bool hasValid = false;
	for (size_t i = 0; i < count; ++i)
	{
		const uint16_t d = depth[i];
		if (d == 0)
		{
			continue;
		}
		if (!hasValid)
		{
			minV = maxV = d;
			hasValid = true;
		}
		else
		{
			if (d < minV) minV = d;
			if (d > maxV) maxV = d;
		}
	}

	vector<uint8_t> gray(count, 0);
	const uint32_t span = (maxV > minV) ? (uint32_t)(maxV - minV) : 0;
	for (size_t i = 0; i < count; ++i)
	{
		const uint16_t d = depth[i];
		if (d == 0 || span == 0)
		{
			continue;
		}
		gray[i] = (uint8_t)(1u + (uint32_t)(d - minV) * 254u / span);
	}

	return stbi_write_png(path.c_str(), w, h, 1, gray.data(), w) != 0;
}

int main()
{
	signal(SIGINT, onSigInt);

	// ---- Fixed configuration: RGB_JPEG color, hard-decoded to RGB888 ----
	const ScPixelFormat requestedColorFormat = SC_PIXEL_FORMAT_RGB_JPEG;
	const ScPixelFormat decodedColorFormat = SC_PIXEL_FORMAT_RGB_888;
	const rk_output_format decoderOutputFormat = rk_output_format::RGB888;

	const string outDir = exeDir();
	const string colorPath = outDir + "/color_decoded.png";
	const string depthPath = outDir + "/depth_decoded.png";
	const string alignedPath = outDir + "/depth_aligned.png";

	rk_mpi_decoder decoder;

	if (!decoder.init())
	{
		cout << "[rk_mpi_decoder] init fail." << endl;
		return 1;
	}
	decoder.setVerbose(false);
	decoder.setOutputFormat(decoderOutputFormat);

	ScStatus status = scInitialize();
	if (status != ScStatus::SC_OK)
	{
		cout << "[scInitialize] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	uint32_t deviceCount = 0;
	status = scGetDeviceCount(&deviceCount, 3000);
	if (status != ScStatus::SC_OK || deviceCount == 0)
	{
		cout << "[scGetDeviceCount] fail, ScStatus(" << status << "), count " << deviceCount << "." << endl;
		return 1;
	}

	ScDeviceInfo* pDeviceListInfo = new ScDeviceInfo[deviceCount];
	status = scGetDeviceInfoList(deviceCount, pDeviceListInfo);
	if (status != ScStatus::SC_OK || SC_CONNECTABLE != pDeviceListInfo[0].status)
	{
		cout << "[scGetDeviceInfoList] fail, ScStatus(" << status << ")." << endl;
		delete[] pDeviceListInfo;
		return 1;
	}

	// Keep the serial number: the rgbd_align module keys its context by SN.
	char deviceSN[64] = { 0 };
	strncpy(deviceSN, pDeviceListInfo[0].serialNumber, sizeof(deviceSN) - 1);
	const string serial(pDeviceListInfo[0].serialNumber);
	delete[] pDeviceListInfo;

	ScDeviceHandle deviceHandle = 0;
	status = scOpenDeviceBySN(serial.c_str(), &deviceHandle);
	if (status != ScStatus::SC_OK)
	{
		cout << "[scOpenDeviceBySN] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	status = scSetColorPixelFormat(deviceHandle, requestedColorFormat);
	if (status != ScStatus::SC_OK)
	{
		cout << "[scSetColorPixelFormat] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	// ---- Intrinsic/extrinsic for the alignment module (device must be open) ----
	ScSensorIntrinsicParameters tofIntrinsic = { 0 };
	ScSensorIntrinsicParameters colorIntrinsic = { 0 };
	ScSensorExtrinsicParameters extrinsic = { 0 };
	int32_t tofW = 0, tofH = 0;
	int32_t colorW = 0, colorH = 0;

	if (scGetSensorIntrinsicParameters(deviceHandle, SC_TOF_SENSOR, &tofIntrinsic) != ScStatus::SC_OK ||
		scGetSensorIntrinsicParameters(deviceHandle, SC_COLOR_SENSOR, &colorIntrinsic) != ScStatus::SC_OK ||
		scGetSensorExtrinsicParameters(deviceHandle, &extrinsic) != ScStatus::SC_OK ||
		scGetToFResolution(deviceHandle, &tofW, &tofH) != ScStatus::SC_OK ||
		scGetColorResolution(deviceHandle, &colorW, &colorH) != ScStatus::SC_OK ||
		tofW <= 0 || tofH <= 0 || colorW <= 0 || colorH <= 0)
	{
		cout << "calibration query fail, alignment cannot be initialized." << endl;
		return 1;
	}

	ScResolution tofRes = { (uint16_t)tofW, (uint16_t)tofH };
	ScResolution colorRes = { (uint16_t)colorW, (uint16_t)colorH };

	if (sc_rgbd_align_init(deviceSN) != ScStatus::SC_OK ||
		sc_rgbd_align_set_extrinsic(deviceSN, &extrinsic) != ScStatus::SC_OK ||
		sc_rgbd_align_set_intrinsic(deviceSN, SC_TOF_SENSOR, &tofIntrinsic, tofRes) != ScStatus::SC_OK ||
		sc_rgbd_align_set_intrinsic(deviceSN, SC_COLOR_SENSOR, &colorIntrinsic, colorRes) != ScStatus::SC_OK)
	{
		cout << "rgbd align init fail." << endl;
		return 1;
	}

	status = scStartStream(deviceHandle);
	if (status != ScStatus::SC_OK)
	{
		cout << "[scStartStream] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	this_thread::sleep_for(chrono::milliseconds(1000));

	// ---- Host buffers, owned here ----
	const size_t colorBytes = (size_t)colorW * colorH * 3;          // decoded RGB888
	const size_t depthInColorBytes = (size_t)colorW * colorH * 2;   // aligned depth, u16 mm
	uint8_t* colorRgbBuf = (uint8_t*)malloc(colorBytes);
	uint8_t* depthInColorBuf = (uint8_t*)malloc(depthInColorBytes);
	if (colorRgbBuf == NULL || depthInColorBuf == NULL)
	{
		cout << "output buffer allocation failed." << endl;
		return 1;
	}

	ScFrame colorFrame = { 0 };
	ScFrame depthFrame = { 0 };
	ScFrameReady frameReady = { 0 };

	// Decoded color exposed to the align library as a raw BGR888 frame.
	ScFrame colorRgbFrame = { 0 };
	colorRgbFrame.frameType = SC_COLOR_FRAME;
	colorRgbFrame.pixelFormat = decodedColorFormat;
	colorRgbFrame.pFrameData = colorRgbBuf;
	colorRgbFrame.dataLen = (uint32_t)colorBytes;
	colorRgbFrame.width = (uint16_t)colorW;
	colorRgbFrame.height = (uint16_t)colorH;

	// Aligned depth output: color resolution, DEPTH_MM16.
	ScFrame depthInColorFrame = { 0 };
	depthInColorFrame.frameType = SC_TRANSFORM_DEPTH_IMG_TO_COLOR_SENSOR_FRAME;
	depthInColorFrame.pixelFormat = SC_PIXEL_FORMAT_DEPTH_MM16;
	depthInColorFrame.pFrameData = depthInColorBuf;
	depthInColorFrame.dataLen = (uint32_t)depthInColorBytes;
	depthInColorFrame.width = (uint16_t)colorW;
	depthInColorFrame.height = (uint16_t)colorH;

	while (!g_stop)
	{
		status = scGetFrameReady(deviceHandle, 1200, &frameReady);
		if (status != ScStatus::SC_OK)
		{
			if (status != SC_GET_FRAME_READY_TIME_OUT)
			{
				cout << "[scGetFrameReady] fail, ScStatus(" << status << ")." << endl;
			}
			continue;
		}

		bool haveColor = false;
		bool haveDepth = false;

		// ---- Color: RGB_JPEG -> MPP hard decode -> RGB888 ----
		if (1 == frameReady.color)
		{
			status = scGetFrame(deviceHandle, SC_COLOR_FRAME, &colorFrame);
			if (status != ScStatus::SC_OK || colorFrame.pFrameData == NULL || colorFrame.dataLen == 0)
			{
				cout << "[scGetFrame] color fail, ScStatus(" << status << ")." << endl;
			}
			else if (colorFrame.pixelFormat != requestedColorFormat)
			{
				cout << "[scGetFrame] color format mismatch, got " << colorFrame.pixelFormat << "." << endl;
			}
			else
			{
				uint16_t rgbStride = 0;
				uint8_t* rgb = decoder.decode(colorFrame.pFrameData, colorFrame.dataLen,
					(uint16_t)colorFrame.width, (uint16_t)colorFrame.height, &rgbStride, false, colorRgbBuf);
				if (rgb != NULL && rgbStride > 0)
				{
					colorRgbFrame.frameIndex = colorFrame.frameIndex;
					haveColor = true;
				}
			}
		}

		// ---- Depth: 16-bit mm, stays in the SDK buffer ----
		if (1 == frameReady.depth)
		{
			status = scGetFrame(deviceHandle, SC_DEPTH_FRAME, &depthFrame);
			if (status != ScStatus::SC_OK || depthFrame.pFrameData == NULL || depthFrame.dataLen == 0)
			{
				cout << "[scGetFrame] depth fail, ScStatus(" << status << ")." << endl;
			}
			else
			{
				haveDepth = true;
			}
		}

		if (!haveColor || !haveDepth)
		{
			continue;
		}

		// ---- Decoded color -> PNG ----
		if (stbi_write_png(colorPath.c_str(), colorRgbFrame.width, colorRgbFrame.height,
			3, colorRgbBuf, colorRgbFrame.width * 3))
		{
			cout << "saved " << colorPath << endl;
		}
		else
		{
			cout << "stbi_write_png " << colorPath << " fail." << endl;
		}

		// ---- Raw depth -> PNG ----
		if (saveDepthPng(depthPath, (const uint16_t*)depthFrame.pFrameData,
			depthFrame.width, depthFrame.height))
		{
			cout << "saved " << depthPath << endl;
		}
		else
		{
			cout << "stbi_write_png " << depthPath << " fail." << endl;
		}

		// ---- Depth aligned into color space -> PNG ----
		ScStatus s = sc_rgbd_align_transform_depth_img_to_color_img(deviceSN, &colorRgbFrame,
			&depthFrame, &depthInColorFrame);
		if (s == ScStatus::SC_OK)
		{
			if (saveDepthPng(alignedPath, (const uint16_t*)depthInColorBuf, colorW, colorH))
			{
				cout << "saved " << alignedPath << endl;
			}
			else
			{
				cout << "stbi_write_png " << alignedPath << " fail." << endl;
			}
		}
		else
		{
			cout << "[sc_rgbd_align_transform_depth_img_to_color_img] fail, ScStatus(" << s << ")." << endl;
		}

		break;   // one frame is enough
	}

	free(colorRgbBuf);
	free(depthInColorBuf);

	scStopStream(deviceHandle);
	scCloseDevice(&deviceHandle);
	decoder.deinit();
	sc_rgbd_align_shut_down(deviceSN);
	scShutdown();

	return 0;
}
