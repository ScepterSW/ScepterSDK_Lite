#include "rk_mpi_decoder.h"

#include "rk_mpi.h"
#include "rga.h"
#include "im2d.h"

#include "mpp_buffer.h"
#include "mpp_packet.h"
#include "mpp_frame.h"
#include "mpp_meta.h"
#include "mpp_task.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <chrono>
#include <thread>

namespace
{
	const uint32_t DECODE_TIMEOUT_MS = 3000;
	const uint32_t DECODE_POLL_INTERVAL_MS = 10;

	MPP_RET ensure_buf(MppBufferGroup grp, MppBuffer* buf, uint32_t* cap,
					   uint32_t need, const char* name)
	{
		if (*buf != nullptr && *cap >= need)
		{
			return MPP_OK;
		}
		if (*buf != nullptr)
		{
			mpp_buffer_put(*buf);
			*buf = nullptr;
			*cap = 0;
		}
		MPP_RET ret = mpp_buffer_get(grp, buf, need);
		if (ret == MPP_OK)
		{
			*cap = need;
		}
		printf("[rk_mpi_decoder] mpp_buffer_get %s size=%u ret=%d\n",
			   name, (unsigned)need, (int)ret);
		return ret;
	}
}

struct rk_mpi_decoder::rk_mpi_decoder_impl
{
	MppCtx           ctx;
	MppApi*          mpi;
	MppBufferGroup   group;
	MppBuffer        inBuf;
	MppBuffer        outBuf;
	MppBuffer        rgbBuf;
	uint32_t         inCap;
	uint32_t         outCap;
	uint32_t         rgbCap;
	rk_output_format outFormat;
	bool             verbose;
	bool             initialized;

	rk_mpi_decoder_impl()
		: ctx(nullptr)
		, mpi(nullptr)
		, group(nullptr)
		, inBuf(nullptr)
		, outBuf(nullptr)
		, rgbBuf(nullptr)
		, inCap(0)
		, outCap(0)
		, rgbCap(0)
		, outFormat(rk_output_format::RGB888)
		, verbose(true)
		, initialized(false)
	{
	}
};

rk_mpi_decoder::rk_mpi_decoder()
	: m_pImpl(new rk_mpi_decoder_impl())
{
}

rk_mpi_decoder::~rk_mpi_decoder()
{
	deinit();
	delete m_pImpl;
	m_pImpl = nullptr;
}

bool rk_mpi_decoder::init()
{
	deinit();

	printf("[rk_mpi_decoder] init begin.\n");

	MPP_RET ret = mpp_create(&m_pImpl->ctx, &m_pImpl->mpi);
	printf("[rk_mpi_decoder] mpp_create ret=%d ctx=%p mpi=%p\n",
		   (int)ret, (void*)m_pImpl->ctx, (void*)m_pImpl->mpi);
	if (ret != MPP_OK || m_pImpl->mpi == nullptr)
	{
		printf("[rk_mpi_decoder] init fail: mpp_create.\n");
		return false;
	}

	ret = mpp_init(m_pImpl->ctx, MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG);
	printf("[rk_mpi_decoder] mpp_init(MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG) ret=%d\n", (int)ret);
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] init fail: mpp_init.\n");
		return false;
	}

	ret = mpp_buffer_group_get_internal(&m_pImpl->group, MPP_BUFFER_TYPE_ION);
	printf("[rk_mpi_decoder] mpp_buffer_group_get_internal(ION) ret=%d group=%p\n",
		   (int)ret, (void*)m_pImpl->group);
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] init fail: mpp_buffer_group_get_internal.\n");
		return false;
	}

	MppDecCfg cfg = nullptr;
	mpp_dec_cfg_init(&cfg);
	if (cfg != nullptr)
	{
		mpp_dec_cfg_set_u32(cfg, "base:split_parse", 1);
		ret = m_pImpl->mpi->control(m_pImpl->ctx, MPP_DEC_SET_CFG, cfg);
		printf("[rk_mpi_decoder] MPP_DEC_SET_CFG(base:split_parse=1) ret=%d\n", (int)ret);
		mpp_dec_cfg_deinit(cfg);
		cfg = nullptr;
	}

	MppFrameFormat outFmt = MPP_FMT_YUV420SP;
	ret = m_pImpl->mpi->control(m_pImpl->ctx, MPP_DEC_SET_OUTPUT_FORMAT, &outFmt);
	printf("[rk_mpi_decoder] MPP_DEC_SET_OUTPUT_FORMAT(YUV420SP) ret=%d\n", (int)ret);

	m_pImpl->initialized = true;
	printf("[rk_mpi_decoder] init done.\n");
	return true;
}

void rk_mpi_decoder::deinit()
{
	if (m_pImpl == nullptr)
	{
		return;
	}

	if (m_pImpl->inBuf != nullptr)
	{
		mpp_buffer_put(m_pImpl->inBuf);
		m_pImpl->inBuf = nullptr;
		m_pImpl->inCap = 0;
	}
	if (m_pImpl->outBuf != nullptr)
	{
		mpp_buffer_put(m_pImpl->outBuf);
		m_pImpl->outBuf = nullptr;
		m_pImpl->outCap = 0;
	}
	if (m_pImpl->rgbBuf != nullptr)
	{
		mpp_buffer_put(m_pImpl->rgbBuf);
		m_pImpl->rgbBuf = nullptr;
		m_pImpl->rgbCap = 0;
	}
	if (m_pImpl->group != nullptr)
	{
		mpp_buffer_group_clear(m_pImpl->group);
		mpp_buffer_group_put(m_pImpl->group);
		m_pImpl->group = nullptr;
	}

	if (m_pImpl->ctx != nullptr)
	{
		printf("[rk_mpi_decoder] deinit: mpp_destroy.\n");
		mpp_destroy(m_pImpl->ctx);
		m_pImpl->ctx = nullptr;
		m_pImpl->mpi = nullptr;
	}

	m_pImpl->initialized = false;
}

void rk_mpi_decoder::setVerbose(bool verbose)
{
	if (m_pImpl != nullptr)
	{
		m_pImpl->verbose = verbose;
	}
}

void rk_mpi_decoder::setOutputFormat(rk_output_format format)
{
	if (m_pImpl != nullptr)
	{
		m_pImpl->outFormat = format;
	}
}

uint8_t* rk_mpi_decoder::decode(const uint8_t* jpegData, uint32_t jpegSize,
								uint16_t width, uint16_t height, uint16_t* outStride,
								bool isLast, uint8_t* pFrameData)
{
	if (outStride != nullptr)
	{
		*outStride = 0;
	}

	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] decode entry: jpegSize=%u width=%u height=%u isLast=%d\n",
			   (unsigned)jpegSize, (unsigned)width, (unsigned)height, (int)isLast);
	}

	if (m_pImpl == nullptr || !m_pImpl->initialized)
	{
		printf("[rk_mpi_decoder] decode fail: decoder not initialized.\n");
		return nullptr;
	}
	if (jpegData == nullptr || jpegSize == 0)
	{
		printf("[rk_mpi_decoder] decode fail: null data or zero size.\n");
		return nullptr;
	}
	if (width == 0 || height == 0)
	{
		printf("[rk_mpi_decoder] decode fail: invalid width/height.\n");
		return nullptr;
	}

	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] jpeg head: %02X %02X %02X %02X | %02X %02X %02X %02X\n",
			   jpegData[0], jpegData[1], jpegData[2], jpegData[3],
			   jpegData[4], jpegData[5], jpegData[6], jpegData[7]);
	}
	if (jpegData[0] != 0xFF || jpegData[1] != 0xD8)
	{
		printf("[rk_mpi_decoder] decode fail: missing JPEG SOI marker (0xFF 0xD8).\n");
		return nullptr;
	}

	MppPacket packet = nullptr;
	MppFrame outFrm = nullptr;
	bool packetCreated = false;
	uint8_t* result = nullptr;

	auto tDecode0 = std::chrono::steady_clock::now();
	auto msElapsed = [tDecode0]()
	{
		return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - tDecode0).count();
	};

	auto cleanup = [&]()
	{
		if (outFrm != nullptr)
		{
			mpp_frame_deinit(&outFrm);
		}
		if (packetCreated)
		{
			mpp_packet_deinit(&packet);
		}
	};

	uint32_t inSize = (jpegSize + 15) & ~(uint32_t)15u;
	MPP_RET ret = ensure_buf(m_pImpl->group, &m_pImpl->inBuf, &m_pImpl->inCap, inSize, "in");
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] decode fail: mpp_buffer_get (input).\n");
		cleanup();
		return nullptr;
	}
	memcpy(mpp_buffer_get_ptr(m_pImpl->inBuf), jpegData, jpegSize);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] input memcpy done, +%ums\n", msElapsed());
	}

	ret = mpp_packet_init_with_buffer(&packet, m_pImpl->inBuf);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] mpp_packet_init_with_buffer ret=%d\n", (int)ret);
	}
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] decode fail: mpp_packet_init_with_buffer.\n");
		cleanup();
		return nullptr;
	}
	packetCreated = true;
	mpp_packet_set_length(packet, jpegSize);
	if (isLast)
	{
		ret = mpp_packet_set_eos(packet);
		if (m_pImpl->verbose)
		{
			printf("[rk_mpi_decoder] input packet length=%u set_eos ret=%d.\n",
				   (unsigned)jpegSize, (int)ret);
		}
	}

	// The MJPEG decoder writes NV12 (YCbCr_420_SP, 1.5 bytes/pixel), which is
	// also the format handed to RGA further down. Sizing at 4 bytes/pixel wastes
	// 4.58 MiB of ION memory. 2 bytes/pixel keeps a 33% margin over the nominal
	// 1.5 so that a larger-than-requested verStride from the decoder still fits;
	// this is sized from the requested width/height, while the real stride is
	// only known after decode_get_frame.
	uint32_t horStride = (width + 15) & ~(uint32_t)15u;
	uint32_t verStride = (height + 15) & ~(uint32_t)15u;
	uint32_t outBufSize = horStride * verStride * 2;

	ret = ensure_buf(m_pImpl->group, &m_pImpl->outBuf, &m_pImpl->outCap, outBufSize, "out");
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] decode fail: mpp_buffer_get (output).\n");
		cleanup();
		return nullptr;
	}

	ret = mpp_frame_init(&outFrm);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] mpp_frame_init ret=%d frame=%p\n", (int)ret, (void*)outFrm);
	}
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] decode fail: mpp_frame_init.\n");
		cleanup();
		return nullptr;
	}
	mpp_frame_set_buffer(outFrm, m_pImpl->outBuf);

	MppMeta meta = mpp_packet_get_meta(packet);
	ret = mpp_meta_set_frame(meta, KEY_OUTPUT_FRAME, outFrm);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] mpp_meta_set_frame(KEY_OUTPUT_FRAME) ret=%d +%ums\n", (int)ret, msElapsed());
	}

	ret = m_pImpl->mpi->decode_put_packet(m_pImpl->ctx, packet);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] decode_put_packet ret=%d +%ums\n", (int)ret, msElapsed());
	}
	if (ret != MPP_OK)
	{
		printf("[rk_mpi_decoder] decode fail: decode_put_packet.\n");
		cleanup();
		return nullptr;
	}

	MppFrame frameRet = nullptr;
	uint32_t waitedMs = 0;
	bool gotFrame = false;
	while (waitedMs < DECODE_TIMEOUT_MS)
	{
		ret = m_pImpl->mpi->decode_get_frame(m_pImpl->ctx, &frameRet);
		if (ret == MPP_OK && frameRet != nullptr)
		{
			if (m_pImpl->verbose)
			{
				printf("[rk_mpi_decoder] decode_get_frame ready after %ums (+%ums).\n",
					   waitedMs, msElapsed());
			}
			gotFrame = true;
			break;
		}
		if (ret == MPP_ERR_TIMEOUT)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(DECODE_POLL_INTERVAL_MS));
			waitedMs += DECODE_POLL_INTERVAL_MS;
			continue;
		}
		printf("[rk_mpi_decoder] decode_get_frame ret=%d\n", (int)ret);
		break;
	}
	if (!gotFrame)
	{
		printf("[rk_mpi_decoder] decode fail: decode_get_frame TIMEOUT after %ums.\n",
			   (unsigned)DECODE_TIMEOUT_MS);
		cleanup();
		return nullptr;
	}

	uint32_t outW = mpp_frame_get_width(frameRet);
	uint32_t outH = mpp_frame_get_height(frameRet);
	uint32_t frmHorStride = mpp_frame_get_hor_stride(frameRet);
	uint32_t frmVerStride = mpp_frame_get_ver_stride(frameRet);
	uint32_t fmt = (uint32_t)mpp_frame_get_fmt(frameRet);
	uint32_t eos = mpp_frame_get_eos(frameRet);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] frame WxH=%ux%u stride=%ux%u fmt=%u eos=%u\n",
			   (unsigned)outW, (unsigned)outH, (unsigned)frmHorStride, (unsigned)frmVerStride,
			   fmt, eos);
	}

	if (outW == 0)
	{
		outW = width;
	}
	if (outH == 0)
	{
		outH = height;
	}
	if (frmHorStride < outW)
	{
		frmHorStride = outW;
	}
	if (frmVerStride < outH)
	{
		frmVerStride = outH;
	}

	void* yuvPtr = mpp_buffer_get_ptr(m_pImpl->outBuf);
	int fd = mpp_buffer_get_fd(m_pImpl->outBuf);
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] output buffer ptr=%p fd=%d\n", yuvPtr, fd);
	}

	const char* dstFmtName = (m_pImpl->outFormat == rk_output_format::BGR888) ? "BGR888" : "RGB888";
	uint32_t dstRgaFmt = (m_pImpl->outFormat == rk_output_format::BGR888)
		? RK_FORMAT_BGR_888 : RK_FORMAT_RGB_888;

	rga_buffer_t src;
	if (fd >= 0)
	{
		src = wrapbuffer_fd(fd, outW, outH, RK_FORMAT_YCbCr_420_SP);
	}
	else
	{
		src = wrapbuffer_virtualaddr(yuvPtr, outW, outH, frmHorStride, RK_FORMAT_YCbCr_420_SP);
	}
	src.wstride = frmHorStride;
	src.hstride = frmVerStride;

	if (pFrameData != nullptr)
	{
		uint64_t needBytes = (uint64_t)outW * outH * 3;
		uint64_t availBytes = (uint64_t)width * height * 3;
		if (needBytes > availBytes)
		{
			printf("[rk_mpi_decoder] decode fail: decoded %ux%u exceeds buffer sized for %ux%u.\n",
				   (unsigned)outW, (unsigned)outH, (unsigned)width, (unsigned)height);
			cleanup();
			return nullptr;
		}

		rga_buffer_t dst = wrapbuffer_virtualaddr(pFrameData, outW, outH, dstRgaFmt);
		dst.wstride = outW;
		dst.hstride = outH;

		if (m_pImpl->verbose)
		{
			printf("[rk_mpi_decoder] imcvtcolor YCbCr420SP->%s (zero-copy) %ux%u stride %u...\n",
				   dstFmtName, (unsigned)outW, (unsigned)outH, (unsigned)(outW * 3));
		}
		IM_STATUS imRet = imcvtcolor(src, dst, RK_FORMAT_YCbCr_420_SP, dstRgaFmt);
		if (m_pImpl->verbose)
		{
			printf("[rk_mpi_decoder] imcvtcolor ret=%d (+%ums)\n", (int)imRet, msElapsed());
		}

		if (imRet == IM_STATUS_SUCCESS)
		{
			result = pFrameData;
			if (outStride != nullptr)
			{
				*outStride = (uint16_t)(outW * 3);
			}
		}
		else
		{
			printf("[rk_mpi_decoder] decode fail: rga zero-copy %s convert failed, ret=%d (%ux%u).\n",
				   dstFmtName, (int)imRet, (unsigned)outW, (unsigned)outH);
		}
	}
	else
	{
		uint32_t rgbStride = (outW * 3 + 15) & ~(uint32_t)15u;
		uint32_t rgbSize = rgbStride * outH;

		ret = ensure_buf(m_pImpl->group, &m_pImpl->rgbBuf, &m_pImpl->rgbCap, rgbSize, "rgb");
		if (ret != MPP_OK)
		{
			printf("[rk_mpi_decoder] decode fail: mpp_buffer_get (rgb).\n");
			cleanup();
			return nullptr;
		}
		if (m_pImpl->verbose)
		{
			printf("[rk_mpi_decoder] rgb buffer ready (%u bytes, stride %u).\n",
				   (unsigned)rgbSize, (unsigned)rgbStride);
		}
		int rgbFd = mpp_buffer_get_fd(m_pImpl->rgbBuf);

		rga_buffer_t dst = wrapbuffer_fd(rgbFd, outW, outH, dstRgaFmt);
		dst.wstride = outW;
		dst.hstride = outH;

		if (m_pImpl->verbose)
		{
			printf("[rk_mpi_decoder] imcvtcolor YCbCr420SP->%s %ux%u (src %ux%u dstStride %u)...\n",
				   dstFmtName, (unsigned)outW, (unsigned)outH, (unsigned)frmHorStride, (unsigned)frmVerStride,
				   (unsigned)rgbStride);
		}
		IM_STATUS imRet = imcvtcolor(src, dst, RK_FORMAT_YCbCr_420_SP, dstRgaFmt);
		if (m_pImpl->verbose)
		{
			printf("[rk_mpi_decoder] imcvtcolor ret=%d (+%ums)\n", (int)imRet, msElapsed());
		}

		if (imRet == IM_STATUS_SUCCESS)
		{
			result = static_cast<uint8_t*>(mpp_buffer_get_ptr(m_pImpl->rgbBuf));
			if (outStride != nullptr)
			{
				*outStride = (uint16_t)rgbStride;
			}
		}
		else
		{
			printf("[rk_mpi_decoder] decode fail: rga color convert failed, ret=%d.\n", (int)imRet);
		}
	}

	cleanup();
	if (m_pImpl->verbose)
	{
		printf("[rk_mpi_decoder] decode done, result=%p stride=%u total=%ums\n",
			   (void*)result, (unsigned)(outStride != nullptr ? *outStride : 0), msElapsed());
	}
	return result;
}