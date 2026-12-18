#ifndef RK_MPI_DECODER_H
#define RK_MPI_DECODER_H

#include <stdint.h>

enum class rk_output_format
{
	RGB888 = 0,
	BGR888
};

class rk_mpi_decoder
{
public:
	rk_mpi_decoder();
	~rk_mpi_decoder();

	bool init();
	void deinit();

	void setVerbose(bool verbose);
	void setOutputFormat(rk_output_format format);

	uint8_t* decode(const uint8_t* jpegData, uint32_t jpegSize,
					uint16_t width, uint16_t height, uint16_t* outStride,
					bool isLast = false, uint8_t* pFrameData = nullptr);

private:
	struct rk_mpi_decoder_impl;
	rk_mpi_decoder_impl* m_pImpl;
};

#endif