#ifndef SCEPTER_RGBD_ALIGN_API_H
#define SCEPTER_RGBD_ALIGN_API_H

/**
 * @file rgbd_align_api.h
 * @brief Image alignment (depth sensor <-> color sensor) API header file.
 * Copyright (c) 2024 Goermicro Inc.
 */

#include "Scepter_define.h"

/**
/**
 * @brief        Initializes the image alignment module of the device specified by <code>p_sn</code>. 
 *               . Invoke sc_rgbd_align_shut_down() to release the module.
 * @param[in]    p_sn               Pointer to a null-terminated string containing the device serial number. 
 * @return       ::SC_OK           If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_init(const char* p_sn);

/**
 * @brief        Sets the extrinsic parameters from the ToF sensor to the color sensor for the device specified
 *               by <code>p_sn</code>. The module must have been initialized with sc_rgbd_align_init().
 * @param[in]    p_sn               Pointer to a null-terminated string containing the device serial number.
 * @param[in]    p_extrinsic        Extrinsic parameters from the ToF sensor to the color sensor. See
 * ::ScSensorExtrinsicParameters.
 * @return       ::SC_OK           If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_set_extrinsic(const char*                        p_sn,
															   const ScSensorExtrinsicParameters* p_extrinsic);

/**
 * @brief        Sets the intrinsic parameters and the image resolution of the specified sensor. This function
 *               must be invoked for both the ToF sensor and the color sensor before transforming a frame.
 * @param[in]    p_sn             Pointer to a null-terminated string containing the device serial number.
 * @param[in]    sensor_type      The type of sensor. See ::ScSensorType for more information.
 * @param[in]    p_intrinsic      Pointer to the intrinsic parameters of the sensor. See ::ScSensorIntrinsicParameters.
 * @param[in]    resolution      The image resolution of the sensor. See ::ScResolution for more information.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_set_intrinsic(const char*                        p_sn,
                                                               ScSensorType                       sensor_type,
                                                               const ScSensorIntrinsicParameters* p_intrinsic,
                                                               ScResolution                       resolution);

/**
 * @brief        Shuts down the image alignment module of the device specified by <code>p_sn</code>. The device
 *               must be subsequently re-initialized using sc_rgbd_align_init().
 * @param[in]    p_sn             Pointer to a null-terminated string containing the device serial number.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_shut_down(const char* p_sn);

/**
 * @brief        Transforms the depth image to the color sensor space. The resolution of the output frame is the
 *               same as the color frame's resolution, and the pixel format is ::SC_PIXEL_FORMAT_DEPTH_MM16.
 * @param[in]    p_sn             Pointer to a null-terminated string containing the device serial number.
 * @param[in]    p_color          Pointer to the input color frame. See ::ScFrame for more information.
 * @param[in]    p_depth          Pointer to the input depth frame. See ::ScFrame for more information.
 * @param[out]   p_dest_depth      Pointer to the output depth frame in the color sensor space. The pixel buffer of
 *                               the output frame must be allocated by the caller.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_transform_depth_img_to_color_img(const char*    p_sn,
                                                                                  const ScFrame* p_color,
                                                                                  const ScFrame* p_depth,
                                                                                  ScFrame*       p_dest_depth);

/**
 * @brief        Transforms the color image to the depth sensor space. The resolution of the output frame is the
 *               same as the depth frame's resolution, and the pixel format is ::SC_PIXEL_FORMAT_RGB_888 or
 *               ::SC_PIXEL_FORMAT_RGB_565, following the input color frame.
 * @param[in]    p_sn             Pointer to a null-terminated string containing the device serial number.
 * @param[in]    p_depth          Pointer to the input depth frame. See ::ScFrame for more information.
 * @param[in]    p_color          Pointer to the input color frame. See ::ScFrame for more information.
 * @param[out]   p_dest_color      Pointer to the output color frame in the depth sensor space. The pixel buffer of
 *                               the output frame must be allocated by the caller.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_transform_color_img_to_depth_img(const char*    p_sn,
                                                                                  const ScFrame* p_depth,
                                                                                  const ScFrame* p_color,
                                                                                  ScFrame*       p_dest_color);

/**
 * @brief        Maps a depth point to the color sensor space.
 * @param[in]    p_sn             Pointer to a null-terminated string containing the device serial number.
 * @param[in]    p_point_in_depth   Pointer to the input depth point. See ::ScDepthVector3 for more information.
 * @param[in]    p_color_size      Pointer to the resolution of the color frame. See ::ScVector2u16 for more
 * information.
 * @param[out]   p_point_in_color   Pointer to the output point in the color sensor space.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_map_depth_point_to_color_space(const char*           p_sn,
                                                                                const ScDepthVector3* p_point_in_depth,
                                                                                const ScVector2u16*   p_color_size,
                                                                                ScVector2u16*         p_point_in_color);

/**
 * @brief        Maps a color point to the depth sensor space. This is the inverse operation of
 *               sc_rgbd_align_map_depth_point_to_color_space(). Because a color pixel alone is not enough to locate
 *               a unique 3D point, the depth of the point in the color camera space must be provided.
 * @param[in]    p_sn             Pointer to a null-terminated string containing the device serial number.
 * @param[in]    p_point_in_color   Pointer to the input color point. See ::ScVector2u16 for more information.
 * @param[in]    color_z          The depth of the point, in millimeters, along the color camera's optical axis.
 * @param[in]    p_depth_size      Pointer to the resolution of the depth frame. See ::ScVector2u16 for more
 * information.
 * @param[out]   p_point_in_depth   Pointer to the output point in the depth sensor space. Set to (0, 0) when the
 *                                 input has no valid counterpart in the depth frame.
 * @return       ::SC_OK           If the function succeeded. Returns ::SC_INVALID_PARAMS when the input has no valid
 *                                 counterpart in the depth frame (no depth, out of range, or behind the camera).
 */
SCEPTER_C_API_EXPORT ScStatus sc_rgbd_align_map_color_point_to_depth_space(const char*           p_sn,
                                                                                 const ScVector2u16*   p_point_in_color,
                                                                                 ScDepthPixel          color_z,
                                                                                 const ScVector2u16*   p_depth_size,
                                                                                 ScVector2u16*         p_point_in_depth);

#endif /* SCEPTER_RGBD_ALIGN_API_H */
