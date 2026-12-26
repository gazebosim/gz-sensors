/*
 * Copyright (C) 2019 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#include "PointCloudUtil.hh"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

using namespace gz;
using namespace sensors;

namespace
{
/// \brief Where the x, y, z and colour fields of a point go, read once from
/// a message whose first four fields are x, y, z and rgb.
struct PointLayout
{
  explicit PointLayout(const msgs::PointCloudPacked &_msg)
    : x(_msg.field(0).offset()), y(_msg.field(1).offset()),
      z(_msg.field(2).offset()), rgb(_msg.field(3).offset()),
      pointStep(_msg.point_step()), bigEndian(_msg.is_bigendian())
  {
  }

  /// \brief Write one point at _out, the start of its point_step bytes.
  void Write(char *_out, float _x, float _y, float _z,
             uint8_t _r, uint8_t _g, uint8_t _b) const
  {
    // memcpy: the fields need not be aligned for a float store.
    std::memcpy(_out + this->x, &_x, sizeof(float));
    std::memcpy(_out + this->y, &_y, sizeof(float));
    std::memcpy(_out + this->z, &_z, sizeof(float));
    // Put image color data for each point, check endianess first.
    _out[this->rgb + 0] = static_cast<char>(this->bigEndian ? _r : _b);
    _out[this->rgb + 1] = static_cast<char>(_g);
    _out[this->rgb + 2] = static_cast<char>(this->bigEndian ? _b : _r);
  }

  std::size_t x;
  std::size_t y;
  std::size_t z;
  std::size_t rgb;
  std::size_t pointStep;
  bool bigEndian;
};
}  // namespace

//////////////////////////////////////////////////
void PointCloudUtil::FillMsg(msgs::PointCloudPacked &_msg,
    const math::Angle &_hfov, const unsigned char *_imageData,
    const float *_depthData) const
{
  // Fill message. Logic borrowed from
  // https://github.com/ros-simulation/gazebo_ros_pkgs/blob/kinetic-devel/gazebo_plugins/src/gazebo_ros_depth_camera.cpp

  uint32_t width = _msg.width();
  uint32_t height = _msg.height();

  std::string *msgBuffer = _msg.mutable_data();
  msgBuffer->resize(_msg.row_step() * _msg.height());
  char *msgBufferIndex = msgBuffer->data();

  // Set Pointcloud as dense. Change if invalid points are found.
  bool isDense { true };

  // For depth calculation from image
  double fl = width / (2.0 * std::tan(_hfov.Radian() / 2.0));

  // Iterate over scan and populate point cloud
  for (uint32_t j = 0; j < height; ++j)
  {
    float pAngle = 0.0;
    if (fl > 0 && height > 1)
      pAngle = std::atan2((height-j-1) - 0.5 * (height - 1), fl);

    for (uint32_t i = 0; i < width; ++i)
    {
      int fieldIndex = 0;

      // Current point depth
      float depth = _depthData[j * width + i];

      // Validate Depth/Radius and update pointcloud density flag
      if (isDense)
        isDense = !(gz::math::isnan(depth) || std::isinf(depth));

      float yAngle = 0.0;
      if (fl > 0 && width > 1)
        yAngle = std::atan2(0.5 * (width - 1) - i, fl);

      *reinterpret_cast<float*>(msgBufferIndex +
          _msg.field(fieldIndex++).offset()) = depth;
      *reinterpret_cast<float*>(msgBufferIndex +
          _msg.field(fieldIndex++).offset()) =
        depth * std::tan(yAngle);
      *reinterpret_cast<float*>(msgBufferIndex +
          _msg.field(fieldIndex++).offset()) =
        depth * std::tan(pAngle);

      int imgIndex = i * 3 + j * width * 3;
      int fieldOffset = _msg.field(fieldIndex).offset();
      // Put image color data for each point, check endianess first.
      if (_msg.is_bigendian())
      {
        *(msgBufferIndex + fieldOffset + 0) = _imageData[imgIndex + 0];
        *(msgBufferIndex + fieldOffset + 1) = _imageData[imgIndex + 1];
        *(msgBufferIndex + fieldOffset + 2) = _imageData[imgIndex + 2];
      }
      else
      {
        *(msgBufferIndex + fieldOffset + 0) = _imageData[imgIndex + 2];
        *(msgBufferIndex + fieldOffset + 1) = _imageData[imgIndex + 1];
        *(msgBufferIndex + fieldOffset + 2) = _imageData[imgIndex + 0];
      }

      // Add any padding
      msgBufferIndex += _msg.point_step();
    }
  }
  _msg.set_is_dense(isDense);
}

//////////////////////////////////////////////////
void PointCloudUtil::FillMsg(msgs::PointCloudPacked &_msg,
    const float *_xyzData, const unsigned char *_imageData) const
{
  const std::size_t count =
      static_cast<std::size_t>(_msg.width()) * _msg.height();

  std::string *msgBuffer = _msg.mutable_data();
  msgBuffer->resize(_msg.row_step() * _msg.height());
  char *out = msgBuffer->data();

  // The field offsets and the byte order are the same for every point: read
  // them from the message once, not per point.
  const PointLayout layout(_msg);

  // Set Pointcloud as dense. Change if invalid points are found.
  bool isDense { true };

  for (std::size_t k = 0; k < count; ++k)
  {
    const float *xyz = _xyzData + 3 * k;
    const unsigned char *rgb = _imageData + 3 * k;
    isDense = isDense && std::isfinite(xyz[0]) && std::isfinite(xyz[1]) &&
        std::isfinite(xyz[2]);
    layout.Write(out, xyz[0], xyz[1], xyz[2], rgb[0], rgb[1], rgb[2]);
    out += layout.pointStep;
  }
  _msg.set_is_dense(isDense);
}

//////////////////////////////////////////////////
void PointCloudUtil::FillMsg(msgs::PointCloudPacked &_msg,
    const float *_pointCloudData, bool _writeToBuffers,
    unsigned char *_imageData,
    float *_xyzData) const
{
  const std::size_t count =
      static_cast<std::size_t>(_msg.width()) * _msg.height();

  std::string *msgBuffer = _msg.mutable_data();
  msgBuffer->resize(_msg.row_step() * _msg.height());
  char *out = msgBuffer->data();

  // The field offsets, the byte order and the buffers to fill are the same
  // for every point: decide them once, not per point.
  const PointLayout layout(_msg);
  float *xyzOut = (_writeToBuffers && _xyzData) ? _xyzData : nullptr;
  unsigned char *imageOut =
      (_writeToBuffers && _imageData) ? _imageData : nullptr;

  // Set Pointcloud as dense. Change if invalid points are found.
  bool isDense { true };

  for (std::size_t k = 0; k < count; ++k)
  {
    const float *point = _pointCloudData + 4 * k;
    const float x = point[0];
    const float y = point[1];
    const float z = point[2];
    isDense = isDense && std::isfinite(x) && std::isfinite(y) &&
        std::isfinite(z);

    uint8_t r = 0u;
    uint8_t g = 0u;
    uint8_t b = 0u;
    uint8_t a = 255u;
    this->DecodeRGBAFromFloat(point[3], r, g, b, a);

    layout.Write(out, x, y, z, r, g, b);
    out += layout.pointStep;

    if (xyzOut)
    {
      xyzOut[3 * k + 0] = x;
      xyzOut[3 * k + 1] = y;
      xyzOut[3 * k + 2] = z;
    }
    if (imageOut)
    {
      imageOut[3 * k + 0] = r;
      imageOut[3 * k + 1] = g;
      imageOut[3 * k + 2] = b;
    }
  }
  _msg.set_is_dense(isDense);
}

//////////////////////////////////////////////////
void PointCloudUtil::RGBFromPointCloud(unsigned char *_imageData,
    const float *_pointCloudData, unsigned int _width, unsigned int _height)
    const
{
  // Iterate over scan and populate image data
  for (uint32_t j = 0; j < _height; ++j)
  {
    int pcStep = j*_width*4;
    int imgStep = j*_width*3;
    for (uint32_t i = 0; i < _width; ++i)
    {
      int pcIndex = pcStep + i*4;
      float rgba = _pointCloudData[pcIndex + 3];
      uint8_t r = 0u;
      uint8_t g = 0u;
      uint8_t b = 0u;
      uint8_t a = 255u;
      this->DecodeRGBAFromFloat(rgba, r, g, b, a);
      int imgIndex = imgStep + i * 3;
      _imageData[imgIndex] = static_cast<unsigned char>(r);
      _imageData[imgIndex + 1] = static_cast<unsigned char>(g);
      _imageData[imgIndex + 2] = static_cast<unsigned char>(b);
    }
  }
}

//////////////////////////////////////////////////
void PointCloudUtil::XYZFromPointCloud(float *_xyzData,
    const float *_pointCloudData, unsigned int _width, unsigned int _height)
    const
{
  // Iterate over scan and populate image data
  for (uint32_t j = 0; j < _height; ++j)
  {
    int pcStep = j*_width*4;
    int imgStep = j*_width*3;
    for (uint32_t i = 0; i < _width; ++i)
    {
      int pcIndex = pcStep + i*4;
      int imgIndex = imgStep + i * 3;
      _xyzData[imgIndex] = _pointCloudData[pcIndex];
      _xyzData[imgIndex + 1] = _pointCloudData[pcIndex + 1];
      _xyzData[imgIndex + 2] = _pointCloudData[pcIndex + 2];
    }
  }
}

//////////////////////////////////////////////////
void PointCloudUtil::DecodeRGBAFromFloat(float _rgba,
  uint8_t &_r, uint8_t &_g, uint8_t &_b, uint8_t &_a) const
{
  uint32_t rgba;
  std::memcpy(&rgba, &_rgba, sizeof(rgba));
  _r = static_cast<uint8_t>(rgba >> 24 & 0xFF);
  _g = static_cast<uint8_t>(rgba >> 16 & 0xFF);
  _b = static_cast<uint8_t>(rgba >> 8 & 0xFF);
  _a = static_cast<uint8_t>(rgba >> 0 & 0xFF);
}
