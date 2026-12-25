/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/PointCloudPackedUtils.hh>

#include "PointCloudUtil.hh"

using namespace gz;

namespace
{
/// \brief A cloud message with x, y, z and rgb fields, padded to 32 bytes
/// per point.
msgs::PointCloudPacked CloudMsg(uint32_t _width, uint32_t _height,
                                bool _bigEndian)
{
  msgs::PointCloudPacked msg;
  msgs::InitPointCloudPacked(msg, "frame", true,
      {{"xyz", msgs::PointCloudPacked::Field::FLOAT32},
       {"rgb", msgs::PointCloudPacked::Field::FLOAT32}});
  msg.set_width(_width);
  msg.set_height(_height);
  msg.set_row_step(msg.point_step() * _width);
  msg.set_is_bigendian(_bigEndian);
  return msg;
}

/// \brief A float field of point _k.
float FloatAt(const msgs::PointCloudPacked &_msg, std::size_t _k, int _field)
{
  float v;
  std::memcpy(&v, _msg.data().data() + _k * _msg.point_step() +
      _msg.field(_field).offset(), sizeof(v));
  return v;
}

/// \brief Byte _i of the colour of point _k.
uint8_t ColourAt(const msgs::PointCloudPacked &_msg, std::size_t _k, int _i)
{
  return static_cast<uint8_t>(_msg.data()[_k * _msg.point_step() +
      _msg.field(3).offset() + _i]);
}

/// \brief The float whose bits are r, g, b, a from the high byte down, as
/// the rendering point cloud packs a colour.
float PackedColour(uint8_t _r, uint8_t _g, uint8_t _b, uint8_t _a)
{
  const uint32_t bits = (uint32_t(_r) << 24) | (uint32_t(_g) << 16) |
      (uint32_t(_b) << 8) | _a;
  float f;
  std::memcpy(&f, &bits, sizeof(f));
  return f;
}
}  // namespace

//////////////////////////////////////////////////
TEST(PointCloudUtil, FillsFromARenderedCloud)
{
  // 3 x 2 points: x, y, z, packed colour each; one coordinate infinite
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> cloud;
  for (int k = 0; k < 6; ++k)
  {
    cloud.insert(cloud.end(), {1.0f * k, 2.0f * k, k == 4 ? inf : 3.0f * k,
        PackedColour(uint8_t(10 + k), uint8_t(20 + k), uint8_t(30 + k), 255)});
  }
  std::vector<unsigned char> image(6 * 3, 0);
  std::vector<float> xyz(6 * 3, 0.0f);

  sensors::PointCloudUtil util;
  auto msg = CloudMsg(3, 2, false);
  util.FillMsg(msg, cloud.data(), true, image.data(), xyz.data());

  ASSERT_EQ(6u * msg.point_step(), msg.data().size());
  EXPECT_FALSE(msg.is_dense());
  for (std::size_t k = 0; k < 6; ++k)
  {
    EXPECT_FLOAT_EQ(1.0f * k, FloatAt(msg, k, 0));
    EXPECT_FLOAT_EQ(2.0f * k, FloatAt(msg, k, 1));
    EXPECT_EQ(cloud[4 * k + 2], FloatAt(msg, k, 2));
    // Little endian: b, g, r
    EXPECT_EQ(30 + k, ColourAt(msg, k, 0));
    EXPECT_EQ(20 + k, ColourAt(msg, k, 1));
    EXPECT_EQ(10 + k, ColourAt(msg, k, 2));
    // The buffers: r, g, b and x, y, z
    EXPECT_EQ(10 + k, image[3 * k + 0]);
    EXPECT_EQ(20 + k, image[3 * k + 1]);
    EXPECT_EQ(30 + k, image[3 * k + 2]);
    EXPECT_FLOAT_EQ(1.0f * k, xyz[3 * k + 0]);
    EXPECT_FLOAT_EQ(2.0f * k, xyz[3 * k + 1]);
    EXPECT_EQ(cloud[4 * k + 2], xyz[3 * k + 2]);
  }

  // Big endian: r, g, b; all finite: dense; no buffers asked for
  cloud[4 * 4 + 2] = 12.0f;
  std::vector<unsigned char> untouched(6 * 3, 7);
  auto big = CloudMsg(3, 2, true);
  util.FillMsg(big, cloud.data(), false, untouched.data());
  EXPECT_TRUE(big.is_dense());
  for (std::size_t k = 0; k < 6; ++k)
  {
    EXPECT_EQ(10 + k, ColourAt(big, k, 0));
    EXPECT_EQ(20 + k, ColourAt(big, k, 1));
    EXPECT_EQ(30 + k, ColourAt(big, k, 2));
  }
  for (auto v : untouched)
    EXPECT_EQ(7, v);
}

//////////////////////////////////////////////////
TEST(PointCloudUtil, FillsFromXyzAndImage)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<float> xyz;
  std::vector<unsigned char> image;
  for (int k = 0; k < 4; ++k)
  {
    xyz.insert(xyz.end(), {0.5f * k, k == 2 ? nan : -1.0f * k, 4.0f});
    image.insert(image.end(),
        {uint8_t(100 + k), uint8_t(110 + k), uint8_t(120 + k)});
  }

  sensors::PointCloudUtil util;
  auto msg = CloudMsg(2, 2, false);
  util.FillMsg(msg, xyz.data(), image.data());

  ASSERT_EQ(4u * msg.point_step(), msg.data().size());
  EXPECT_FALSE(msg.is_dense());
  for (std::size_t k = 0; k < 4; ++k)
  {
    EXPECT_FLOAT_EQ(0.5f * k, FloatAt(msg, k, 0));
    if (k != 2)
    {
      EXPECT_FLOAT_EQ(-1.0f * k, FloatAt(msg, k, 1));
    }
    EXPECT_FLOAT_EQ(4.0f, FloatAt(msg, k, 2));
    EXPECT_EQ(120 + k, ColourAt(msg, k, 0));
    EXPECT_EQ(110 + k, ColourAt(msg, k, 1));
    EXPECT_EQ(100 + k, ColourAt(msg, k, 2));
  }

  xyz[2 * 3 + 1] = 0.0f;
  util.FillMsg(msg, xyz.data(), image.data());
  EXPECT_TRUE(msg.is_dense());
}
