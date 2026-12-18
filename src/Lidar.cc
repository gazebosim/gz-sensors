/*
 * Copyright (C) 2018 Open Source Robotics Foundation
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

#include <algorithm>
#include <cmath>
#include <limits>

#if defined(_MSC_VER)
  #pragma warning(push)
  #pragma warning(disable: 4005)
  #pragma warning(disable: 4251)
#endif
#include <gz/msgs/laserscan.pb.h>
#if defined(_MSC_VER)
  #pragma warning(pop)
#endif

#include <gz/common/Console.hh>
#include <gz/common/Event.hh>
#include <gz/common/Profiler.hh>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>
#include <sdf/Lidar.hh>

#include "gz/sensors/GaussianNoiseModel.hh"
#include "gz/sensors/Lidar.hh"
#include "gz/sensors/Noise.hh"
#include "gz/sensors/SensorFactory.hh"
#include "gz/sensors/SensorTypes.hh"

using namespace gz::sensors;

namespace
{
  // Preserve the first and last ray directions when the scan is resampled.
  struct RayInterval
  {
    unsigned int lower;
    unsigned int upper;
    double fraction;
  };

  RayInterval SourceRays(unsigned int _index, unsigned int _rays,
      unsigned int _ranges)
  {
    const double position = _ranges > 1 ?
        static_cast<double>(_index) * (_rays - 1) / (_ranges - 1) : 0.0;
    const auto lower = static_cast<unsigned int>(position);
    return {lower, std::min(lower + 1, _rays - 1), position - lower};
  }

  using Reading = std::pair<double, double>;

  Reading Interpolate(const Reading &_a, const Reading &_b, double _fraction)
  {
    // A missing return has no distance to interpolate. Keep the nearest
    // ray and its intensity together, including at the edge of an object.
    if (!std::isfinite(_a.first) || !std::isfinite(_b.first))
      return _fraction < 0.5 ? _a : _b;

    return {_a.first + _fraction * (_b.first - _a.first),
            _a.second + _fraction * (_b.second - _a.second)};
  }

  unsigned int ScanCount(unsigned int _samples, double _resolution)
  {
    const double count = _samples * _resolution;
    if (!std::isfinite(count) || count <= 0 ||
        count > std::numeric_limits<int>::max())
      return 0u;
    return std::max(1u, static_cast<unsigned int>(count));
  }
}

/// \brief Private data for Lidar class
class gz::sensors::Lidar::Implementation
{
  /// \brief node to create publisher
  public: transport::Node node;

  /// \brief publisher to publish images
  public: transport::Node::Publisher pub;

  /// \brief Laser message to publish data.
  public: gz::msgs::LaserScan laserMsg;

  /// \brief Noise added to sensor data
  public: std::map<SensorNoiseType, NoisePtr> noises;

  /// \brief Sdf sensor.
  public: sdf::Lidar sdfLidar;

  /// \brief Sampling parameters used for every reading in a scan.
  public: unsigned int rayWidth = 0;
  public: unsigned int rayHeight = 0;
  public: double rangeResolution = 0.0;

  /// \brief Number of channels of the raw lidar buffer
  public: const unsigned int kChannelCount = 3u;
};

//////////////////////////////////////////////////
Lidar::Lidar()
  : dataPtr(gz::utils::MakeUniqueImpl<Implementation>())
{
}

//////////////////////////////////////////////////
Lidar::~Lidar()
{
  this->Fini();
}

//////////////////////////////////////////////////
bool Lidar::Init()
{
  return this->Sensor::Init();
}

//////////////////////////////////////////////////
void Lidar::Fini()
{
  if (this->laserBuffer)
  {
    delete [] this->laserBuffer;
    this->laserBuffer = nullptr;
  }
}

//////////////////////////////////////////////////
bool Lidar::CreateLidar()
{
  return false;
}

//////////////////////////////////////////////////
bool Lidar::Load(const sdf::Sensor &_sdf)
{
  // Load sensor element
  if (!this->Sensor::Load(_sdf))
  {
    return false;
  }

  // Check if this is the right type
  if (_sdf.Type() != sdf::SensorType::LIDAR &&
      _sdf.Type() != sdf::SensorType::GPU_LIDAR)
  {
    gzerr << "Attempting to a load a Lidar sensor, but received "
      << "a " << _sdf.TypeStr() << std::endl;
  }

  if (_sdf.LidarSensor() == nullptr)
  {
    gzerr << "Attempting to a load a Lidar sensor, but received "
      << "a null sensor." << std::endl;
    return false;
  }

  const auto &lidar = *_sdf.LidarSensor();
  const auto width = ScanCount(lidar.HorizontalScanSamples(),
      lidar.HorizontalScanResolution());
  const auto height = ScanCount(lidar.VerticalScanSamples(),
      lidar.VerticalScanResolution());
  // Each returned reading adds two doubles to the LaserScan message.
  const auto maxCount = std::numeric_limits<int>::max() / (2 * sizeof(double));
  if ((lidar.HorizontalScanSamples() && !width) ||
      (lidar.VerticalScanSamples() && !height) ||
      static_cast<uint64_t>(width) * height > maxCount ||
      !std::isfinite(lidar.RangeResolution()) || lidar.RangeResolution() < 0)
  {
    gzerr << "Invalid lidar scan or range resolution.\n";
    return false;
  }

  // Register publisher
  if (this->Topic().empty())
    this->SetTopic("/lidar");

  this->dataPtr->pub =
      this->dataPtr->node.Advertise<gz::msgs::LaserScan>(
        this->Topic());
  if (!this->dataPtr->pub)
  {
    gzerr << "Unable to create publisher on topic["
      << this->Topic() << "].\n";
    return false;
  }

  gzdbg << "Laser scans for [" << this->Name() << "] advertised on ["
         << this->Topic() << "]" << std::endl;

  this->dataPtr->sdfLidar = lidar;
  this->dataPtr->rayWidth = lidar.HorizontalScanSamples();
  this->dataPtr->rayHeight = lidar.VerticalScanSamples();
  this->dataPtr->rangeResolution = lidar.RangeResolution();
  if (!width || !height)
    gzerr << "Lidar: Image has 0 size!\n";

  // Create the message.
  this->dataPtr->laserMsg.set_count(width);
  this->dataPtr->laserMsg.set_range_min(this->RangeMin());
  this->dataPtr->laserMsg.set_range_max(this->RangeMax());
  this->dataPtr->laserMsg.set_angle_min(this->AngleMin().Radian());
  this->dataPtr->laserMsg.set_angle_max(this->AngleMax().Radian());
  this->dataPtr->laserMsg.set_angle_step(this->AngleResolution());
  this->dataPtr->laserMsg.set_vertical_angle_min(
      this->VerticalAngleMin().Radian());
  this->dataPtr->laserMsg.set_vertical_angle_max(
      this->VerticalAngleMax().Radian());
  this->dataPtr->laserMsg.set_vertical_angle_step(
      this->VerticalAngleResolution());
  this->dataPtr->laserMsg.set_vertical_count(height);

  // Handle noise model settings.
  const std::map<SensorNoiseType, sdf::Noise> noises = {
    {LIDAR_NOISE, this->dataPtr->sdfLidar.LidarNoise()},
  };

  for (const auto & [noiseType, noiseSdf] : noises)
  {
    if (noiseSdf.Type() == sdf::NoiseType::GAUSSIAN)
    {
      // Skip applying noise if gaussian noise params are all 0s
      if (!math::equal(noiseSdf.Mean(), 0.0) ||
          !math::equal(noiseSdf.StdDev(), 0.0) ||
          !math::equal(noiseSdf.BiasMean(), 0.0) ||
          !math::equal(noiseSdf.DynamicBiasStdDev(), 0.0) ||
          !math::equal(noiseSdf.DynamicBiasCorrelationTime(), 0.0))
      {
        this->dataPtr->noises[noiseType] =
          NoiseFactory::NewNoiseModel(noiseSdf);
      }
    }
    else if (noiseSdf.Type() != sdf::NoiseType::NONE)
    {
      gzwarn << "The lidar sensor only supports Gaussian noise. "
       << "The supplied noise type[" << static_cast<int>(noiseSdf.Type())
       << "] is not supported." << std::endl;
    }
  }

  this->initialized = true;
  return true;
}

//////////////////////////////////////////////////
bool Lidar::Load(sdf::ElementPtr _sdf)
{
  sdf::Sensor sdfSensor;
  sdfSensor.Load(_sdf);
  return this->Load(sdfSensor);
}

/////////////////////////////////////////////////
gz::common::ConnectionPtr Lidar::ConnectNewLidarFrame(
          std::function<void(const float *_scan, unsigned int _width,
                  unsigned int _heighti, unsigned int _channels,
                  const std::string &/*_format*/)> /*_subscriber*/)
{
  return nullptr;
}

//////////////////////////////////////////////////
bool Lidar::Update(const std::chrono::steady_clock::duration &/*_now*/)
{
  gzerr << "No lidar data being updated.\n";
  return false;
}

//////////////////////////////////////////////////
void Lidar::ApplyNoise()
{
  if (this->dataPtr->noises.find(LIDAR_NOISE) != this->dataPtr->noises.end())
  {
    for (unsigned int j = 0; j < this->VerticalRayCount(); ++j)
    {
      for (unsigned int i = 0; i < this->RayCount(); ++i)
      {
        int index = j * this->RayCount() + i;
        double range = this->laserBuffer[index * this->dataPtr->kChannelCount];
        range = this->dataPtr->noises[LIDAR_NOISE]->Apply(range);
        this->laserBuffer[index * this->dataPtr->kChannelCount] =
            this->Clamp(range);
      }
    }
  }
}

//////////////////////////////////////////////////
bool Lidar::PublishLidarScan(const std::chrono::steady_clock::duration &_now)
{
  GZ_PROFILE("Lidar::PublishLidarScan");

  if (!this->dataPtr->pub.HasConnections())
  {
    return false;
  }

  if (!this->laserBuffer)
    return false;

  std::lock_guard<std::mutex> lock(this->lidarMutex);

  *this->dataPtr->laserMsg.mutable_header()->mutable_stamp() =
    msgs::Convert(_now);
  // Remove 'data' entries before adding new ones
  this->dataPtr->laserMsg.mutable_header()->clear_data();
  auto frame = this->dataPtr->laserMsg.mutable_header()->add_data();
  frame->set_key("frame_id");
  // keeping here the sensor name instead of frame_id because the visualizeLidar
  // plugin relies on this value to get the position of the lidar.
  // the ros_gz plugin is using the laserscan.proto 'frame' field
  frame->add_value(this->FrameId());
  this->dataPtr->laserMsg.set_frame(this->FrameId());

  // Store the latest laser scans into laserMsg
  msgs::Set(this->dataPtr->laserMsg.mutable_world_pose(),
      this->Pose());

  auto &msg = this->dataPtr->laserMsg;
  const int count = msg.count() * msg.vertical_count();
  msg.clear_ranges();
  msg.clear_intensities();
  msg.mutable_ranges()->Reserve(count);
  msg.mutable_intensities()->Reserve(count);
  for (int i = 0; i < count; ++i)
  {
    const auto [range, intensity] = this->RangeAndIntensity(i);
    msg.add_ranges(this->Clamp(range));
    msg.add_intensities(intensity);
  }

  // publish
  this->AddSequence(this->dataPtr->laserMsg.mutable_header());
  this->dataPtr->pub.Publish(this->dataPtr->laserMsg);

  return true;
}

//////////////////////////////////////////////////
bool Lidar::IsHorizontal() const
{
//  return this->dataPtr->laserCam->IsHorizontal();
  return 0;
}

//////////////////////////////////////////////////
double Lidar::RangeCountRatio() const
{
  return static_cast<double>(this->RangeCount()) / this->VerticalRangeCount();
}

//////////////////////////////////////////////////
gz::math::Angle Lidar::AngleMin() const
{
  return this->dataPtr->sdfLidar.HorizontalScanMinAngle();
}

//////////////////////////////////////////////////
void Lidar::SetAngleMin(double _angle)
{
  this->dataPtr->sdfLidar.SetHorizontalScanMinAngle(_angle);
}

//////////////////////////////////////////////////
gz::math::Angle Lidar::AngleMax() const
{
  return this->dataPtr->sdfLidar.HorizontalScanMaxAngle();
}

//////////////////////////////////////////////////
void Lidar::SetAngleMax(double _angle)
{
  this->dataPtr->sdfLidar.SetHorizontalScanMaxAngle(_angle);
}

//////////////////////////////////////////////////
double Lidar::RangeMin() const
{
  return this->dataPtr->sdfLidar.RangeMin();
}

//////////////////////////////////////////////////
double Lidar::RangeMax() const
{
  return this->dataPtr->sdfLidar.RangeMax();
}

/////////////////////////////////////////////////
double Lidar::AngleResolution() const
{
  const auto count = this->RangeCount();
  return count > 1 ? (this->AngleMax() - this->AngleMin()).Radian() /
      (count - 1) : 0.0;
}

//////////////////////////////////////////////////
double Lidar::RangeResolution() const
{
  return this->dataPtr->sdfLidar.RangeResolution();
}

//////////////////////////////////////////////////
unsigned int Lidar::RayCount() const
{
  return this->dataPtr->sdfLidar.HorizontalScanSamples();
}

//////////////////////////////////////////////////
unsigned int Lidar::RangeCount() const
{
  return ScanCount(this->RayCount(),
      this->dataPtr->sdfLidar.HorizontalScanResolution());
}

//////////////////////////////////////////////////
unsigned int Lidar::VerticalRayCount() const
{
  return this->dataPtr->sdfLidar.VerticalScanSamples();
}

//////////////////////////////////////////////////
unsigned int Lidar::VerticalRangeCount() const
{
  return ScanCount(this->VerticalRayCount(),
      this->dataPtr->sdfLidar.VerticalScanResolution());
}

//////////////////////////////////////////////////
void Lidar::SetParent(const std::string &_parent)
{
  Sensor::SetParent(_parent);
}

//////////////////////////////////////////////////
gz::math::Angle Lidar::VerticalAngleMin() const
{
  return this->dataPtr->sdfLidar.VerticalScanMinAngle();
}

//////////////////////////////////////////////////
void Lidar::SetVerticalAngleMin(const double _angle)
{
  this->dataPtr->sdfLidar.SetVerticalScanMinAngle(_angle);
}

//////////////////////////////////////////////////
gz::math::Angle Lidar::VerticalAngleMax() const
{
  return this->dataPtr->sdfLidar.VerticalScanMaxAngle();
}

//////////////////////////////////////////////////
double Lidar::VerticalAngleResolution() const
{
  const auto count = this->VerticalRangeCount();
  return count > 1 ?
      (this->VerticalAngleMax() - this->VerticalAngleMin()).Radian() /
      (count - 1) : 0.0;
}

//////////////////////////////////////////////////
void Lidar::SetVerticalAngleMax(const double _angle)
{
  this->dataPtr->sdfLidar.SetVerticalScanMaxAngle(_angle);
}

//////////////////////////////////////////////////
std::pair<double, double> Lidar::RangeAndIntensity(unsigned int _index) const
{
  const auto ray = [this](size_t _i) -> Reading
  {
    const float *data = this->laserBuffer + _i * this->dataPtr->kChannelCount;
    return {data[0], data[1]};
  };

  const auto width = this->dataPtr->laserMsg.count();
  const auto height = this->dataPtr->laserMsg.vertical_count();
  const auto rayWidth = this->dataPtr->rayWidth;
  const auto rayHeight = this->dataPtr->rayHeight;
  Reading reading;
  if (width != rayWidth || height != rayHeight)
  {
    const auto x = SourceRays(_index % width, rayWidth, width);
    const auto y = SourceRays(_index / width, rayHeight, height);
    const auto row = [&](unsigned int _row)
    {
      const size_t offset = static_cast<size_t>(_row) * rayWidth;
      const auto left = ray(offset + x.lower);
      if (x.fraction == 0.0)
        return left;
      return Interpolate(left, ray(offset + x.upper), x.fraction);
    };
    // A single-row scan always lands exactly on its source row.
    reading = row(y.lower);
    if (y.fraction != 0.0)
      reading = Interpolate(reading, row(y.upper), y.fraction);
  }
  else
  {
    reading = ray(_index);
  }

  // Round once, after interpolation and noise, without changing raw rays.
  const double resolution = this->dataPtr->rangeResolution;
  if (resolution > 0 && std::isfinite(reading.first))
  {
    const double steps = reading.first / resolution;
    if (std::isfinite(steps))
      reading.first = std::round(steps) * resolution;
  }

  // Point clouds use this reading directly. Keep non-finite returns invalid.
  if (std::isfinite(reading.first))
    reading.first = this->Clamp(reading.first);
  return reading;
}

//////////////////////////////////////////////////
void Lidar::Ranges(std::vector<double> &_ranges) const
{
  std::lock_guard<std::mutex> lock(this->lidarMutex);
  if (!this->laserBuffer)
  {
    gzwarn << "Lidar ranges not available" << std::endl;
    return;
  }

  const auto &msg = this->dataPtr->laserMsg;
  const auto count = msg.count() * msg.vertical_count();
  _ranges.resize(count);
  for (unsigned int i = 0; i < count; ++i)
    _ranges[i] = this->Clamp(this->RangeAndIntensity(i).first);
}

//////////////////////////////////////////////////
double Lidar::Range(const int _index) const
{
  std::lock_guard<std::mutex> lock(this->lidarMutex);

  const auto &msg = this->dataPtr->laserMsg;
  const auto count = msg.count() * msg.vertical_count();
  if (!this->laserBuffer || _index < 0 ||
      static_cast<unsigned int>(_index) >= count)
  {
    gzwarn << "Lidar range not available for index: " << _index << std::endl;
    return 0.0;
  }

  return this->Clamp(this->RangeAndIntensity(_index).first);
}

//////////////////////////////////////////////////
double Lidar::Retro(const int _index) const
{
  std::lock_guard<std::mutex> lock(this->lidarMutex);

  const auto &msg = this->dataPtr->laserMsg;
  const auto count = msg.count() * msg.vertical_count();
  if (!this->laserBuffer || _index < 0 ||
      static_cast<unsigned int>(_index) >= count)
  {
    gzwarn << "Lidar retro not available for index: " << _index << std::endl;
    return 0.0;
  }
  return this->RangeAndIntensity(_index).second;
}

//////////////////////////////////////////////////
int Lidar::Fiducial(const unsigned int /*_index*/) const
{
  return -1;
}

//////////////////////////////////////////////////
uint32_t Lidar::VisibilityMask() const
{
  return this->dataPtr->sdfLidar.VisibilityMask();
}

//////////////////////////////////////////////////
bool Lidar::IsActive() const
{
//  return Sensor::IsActive() ||
//    (this->dataPtr->pub && this->dataPtr->pub->HasConnections());
  return true;
}

//////////////////////////////////////////////////
bool Lidar::HasConnections() const
{
  return this->dataPtr->pub && this->dataPtr->pub.HasConnections();
}

//////////////////////////////////////////////////
double Lidar::Clamp(double _range) const
{
  const auto &msg = this->dataPtr->laserMsg;
  if (gz::math::isnan(_range))
    return msg.range_max();

  if (std::isfinite(_range))
    return std::clamp(_range, msg.range_min(), msg.range_max());

  return _range;
}
