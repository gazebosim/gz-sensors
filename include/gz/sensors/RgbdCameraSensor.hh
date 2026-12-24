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
#ifndef GZ_SENSORS_RGBDCAMERASENSOR_HH_
#define GZ_SENSORS_RGBDCAMERASENSOR_HH_

#include <sdf/sdf.hh>

#include <gz/utils/ImplPtr.hh>

#include "gz/sensors/CameraSensor.hh"
#include "gz/sensors/config.hh"
#include "gz/sensors/rgbd_camera/Export.hh"
#include "gz/sensors/Export.hh"

namespace gz
{
  namespace sensors
  {
    // Inline bracket to help doxygen filtering.
    inline namespace GZ_SENSORS_VERSION_NAMESPACE {

    /// \brief RGBD camera sensor class.
    ///
    /// This class creates a few types of sensor data from a Gazebo
    /// Rendering scene:
    /// * RGB image (same as CameraSensor)
    /// * Depth image (same as DepthCamera)
    /// * (future / todo) Color point cloud
    /// The scene  must be created in advance and given to Manager::Init().
    /// It offers both a gz-transport interface and a direct C++ API
    /// to access the image data. The API works by setting a callback to be
    /// called with image data.
    class GZ_SENSORS_RGBD_CAMERA_VISIBLE RgbdCameraSensor
      : public CameraSensor
    {
      /// \brief constructor
      public: RgbdCameraSensor();

      /// \brief destructor
      public: virtual ~RgbdCameraSensor();

      /// \brief Load the sensor based on data from an sdf::Sensor object.
      /// \param[in] _sdf SDF Sensor parameters.
      /// \return true if loading was successful
      public: virtual bool Load(const sdf::Sensor &_sdf) override;

      /// \brief Load the sensor with SDF parameters.
      /// \param[in] _sdf SDF Sensor parameters.
      /// \return true if loading was successful
      public: virtual bool Load(sdf::ElementPtr _sdf) override;

      /// \brief Initialize values in the sensor
      /// \return True on success
      public: virtual bool Init() override;

      /// \brief Force the sensor to generate data
      /// \param[in] _now The current time
      /// \return true if the update was successful
      public: virtual bool Update(
        const std::chrono::steady_clock::duration &_now) override;

      /// \brief Experimental (GZ_PIPELINED_READBACK): render the depth
      /// camera now if the sensor is due at _now and has subscribers, and
      /// start its readback, so that Update(_now) only maps, copies and
      /// publishes the frame.
      /// \param[in] _now Simulation time the next Update() is for
      /// \return True if it rendered
      /// Not virtual, to keep CameraSensor's vtable: a caller casts to
      /// RgbdCameraSensor first.
      public: bool PrepareRender(
        const std::chrono::steady_clock::duration &_now);

      /// \brief Set the rendering scene.
      /// \param[in] _scene Pointer to the scene
      public: virtual void SetScene(
                  gz::rendering::ScenePtr _scene) override;

      /// \brief Get image width.
      /// \return width of the image
      public: virtual unsigned int ImageWidth() const override;

      /// \brief Get image height.
      /// \return height of the image
      public: virtual unsigned int ImageHeight() const override;

      // Documentation inherited.
      public: virtual bool HasConnections() const override;

      /// \brief Check if there are color subscribers
      /// \return True if there are subscribers, false otherwise
      public: virtual bool HasColorConnections() const;

      /// \brief Check if there are depth subscribers
      /// \return True if there are subscribers, false otherwise
      public: virtual bool HasDepthConnections() const;

      /// \brief Check if there are point cloud subscribers
      /// \return True if there are subscribers, false otherwise
      public: virtual bool HasPointConnections() const;

      /// \brief Create an RGB camera and a depth camera.
      /// \return True on success.
      private: bool CreateCameras();

      GZ_UTILS_UNIQUE_IMPL_PTR(dataPtr)
    };
    }
  }
}

#endif
