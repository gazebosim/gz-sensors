/*
 * Copyright (C) 2017 Open Source Robotics Foundation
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
#ifndef GZ_SENSORS_CAMERASENSOR_HH_
#define GZ_SENSORS_CAMERASENSOR_HH_

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/msgs/image.pb.h>

#include <sdf/sdf.hh>

#include <gz/utils/ImplPtr.hh>

// TODO(louise) Remove these pragmas once gz-rendering is disabling the
// warnings
#ifdef _WIN32
#pragma warning(push)
#pragma warning(disable: 4251)
#endif
#include <gz/rendering/Camera.hh>
#ifdef _WIN32
#pragma warning(pop)
#endif

#include "gz/sensors/camera/Export.hh"
#include "gz/sensors/config.hh"
#include "gz/sensors/Export.hh"
#include "gz/sensors/RenderingSensor.hh"

namespace gz
{
  namespace sensors
  {
    // Inline bracket to help doxygen filtering.
    inline namespace GZ_SENSORS_VERSION_NAMESPACE {
    //


    /// \brief Camera Sensor Class
    ///
    ///   This class creates images from a Gazebo Rendering scene. The scene
    ///   must be created in advance and given to Manager::Init().
    ///   It offers both a gz-transport interface and a direct C++ API
    ///   to access the image data. The API works by setting a callback to be
    ///   called with image data.
    class GZ_SENSORS_CAMERA_VISIBLE CameraSensor : public RenderingSensor
    {
      /// \brief constructor
      public: CameraSensor();

      /// \brief destructor
      public: virtual ~CameraSensor();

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

      using Sensor::Update;

      /// \brief Force the sensor to generate data
      /// \param[in] _now The current time
      /// \return true if the update was successfull
      public: virtual bool Update(
        const std::chrono::steady_clock::duration &_now) override;

      /// \brief Set a callback to be called when image frame data is
      /// generated.
      /// \param[in] _callback This callback will be called every time the
      /// camera produces image data. The Update function will be blocked
      /// while the callbacks are executed.
      /// \remark Do not block inside of the callback.
      /// \return A connection pointer that must remain in scope. When the
      /// connection pointer falls out of scope, the connection is broken.
      public: gz::common::ConnectionPtr ConnectImageCallback(
                  std::function<
                  void(const gz::msgs::Image &)> _callback);

      /// \brief Edit the image header before CameraSensor::Update publishes
      /// the frame and calls the image callbacks.
      ///
      /// The header already contains the simulation time, frame ID and
      /// sequence number. For example, use the time to attach a matching
      /// camera pose. If a callback throws, its edits are discarded.
      /// Registering a header callback alone does not trigger rendering.
      /// \param[in] _callback Called synchronously during Update. Do not
      /// block, call Update or SetScene, or retain the header reference.
      /// \return Keep this connection alive to receive callbacks. Connect
      /// and disconnect between updates.
      public: gz::common::ConnectionPtr ConnectImageHeaderCallback(
                  std::function<void(gz::msgs::Header &)> _callback);

      /// \brief Set the rendering scene.
      /// \param[in] _scene Pointer to the scene
      public: virtual void SetScene(
                  gz::rendering::ScenePtr _scene) override;

      /// \brief Get image width.
      /// \return width of the image
      public: virtual unsigned int ImageWidth() const;

      /// \brief Get image height.
      /// \return height of the image
      public: virtual unsigned int ImageHeight() const;

      /// \brief Get pointer to rendering camera object.
      /// \return Camera in Gazebo Rendering.
      public: virtual rendering::CameraPtr RenderingCamera() const;

      /// \brief Set the camera info topic.
      /// \param[in] _topic Topic sensor publishes camera info data to.
      /// \return True if a valid topic was set.
      public: bool SetInfoTopic(const std::string &_topic);

      /// \brief Topic where camera info is published.
      /// \return Camera info topic.
      public: const std::string& InfoTopic() const;

      /// \brief Set baseline for stereo cameras. This is used to populate the
      /// projection matrix in the camera info message.
      /// \param[in] _baseline The distance from the 1st camera, in meters.
      public: void SetBaseline(double _baseline);

      /// \brief Get baseline for stereo cameras.
      /// \return The distance from the 1st camera, in meters.
      public: double Baseline() const;

      // Documentation inherited.
      public: virtual bool HasConnections() const override;

      /// \brief Check if there are any image subscribers
      /// \return True if there are image subscribers, false otherwise
      public: virtual bool HasImageConnections() const;

      /// \brief Check if there are any info subscribers
      /// \return True if there are info subscribers, false otherwise
      public: virtual bool HasInfoConnections() const;

      /// \brief Get the camera optical frame
      /// \return The camera optical frame
      public: const std::string& OpticalFrameId() const;

      /// \brief Set camera lens intrinsics and projection based on
      /// values from SDF. If the camera SDF does not contain intrinsic or
      /// projection parameters, the camera will not be updated. Instead, the
      /// camera SDF will be updated with intrinsic and projection values
      /// computed manually from current camera intrinsic properties.
      /// \param[in] _camera Camera to set intrinsic and projection params.
      /// \param[in,out] _cameraSdf Camera sdf with intrinisc and projection
      /// parameters.
      public: void UpdateLensIntrinsicsAndProjection(
          rendering::CameraPtr _camera, sdf::Camera &_cameraSdf);

      /// \brief Advertise camera info topic.
      /// \return True if successful.
      protected: bool AdvertiseInfo();

      /// \brief Advertise camera info topic.
      /// This version takes a string that allows one to override the
      /// camera_info topic.
      /// \param[in] _topic The topic on which camera info is to be published.
      /// \return True if successful.
      protected: bool AdvertiseInfo(const std::string &_topic);

      /// \brief Populate camera info message.
      /// \param[in] _cameraSdf Pointer to SDF object containing camera
      /// information.
      protected: void PopulateInfo(const sdf::Camera *_cameraSdf);

      /// \brief Set the distortion model and coefficients of the camera info
      /// message. Call after PopulateInfo().
      /// \param[in] _model Distortion model.
      /// \param[in] _k Distortion coefficients, see msgs::CameraInfo.
      protected: void SetInfoDistortion(
          msgs::CameraInfo::Distortion::DistortionModelType _model,
          const std::vector<double> &_k);

      /// \brief Publish camera info message.
      /// \param[in] _now The current time
      protected: void PublishInfo(
        const std::chrono::steady_clock::duration &_now);

      /// \brief Create a camera in a scene
      /// \return True on success.
      private: bool CreateCamera();

      /// \brief Callback that is triggered when the scene changes on
      /// the Manager.
      /// \param[in] _scene Pointer to the new scene.
      private: void OnSceneChange(gz::rendering::ScenePtr /*_scene*/);

      GZ_UTILS_UNIQUE_IMPL_PTR(dataPtr)
    };
    }
  }
}

#endif
