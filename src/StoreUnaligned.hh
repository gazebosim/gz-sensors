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

#ifndef GZ_SENSORS_STOREUNALIGNED_HH_
#define GZ_SENSORS_STOREUNALIGNED_HH_

#include <cstring>
#include <type_traits>

#include "gz/sensors/config.hh"

namespace gz
{
  namespace sensors
  {
    // Inline bracket to help doxygen filtering.
    inline namespace GZ_SENSORS_VERSION_NAMESPACE {
    //
    /// \brief Write a value into a packed buffer, such as the data of a
    /// msgs::PointCloudPacked that is not memory aligned. A field may sit at
    /// any address there, so a plain store through a cast pointer would be
    /// undefined behaviour.
    /// \param[out] _dst Address to write to. It doesn't need to be aligned.
    /// \param[in] _value Value to write.
    template <typename T>
    void StoreUnaligned(char *_dst, T _value)
    {
      static_assert(std::is_trivially_copyable_v<T>);
      std::memcpy(_dst, &_value, sizeof(T));
    }
    }
  }
}
#endif
