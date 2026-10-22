/*
 * Copyright (C) 2022 Open Source Robotics Foundation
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

#ifndef GZ_USD_USD_GZ_USD_PARSER_COLLISION_HH_
#define GZ_USD_USD_GZ_USD_PARSER_COLLISION_HH_

#include <string>

// TODO(adlarkin) this is to remove deprecated "warnings" in usd, these warnings
// are reported using #pragma message so normal diagnostic flags cannot remove
// them. This workaround requires this block to be used whenever usd is
// included.
#pragma push_macro ("__DEPRECATED")
#undef __DEPRECATED
#include <pxr/usd/usd/stage.h>
#pragma pop_macro ("__DEPRECATED")

#include "sdf/Collision.hh"
#include <gz/usd/config.hh>
#include "gz/usd/UsdError.hh"

namespace gz
{
  // Inline bracket to help doxygen filtering.
  inline namespace GZ_USD_VERSION_NAMESPACE {
  //
  namespace usd
  {
    /// \brief Set the maximum friction coefficient exported to USD. Larger
    /// values, e.g. ODE's "no slip" mu=100, are clamped to it.
    /// \param[in] _maxFriction Maximum friction. 0.5 by default, the friction
    /// of Isaac Lab's default ground plane.
    void GZ_USD_VISIBLE SetMaxFriction(double _maxFriction);

    /// \brief Parse an SDF collision into a USD stage.
    /// \param[in] _collision The SDF collision to parse.
    /// \param[in] _stage The stage that should contain the USD representation
    /// of _collision.
    /// \param[in] _path The USD path of the parsed collision in _stage,
    /// which must be a valid USD path.
    /// \param[in] _rigidBody Whether the collision belongs to a rigid body
    /// (i.e., non-static). Mesh collisions of rigid bodies use a convex
    /// decomposition, while static ones keep the exact mesh.
    /// \return gz::usd::UsdErrors, which is a vector of UsdError objects.
    /// Each UsdError includes an error code and message. An empty vector
    /// indicates no error.
    gz::usd::UsdErrors ParseSdfCollision(
        const sdf::Collision &_collision,
        pxr::UsdStageRefPtr &_stage,
        const std::string &_path,
        bool _rigidBody);
  }
  }
}

#endif
