/*
 * Copyright 2026 Open Source Robotics Foundation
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

#include <string>

#include <gtest/gtest.h>

// TODO(ahcorde) this is to remove deprecated "warnings" in usd, these warnings
// are reported using #pragma message so normal diagnostic flags cannot remove
// them. This workaround requires this block to be used whenever usd is
// included.
#pragma push_macro ("__DEPRECATED")
#undef __DEPRECATED
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdShade/materialBindingAPI.h>
#pragma pop_macro ("__DEPRECATED")

#include "gz/usd/sdf_parser/World.hh"
#include "sdf/Root.hh"
#include "../sdf_parser/Collision.hh"

/////////////////////////////////////////////////
// Build a world with one box collision with the given surface values and
// return the physics material bound to the collision geometry.
static pxr::UsdPrim ParseCollisionMaterial(
    pxr::UsdStageRefPtr &_stage, double _mu, double _mu2,
    const std::string &_bounce)
{
  const std::string sdfStr =
    "<sdf version='1.8'><world name='w'><model name='m'>"
    "<link name='l'><collision name='c'>"
    "<geometry><box><size>1 1 1</size></box></geometry>"
    "<surface>" + _bounce + "<friction><ode><mu>" + std::to_string(_mu) +
    "</mu><mu2>" + std::to_string(_mu2) + "</mu2></ode></friction></surface>"
    "</collision></link></model></world></sdf>";

  sdf::Root root;
  auto errors = root.LoadSdfString(sdfStr);
  EXPECT_TRUE(errors.empty());
  EXPECT_EQ(1u, root.WorldCount());
  auto usdErrors =
    gz::usd::ParseSdfWorld(*root.WorldByIndex(0u), _stage, "/w");
  EXPECT_TRUE(usdErrors.empty());

  auto geomPrim = _stage->GetPrimAtPath(pxr::SdfPath("/w/m/l/c/geometry"));
  EXPECT_TRUE(geomPrim);
  auto rel = geomPrim.GetRelationship(pxr::TfToken("material:binding"));
  pxr::SdfPathVector paths;
  rel.GetTargets(&paths);
  EXPECT_EQ(1u, paths.size());
  return paths.empty() ? pxr::UsdPrim() : _stage->GetPrimAtPath(paths[0]);
}

/////////////////////////////////////////////////
static float GetFloat(const pxr::UsdPrim &_prim, const char *_name)
{
  float value = -1.0f;
  EXPECT_TRUE(_prim.GetAttribute(pxr::TfToken(_name)).Get(&value)) << _name;
  return value;
}

/////////////////////////////////////////////////
TEST(UsdCollision, Restitution)
{
  auto stage = pxr::UsdStage::CreateInMemory();
  auto prim = ParseCollisionMaterial(stage, 0.4, 0.9,
    "<bounce><restitution_coefficient>0.3</restitution_coefficient></bounce>");
  ASSERT_TRUE(prim);
  EXPECT_FLOAT_EQ(0.3f, GetFloat(prim, "physics:restitution"));
  // Both frictions come from mu, mu2 is ignored
  EXPECT_FLOAT_EQ(0.4f, GetFloat(prim, "physics:staticFriction"));
  EXPECT_FLOAT_EQ(0.4f, GetFloat(prim, "physics:dynamicFriction"));

  // Restitution defaults to 0 without a bounce element
  auto stage2 = pxr::UsdStage::CreateInMemory();
  auto prim2 = ParseCollisionMaterial(stage2, 0.5, 0.9, "");
  ASSERT_TRUE(prim2);
  EXPECT_FLOAT_EQ(0.0f, GetFloat(prim2, "physics:restitution"));
}

/////////////////////////////////////////////////
TEST(UsdCollision, MaxFriction)
{
  // Default maximum is 0.5
  auto stage = pxr::UsdStage::CreateInMemory();
  auto prim = ParseCollisionMaterial(stage, 100, 50, "");
  ASSERT_TRUE(prim);
  EXPECT_FLOAT_EQ(0.5f, GetFloat(prim, "physics:staticFriction"));
  EXPECT_FLOAT_EQ(0.5f, GetFloat(prim, "physics:dynamicFriction"));

  gz::usd::SetMaxFriction(2.5);
  auto stage2 = pxr::UsdStage::CreateInMemory();
  auto prim2 = ParseCollisionMaterial(stage2, 100, 50, "");
  ASSERT_TRUE(prim2);
  EXPECT_FLOAT_EQ(2.5f, GetFloat(prim2, "physics:staticFriction"));
  EXPECT_FLOAT_EQ(2.5f, GetFloat(prim2, "physics:dynamicFriction"));

  // Values below the maximum are kept
  auto stage3 = pxr::UsdStage::CreateInMemory();
  auto prim3 = ParseCollisionMaterial(stage3, 0.4, 50, "");
  ASSERT_TRUE(prim3);
  EXPECT_FLOAT_EQ(0.4f, GetFloat(prim3, "physics:dynamicFriction"));
  gz::usd::SetMaxFriction(0.5);
}
