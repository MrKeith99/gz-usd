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
#include <set>
#include <string>

#include <gtest/gtest.h>

#include <gz/common/Filesystem.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/TempDirectory.hh>
#include <gz/common/Util.hh>

#include <gz/utils/ExtraTestMacros.hh>

#include "gz/usd/config.hh"

#include "sdf/Collision.hh"
#include "sdf/Geometry.hh"
#include "sdf/Light.hh"
#include "sdf/Link.hh"
#include "sdf/Mesh.hh"
#include "sdf/Model.hh"
#include "sdf/Root.hh"
#include "sdf/Surface.hh"
#include "sdf/Visual.hh"
#include "sdf/World.hh"
#include "test_config.h"
#include "test_utils.hh"

#ifdef _WIN32
  #define popen  _popen
  #define pclose _pclose
#endif

static std::string usd2sdfCommand()
{
  return gz::common::joinPaths(std::string(PROJECT_BINARY_DIR), "bin",
      "usd2sdf");
}

/////////////////////////////////////////////////
std::string custom_exec_str(std::string _cmd)
{
  _cmd += " 2>&1";
  FILE *pipe = popen(_cmd.c_str(), "r");

  if (!pipe)
    return "ERROR";

  char buffer[128];
  std::string result = "";

  while (!feof(pipe))
  {
    if (fgets(buffer, 128, pipe) != NULL)
      result += buffer;
  }

  pclose(pipe);
  return result;
}

/////////////////////////////////////////////////
TEST(version_cmd, GZ_UTILS_TEST_DISABLED_ON_WIN32(SDF))
{
  std::string output =
    custom_exec_str(usd2sdfCommand() + " --version");
  EXPECT_EQ(output, std::string(GZ_USD_VERSION_FULL) + "\n");
}

/////////////////////////////////////////////////
TEST(check_cmd, GZ_UTILS_TEST_DISABLED_ON_WIN32(SDF))
{
  const auto tmp = gz::common::createTempDirectory("usd",
      gz::common::tempDirectoryPath());

  auto systemPaths = gz::common::systemPaths();
  systemPaths->AddFilePaths(gz::common::joinPaths(
    gz::testing::TestFile("usd"), "materials", "textures"));
  // Check a good SDF file
  {
    const std::string path = gz::testing::TestFile("usd", "upAxisZ.usda");
    const auto outputSdfFilePath =
      gz::common::joinPaths(tmp, "upAxisZ.sdf");
    EXPECT_FALSE(gz::common::isFile(outputSdfFilePath));
    const std::string output =
      custom_exec_str(usd2sdfCommand() + " " + path + " " + outputSdfFilePath);

    // make sure that a sdf file was generated
    ASSERT_TRUE(gz::common::isFile(outputSdfFilePath)) << output;

    // check the contents of the generated SDF file
    sdf::Root root;
    const auto errors = root.Load(outputSdfFilePath);
    EXPECT_TRUE(errors.empty());

    // check the value of the gravity element
    ASSERT_EQ(1u, root.WorldCount());
    const auto world = root.WorldByIndex(0u);
    ASSERT_NE(nullptr, world);
    EXPECT_DOUBLE_EQ(0.0, world->Gravity()[0]);
    EXPECT_DOUBLE_EQ(0.0, world->Gravity()[1]);
    EXPECT_FLOAT_EQ(-0.098f, world->Gravity()[2]);

    auto plugins = world->Plugins();
    EXPECT_EQ(4u, plugins.size());
    EXPECT_EQ("gz::sim::systems::Physics", plugins[0].Name());
    EXPECT_EQ("gz-sim-physics-system", plugins[0].Filename());

    EXPECT_EQ("gz::sim::systems::Sensors", plugins[1].Name());
    EXPECT_EQ("gz-sim-sensors-system", plugins[1].Filename());

    EXPECT_EQ("gz::sim::systems::UserCommands", plugins[2].Name());
    EXPECT_EQ("gz-sim-user-commands-system", plugins[2].Filename());

    EXPECT_EQ("gz::sim::systems::SceneBroadcaster", plugins[3].Name());
    EXPECT_EQ(
      "gz-sim-scene-broadcaster-system", plugins[3].Filename());

    // the world should have lights attached to it
    std::set<std::string> savedLightNames;
    for (unsigned int i = 0; i < world->LightCount(); ++i)
      savedLightNames.insert(world->LightByIndex(i)->Name());
    EXPECT_EQ(3u, savedLightNames.size());

    EXPECT_NE(savedLightNames.end(), savedLightNames.find("defaultLight"));
    EXPECT_NE(savedLightNames.end(), savedLightNames.find("diskLight"));
    EXPECT_NE(savedLightNames.end(), savedLightNames.find("sun"));

    // make sure all models in the USD file were correctly parsed to SDF
    std::set<std::string> savedModelNames;
    for (unsigned int i = 0; i < world->ModelCount(); ++i)
      savedModelNames.insert(world->ModelByIndex(i)->Name());
    EXPECT_EQ(6u, savedModelNames.size());

    EXPECT_NE(savedModelNames.end(), savedModelNames.find("ground_plane"));
    EXPECT_NE(savedModelNames.end(), savedModelNames.find("box"));
    EXPECT_NE(savedModelNames.end(), savedModelNames.find("cylinder"));
    EXPECT_NE(savedModelNames.end(), savedModelNames.find("sphere"));
    EXPECT_NE(savedModelNames.end(), savedModelNames.find("capsule"));
    EXPECT_NE(savedModelNames.end(), savedModelNames.find("ellipsoid"));

    // check for static/non-static models
    ASSERT_NE(nullptr, world->ModelByName("ground_plane"));
    EXPECT_TRUE(world->ModelByName("ground_plane")->Static());
    ASSERT_NE(nullptr, world->ModelByName("box"));
    EXPECT_FALSE(world->ModelByName("box")->Static());

    // Check that models have the right links.
    // If a link should have a light attached to it, check that as well
    std::function<void(const std::string &, const std::string &,
        const std::string &)> checkLink =
      [&world](const std::string &_modelName, const std::string &_linkName,
          const std::string &_lightLinkName)
      {
        const auto modelPtr = world->ModelByName(_modelName);
        ASSERT_NE(nullptr, modelPtr);
        EXPECT_EQ(1u, modelPtr->LinkCount());
        const auto modelLink = modelPtr->LinkByName(_linkName);
        ASSERT_NE(nullptr, modelLink);

        if (!_lightLinkName.empty())
          EXPECT_NE(nullptr, modelLink->LightByName(_lightLinkName));
        else
          EXPECT_EQ(0u, modelLink->LightCount());
      };
    checkLink("ground_plane", "link", "");
    checkLink("box", "box_link", "boxModelLight");
    checkLink("cylinder", "cylinder_link", "");
    checkLink("sphere", "sphere_link", "");
    checkLink("capsule", "capsule_link", "");
    checkLink("ellipsoid", "ellipsoid_link", "");
  }
}

/////////////////////////////////////////////////
// A rigid body below the model prim with its mass on the colliders, as in
// NVIDIA SimReady packages
TEST(check_cmd, GZ_UTILS_TEST_DISABLED_ON_WIN32(NestedRigidBody))
{
  const auto tmp = gz::common::createTempDirectory("usd",
      gz::common::tempDirectoryPath());
  const std::string path =
    gz::testing::TestFile("usd", "nested_rigid_body.usda");
  const auto outputSdfFilePath =
    gz::common::joinPaths(tmp, "nested_rigid_body.sdf");
  const std::string output = custom_exec_str(
    "cd " + tmp + " && " + usd2sdfCommand() + " " + path + " " +
    outputSdfFilePath);
  ASSERT_TRUE(gz::common::isFile(outputSdfFilePath)) << output;

  sdf::Root root;
  const auto errors = root.Load(outputSdfFilePath);
  EXPECT_TRUE(errors.empty()) << errors;
  ASSERT_EQ(1u, root.WorldCount());
  const auto world = root.WorldByIndex(0u);

  // The link is the rigid body prim, at its pose, and makes the model dynamic.
  // The instanced collider is part of it; the grasp curve adds no link.
  const auto model = world->ModelByName("asset");
  ASSERT_NE(nullptr, model);
  EXPECT_FALSE(model->Static());
  ASSERT_EQ(1u, model->LinkCount());
  const auto link = model->LinkByName("body");
  ASSERT_NE(nullptr, link) << model->LinkByIndex(0)->Name();
  EXPECT_EQ(gz::math::Pose3d(0, 0, 0.5, 0, 0, 0), link->RawPose());
  EXPECT_EQ(2u, link->VisualCount());
  ASSERT_EQ(2u, link->CollisionCount());

  // Face-varying texture coordinates: a vertex per face corner, each with
  // its coordinate (8 shared points would leave 24 coordinates unmatched)
  const auto handle = link->VisualByName("handle_mesh_visual");
  ASSERT_NE(nullptr, handle);
  ASSERT_NE(nullptr, handle->Geom()->MeshShape());
  const std::string handleMesh = gz::common::joinPaths(
    tmp, handle->Geom()->MeshShape()->Uri());
  const gz::common::Mesh *mesh =
    gz::common::MeshManager::Instance()->Load(handleMesh);
  ASSERT_NE(nullptr, mesh) << handleMesh;
  ASSERT_EQ(1u, mesh->SubMeshCount());
  const auto sub = mesh->SubMeshByIndex(0).lock();
  EXPECT_GT(sub->VertexCount(), 8u);
  EXPECT_EQ(sub->VertexCount(), sub->TexCoordCount());
  EXPECT_EQ(12u, sub->IndexCount() / 3);

  // physics:approximation convexHull of a dynamic collider
  const auto box = link->CollisionByName("box_collision");
  ASSERT_NE(nullptr, box);
  ASSERT_NE(nullptr, box->Geom()->MeshShape());
  EXPECT_EQ(sdf::MeshOptimization::CONVEX_HULL,
      box->Geom()->MeshShape()->Optimization());

  // dynamic friction of the bound physics material
  ASSERT_NE(nullptr, box->Surface());
  ASSERT_NE(nullptr, box->Surface()->Friction());
  ASSERT_NE(nullptr, box->Surface()->Friction()->ODE());
  EXPECT_NEAR(0.7, box->Surface()->Friction()->ODE()->Mu(), 1e-6);
  EXPECT_NEAR(0.7, box->Surface()->Friction()->ODE()->Mu2(), 1e-6);

  // Mass of both colliders: the box's inertia from its closed mesh (2 kg,
  // 0.2 x 0.4 x 0.6 m at (0.1, 0, 0)), the handle's as authored (1 kg at
  // (0, 0.3, 0)), summed about the center of mass
  const auto &inertial = link->Inertial();
  EXPECT_NEAR(3.0, inertial.MassMatrix().Mass(), 1e-6);
  EXPECT_TRUE(inertial.Pose().Pos().Equal(
    gz::math::Vector3d(0.2 / 3, 0.1, 0), 1e-6)) << inertial.Pose();
  const gz::math::Matrix3d moi = inertial.Moi();
  EXPECT_NEAR(0.156667, moi(0, 0), 1e-5);
  EXPECT_NEAR(0.093333, moi(1, 1), 1e-5);
  EXPECT_NEAR(0.13, moi(2, 2), 1e-5);
  EXPECT_NEAR(0.02, moi(0, 1), 1e-5);
  EXPECT_NEAR(0.0, moi(0, 2), 1e-5);
  EXPECT_NEAR(0.0, moi(1, 2), 1e-5);

  // An open surface: inertia of its convex decomposition, close to the
  // solid cube's m a^2 / 6
  const auto seamModel = world->ModelByName("open_asset");
  ASSERT_NE(nullptr, seamModel);
  EXPECT_FALSE(seamModel->Static());
  const auto seamLink = seamModel->LinkByName("seam_box");
  ASSERT_NE(nullptr, seamLink);
  const auto &seam = seamLink->Inertial();
  EXPECT_NEAR(1.0, seam.MassMatrix().Mass(), 1e-6);
  for (int i = 0; i < 3; ++i)
    EXPECT_NEAR(0.04 / 6, seam.Moi()(i, i), 0.04 / 6 * 0.1) << i;
}
