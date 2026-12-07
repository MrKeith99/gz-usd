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

#include "USDLinks.hh"

#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#pragma push_macro ("__DEPRECATED")
#undef __DEPRECATED
#include <pxr/usd/kind/registry.h>
#include <pxr/usd/usd/modelAPI.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usdGeom/cone.h>
#include <pxr/usd/usdGeom/cube.h>
#include <pxr/usd/usdGeom/cylinder.h>
#include <pxr/usd/usdGeom/gprim.h>
#include <pxr/usd/usdGeom/mesh.h>
#include <pxr/usd/usdGeom/primvarsAPI.h>
#include <pxr/usd/usdGeom/metrics.h>
#include <pxr/usd/usdGeom/sphere.h>
#include <pxr/usd/usdGeom/subset.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include "pxr/usd/usdPhysics/meshCollisionAPI.h"
#include "pxr/usd/usdPhysics/collisionAPI.h"
#include "pxr/usd/usdPhysics/massAPI.h"
#include "pxr/usd/usdPhysics/materialAPI.h"
#include <pxr/usd/usdPhysics/rigidBodyAPI.h>
#include <pxr/usd/usdShade/materialBindingAPI.h>
#pragma pop_macro ("__DEPRECATED")

#include <gz/common/ColladaExporter.hh>
#include <gz/common/Filesystem.hh>
#include <gz/common/Material.hh>
#include <gz/common/Console.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/Util.hh>

#include <gz/math/Inertial.hh>
#include <gz/math/Matrix3.hh>

#include "sdf/Box.hh"
#include "sdf/Collision.hh"
#include "sdf/Cone.hh"
#include "sdf/Cylinder.hh"
#include "sdf/Geometry.hh"
#include "sdf/Link.hh"
#include "sdf/Material.hh"
#include "sdf/Mesh.hh"
#include "sdf/Pbr.hh"
#include "sdf/Sphere.hh"
#include "sdf/Surface.hh"
#include "sdf/Visual.hh"

#include "polygon_helper.hh"

#include "gz/usd/usd_parser/USDTransforms.hh"
#include "gz/usd/UsdError.hh"
#include "../Conversions.hh"

namespace gz
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_USD_VERSION_NAMESPACE {
//
namespace usd
{
//////////////////////////////////////////////////
/// \brief Nearest prim with the rigid body API among _prim and its ancestors
/// \param[in] _prim A prim
/// \return The rigid body prim, or an invalid prim when there is none
static pxr::UsdPrim RigidBodyOf(const pxr::UsdPrim &_prim)
{
  for (pxr::UsdPrim p = _prim; p && !p.IsPseudoRoot(); p = p.GetParent())
  {
    if (p.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
      return p;
  }
  return pxr::UsdPrim();
}

//////////////////////////////////////////////////
/// \brief Volume, first and second moments of a solid (density 1)
struct SolidMoments
{
  double volume{0};
  math::Vector3d first{0, 0, 0};
  /// \brief Covariance about the origin: integral of r r^T
  math::Matrix3d second{math::Matrix3d::Zero};
};

//////////////////////////////////////////////////
/// \brief Add the moments of the tetrahedron (origin, _a, _b, _c), signed by
/// its orientation, so that a closed outward-wound surface sums to its solid
static void AddTetrahedron(const math::Vector3d &_a, const math::Vector3d &_b,
    const math::Vector3d &_c, SolidMoments &_m)
{
  const double det = _a.Dot(_b.Cross(_c));
  _m.volume += det / 6.0;
  _m.first += (_a + _b + _c) * (det / 24.0);
  const std::array<math::Vector3d, 3> v{_a, _b, _c};
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      double sum = 0;
      for (int k = 0; k < 3; ++k)
      {
        for (int l = 0; l < 3; ++l)
          sum += (k == l ? 2.0 : 1.0) * v[k][i] * v[l][j];
      }
      _m.second(i, j) += det / 120.0 * sum;
    }
  }
}

//////////////////////////////////////////////////
/// \brief Moments of the closed triangle surfaces in _subMeshes
static SolidMoments MeshMoments(const std::vector<common::SubMesh> &_subMeshes)
{
  SolidMoments m;
  for (const auto &sub : _subMeshes)
  {
    for (unsigned int i = 0; i + 2 < sub.IndexCount(); i += 3)
    {
      AddTetrahedron(sub.Vertex(sub.Index(i)), sub.Vertex(sub.Index(i + 1)),
          sub.Vertex(sub.Index(i + 2)), m);
    }
  }
  return m;
}

//////////////////////////////////////////////////
/// \brief Whether a triangle soup encloses a volume: with vertices welded by
/// position, every edge is shared by exactly two triangles
static bool IsClosed(const common::SubMesh &_sub)
{
  std::map<std::array<int64_t, 3>, unsigned int> weld;
  std::vector<unsigned int> id(_sub.VertexCount());
  for (unsigned int i = 0; i < _sub.VertexCount(); ++i)
  {
    const auto &v = _sub.Vertex(i);
    const std::array<int64_t, 3> key{std::llround(v.X() * 1e6),
      std::llround(v.Y() * 1e6), std::llround(v.Z() * 1e6)};
    id[i] = weld.emplace(key, static_cast<unsigned int>(weld.size()))
      .first->second;
  }
  std::map<std::pair<unsigned int, unsigned int>, int> edges;
  for (unsigned int i = 0; i + 2 < _sub.IndexCount(); i += 3)
  {
    for (int k = 0; k < 3; ++k)
    {
      unsigned int a = id[_sub.Index(i + k)];
      unsigned int b = id[_sub.Index(i + (k + 1) % 3)];
      if (a == b)
        continue;
      ++edges[{std::min(a, b), std::max(a, b)}];
    }
  }
  for (const auto &e : edges)
  {
    if (e.second != 2)
      return false;
  }
  return !edges.empty();
}

//////////////////////////////////////////////////
/// \brief Inertial of a collider at _mass in its own frame, from its shape:
/// primitive formulas, the mesh when it is closed, else the convex hulls of
/// a convex decomposition of the mesh
/// \return False when the shape gives no volume
static bool ShapeInertial(const pxr::UsdPrim &_prim, double _mass,
    double _metersPerUnit, math::Inertiald &_inertial)
{
  math::MassMatrix3d mm;
  math::Pose3d pose;
  const double s = _metersPerUnit;
  if (_prim.IsA<pxr::UsdGeomSphere>())
  {
    double r = 1;
    pxr::UsdGeomSphere(_prim).GetRadiusAttr().Get(&r);
    if (!mm.SetFromSphere(_mass, r * s))
      return false;
  }
  else if (_prim.IsA<pxr::UsdGeomCube>())
  {
    double size = 2;
    pxr::UsdGeomCube(_prim).GetSizeAttr().Get(&size);
    if (!mm.SetFromBox(_mass, math::Vector3d::One * size * s))
      return false;
  }
  else if (_prim.IsA<pxr::UsdGeomCylinder>())
  {
    double r = 1, h = 2;
    pxr::TfToken axis = pxr::UsdGeomTokens->z;
    pxr::UsdGeomCylinder cyl(_prim);
    cyl.GetRadiusAttr().Get(&r);
    cyl.GetHeightAttr().Get(&h);
    cyl.GetAxisAttr().Get(&axis);
    math::Quaterniond rot;
    if (axis == pxr::UsdGeomTokens->x)
      rot = math::Quaterniond(0, GZ_PI_2, 0);
    else if (axis == pxr::UsdGeomTokens->y)
      rot = math::Quaterniond(-GZ_PI_2, 0, 0);
    if (!mm.SetFromCylinderZ(_mass, h * s, r * s, rot))
      return false;
  }
  else if (_prim.IsA<pxr::UsdGeomMesh>())
  {
    pxr::VtIntArray counts, indices;
    pxr::VtArray<pxr::GfVec3f> points;
    pxr::UsdGeomMesh mesh(_prim);
    mesh.GetFaceVertexCountsAttr().Get(&counts);
    mesh.GetFaceVertexIndicesAttr().Get(&indices);
    mesh.GetPointsAttr().Get(&points);
    common::SubMesh sub;
    sub.SetPrimitiveType(common::SubMesh::TRIANGLES);
    for (const auto &p : points)
      sub.AddVertex(math::Vector3d(p[0], p[1], p[2]) * s);
    size_t start = 0;
    for (int n : counts)
    {
      for (int k = 1; k + 1 < n; ++k)
      {
        sub.AddIndex(indices[start]);
        sub.AddIndex(indices[start + k]);
        sub.AddIndex(indices[start + k + 1]);
      }
      start += n;
    }
    std::vector<common::SubMesh> solids;
    if (IsClosed(sub))
    {
      solids.push_back(sub);
    }
    else
    {
      // An open surface (seams, missing caps) encloses no volume
      solids = common::MeshManager::ConvexDecomposition(sub, 16u);
      gzdbg << "Inertia of the open mesh [" << _prim.GetPath() << "] from "
            << solids.size() << " convex hulls\n";
    }
    SolidMoments m = MeshMoments(solids);
    if (m.volume < 0)
    {
      // inward winding
      m.volume = -m.volume;
      m.first = -m.first;
      m.second = m.second * -1.0;
    }
    if (m.volume <= 1e-12)
      return false;
    const math::Vector3d com = m.first / m.volume;
    // inertia about the origin, shifted to the center of mass
    const double trace = m.second(0, 0) + m.second(1, 1) + m.second(2, 2);
    math::Matrix3d moi = math::Matrix3d::Identity * trace - m.second;
    const math::Matrix3d shift = math::Matrix3d::Identity * com.Dot(com) -
      math::Matrix3d(com.X() * com.X(), com.X() * com.Y(), com.X() * com.Z(),
                     com.Y() * com.X(), com.Y() * com.Y(), com.Y() * com.Z(),
                     com.Z() * com.X(), com.Z() * com.Y(), com.Z() * com.Z());
    moi = (moi - shift * m.volume) * (_mass / m.volume);
    mm.SetMass(_mass);
    mm.SetMoi(moi);
    pose.Pos() = com;
  }
  else
  {
    return false;
  }
  _inertial.SetMassMatrix(mm);
  _inertial.SetPose(pose);
  return true;
}

//////////////////////////////////////////////////
/// \brief Inertial of a rigid body in its frame, summed over the colliders
/// below it (not those of nested rigid bodies) that carry a mass. A collider
/// uses its authored center of mass, diagonal inertia and principal axes,
/// else the inertia of its shape at its mass.
/// \return False when no collider has a mass
static bool CollidersInertial(const pxr::UsdPrim &_body, double _metersPerUnit,
    math::Inertiald &_inertial)
{
  pxr::UsdGeomXformCache cache;
  bool found = false;
  math::Inertiald total;
  const auto range =
    pxr::UsdPrimRange(_body, pxr::UsdTraverseInstanceProxies());
  for (auto it = range.begin(); it != range.end(); ++it)
  {
    const pxr::UsdPrim &p = *it;
    if (p != _body && p.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
    {
      it.PruneChildren();
      continue;
    }
    if (!p.HasAPI<pxr::UsdPhysicsCollisionAPI>() ||
        !p.HasAPI<pxr::UsdPhysicsMassAPI>())
    {
      continue;
    }
    pxr::UsdPhysicsMassAPI massAPI(p);
    float mass = 0;
    massAPI.GetMassAttr().Get(&mass);
    if (mass <= 0)
      continue;

    math::Inertiald local;
    pxr::GfVec3f diag(0, 0, 0);
    massAPI.GetDiagonalInertiaAttr().Get(&diag);
    if (diag[0] > 0 && diag[1] > 0 && diag[2] > 0)
    {
      pxr::GfVec3f com(0, 0, 0);
      pxr::GfQuatf axes(1, 0, 0, 0);
      massAPI.GetCenterOfMassAttr().Get(&com);
      massAPI.GetPrincipalAxesAttr().Get(&axes);
      math::MassMatrix3d mm(mass, math::Vector3d(
        diag[0], diag[1], diag[2]) * _metersPerUnit * _metersPerUnit,
        math::Vector3d::Zero);
      local.SetMassMatrix(mm);
      local.SetPose(math::Pose3d(
        math::Vector3d(com[0], com[1], com[2]) * _metersPerUnit,
        math::Quaterniond(axes.GetReal(), axes.GetImaginary()[0],
          axes.GetImaginary()[1], axes.GetImaginary()[2])));
    }
    else if (!ShapeInertial(p, mass, _metersPerUnit, local))
    {
      gzwarn << "No inertia for the collider [" << p.GetPath()
             << "]: its mass is left out\n";
      continue;
    }

    bool resets = false;
    const pxr::GfMatrix4d rel =
      cache.ComputeRelativeTransform(p, _body, &resets);
    pxr::GfMatrix4d m = rel;
    const pxr::GfMatrix4d rot = m.RemoveScaleShear();
    const pxr::GfQuatd q = rot.ExtractRotationQuat();
    const pxr::GfVec3d t = rel.ExtractTranslation();
    const math::Pose3d toBody(
      math::Vector3d(t[0], t[1], t[2]) * _metersPerUnit,
      math::Quaterniond(q.GetReal(), q.GetImaginary()[0],
        q.GetImaginary()[1], q.GetImaginary()[2]));
    local.SetPose(toBody * local.Pose());
    total = found ? total + local : local;
    found = true;
  }
  if (found)
    _inertial = total;
  return found;
}

//////////////////////////////////////////////////
void GetInertial(
  const pxr::UsdPrim &_prim,
  math::Inertiald &_inertial)
{
  float mass;
  pxr::GfVec3f centerOfMass;
  pxr::GfVec3f diagonalInertia;
  pxr::GfQuatf principalAxes;

  math::MassMatrix3d massMatrix;

  if (_prim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
  {
    // Without a mass of its own, a body has the mass of its colliders
    // (UsdPhysics MassAPI on collision prims, as in SimReady assets)
    float bodyMass = 0;
    pxr::UsdAttribute bodyMassAttr =
      _prim.GetAttribute(pxr::TfToken("physics:mass"));
    if (!bodyMassAttr || !bodyMassAttr.Get(&bodyMass) || bodyMass <= 0)
    {
      if (CollidersInertial(_prim,
          pxr::UsdGeomGetStageMetersPerUnit(_prim.GetStage()), _inertial))
      {
        return;
      }
    }

    if (pxr::UsdAttribute massAttribute =
      _prim.GetAttribute(pxr::TfToken("physics:mass")))
    {
      massAttribute.Get(&mass);

      if (pxr::UsdAttribute centerOfMassAttribute =
        _prim.GetAttribute(pxr::TfToken("physics:centerOfMass")))
      {
        centerOfMassAttribute.Get(&centerOfMass);
      }

      if (pxr::UsdAttribute diagonalInertiaAttribute =
        _prim.GetAttribute(pxr::TfToken("physics:diagonalInertia")))
      {
        diagonalInertiaAttribute.Get(&diagonalInertia);
      }

      if (pxr::UsdAttribute principalAxesAttribute =
        _prim.GetAttribute(pxr::TfToken("physics:principalAxes")))
      {
        principalAxesAttribute.Get(&principalAxes);
      }

      // Added a diagonal inertia to avoid crash with the physics engine
      if (diagonalInertia == pxr::GfVec3f(0, 0, 0))
      {
        diagonalInertia = pxr::GfVec3f(0.0001, 0.0001, 0.0001);
      }

      // Added a mass to avoid crash with the physics engine
      if (mass < 0.0001)
      {
        mass = 0.1;
      }

      massMatrix.SetMass(mass);

      // TODO(ahcorde) Figure out how to use PrincipalMoments and
      // PrincipalAxesOffset: see
      // https://github.com/gazebosim/sdformat/pull/902#discussion_r840905534
      massMatrix.SetDiagonalMoments(
        math::Vector3d(
          diagonalInertia[0],
          diagonalInertia[1],
          diagonalInertia[2]));

      _inertial.SetPose(math::Pose3d(
          math::Vector3d(
            centerOfMass[0], centerOfMass[1], centerOfMass[2]),
          math::Quaterniond(1.0, 0, 0, 0)));

      _inertial.SetMassMatrix(massMatrix);
    }
  }
  else
  {
    auto parent = _prim.GetParent();
    if (parent)
    {
      GetInertial(parent, _inertial);
    }
  }
}

//////////////////////////////////////////////////
/// \brief Material of an exported mesh: the SDF material, with its PBR
/// albedo map as the texture image, which mesh formats carry (a consumer
/// that reads the mesh alone then keeps the texture)
/// \param[in] _material SDF material of the visual
/// \return The mesh material
std::shared_ptr<common::Material> MeshMaterial(const sdf::Material &_material)
{
  auto out = std::make_shared<common::Material>();
  convert(_material, *out);
  const auto *pbr = _material.PbrMaterial();
  const auto *workflow =
    pbr ? pbr->Workflow(sdf::PbrWorkflowType::METAL) : nullptr;
  if (out->TextureImage().empty() && workflow &&
      !workflow->AlbedoMap().empty() &&
      common::exists(workflow->AlbedoMap()))
  {
    out->SetTextureImage(common::absPath(workflow->AlbedoMap()));
  }
  return out;
}

//////////////////////////////////////////////////
/// \brief Export a mesh to COLLADA
/// A textured mesh is exported with its textures, in the exporter's layout
/// (<path>/meshes/<name>.dae and <path>/materials/textures/), so the file
/// carries its texture for any consumer.
/// \param[in] _mesh Mesh to export
/// \param[in] _path Path of the export, without extension
/// \return Path of the COLLADA file
std::string ExportMesh(const common::Mesh &_mesh, const std::string &_path)
{
  bool textured = false;
  for (unsigned int i = 0; i < _mesh.MaterialCount(); ++i)
  {
    const auto material = _mesh.MaterialByIndex(i);
    textured = textured || (material && !material->TextureImage().empty());
  }
  common::ColladaExporter exporter;
  exporter.Export(&_mesh, _path, textured);
  if (textured)
  {
    return common::joinPaths(
      _path, "meshes", common::basename(_path)) + ".dae";
  }
  return _path + ".dae";
}

//////////////////////////////////////////////////
/// \brief Create the directory based on the USD path
/// \param[in] _primPath Reference to the USD prim
/// \return A string with the path
std::string directoryFromUSDPath(const std::string &_primPath)
{
  std::vector<std::string> tokensChild =
    gz::common::split(_primPath, "/");
  std::string directoryMesh;
  if (tokensChild.size() > 1)
  {
    directoryMesh = tokensChild[0];
    for (unsigned int i = 1; i < tokensChild.size() - 1; ++i)
    {
        directoryMesh = gz::common::joinPaths(
          directoryMesh, tokensChild[i+1]);
    }
  }
  return directoryMesh;
}

//////////////////////////////////////////////////
/// \brief Get the material name of the prim
/// \param[in] _prim Reference to the USD prim
/// \return A string with the material name
std::string ParseMaterialName(const pxr::UsdPrim &_prim)
{
  // Materials
  std::string nameMaterial;

  auto bindMaterial = pxr::UsdShadeMaterialBindingAPI(_prim);
  pxr::UsdRelationship directBindingRel =
    bindMaterial.GetDirectBindingRel();

  pxr::SdfPathVector paths;
  directBindingRel.GetTargets(&paths);
  for (const auto & p : paths)
  {
    std::vector<std::string> tokensMaterial =
      gz::common::split(pxr::TfStringify(p), "/");

    if(tokensMaterial.size() > 0)
    {
      nameMaterial = tokensMaterial[tokensMaterial.size() - 1];
    }
  }
  return nameMaterial;
}

//////////////////////////////////////////////////
/// \brief Parse USD mesh subsets
/// \param[in] _prim Reference to the USD prim
/// \param[in] _link Current link
/// \param[in] _subMesh submesh to add the subsets
/// \param[in] _faceTriangles First triangle of each face of _subMesh, and
/// the triangle count at the end
/// \param[in] _meshGeom Mesh geom
/// \param[inout] _scale scale mesh
/// \param[in] _usdData metadata of the USD file
/// \return Number of mesh subsets
int ParseMeshSubGeom(const pxr::UsdPrim &_prim,
  sdf::Link *_link,
  gz::common::SubMesh &_subMesh,
  const std::vector<unsigned int> &_faceTriangles,
  sdf::Mesh &_meshGeom,
  math::Vector3d &_scale,
  const USDData &_usdData)
{
  int numSubMeshes = 0;

  for (const auto & child : _prim.GetChildren())
  {
    if (child.IsA<pxr::UsdGeomSubset>())
    {
      sdf::Visual visSubset;
      std::string nameMaterial = ParseMaterialName(child);
      auto it = _usdData.Materials().find(nameMaterial);
      if (it != _usdData.Materials().end())
      {
        visSubset.SetMaterial(it->second);
      }

      gz::common::Mesh meshSubset;

      numSubMeshes++;

      gz::common::SubMesh subMeshSubset;
      subMeshSubset.SetPrimitiveType(gz::common::SubMesh::TRISTRIPS);
      subMeshSubset.SetName("subgeommesh_" + std::to_string(numSubMeshes));

      if (it != _usdData.Materials().end())
      {
        std::shared_ptr<gz::common::Material> matCommon =
          MeshMaterial(it->second);
        meshSubset.AddMaterial(matCommon);
        subMeshSubset.SetMaterialIndex(meshSubset.MaterialCount() - 1);
      }
      pxr::VtIntArray faceVertexIndices;
      child.GetAttribute(pxr::TfToken("indices")).Get(&faceVertexIndices);

      // The subset lists faces; a face has one triangle per corner past two
      for (const int face : faceVertexIndices)
      {
        if (face < 0 || face + 1 >= static_cast<int>(_faceTriangles.size()))
          continue;
        for (unsigned int t = _faceTriangles[face];
             t < _faceTriangles[face + 1]; ++t)
        {
          subMeshSubset.AddIndex(_subMesh.Index(t * 3));
          subMeshSubset.AddIndex(_subMesh.Index(t * 3 + 1));
          subMeshSubset.AddIndex(_subMesh.Index(t * 3 + 2));
        }
      }

      for (unsigned int i = 0; i < _subMesh.VertexCount(); ++i)
      {
        subMeshSubset.AddVertex(_subMesh.Vertex(i));
      }
      for (unsigned int i = 0; i < _subMesh.NormalCount(); ++i)
      {
        subMeshSubset.AddNormal(_subMesh.Normal(i));
      }
      for (unsigned int i = 0; i < _subMesh.TexCoordCount(); ++i)
      {
        subMeshSubset.AddTexCoord(_subMesh.TexCoord(i));
      }

      meshSubset.AddSubMesh(subMeshSubset);
      sdf::Mesh meshGeomSubset;
      sdf::Geometry geomSubset;
      geomSubset.SetType(sdf::GeometryType::MESH);

      std::string childPathName = pxr::TfStringify(child.GetPath());
      std::string directoryMesh = directoryFromUSDPath(childPathName) +
        childPathName;

      std::string meshFile = gz::common::joinPaths(directoryMesh,
          gz::common::basename(directoryMesh)) + ".dae";
      if (gz::common::createDirectories(directoryMesh))
      {
        meshFile = ExportMesh(meshSubset, gz::common::joinPaths(
          directoryMesh, gz::common::basename(directoryMesh)));
      }
      // The subset's own file; _meshGeom (the whole mesh) is left as is
      sdf::Mesh subsetShape = _meshGeom;
      subsetShape.SetFilePath(meshFile);
      subsetShape.SetUri(meshFile);

      geomSubset.SetMeshShape(subsetShape);
      visSubset.SetName("mesh_subset_" + std::to_string(numSubMeshes));
      visSubset.SetGeom(geomSubset);

      math::Pose3d pose;
      math::Vector3d scale(1, 1, 1);
      std::string linkName = pxr::TfStringify(_prim.GetPath());
      auto found = linkName.find(_link->Name());
      if (found != std::string::npos)
      {
        linkName = linkName.substr(0, found + _link->Name().size());
      }
      GetTransform(child, _usdData, pose, scale, linkName);
      _scale *= scale;
      visSubset.SetRawPose(pose);
      _link->AddVisual(visSubset);
    }
  }
  return numSubMeshes;
}

//////////////////////////////////////////////////
/// \brief Parse USD mesh
/// \param[in] _prim Reference to the USD prim
/// \param[in] _link Current link
/// \param[in] _vis sdf visual
/// \param[in] _geom sdf geom
/// \param[in] _scale scale mesh
/// \param[in] _usdData metadata of the USD file
/// \param[out] _pose The pose of the parsed mesh
/// \return gz::usd::UsdErrors, which is a list of UsdError objects.
///  An empty list means that no errors occurred when parsing the USD mesh
gz::usd::UsdErrors ParseMesh(
  const pxr::UsdPrim &_prim,
  sdf::Link *_link,
  sdf::Visual &_vis,
  sdf::Geometry &_geom,
  math::Vector3d &_scale,
  const USDData &_usdData,
  math::Pose3d &_pose)
{
  gz::usd::UsdErrors errors;

  const std::pair<std::string, std::shared_ptr<USDStage>> data =
    _usdData.FindStage(_prim.GetPath().GetName());

  double metersPerUnit = data.second->MetersPerUnit();

  gz::common::Mesh mesh;
  gz::common::SubMesh subMesh;
  subMesh.SetPrimitiveType(gz::common::SubMesh::TRISTRIPS);
  pxr::VtIntArray faceVertexIndices;
  pxr::VtIntArray faceVertexCounts;
  pxr::VtArray<pxr::GfVec3f> normals;
  pxr::VtArray<pxr::GfVec3f> points;
  pxr::VtArray<pxr::GfVec2f> textCoords;
  _prim.GetAttribute(pxr::TfToken("faceVertexCounts")).Get(&faceVertexCounts);
  _prim.GetAttribute(pxr::TfToken("faceVertexIndices")).Get(&faceVertexIndices);
  _prim.GetAttribute(pxr::TfToken("points")).Get(&points);

  // Texture coordinates and normals with their primvar indices resolved, per
  // point (vertex, varying), per face (uniform) or per face corner
  // (faceVarying, as exported by most DCC tools)
  const pxr::UsdGeomPrimvarsAPI primvars(_prim);
  pxr::UsdGeomPrimvar stPrimvar = primvars.GetPrimvar(pxr::TfToken("st"));
  if (!stPrimvar || !stPrimvar.HasValue())
    stPrimvar = primvars.GetPrimvar(pxr::TfToken("st_0"));
  pxr::TfToken stInterpolation;
  if (stPrimvar && stPrimvar.ComputeFlattened(&textCoords))
    stInterpolation = stPrimvar.GetInterpolation();
  pxr::TfToken normalsInterpolation;
  const pxr::UsdGeomPrimvar normalsPrimvar =
    primvars.GetPrimvar(pxr::TfToken("normals"));
  if (normalsPrimvar && normalsPrimvar.HasValue() &&
      normalsPrimvar.ComputeFlattened(&normals))
  {
    normalsInterpolation = normalsPrimvar.GetInterpolation();
  }
  else if (pxr::UsdGeomMesh(_prim).GetNormalsAttr().Get(&normals))
  {
    normalsInterpolation = pxr::UsdGeomMesh(_prim).GetNormalsInterpolation();
  }

  // Which value of an array a face corner takes, or -1 when the array does
  // not match its interpolation
  const size_t nCorners = faceVertexIndices.size();
  auto valueIndex = [&](const pxr::TfToken &_interpolation, size_t _size,
      size_t _corner, size_t _face) -> int64_t
  {
    if (_interpolation == pxr::UsdGeomTokens->faceVarying &&
        _size == nCorners)
      return static_cast<int64_t>(_corner);
    if (_interpolation == pxr::UsdGeomTokens->uniform &&
        _size == faceVertexCounts.size())
      return static_cast<int64_t>(_face);
    if ((_interpolation == pxr::UsdGeomTokens->vertex ||
         _interpolation == pxr::UsdGeomTokens->varying) &&
        _size == points.size() &&
        faceVertexIndices[_corner] < static_cast<int>(_size))
      return faceVertexIndices[_corner];
    return -1;
  };
  auto perPoint = [&](const pxr::TfToken &_interpolation, size_t _size)
  {
    return (_interpolation == pxr::UsdGeomTokens->vertex ||
            _interpolation == pxr::UsdGeomTokens->varying) &&
           _size == points.size();
  };
  const bool hasST = !textCoords.empty() &&
    valueIndex(stInterpolation, textCoords.size(), 0, 0) >= 0;
  const bool hasNormals = !normals.empty() &&
    valueIndex(normalsInterpolation, normals.size(), 0, 0) >= 0;
  // A vertex per face corner unless every attribute is per point
  const bool perCorner =
    (hasST && !perPoint(stInterpolation, textCoords.size())) ||
    (hasNormals && !perPoint(normalsInterpolation, normals.size()));

  std::vector<unsigned int> indexes;
  errors = PolygonToTriangles(
    faceVertexIndices, faceVertexCounts, indexes);
  if (!errors.empty())
  {
    errors.emplace_back(UsdErrorCode::USD_TO_GZ_USD_POLYGON_PARSING_ERROR,
      "Unable to parse polygon in path [" + pxr::TfStringify(_prim.GetPath())
      + "]");
    return errors;
  }

  // First triangle of each face (fan triangulation, as PolygonToTriangles)
  std::vector<unsigned int> faceTriangles{0};
  for (const int count : faceVertexCounts)
    faceTriangles.push_back(faceTriangles.back() + std::max(count - 2, 0));

  if (perCorner)
  {
    size_t corner = 0;
    for (size_t face = 0; face < faceVertexCounts.size(); ++face)
    {
      const size_t first = corner;
      for (int k = 0; k < faceVertexCounts[face]; ++k, ++corner)
      {
        const auto &point = points[faceVertexIndices[corner]];
        subMesh.AddVertex(
          math::Vector3d(point[0], point[1], point[2]) * metersPerUnit);
        if (hasST)
        {
          const auto &uv = textCoords[valueIndex(
            stInterpolation, textCoords.size(), corner, face)];
          subMesh.AddTexCoord(uv[0], 1 - uv[1]);
        }
        if (hasNormals)
        {
          const auto &n = normals[valueIndex(
            normalsInterpolation, normals.size(), corner, face)];
          subMesh.AddNormal(n[0], n[1], n[2]);
        }
      }
      for (size_t i = first + 2; i < corner; ++i)
      {
        subMesh.AddIndex(static_cast<unsigned int>(first));
        subMesh.AddIndex(static_cast<unsigned int>(i - 1));
        subMesh.AddIndex(static_cast<unsigned int>(i));
      }
    }
  }
  else
  {
    for (unsigned int i = 0; i < indexes.size(); ++i)
    {
      subMesh.AddIndex(indexes[i]);
    }
    for (const auto & point : points)
    {
      math::Vector3d v =
        math::Vector3d(point[0], point[1], point[2]) * metersPerUnit;
      subMesh.AddVertex(v);
    }
    if (hasST)
    {
      for (const auto & textCoord : textCoords)
        subMesh.AddTexCoord(textCoord[0], (1 - textCoord[1]));
    }
    if (hasNormals)
    {
      for (const auto & normal : normals)
        subMesh.AddNormal(normal[0], normal[1], normal[2]);
    }
  }

  sdf::Mesh meshGeom;
  _geom.SetType(sdf::GeometryType::MESH);

  math::Pose3d pose;
  math::Vector3d scale(1, 1, 1);
  std::string linkName = pxr::TfStringify(_prim.GetPath());
  auto found = linkName.find(_link->Name());
  if (found != std::string::npos)
  {
    linkName = linkName.substr(0, found + _link->Name().size());
  }

  size_t nSlash = std::count(linkName.begin(), linkName.end(), '/');
  if (nSlash == 1)
  {
    GetTransform(_prim, _usdData, pose, scale, "/");
  }
  else
  {
    GetTransform(_prim, _usdData, pose, scale, linkName);
  }

  _pose = pose;

  meshGeom.SetScale(scale * _scale);

  std::string primName = pxr::TfStringify(_prim.GetPath());

  std::string directoryMesh = directoryFromUSDPath(primName) + primName;

  int numSubMeshes = ParseMeshSubGeom(
    _prim, _link, subMesh, faceTriangles, meshGeom, _scale, _usdData);

  // Without subsets the whole mesh is the visual, with its material
  if (numSubMeshes == 0)
  {
    std::string nameMaterial = ParseMaterialName(_prim);
    auto it = _usdData.Materials().find(nameMaterial);
    if (it != _usdData.Materials().end())
    {
      _vis.SetMaterial(it->second);
      std::shared_ptr<gz::common::Material> matCommon =
        MeshMaterial(it->second);
      mesh.AddMaterial(matCommon);
      subMesh.SetMaterialIndex(mesh.MaterialCount() - 1);
    }
  }

  // The whole mesh is exported in any case: with subsets it is still the
  // geometry of a collision, which used to get the last subset's file
  mesh.AddSubMesh(subMesh);
  std::string meshFile = gz::common::joinPaths(
      directoryMesh, gz::common::basename(directoryMesh)) + ".dae";
  if (gz::common::createDirectories(directoryMesh))
  {
    meshFile = ExportMesh(mesh, gz::common::joinPaths(
      directoryMesh, gz::common::basename(directoryMesh)));
  }
  meshGeom.SetFilePath(meshFile);
  meshGeom.SetUri(meshFile);
  _geom.SetMeshShape(meshGeom);

  if (numSubMeshes == 0)
  {
    std::string primNameStr = _prim.GetPath().GetName();
    _vis.SetName(primNameStr + "_visual");
    _vis.SetRawPose(pose);
    _vis.SetGeom(_geom);

    _link->AddVisual(_vis);
  }

  return errors;
}

//////////////////////////////////////////////////
/// \brief Parse USD cube
/// \param[in] _prim Reference to the USD prim
/// \param[in] _geom sdf geom
/// \param[in] _scale scale mesh
/// \param[in] _metersPerUnit meter per unit of the stage
void ParseCube(const pxr::UsdPrim &_prim,
  sdf::Geometry &_geom,
  const math::Vector3d &_scale,
  double _metersPerUnit)
{
  double size;
  auto variant_cube = pxr::UsdGeomCube(_prim);
  variant_cube.GetSizeAttr().Get(&size);

  size = size * _metersPerUnit;

  sdf::Box box;
  _geom.SetType(sdf::GeometryType::BOX);
  box.SetSize(math::Vector3d(
    size * _scale.X(),
    size * _scale.Y(),
    size * _scale.Z()));

  _geom.SetBoxShape(box);
}

//////////////////////////////////////////////////
/// \brief Parse USD sphere
/// \param[in] _prim Reference to the USD prim
/// \param[in] _geom sdf geom
/// \param[in] _scale scale mesh
/// \param[in] _metersPerUnit meter per unit of the stage
void ParseSphere(const pxr::UsdPrim &_prim,
  sdf::Geometry &_geom,
  const math::Vector3d &_scale,
  double _metersPerUnit)
{
  double radius;
  auto variant_sphere = pxr::UsdGeomSphere(_prim);
  variant_sphere.GetRadiusAttr().Get(&radius);

  sdf::Sphere s;
  _geom.SetType(sdf::GeometryType::SPHERE);
  s.SetRadius(radius * _metersPerUnit * _scale.X());
  _geom.SetSphereShape(s);
}

//////////////////////////////////////////////////
/// \brief Parse USD cone
/// \param[in] _prim Reference to the USD prim
/// \param[in] _geom sdf geom
/// \param[in] _scale scale mesh
/// \param[in] _metersPerUnit meter per unit of the stage
void ParseCone(
  const pxr::UsdPrim &_prim,
  sdf::Geometry &_geom,
  const math::Vector3d &_scale,
  double _metersPerUnit)
{
  auto variant_cone = pxr::UsdGeomCone(_prim);
  double radius;
  double height;
  variant_cone.GetRadiusAttr().Get(&radius);
  variant_cone.GetHeightAttr().Get(&height);

  sdf::Cone c;
  _geom.SetType(sdf::GeometryType::CONE);

  c.SetRadius(radius * _metersPerUnit * _scale.X());
  c.SetLength(height * _metersPerUnit * _scale.Z());

  _geom.SetConeShape(c);
}

//////////////////////////////////////////////////
/// \brief Parse USD cylinder
/// \param[in] _prim Reference to the USD prim
/// \param[in] _geom sdf geom
/// \param[in] _scale scale mesh
/// \param[in] _metersPerUnit meter per unit of the stage
void ParseCylinder(
  const pxr::UsdPrim &_prim,
  sdf::Geometry &_geom,
  const math::Vector3d &_scale,
  double _metersPerUnit)
{
  auto variant_cylinder = pxr::UsdGeomCylinder(_prim);
  double radius;
  double height;
  variant_cylinder.GetRadiusAttr().Get(&radius);
  variant_cylinder.GetHeightAttr().Get(&height);

  sdf::Cylinder c;
  _geom.SetType(sdf::GeometryType::CYLINDER);

  c.SetRadius(radius * _metersPerUnit * _scale.X());
  c.SetLength(height * _metersPerUnit * _scale.Z());

  _geom.SetCylinderShape(c);
}

//////////////////////////////////////////////////
gz::usd::UsdErrors ParseUSDLinks(
  const pxr::UsdPrim &_prim,
  const std::string &_nameLink,
  std::optional<sdf::Link> &_link,
  const USDData &_usdData,
  math::Vector3d &_scale)
{
  gz::usd::UsdErrors errors;
  const std::string primNameStr = _prim.GetPath().GetName();
  const std::string primPathStr = pxr::TfStringify(_prim.GetPath());
  const std::string primType = _prim.GetPrimTypeInfo().GetTypeName().GetText();

  const std::pair<std::string, std::shared_ptr<USDStage>> data =
    _usdData.FindStage(primNameStr);

  // Is this a new link ?
  if (!_link)
  {
    _link = sdf::Link();
    _link->SetName(gz::common::basename(_nameLink));

    // USD define visual inside other visuals or links
    // This loop allow to find the link for a specific visual
    // For example
    // This visual /ur10_long_suction/shoulder_link/cylinder
    // correponds to the link /ur10_long_suction/wrist_3_link
    // Then we can find the right transformations
    std::string originalPrimName = pxr::TfStringify(_prim.GetPath());
    size_t pos = std::string::npos;
    std::string nameOfLink;
    if ((pos = originalPrimName.find(_link->Name()))!= std::string::npos)
    {
      nameOfLink = originalPrimName.erase(
        pos + _link->Name().length(),
        originalPrimName.length() - (pos + _link->Name().length()));
    }
    pxr::UsdPrim tmpPrim = _prim;
    if (!nameOfLink.empty())
    {
      while (tmpPrim)
      {
        if (pxr::TfStringify(tmpPrim.GetPath()) == nameOfLink)
        {
          break;
        }
        tmpPrim = tmpPrim.GetParent();
      }
    }

    math::Pose3d pose;
    math::Vector3d scale(1, 1, 1);
    GetTransform(tmpPrim, _usdData, pose, scale, "");
    // This is a special case when a geometry is defined in the higher level
    // of the path. we should only set the position if the path at least has
    // more than 1 level.
    // TODO(ahcorde) Review this code and improve this logic
    size_t nSlash = std::count(_nameLink.begin(), _nameLink.end(), '/');
    if (nSlash > 1)
      _link->SetRawPose(pose);
    _scale *= scale;
  }

  // If the schema is a rigid body use this name instead.
  if (_prim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>())
  {
    _link->SetName(gz::common::basename(primPathStr));
  }

  math::Inertiald noneInertial = {{1.0,
            math::Vector3d::One, math::Vector3d::Zero},
            math::Pose3d::Zero};
  const auto inertial = _link->Inertial();
  if (inertial == noneInertial)
  {
    math::Inertiald newInertial;
    GetInertial(_prim, newInertial);
    _link->SetInertial(newInertial);
  }

  sdf::Geometry geom;
  if (_prim.IsA<pxr::UsdGeomSphere>() ||
      _prim.IsA<pxr::UsdGeomCone>() ||
      _prim.IsA<pxr::UsdGeomCylinder>() ||
      _prim.IsA<pxr::UsdGeomCube>() ||
      _prim.IsA<pxr::UsdGeomMesh>() ||
      primType == "Plane")
  {
    sdf::Visual vis;

    auto variant_geom = pxr::UsdGeomGprim(_prim);

    bool collisionEnabled = false;
    if (_prim.HasAPI<pxr::UsdPhysicsCollisionAPI>())
    {
      _prim.GetAttribute(
        pxr::TfToken("physics:collisionEnabled")).Get(&collisionEnabled);
    }

    pxr::TfToken kindOfSchema;
    if(!pxr::UsdModelAPI(_prim).GetKind(&kindOfSchema))
    {
      auto parent = _prim.GetParent();
      pxr::UsdModelAPI(parent).GetKind(&kindOfSchema);
    }

    if ((_prim.HasAPI<pxr::UsdPhysicsRigidBodyAPI>()
      || pxr::KindRegistry::IsA(kindOfSchema, pxr::KindTokens->model)
      || RigidBodyOf(_prim))
      && (!collisionEnabled || _prim.HasAPI<pxr::UsdPhysicsMassAPI>()))
    {
      double metersPerUnit = data.second->MetersPerUnit();

      if (_prim.IsA<pxr::UsdGeomSphere>())
      {
        ParseSphere(_prim, geom, _scale, metersPerUnit);
        vis.SetName("visual_sphere");
        vis.SetGeom(geom);
        _link->AddVisual(vis);
      }
      else if (_prim.IsA<pxr::UsdGeomCone>())
      {
        ParseCone(_prim, geom, _scale, metersPerUnit);
        vis.SetName("visual_cone");
        vis.SetGeom(geom);
        _link->AddVisual(vis);
      }
      else if (_prim.IsA<pxr::UsdGeomCylinder>())
      {
        ParseCylinder(_prim, geom, _scale, metersPerUnit);
        vis.SetName("visual_cylinder");
        vis.SetGeom(geom);
        _link->AddVisual(vis);
      }
      else if (_prim.IsA<pxr::UsdGeomCube>())
      {
        ParseCube(_prim, geom, _scale, metersPerUnit);
        vis.SetName("visual_box");
        vis.SetGeom(geom);
        _link->AddVisual(vis);
      }
      else if (_prim.IsA<pxr::UsdGeomMesh>())
      {
        math::Pose3d poseTmp;
        errors = ParseMesh(
          _prim, &_link.value(), vis, geom, _scale, _usdData, poseTmp);
        if (!errors.empty())
        {
          errors.emplace_back(UsdError(
          gz::usd::UsdErrorCode::GZ_USD_TO_USD_PARSING_ERROR,
            "Error parsing mesh"));
          return errors;
        }
      }
    }

    pxr::TfTokenVector schemasCollision = _prim.GetAppliedSchemas();
    bool physxCollisionAPIenable = false;
    for (const auto & token : schemasCollision)
    {
      if (std::string(token.GetText()) == "PhysxCollisionAPI")
      {
        physxCollisionAPIenable = true;
        break;
      }
    }

    if (collisionEnabled || physxCollisionAPIenable)
    {
      sdf::Collision col;

      // add _collision extension
      std::string collisionName = _prim.GetPath().GetName() + "_collision";
      col.SetName(collisionName);
      sdf::Geometry colGeom;

      math::Pose3d poseCol;
      math::Vector3d scaleCol(1, 1, 1);
      std::string linkName = pxr::TfStringify(_prim.GetPath());
      auto found = linkName.find(_link->Name());
      if (found != std::string::npos)
      {
        linkName = linkName.substr(0, found + _link->Name().size());
      }
      GetTransform(_prim, _usdData, poseCol, scaleCol, linkName);

      scaleCol *= _scale;

      double metersPerUnit = data.second->MetersPerUnit();

      if (_prim.IsA<pxr::UsdGeomSphere>())
      {
        ParseSphere(_prim, colGeom, scaleCol, metersPerUnit);
        col.SetGeom(colGeom);
        col.SetRawPose(poseCol);
      }
      else if (_prim.IsA<pxr::UsdGeomCone>())
      {
        ParseCone(_prim, colGeom, scaleCol, metersPerUnit);
        col.SetGeom(colGeom);
        col.SetRawPose(poseCol);
      }
      else if (_prim.IsA<pxr::UsdGeomCylinder>())
      {
        ParseCylinder(_prim, colGeom, scaleCol, metersPerUnit);
        col.SetGeom(colGeom);
        col.SetRawPose(poseCol);
      }
      else if (_prim.IsA<pxr::UsdGeomCube>())
      {
        ParseCube(_prim, colGeom, scaleCol, metersPerUnit);
        col.SetGeom(colGeom);
        col.SetRawPose(poseCol);
      }
      else if (_prim.IsA<pxr::UsdGeomMesh>())
      {
        sdf::Visual visTmp;
        math::Pose3d poseTmp;
        errors = ParseMesh(
          _prim, &_link.value(), visTmp, colGeom, scaleCol, _usdData, poseTmp);
        if (!errors.empty())
        {
          errors.emplace_back(UsdError(
          gz::usd::UsdErrorCode::GZ_USD_TO_USD_PARSING_ERROR,
            "Error parsing mesh"));
          return errors;
        }
        col.SetRawPose(poseTmp);
        // UsdPhysics mesh approximation of a dynamic collider: gz-sim builds
        // the same convex shapes (a triangle mesh is not a dynamic collider
        // in PhysX either)
        pxr::TfToken approximation;
        if (_prim.HasAPI<pxr::UsdPhysicsMeshCollisionAPI>() &&
            RigidBodyOf(_prim) &&
            pxr::UsdPhysicsMeshCollisionAPI(_prim).GetApproximationAttr().Get(
              &approximation) && colGeom.MeshShape())
        {
          sdf::Mesh meshShape = *colGeom.MeshShape();
          if (approximation == pxr::UsdPhysicsTokens->convexHull)
          {
            meshShape.SetOptimization(sdf::MeshOptimization::CONVEX_HULL);
          }
          else if (approximation ==
                     pxr::UsdPhysicsTokens->convexDecomposition ||
                   approximation == pxr::TfToken("sdf"))
          {
            meshShape.SetOptimization(
              sdf::MeshOptimization::CONVEX_DECOMPOSITION);
          }
          colGeom.SetMeshShape(meshShape);
        }
        col.SetGeom(colGeom);
      }
      else if (primType == "Plane")
      {
        sdf::Plane plane;
        colGeom.SetType(sdf::GeometryType::PLANE);
        plane.SetSize(math::Vector2d(100, 100));
        colGeom.SetPlaneShape(plane);

        math::Pose3d pose;
        math::Vector3d scale(1, 1, 1);
        GetTransform(
          _prim, _usdData, pose, scale, pxr::TfStringify(_prim.GetPath()));
        col.SetRawPose(pose);
        col.SetGeom(colGeom);
      }

      // Friction of the bound UsdPhysics material (ODE and Bullet): the
      // dynamic coefficient, as sdf2usd writes ODE mu to both coefficients
      const pxr::UsdShadeMaterial physicsMaterial =
        pxr::UsdShadeMaterialBindingAPI(_prim).ComputeBoundMaterial(
          pxr::TfToken("physics"));
      if (physicsMaterial &&
          physicsMaterial.GetPrim().HasAPI<pxr::UsdPhysicsMaterialAPI>())
      {
        float mu = 0;
        if (pxr::UsdPhysicsMaterialAPI(physicsMaterial.GetPrim())
              .GetDynamicFrictionAttr().Get(&mu))
        {
          sdf::ODE ode;
          ode.SetMu(mu);
          ode.SetMu2(mu);
          sdf::BulletFriction bullet;
          bullet.SetFriction(mu);
          bullet.SetFriction2(mu);
          sdf::Friction friction;
          friction.SetODE(ode);
          friction.SetBulletFriction(bullet);
          sdf::Surface surface;
          surface.SetFriction(friction);
          col.SetSurface(surface);
        }
      }

      _link->AddCollision(col);
    }

  }
  return errors;
}
}
}
}
