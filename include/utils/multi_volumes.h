// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <vector>

/* This file contains code to help fixing up and changing layers that are built from multiple volumes. */
namespace curaengine
{

class Mesh;
class Slicer;

void carveMultipleVolumes(std::vector<Slicer*>& meshes);

/*!
 * Expand each layer a bit and then keep the extra overlapping parts that overlap with other volumes.
 * This generates some overlap in dual extrusion, for better bonding in touching parts.
 */
void generateMultipleVolumesOverlap(std::vector<Slicer*>& meshes);

namespace utils::multi_volumes
{
/*!
 * Carve all cutting meshes.
 *
 * Make a cutting mesh limited to within the volume of all other meshes
 * and carve this volume from those meshes.
 *
 * Don't carve other cutting meshes.
 *
 * Cutting meshes that have an extruder become regular meshes, unless they only remove a part of the other meshes.
 *
 * \warning Overlapping cutting meshes result in overlapping volumes. \ref carveMultipleVolumes still needs to be called
 *
 * \param[in,out] volumes The outline data of each mesh
 * \param meshes The meshes which contain the settings for each volume
 */
void carveCuttingMeshes(std::vector<Slicer*>& volumes, std::vector<Mesh>& meshes);
} // namespace utils::multi_volumes

} // namespace curaengine
