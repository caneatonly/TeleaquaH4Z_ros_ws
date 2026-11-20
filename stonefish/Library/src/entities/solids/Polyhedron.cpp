/*    
    This file is a part of Stonefish.

    Stonefish is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Stonefish is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

//
//  Polyhedron.cpp
//  Stonefish
//
//  Created by Patryk Cieslak on 29/12/12.
//  Copyright (c) 2012-2024 Patryk Cieslak. All rights reserved.
//

#include "entities/solids/Polyhedron.h"

#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLContent.h"
#include "utils/SystemUtil.hpp"
#include "utils/GeometryFileUtil.h"

namespace sf
{

Polyhedron::Polyhedron(std::string uniqueName, BodyPhysicsSettings phy, 
                       std::string graphicsFilename, Scalar graphicsScale, const Transform& graphicsOrigin,
                       std::string physicsFilename, Scalar physicsScale, const Transform& physicsOrigin,
                       std::string material, std::string look, Scalar thickness, GeometryApproxType approx)
                        : SolidEntity(uniqueName, phy, material, look, thickness)
{
    //1.Load geometry from file
    graMesh = OpenGLContent::LoadMesh(graphicsFilename, graphicsScale, false);
    T_O2G = graphicsOrigin;
    
    if(physicsFilename != "")
    {
        phyMesh = OpenGLContent::LoadMesh(physicsFilename, physicsScale, false);
        T_O2C = physicsOrigin;
    }
    else
    {
        phyMesh = graMesh;
        T_O2C = T_O2G;
    }
    
    // TODO: Refine can be slow for large meshes. Consider using simplified physics mesh.
    // OpenGLContent::Refine(phyMesh, 3.f);
    
    //2. Compute physical properties
    Vector3 CG;
    Matrix3 Irot;
    ComputePhysicalProperties(phyMesh, thickness, mat.density, mass, CG, volume, surface, Ipri, Irot);
    T_CG2C.setOrigin(-CG); //Set CG position
    T_CG2C = Transform(Irot, Vector3(0,0,0)).inverse() * T_CG2C; //Align CG frame to principal axes of inertia
    T_CG2O = T_CG2C * T_O2C.inverse();
    T_CG2G = T_CG2O * T_O2G;

    //3.Calculate equivalent ellipsoid for hydrodynamic force computation
    // Skip for disabled physics (rendering only) to save loading time
    if(phy.mode != BodyPhysicsMode::DISABLED)
    {
        ComputeFluidDynamicsApprox(approx);
        T_O2H = T_CG2O.inverse() * T_CG2H;
    }
    else
    {
        // Initialize with default values for disabled physics
        fdApproxType = GeometryApproxType::ELLIPSOID;
        fdApproxParams.resize(3, Scalar(0.1));
        aMass = Vector3(0, 0, 0);
        aI = Vector3(0, 0, 0);
        T_CG2H = Transform::getIdentity();
        T_O2H = Transform::getIdentity();
    }
    P_CB = Vector3(0,0,0);
}
    
Polyhedron::Polyhedron(std::string uniqueName, BodyPhysicsSettings phy, 
                       std::string modelFilename, Scalar scale, const Transform& origin,
                       std::string material, std::string look, Scalar thickness, GeometryApproxType approx)
                        : Polyhedron(uniqueName, phy, modelFilename, scale, origin, "", scale, origin, material, look, thickness, approx)
{
}

Polyhedron::~Polyhedron()
{
    if(graMesh != nullptr && graMesh != phyMesh)
        delete graMesh;
}
    
SolidType Polyhedron::getSolidType()
{
    return SolidType::POLYHEDRON;
}

btCollisionShape* Polyhedron::BuildCollisionShape()
{
    int64_t startTime = GetTimeInMicroseconds();
    btConvexHullShape* convex = new btConvexHullShape();

    // OPTIMIZATION: For large meshes, use vertex sampling to reduce collision shape complexity
    // Bullet's btConvexHullShape is slow for large vertex counts
    // A few thousand vertices are sufficient for accurate collision detection
    const size_t MAX_COLLISION_VERTICES = 4000;
    size_t numVertices = phyMesh->getNumOfVertices();

    if(numVertices > MAX_COLLISION_VERTICES)
    {
        // Stratified sampling for collision shape
        size_t step = numVertices / MAX_COLLISION_VERTICES;
        for(size_t i=0; i<numVertices; i += step)
        {
            glm::vec3 pos = phyMesh->getVertexPos(i);
            Vector3 v(pos.x, pos.y, pos.z);
            convex->addPoint(v);
        }
        // Always include last vertex
        glm::vec3 pos = phyMesh->getVertexPos(numVertices - 1);
        convex->addPoint(Vector3(pos.x, pos.y, pos.z));
    }
    else
    {
        for(size_t i=0; i<numVertices; ++i)
        {
            glm::vec3 pos = phyMesh->getVertexPos(i);
            Vector3 v(pos.x, pos.y, pos.z);
            convex->addPoint(v);
        }
    }

    convex->setMargin(0);
    int64_t endTime = GetTimeInMicroseconds();
    cInfo("Built collision shape for %s (%ld/%ld vertices) in %ld ms",
          getName().c_str(),
          convex->getNumPoints(),
          numVertices,
          (endTime - startTime)/1000);
    return convex;
}

void Polyhedron::BuildGraphicalObject()
{
    if(graMesh == NULL || !SimulationApp::getApp()->hasGraphics())
        return;

    int64_t startTime = GetTimeInMicroseconds();
    graObjectId = ((GraphicalSimulationApp*)SimulationApp::getApp())->getGLPipeline()->getContent()->BuildObject(graMesh);
    phyObjectId = ((GraphicalSimulationApp*)SimulationApp::getApp())->getGLPipeline()->getContent()->BuildObject(phyMesh);
    int64_t endTime = GetTimeInMicroseconds();
    cInfo("Built graphical object for %s in %ld ms", getName().c_str(), (endTime - startTime)/1000);
}

}
