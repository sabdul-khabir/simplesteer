// ----------------------------------------------------------------------------
//
//
// OpenSteer -- Steering Behaviors for Autonomous Characters
//
// Copyright (c) 2002-2005, Sony Computer Entertainment America
// Original author: Craig Reynolds <craig_reynolds@playstation.sony.com>
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
// DEALINGS IN THE SOFTWARE.
//
//
// ----------------------------------------------------------------------------
//
//
// AnnotationMixin
//
// This mixin (class with templated superclass) adds OpenSteerDemo-based
// graphical annotation functionality to a given base class, which is
// typically something that supports the AbstractVehicle interface.
//
// 10-04-04 bk:  put everything into the OpenSteer namespace
// 04-01-03 cwr: made into a mixin
// 07-01-02 cwr: created (as Annotation.h) 
//
//
// ----------------------------------------------------------------------------


#ifndef OPENSTEER_SIMPLEANNOTATE_H
#define OPENSTEER_SIMPLEANNOTATE_H

#include "OpenSteer/Vec3.h"
#include "utils/Color.h"

// ----------------------------------------------------------------------------
    extern bool enableAnnotation;
    extern bool drawPhaseActive;

    // graphical annotation: master on/off switch
    inline bool annotationIsOn (void) {return enableAnnotation;}
    inline void setAnnotationOn (void) {enableAnnotation = true;}
    inline void setAnnotationOff (void) {enableAnnotation = false;}
    inline bool toggleAnnotationState (void) {return (enableAnnotation = !enableAnnotation);}

   
namespace OpenSteer {
	class SimpleSteer;

   class SimpleAnnotate {
      public:

         float screenWidth;//for draw2dTextAt3dLocation
         float screenHeight;

         // constructor
         SimpleAnnotate():screenWidth(0), screenHeight(0) {}

         // destructor
         virtual ~SimpleAnnotate() {}

         // ------------------------------------------------------------------------
         // trails / streamers
         //
         // these routines support visualization of a vehicle's recent path
         //
         // XXX conceivable trail/streamer should be a separate class,
         // XXX Annotation would "has-a" one (or more))

         // record a position for the current time, called once per update
         virtual void recordTrailVertex(const float currentTime, const OpenSteer::Vec3 & position) {}

         // draw the trail as a dotted line, fading away with age
         virtual void drawTrail(void) { drawTrail(OpenSteer::grayColor(0.7f), OpenSteer::gWhite); }
         virtual void drawTrail(const OpenSteer::Color & trailColor, const OpenSteer::Color & tickColor){}

         // set trail parameters: the amount of time it represents and the
         // number of samples along its length.  re-allocates internal buffers.
         virtual void setTrailParameters(const float duration, const int vertexCount) {}

         // forget trail history: used to prevent long streaks due to teleportation
         virtual void clearTrailHistory(void) {}

         // ------------------------------------------------------------------------
         // drawing of lines, circles and (filled) disks to annotate steering
         // behaviors.  When called during OpenSteerDemo's simulation update phase,
         // these functions call a "deferred draw" routine which buffer the
         // arguments for use during the redraw phase.
         //
         // note: "circle" means unfilled
         //       "disk" means filled
         //       "XZ" means on a plane parallel to the X and Z axes (perp to Y)
         //       "3d" means the circle is perpendicular to the given "axis"
         //       "segments" is the number of line segments used to draw the circle

         // draw an opaque colored line segment between two locations in space
         virtual void annotationLine(const OpenSteer::Vec3 & startPoint,
            const OpenSteer::Vec3 & endPoint,
            const OpenSteer::Color & color) const {
         }

         // draw a circle on the XZ plane
         virtual void annotationXZCircle(const float radius,
            const OpenSteer::Vec3& center,
            const OpenSteer::Color& color,
            const int segments) const {
         }

         // draw a disk on the XZ plane
         virtual void annotationXZDisk(const float radius,
            const OpenSteer::Vec3& center,
            const OpenSteer::Color& color,
            const int segments) const {
         }


         // draw a circle perpendicular to the given axis
         virtual void annotation3dCircle(const float radius,
            const OpenSteer::Vec3& center,
            const OpenSteer::Vec3& axis,
            const OpenSteer::Color& color,
            const int segments) const {
         }


         // draw a disk perpendicular to the given axis
         virtual void annotation3dDisk(const float radius,
            const OpenSteer::Vec3& center,
            const OpenSteer::Vec3& axis,
            const OpenSteer::Color& color,
            const int segments) const {
         }

         //

         // ------------------------------------------------------------------------
         // support for annotation circles

         virtual void annotationXZCircleOrDisk(const float radius,
            const OpenSteer::Vec3& center,
            const OpenSteer::Color& color,
            const int segments,
            const bool filled) const {
         }


         virtual void annotation3dCircleOrDisk(const float radius,
            const OpenSteer::Vec3& center,
            const OpenSteer::Vec3& axis,
            const OpenSteer::Color& color,
            const int segments,
            const bool filled) const {
         }

         virtual void annotationCircleOrDisk(const float radius,
            const OpenSteer::Vec3 & axis,
            const OpenSteer::Vec3 & center,
            const OpenSteer::Color & color,
            const int segments,
            const bool filled,
            const bool in3d) const {
         }

         virtual void annotateAvoidNeighbor(const OpenSteer::SimpleSteer & me,
            const OpenSteer::SimpleSteer & threat,
            const float steer,
            const OpenSteer::Vec3 & ourFuture,
            const OpenSteer::Vec3 & threatFuture) {
         }

         virtual void annotateAvoidCloseNeighbor(const OpenSteer::SimpleSteer & me,
            const OpenSteer::SimpleSteer& /*other*/,
            const float /*additionalDistance*/){ }

         virtual void annotatePathFollowing(const OpenSteer::SimpleSteer & me,
            const OpenSteer::Vec3 & future,
            const OpenSteer::Vec3 & onPath,
            const OpenSteer::Vec3 & target,
            const float outside,
            bool curvedSteering) {
         }

         virtual void annotateAvoidObstacle(const OpenSteer::SimpleSteer & me, const float minDistanceToCollision) {}

      };
   }
// ----------------------------------------------------------------------------
#endif // OPENSTEER_SIMPLEANNOTATE_H
