#include "Annotation.h"
#include "OpenSteer/SimpleSteer.h"


// ----------------------------------------------------------------------------
// Constructor and destructor

AnnotationMixin::AnnotationMixin(void)
{
   trailVertices = NULL;
   trailFlags = NULL;

   // xxx I wonder if it makes more sense to NOT do this here, see if the
   // xxx vehicle class calls it to set custom parameters, and if not, set
   // xxx these default parameters on first call to a "trail" function.  The
   // xxx issue is whether it is a problem to allocate default-sized arrays
   // xxx then to free them and allocate new ones
   setTrailParameters(5, 100);  // 5 seconds with 100 points along the trail
}


AnnotationMixin::~AnnotationMixin(void)
{
   delete[] trailVertices;
   delete[] trailFlags;
}


// ----------------------------------------------------------------------------
// set trail parameters: the amount of time it represents and the number of
// samples along its length.  re-allocates internal buffers.

void AnnotationMixin::setTrailParameters(const float duration,
   const int vertexCount)
{
   // record new parameters
   trailDuration = duration;
   trailVertexCount = vertexCount;

   // reset other internal trail state
   trailIndex = 0;
   trailLastSampleTime = 0;
   trailSampleInterval = trailDuration / trailVertexCount;
   trailDottedPhase = 1;

   // prepare trailVertices array: free old one if needed, allocate new one
   delete[] trailVertices;
   trailVertices = new OpenSteer::Vec3[trailVertexCount];

   // prepare trailFlags array: free old one if needed, allocate new one
   delete[] trailFlags;
   trailFlags = new char[trailVertexCount];

   // initializing all flags to zero means "do not draw this segment"
   for (int i = 0; i < trailVertexCount; i++) trailFlags[i] = 0;
}


// ----------------------------------------------------------------------------
// forget trail history: used to prevent long streaks due to teleportation
//
// XXX perhaps this coudl be made automatic: triggered when the change in
// XXX position is well out of the range of the vehicles top velocity

void AnnotationMixin::clearTrailHistory(void)
{
   // brute force implementation, reset everything
   setTrailParameters(trailDuration, trailVertexCount);
}


// ----------------------------------------------------------------------------
// record a position for the current time, called once per update

void AnnotationMixin::recordTrailVertex(const float currentTime,
   const OpenSteer::Vec3& position)
{
   const float timeSinceLastTrailSample = currentTime - trailLastSampleTime;
   if (timeSinceLastTrailSample > trailSampleInterval)
   {
      trailIndex = (trailIndex + 1) % trailVertexCount;
      trailVertices[trailIndex] = position;
      trailDottedPhase = (trailDottedPhase + 1) % 2;
      const int tick = (OpenSteer::floorXXX(currentTime) >
         OpenSteer::floorXXX(trailLastSampleTime));
      trailFlags[trailIndex] = trailDottedPhase | (tick ? '\2' : '\0');
      trailLastSampleTime = currentTime;
   }
   curPosition = position;
}


// ----------------------------------------------------------------------------
// draw the trail as a dotted line, fading away with age

void AnnotationMixin::drawTrail(const OpenSteer::Color& trailColor,
   const OpenSteer::Color& tickColor)
{
   if (enableAnnotation)
   {
      int index = trailIndex;
      for (int j = 0; j < trailVertexCount; j++)
      {
         // index of the next vertex (mod around ring buffer)
         const int next = (index + 1) % trailVertexCount;

         // "tick mark": every second, draw a segment in a different color
         const int tick = ((trailFlags[index] & 2) || (trailFlags[next] & 2));
         const OpenSteer::Color color = tick ? tickColor : trailColor;

         // draw every other segment
         if (trailFlags[index] & 1)
         {
            if (j == 0)
            {
               // draw segment from current position to first trail point
               drawLineAlpha(curPosition,
                  trailVertices[index],
                  color,
                  1);
            }
            else
            {
               // draw trail segments with opacity decreasing with age
               const float minO = 0.05f; // minimum opacity
               const float fraction = (float)j / trailVertexCount;
               const float opacity = (fraction * (1 - minO)) + minO;
               drawLineAlpha(trailVertices[index],
                  trailVertices[next],
                  color,
                  opacity);
            }
         }
         index = next;
      }
   }
}


// ----------------------------------------------------------------------------
// request (deferred) drawing of a line for graphical annotation
//
// This is called during OpenSteerDemo's simulation phase to annotate behavioral
// or steering state.  When annotation is enabled, a description of the line
// segment is queued to be drawn during OpenSteerDemo's redraw phase.


#ifndef NOT_OPENSTEERDEMO  // only when building OpenSteerDemo
void AnnotationMixin::annotationLine(const OpenSteer::Vec3& startPoint,
   const OpenSteer::Vec3& endPoint,
   const OpenSteer::Color& color) const
{
   if (enableAnnotation)
   {
      if (drawPhaseActive)
      {
         drawLine(startPoint, endPoint, color);
      }
      else
      {
         deferredDrawLine(startPoint, endPoint, color);
      }
   }
}
#else
void AnnotationMixin::annotationLine
(const OpenSteer::Vec3&, const OpenSteer::Vec3&, const OpenSteer::Vec3&) const {
}
#endif // NOT_OPENSTEERDEMO


// ----------------------------------------------------------------------------
// request (deferred) drawing of a circle (or disk) for graphical annotation
//
// This is called during OpenSteerDemo's simulation phase to annotate behavioral
// or steering state.  When annotation is enabled, a description of the
// "circle or disk" is queued to be drawn during OpenSteerDemo's redraw phase.


#ifndef NOT_OPENSTEERDEMO  // only when building OpenSteerDemo
void AnnotationMixin::annotationCircleOrDisk(const float radius,
   const OpenSteer::Vec3& axis,
   const OpenSteer::Vec3& center,
   const OpenSteer::Color& color,
   const int segments,
   const bool filled,
   const bool in3d) const
{
   if (enableAnnotation)
   {
      if (drawPhaseActive)
      {
         drawCircleOrDisk(radius, axis, center, color,
            segments, filled, in3d);
      }
      else
      {
         deferredDrawCircleOrDisk(radius, axis, center, color,
            segments, filled, in3d);
      }
   }
}
#else
void AnnotationMixin::annotationCircleOrDisk
(const float, const OpenSteer::Vec3&, const OpenSteer::Vec3&, const OpenSteer::Vec3&, const int,
   const bool, const bool) const {
}
#endif

// called when steerToAvoidObstacles decides steering is required
// (default action is to do nothing, layered classes can overload it)
void AnnotationMixin::annotateAvoidObstacle(const OpenSteer::SimpleSteer& me, const float minDistanceToCollision)
{
   const OpenSteer::Vec3 boxSide = me.space.side() * me.radius();
   const OpenSteer::Vec3 boxFront = me.space.forward() * minDistanceToCollision;
   const OpenSteer::Vec3 FR = me.space.position() + boxFront - boxSide;
   const OpenSteer::Vec3 FL = me.space.position() + boxFront + boxSide;
   const OpenSteer::Vec3 BR = me.space.position() - boxSide;
   const OpenSteer::Vec3 BL = me.space.position() + boxSide;
   const OpenSteer::Color white(1, 1, 1);
   annotationLine(FR, FL, white);
   annotationLine(FL, BL, white);
   annotationLine(BL, BR, white);
   annotationLine(BR, FR, white);
}

// called when steerToFollowPath decides steering is required
// (default action is to do nothing, layered classes can overload it)
void AnnotationMixin::annotatePathFollowing(const OpenSteer::SimpleSteer& me, 
   const OpenSteer::Vec3& future,
   const OpenSteer::Vec3& onPath,
   const OpenSteer::Vec3& target,
   const float outside,
   bool curvedSteering)
{
   const OpenSteer::Color toTargetColor(OpenSteer::gGreen * 0.6f);
   const OpenSteer::Color insidePathColor(OpenSteer::gCyan * 0.6f);
   const OpenSteer::Color outsidePathColor(OpenSteer::gBlue * 0.6f);
   const OpenSteer::Color futurePositionColor(0.5f, 0.5f, 0.6f);

   // draw line from our position to our predicted future position
   if (!curvedSteering)
      annotationLine(me.space.position(), future, futurePositionColor);

   // draw line from our position to our steering target on the path
   annotationLine(me.space.position(), target, toTargetColor);

   // draw a two-toned line between the future test point and its
   // projection onto the path, the change from dark to light color
   // indicates the boundary of the tube.

   const float o = outside + me.radius() + (curvedSteering ? 1.0f : 0.0f);
   const OpenSteer::Vec3 boundaryOffset = ((onPath - future).normalize() * o);

   const OpenSteer::Vec3 onPathBoundary = future + boundaryOffset;
   annotationLine(onPath, onPathBoundary, insidePathColor);
   annotationLine(onPathBoundary, future, outsidePathColor);
}

// called when steerToAvoidCloseNeighbors decides steering is required
// (default action is to do nothing, layered classes can overload it)
void AnnotationMixin::annotateAvoidCloseNeighbor(const OpenSteer::SimpleSteer& me, 
   const OpenSteer::SimpleSteer& other,
   const float /*additionalDistance*/)
{
   // draw the word "Ouch!" above colliding vehicles
   const float headOn = me.space.forward().dot(other.space.forward()) < 0;
   const OpenSteer::Color green(0.4f, 0.8f, 0.1f);
   const OpenSteer::Color red(1, 0.1f, 0);
   const OpenSteer::Color color = headOn ? red : green;
   const char* string = headOn ? "OUCH!" : "pardon me";
   const OpenSteer::Vec3 location = me.space.position() + OpenSteer::Vec3(0, 0.5f, 0);
   // This is called from steering code during the simulation update, when
   // drawing directly is invalid (and screenWidth/Height are usually still
   // 0, which gave GL_INVALID_VALUE), so queue the label unless we are
   // already in the draw phase.
   if (annotationIsOn())
   {
      if (drawPhaseActive && screenWidth > 0 && screenHeight > 0)
         draw2dTextAt3dLocation(*string, location, color, screenWidth, screenHeight);
      else
         deferredDraw2dTextAt3dLocation(string, location, color);
   }
}

// called when steerToAvoidNeighbors decides steering is required
// (default action is to do nothing, layered classes can overload it)
void AnnotationMixin::annotateAvoidNeighbor(const OpenSteer::SimpleSteer& me, 
   const OpenSteer::SimpleSteer& threat,
   const float steer,
   const OpenSteer::Vec3& ourFuture,
   const OpenSteer::Vec3& threatFuture)
{
   const OpenSteer::Color green(0.15f, 0.6f, 0.0f);

   annotationLine(me.space.position(), ourFuture, green);
   annotationLine(threat.space.position(), threatFuture, green);
   annotationLine(ourFuture, threatFuture, OpenSteer::gRed);
   annotationXZCircle(me.radius(), ourFuture, green, 12);
   annotationXZCircle(threat.radius(), threatFuture, green, 12);
}
