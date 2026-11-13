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

#ifndef OPENSTEER_SIMPLESTEER_H
#define OPENSTEER_SIMPLESTEER_H


#include "path/Pathway.h" //steerToFollowPath, etc..
#include "OpenSteer/Obstacle.h"
#include "utils/Utilities.h"
#include "OpenSteer/SimpleBasis.h"
#include "utils/FlowField.h"

// STL vector containers
#include <vector>

namespace OpenSteer 
{
	
   class SimpleAnnotate;//fwd declaration for annotation interface

   // ----------------------------------------------------------------------------
   class SimpleSteer
   {
   public:
      // transformation as three orthonormal unit basis vectors and the
      // origin of the local space.  These correspond to the "rows" of
      // a 3x4 transformation matrix with [0 0 0 1] as the final column
      SimpleBasis space;

      //VEHICLE
      float _mass;       // mass (defaults to unity so acceleration=force)

      float _radius;     // size of bounding sphere, for obstacle avoidance, etc.

      float _speed;      // speed along Forward direction.  Because local space
      // is velocity-aligned, velocity = Forward * Speed

      float _maxForce;   // the maximum steering force this vehicle can apply
      // (steering force is clipped to this magnitude)

      float _maxSpeed;   // the maximum speed this vehicle is allowed to move
      // (velocity is clipped to this magnitude)

      float _curvature;
      Vec3 _lastForward;
      Vec3 _lastPosition;
      Vec3 _smoothedPosition;
      float _smoothedCurvature;
      Vec3 _smoothedAcceleration;

      // measure path curvature (1/turning-radius), maintain smoothed version
      void measurePathCurvature(const float elapsedTime);
      // reset vehicle state
      void resetVehicle(void)
      {
         // reset LocalSpace state
         space.resetLocalSpace();

         // reset SteerLibraryMixin state
         // (XXX this seems really fragile, needs to be redesigned XXX)
        // SimpleVehicle_3::reset();

         setMass(1);          // mass (defaults to 1 so acceleration=force)
         setSpeed(0);         // speed along Forward direction.

         setRadius(0.5f);     // size of bounding sphere

         setMaxForce(0.1f);   // steering force is clipped to this magnitude
         setMaxSpeed(1.0f);   // velocity is clipped to this magnitude

         // reset bookkeeping to do running averages of these quanities
         resetSmoothedPosition();
         resetSmoothedCurvature();
         resetSmoothedAcceleration();
      }

      // get/set mass
      float mass(void) const { return _mass; }
      float setMass(float m) { return _mass = m; }

      // get velocity of vehicle
      Vec3 velocity(void) const { return space.forward() * _speed; }

      // get/set speed of vehicle  (may be faster than taking mag of velocity)
      float speed(void) const { return _speed; }
      float setSpeed(float s) { return _speed = s; }

      // size of bounding sphere, for obstacle avoidance, etc.
      float radius(void) const { return _radius; }
      float setRadius(float m) { return _radius = m; }

      // get/set maxForce
      float maxForce(void) const { return _maxForce; }
      float setMaxForce(float mf) { return _maxForce = mf; }

      // get/set maxSpeed
      float maxSpeed(void) const { return _maxSpeed; }
      float setMaxSpeed(float ms) { return _maxSpeed = ms; }

      // ratio of speed to max possible speed (0 slowest, 1 fastest)
      float relativeSpeed(void) const { return speed() / maxSpeed(); }


      // apply a given steering force to our momentum,
      // adjusting our orientation to maintain velocity-alignment.
      void applySteeringForce(const Vec3& force, const float deltaTime);

      // the default version: keep FORWARD parallel to velocity, change
      // UP as little as possible.
      virtual void regenerateLocalSpace(const Vec3& newVelocity,
         const float elapsedTime);

      // alternate version: keep FORWARD parallel to velocity, adjust UP
      // according to a no-basis-in-reality "banking" behavior, something
      // like what birds and airplanes do.  (XXX experimental cwr 6-5-03)
      void regenerateLocalSpaceForBanking(const Vec3& newVelocity,
         const float elapsedTime, 
         SimpleAnnotate* annotate);

      // adjust the steering force passed to applySteeringForce.
      // allows a specific vehicle class to redefine this adjustment.
      // default is to disallow backward-facing steering at low speed.
      // xxx experimental 8-20-02
      virtual Vec3 adjustRawSteeringForce(const Vec3& force,
         const float deltaTime);

      // apply a given braking force (for a given dt) to our momentum.
      // xxx experimental 9-6-02
      void applyBrakingForce(const float rate, const float deltaTime);

      // predict position of this vehicle at some time in the future
      // (assumes velocity remains constant)
      Vec3 predictFuturePosition(const float predictionTime) const;

      // get instantaneous curvature (since last update)
      float curvature(void) const { return _curvature; }

      // get/reset smoothedCurvature, smoothedAcceleration and smoothedPosition
      float smoothedCurvature(void) const { return _smoothedCurvature; }
      float resetSmoothedCurvature(float value = 0)
      {
         // seed "last" state from the current pose so the first curvature
         // measurement after a reset is not computed against the origin
         _lastForward = space.forward();
         _lastPosition = space.position();
         return _smoothedCurvature = _curvature = value;
      }
      Vec3 smoothedAcceleration(void) const { return _smoothedAcceleration; }
      Vec3 resetSmoothedAcceleration(const Vec3& value = Vec3::zero)
      {
         return _smoothedAcceleration = value;
      }
      Vec3 smoothedPosition(void) const { return _smoothedPosition; }
      Vec3 resetSmoothedPosition(const Vec3& value = Vec3::zero)
      {
         return _smoothedPosition = value;
      }

      // give each vehicle a unique number
      int serialNumber;
      static int serialNumberCounter;

      // draw lines from vehicle's position showing its velocity and acceleration
      void annotationVelocityAcceleration(float maxLengthA, float maxLengthV);
      void annotationVelocityAcceleration(float maxLength)
      {
         annotationVelocityAcceleration(maxLength, maxLength);
      }
      void annotationVelocityAcceleration(void)
      {
         annotationVelocityAcceleration(3, 3);
      }

      // set a random "2D" heading: set local Up to global Y, then effectively
      // rotate about it by a random angle (pick random forward, derive side).
      void randomizeHeadingOnXZPlane(void)
      {
         space.setUp(Vec3::up);
         space.setForward(RandomUnitVectorOnXZPlane());
         space.setSide(space.localRotateForwardToSide(space.forward()));
      }
   public:

      // Constructor: initializes state
      SimpleSteer()
      {
         // set inital state
         reset();

         // maintain unique serial numbers
         serialNumber = serialNumberCounter++;
      }

      // virtual: derived vehicles are owned/deleted through SimpleSteer*
      virtual ~SimpleSteer() {}

      // reset state
      void reset(void)
      {
         resetVehicle(); // also resets the local space

         // initial state of wander behavior
         WanderSide = 0;
         WanderUp = 0;

         // default to non-gaudyPursuitAnnotation
         gaudyPursuitAnnotation = false;

         timeSinceExploreTarget = -1.0f; // < 0: no explore target picked yet
      }

      // -------------------------------------------------- steering behaviors

      // Wander behavior (rate: how fast the wander direction random-walks)
      float WanderSide;
      float WanderUp;
      Vec3 steerForWander(float dt, float rate = 12.0f);

      // Seek behavior
      Vec3 steerForSeek(const Vec3& target);

      // Flee behavior
      Vec3 steerForFlee(const Vec3& target);

      // xxx proposed, experimental new seek/flee [cwr 9-16-02]
      Vec3 xxxsteerForFlee(const Vec3& target);
      Vec3 xxxsteerForSeek(const Vec3& target);

      // Path Following behaviors
      Vec3 steerToFollowPath(const int direction,
         const float predictionTime,
         Pathway& path,
         SimpleAnnotate* annotate);
      Vec3 steerToStayOnPath(const float predictionTime, Pathway& path);

      // Arrival behavior: like seek, but slows down inside slowingRadius.
      // slowingRadius <= 0 means "use 3 * radius()".
      Vec3 steerForArrival(const Vec3& target, float slowingRadius = 0.0f);

      // ------------------------------------------------------------------------
      // Obstacle Avoidance behavior
      //
      // Returns a steering force to avoid a given obstacle.  The purely
      // lateral steering force will turn our vehicle towards a silhouette edge
      // of the obstacle.  Avoidance is required when (1) the obstacle
      // intersects the vehicle's current path, (2) it is in front of the
      // vehicle, and (3) is within minTimeToCollision seconds of travel at the
      // vehicle's current velocity.  Returns a zero vector value (Vec3::zero)
      // when no avoidance is required.


      Vec3 steerToAvoidObstacle(const float minTimeToCollision,
         const Obstacle& obstacle, 
         SimpleAnnotate* annotate);


      // avoids all obstacles in an ObstacleGroup

      Vec3 steerToAvoidObstacles(const float minTimeToCollision,
         const ObstacleGroup& obstacles, 
         SimpleAnnotate* annotate);


      // ------------------------------------------------------------------------
      // Unaligned collision avoidance behavior: avoid colliding with other
      // nearby vehicles moving in unconstrained directions.  Determine which
      // (if any) other other vehicle we would collide with first, then steers
      // to avoid the site of that potential collision.  Returns a steering
      // force vector, which is zero length if there is no impending collision.


      Vec3 steerToAvoidNeighbors(const float minTimeToCollision,
         const std::vector<SimpleSteer*>& others,
         SimpleAnnotate* annotate);


      // Given two vehicles, based on their current positions and velocities,
      // determine the time until nearest approach
      float predictNearestApproachTime(SimpleSteer& otherVehicle);

      // Given the time until nearest approach (predictNearestApproachTime)
      // determine position of each vehicle at that time, and the distance
      // between them
      float computeNearestApproachPositions(SimpleSteer& otherVehicle,
         float time);


      /// XXX globals only for the sake of graphical annotation
      Vec3 hisPositionAtNearestApproach;
      Vec3 ourPositionAtNearestApproach;


      // ------------------------------------------------------------------------
      // avoidance of "close neighbors" -- used only by steerToAvoidNeighbors
      //
      // XXX  Does a hard steer away from any other agent who comes withing a
      // XXX  critical distance.  Ideally this should be replaced with a call
      // XXX  to steerForSeparation.


      Vec3 steerToAvoidCloseNeighbors(const float minSeparationDistance,
         const std::vector<SimpleSteer*>& others, 
         SimpleAnnotate* annotate);


      // ------------------------------------------------------------------------
      // used by boid behaviors


      bool inBoidNeighborhood(const SimpleSteer& otherVehicle,
         const float minDistance,
         const float maxDistance,
         const float cosMaxAngle);


      // ------------------------------------------------------------------------
      // Separation behavior -- determines the direction away from nearby boids


      Vec3 steerForSeparation(const float maxDistance,
         const float cosMaxAngle,
         const std::vector<SimpleSteer*>& flock);


      // ------------------------------------------------------------------------
      // Alignment behavior

      Vec3 steerForAlignment(const float maxDistance,
         const float cosMaxAngle,
         const std::vector<SimpleSteer*>& flock);


      // ------------------------------------------------------------------------
      // Cohesion behavior


      Vec3 steerForCohesion(const float maxDistance,
         const float cosMaxAngle,
         const std::vector<SimpleSteer*>& flock);


      // ------------------------------------------------------------------------
      // pursuit of another vehicle (& version with ceiling on prediction time)


      Vec3 steerForPursuit(const SimpleSteer& quarry, 
         SimpleAnnotate* annotate);

      Vec3 steerForPursuit(const SimpleSteer& quarry,
         const float maxPredictionTime, 
         SimpleAnnotate* annotate);

      // for annotation
      bool gaudyPursuitAnnotation;

      // Offset Pursuit behavior
      Vec3 steerForOffsetPursuit(const SimpleSteer& quarry,
         const Vec3& offset);
      Vec3 steerForOffsetPursuit(const SimpleSteer& quarry,
         const Vec3& offset,
         const float maxPredictionTime);


      // Leader Following behavior
      Vec3 steerForLeaderFollowing(const SimpleSteer& leader,
         const float behindDistance);
      Vec3 steerForLeaderFollowing(const SimpleSteer& leader,
         const float behindDistance,
         const float maxPredictionTime);


      // Wall Following behavior: when a wall is within minTimeToCollision,
      // steer to travel parallel to it (along the wall's tangent) while
      // being pushed away from it; otherwise keep going forward.
      Vec3 steerForWallFollowing(const float minTimeToCollision,
         const ObstacleGroup& walls,
         const float wallAvoidanceWeight, SimpleAnnotate* annotate);


      // Containment behavior
      Vec3 steerForContainment(const Vec3& center,
         const float containerRadius,
         const float predictionTime);


      // Flow Field Following behavior
      Vec3 steerToFollowFlowField(const FlowField& field);


      // Explore behavior. exploreTarget is per-vehicle state owned by the
      // caller; a new one is picked on the first call and every changeInterval.
      Vec3 steerForExplore(float dt, float changeInterval, float exploreRadius, Vec3& exploreTarget);
      float timeSinceExploreTarget = -1.0f;

      // Forage behavior
      Vec3 steerForForage(const std::vector<Vec3>& foodPositions, float dt);


      // Interpose behavior
      Vec3 steerForInterpose(const SimpleSteer& vA, const SimpleSteer& vB);


      // Shadow behavior (path shadowing)
      Vec3 steerForShadow(Pathway& path, float predictionTime, float shadowDistance);


      // Docking behavior
      Vec3 steerForDocking(const SimpleSteer& target);


      // Hide behavior
      Vec3 steerForHide(const SimpleSteer& menace,
         const std::vector<SimpleSteer*>& blockers,
         float hidingDistance,
         float maxPredictionTime);

      // ------------------------------------------------------------------------
      // evasion of another vehicle


      Vec3 steerForEvasion(const SimpleSteer& menace,
         const float maxPredictionTime);


      // ------------------------------------------------------------------------
      // tries to maintain a given speed, returns a maxForce-clipped steering
      // force along the forward/backward axis


      Vec3 steerForTargetSpeed(const float targetSpeed);


      // ----------------------------------------------------------- utilities
      // XXX these belong somewhere besides the steering library
      // XXX above AbstractVehicle, below SimpleVehicle
      // XXX ("utility vehicle"?)

      // xxx cwr experimental 9-9-02 -- names OK?
      bool isAhead(const Vec3& target) const { return isAhead(target, 0.707f); }
      bool isAside(const Vec3& target) const { return isAside(target, 0.707f); }
      bool isBehind(const Vec3& target) const { return isBehind(target, -0.707f); }

      bool isAhead(const Vec3& target, float cosThreshold) const
      {
         const Vec3 targetDirection = (target - space.position()).normalize();
         return space.forward().dot(targetDirection) > cosThreshold;
      }
      bool isAside(const Vec3& target, float cosThreshold) const
      {
         const Vec3 targetDirection = (target - space.position()).normalize();
         const float dp = space.forward().dot(targetDirection);
         return (dp < cosThreshold) && (dp > -cosThreshold);
      }
      bool isBehind(const Vec3& target, float cosThreshold) const
      {
         const Vec3 targetDirection = (target - space.position()).normalize();
         return space.forward().dot(targetDirection) < cosThreshold;
      }

   };//class SimpleSteer

} // namespace OpenSteer
// ----------------------------------------------------------------------------
#endif // OPENSTEER_SIMPLESTEER_H

