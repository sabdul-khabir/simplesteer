#include "OpenSteer/SimpleSteer.h"
#include "utils/SimpleAnnotate.h"

namespace OpenSteer {

   int SimpleSteer::serialNumberCounter = 0;

   // ----------------------------------------------------------------------------
   Vec3 SimpleSteer::steerForWander(float dt)
   {
      // random walk WanderSide and WanderUp between -1 and +1
      const float speed = 12.0f * dt; // maybe this (12) should be an argument?
      WanderSide = scalarRandomWalk(WanderSide, speed, -1, +1);
      WanderUp = scalarRandomWalk(WanderUp, speed, -1, +1);

      // return a pure lateral steering vector: (+/-Side) + (+/-Up)
      return (space.side() * WanderSide) + (space.up() * WanderUp);
   }


   // ----------------------------------------------------------------------------
   // Seek behavior
   Vec3 SimpleSteer::steerForSeek(const Vec3& target)
   {
      const Vec3 desiredVelocity = target - space.position();
      return desiredVelocity - velocity();
   }


   // ----------------------------------------------------------------------------
   // Flee behavior
   Vec3 SimpleSteer::steerForFlee(const Vec3& target)
   {
      const Vec3 desiredVelocity = space.position() - target;
      return desiredVelocity - velocity();
   }


   // ----------------------------------------------------------------------------
   // xxx proposed, experimental new seek/flee [cwr 9-16-02]
   Vec3 SimpleSteer::xxxsteerForFlee(const Vec3& target)
   {
      //  const Vec3 offset = position - target;
      const Vec3 offset = space.position() - target;
      const Vec3 desiredVelocity = offset.truncateLength(maxSpeed()); //xxxnew
      return desiredVelocity - velocity();
   }

   Vec3 SimpleSteer::xxxsteerForSeek(const Vec3& target)
   {
      //  const Vec3 offset = target - position;
      const Vec3 offset = target - space.position();
      const Vec3 desiredVelocity = offset.truncateLength(maxSpeed()); //xxxnew
      return desiredVelocity - velocity();
   }


   // ----------------------------------------------------------------------------
   // Path Following behaviors
   Vec3 SimpleSteer::steerToStayOnPath(const float predictionTime, Pathway& path)
   {
      // predict our future position
      const Vec3 futurePosition = predictFuturePosition(predictionTime);

      // find the point on the path nearest the predicted future position
      Vec3 tangent;
      float outside;
      const Vec3 onPath = path.mapPointToPath(futurePosition,
         tangent,     // output argument
         outside);    // output argument

      if (outside < 0)
      {
         // our predicted future position was in the path,
         // return zero steering.
         return Vec3::zero;
      }
      else
      {
         // our predicted future position was outside the path, need to
         // steer towards it.  Use onPath projection of futurePosition
         // as seek target
         //annotate->annotatePathFollowing(futurePosition, onPath, onPath, outside);
         return steerForSeek(onPath);
      }
   }

   Vec3 SimpleSteer::steerToFollowPath(const int direction,
         const float predictionTime,
         Pathway& path, 
         SimpleAnnotate* annotate)
   {
      // our goal will be offset from our path distance by this amount
      const float pathDistanceOffset = direction * predictionTime * speed();

      // predict our future position
      const Vec3 futurePosition = predictFuturePosition(predictionTime);

      // measure distance along path of our current and predicted positions
      const float nowPathDistance =
         path.mapPointToPathDistance(space.position());
      const float futurePathDistance =
         path.mapPointToPathDistance(futurePosition);

      // are we facing in the correction direction?
      const bool rightway = ((pathDistanceOffset > 0) ?
         (nowPathDistance < futurePathDistance) :
         (nowPathDistance > futurePathDistance));

      // find the point on the path nearest the predicted future position
      // XXX need to improve calling sequence, maybe change to return a
      // XXX special path-defined object which includes two Vec3s and a 
      // XXX bool (onPath,tangent (ignored), withinPath)
      Vec3 tangent;
      float outside;
      const Vec3 onPath = path.mapPointToPath(futurePosition,
         // output arguments:
         tangent,
         outside);

      // no steering is required if (a) our future position is inside
      // the path tube and (b) we are facing in the correct direction
      if ((outside < 0) && rightway)
      {
         // all is well, return zero steering
         return Vec3::zero;
      }
      else
      {
         // otherwise we need to steer towards a target point obtained
         // by adding pathDistanceOffset to our current path position

         float const targetPathDistance = nowPathDistance + pathDistanceOffset;
         Vec3 const target = path.mapPathDistanceToPoint(targetPathDistance);

         annotate->annotatePathFollowing(*this, futurePosition, onPath, target, outside, false);

         // return steering to seek target on path
         return steerForSeek(target);
      }
   }


   // ----------------------------------------------------------------------------
   // Obstacle Avoidance behavior
   //
   // Returns a steering force to avoid a given obstacle.  The purely lateral
   // steering force will turn our vehicle towards a silhouette edge of the
   // obstacle.  Avoidance is required when (1) the obstacle intersects the
   // vehicle's current path, (2) it is in front of the vehicle, and (3) is
   // within minTimeToCollision seconds of travel at the vehicle's current
   // velocity.  Returns a zero vector value (Vec3::zero) when no avoidance is
   // required.
   //
   // XXX The current (4-23-03) scheme is to dump all the work on the various
   // XXX Obstacle classes, making them provide a "steer vehicle to avoid me"
   // XXX method.  This may well change.
   //
   // XXX 9-12-03: this routine is probably obsolete: its name is too close to
   // XXX the new steerToAvoidObstacles and the arguments are reversed
   // XXX (perhaps there should be another version of steerToAvoidObstacles
   // XXX whose second arg is "const Obstacle& obstacle" just in case we want
   // XXX to avoid a non-grouped obstacle)
   Vec3 SimpleSteer::steerToAvoidObstacle(const float minTimeToCollision,
         const Obstacle& obstacle, SimpleAnnotate* annotate)
   {
      const Vec3 avoidance = obstacle.steerToAvoid(const_cast<SimpleSteer&>(*this), minTimeToCollision);

      // XXX more annotation modularity problems (assumes spherical obstacle)
      if (avoidance != Vec3::zero)
         annotate->annotateAvoidObstacle(*this, minTimeToCollision * speed());

      return avoidance;
   }


   // this version avoids all of the obstacles in an ObstacleGroup
   Vec3 SimpleSteer::steerToAvoidObstacles(const float minTimeToCollision,
         const ObstacleGroup& obstacles, SimpleAnnotate* annotate)
   {
      const Vec3 avoidance = Obstacle::steerToAvoidObstacles(const_cast<SimpleSteer&>(*this),
         minTimeToCollision,
         obstacles);

      // XXX more annotation modularity problems (assumes spherical obstacle)
      if (avoidance != Vec3::zero)
         annotate->annotateAvoidObstacle(*this, minTimeToCollision * speed());

      return avoidance;
   }


   // ----------------------------------------------------------------------------
   // Unaligned collision avoidance behavior: avoid colliding with other nearby
   // vehicles moving in unconstrained directions.  Determine which (if any)
   // other other vehicle we would collide with first, then steers to avoid the
   // site of that potential collision.  Returns a steering force vector, which
   // is zero length if there is no impending collision.
   Vec3 SimpleSteer::steerToAvoidNeighbors(const float minTimeToCollision,
         const std::vector<SimpleSteer*>& others, SimpleAnnotate* annotate)
   {
      // first priority is to prevent immediate interpenetration
      const Vec3 separation = steerToAvoidCloseNeighbors(0, others, annotate);
      if (separation != Vec3::zero) return separation;

      // otherwise, go on to consider potential future collisions
      float steer = 0;
      SimpleSteer* threat = NULL;

      // Time (in seconds) until the most immediate collision threat found
      // so far.  Initial value is a threshold: don't look more than this
      // many frames into the future.
      float minTime = minTimeToCollision;

      // xxx solely for annotation
      Vec3 xxxThreatPositionAtNearestApproach;
      Vec3 xxxOurPositionAtNearestApproach;

      // for each of the other vehicles, determine which (if any)
      // pose the most immediate threat of collision.
      for (std::vector<SimpleSteer*>::const_iterator i = others.begin(); i != others.end(); i++)
      {
         SimpleSteer& other = **i;
         if (&other != this)
         {
            // avoid when future positions are this close (or less)
            const float collisionDangerThreshold = radius() * 2;

            // predicted time until nearest approach of "this" and "other"
            const float time = predictNearestApproachTime(other);

            // If the time is in the future, sooner than any other
            // threatened collision...
            if ((time >= 0) && (time < minTime))
            {
               // if the two will be close enough to collide,
               // make a note of it
               if (computeNearestApproachPositions(other, time)
                  < collisionDangerThreshold)
               {
                  minTime = time;
                  threat = &other;
                  xxxThreatPositionAtNearestApproach
                     = hisPositionAtNearestApproach;
                  xxxOurPositionAtNearestApproach
                     = ourPositionAtNearestApproach;
               }
            }
         }
      }

      // if a potential collision was found, compute steering to avoid
      if (threat != NULL)
      {
         // parallel: +1, perpendicular: 0, anti-parallel: -1
         float parallelness = space.forward().dot(threat->space.forward());
         float angle = 0.707f;

         if (parallelness < -angle)
         {
            // anti-parallel "head on" paths:
            // steer away from future threat position
            Vec3 offset = xxxThreatPositionAtNearestApproach - space.position();
            float sideDot = offset.dot(space.side());
            steer = (sideDot > 0) ? -1.0f : 1.0f;
         }
         else
         {
            if (parallelness > angle)
            {
               // parallel paths: steer away from threat
               Vec3 offset = threat->space.position() - space.position();
               float sideDot = offset.dot(space.side());
               steer = (sideDot > 0) ? -1.0f : 1.0f;
            }
            else
            {
               // perpendicular paths: steer behind threat
               // (only the slower of the two does this)
               if (threat->speed() <= speed())
               {
                  float sideDot = space.side().dot(threat->velocity());
                  steer = (sideDot > 0) ? -1.0f : 1.0f;
               }
            }
         }

         annotate->annotateAvoidNeighbor(*this, *threat,
            steer,
            xxxOurPositionAtNearestApproach,
            xxxThreatPositionAtNearestApproach);
      }

      return space.side() * steer;
   }



   // Given two vehicles, based on their current positions and velocities,
   // determine the time until nearest approach
   //
   // XXX should this return zero if they are already in contact?
   float SimpleSteer::predictNearestApproachTime(SimpleSteer& otherVehicle)
   {
      // imagine we are at the origin with no velocity,
      // compute the relative velocity of the other vehicle
      const Vec3 myVelocity = velocity();
      const Vec3 otherVelocity = otherVehicle.velocity();
      const Vec3 relVelocity = otherVelocity - myVelocity;
      const float relSpeed = relVelocity.length();

      // for parallel paths, the vehicles will always be at the same distance,
      // so return 0 (aka "now") since "there is no time like the present"
      if (relSpeed == 0) return 0;

      // Now consider the path of the other vehicle in this relative
      // space, a line defined by the relative position and velocity.
      // The distance from the origin (our vehicle) to that line is
      // the nearest approach.

      // Take the unit tangent along the other vehicle's path
      const Vec3 relTangent = relVelocity / relSpeed;

      // find distance from its path to origin (compute offset from
      // other to us, find length of projection onto path)
      const Vec3 relPosition = space.position() - otherVehicle.space.position();
      const float projection = relTangent.dot(relPosition);

      return projection / relSpeed;
   }


   // Given the time until nearest approach (predictNearestApproachTime)
   // determine position of each vehicle at that time, and the distance
   // between them
   float SimpleSteer::computeNearestApproachPositions(SimpleSteer& otherVehicle,
         float time)
   {
      const Vec3    myTravel = space.forward() * speed() * time;
      const Vec3 otherTravel = otherVehicle.space.forward() * otherVehicle.speed() * time;

      const Vec3    myFinal = space.position() + myTravel;
      const Vec3 otherFinal = otherVehicle.space.position() + otherTravel;

      // xxx for annotation
      ourPositionAtNearestApproach = myFinal;
      hisPositionAtNearestApproach = otherFinal;

      return Vec3::distance(myFinal, otherFinal);
   }



   // ----------------------------------------------------------------------------
   // avoidance of "close neighbors" -- used only by steerToAvoidNeighbors
   //
   // XXX  Does a hard steer away from any other agent who comes withing a
   // XXX  critical distance.  Ideally this should be replaced with a call
   // XXX  to steerForSeparation.
   Vec3 SimpleSteer::steerToAvoidCloseNeighbors(const float minSeparationDistance,
         const std::vector<SimpleSteer*>& others, SimpleAnnotate* annotate)
   {
      // for each of the other vehicles...
      for (std::vector<SimpleSteer*>::const_iterator i = others.begin(); i != others.end(); i++)
      {
         SimpleSteer& other = **i;
         if (&other != this)
         {
            const float sumOfRadii = radius() + other.radius();
            const float minCenterToCenter = minSeparationDistance + sumOfRadii;
            const Vec3 offset = other.space.position() - space.position();
            const float currentDistance = offset.length();

            if (currentDistance < minCenterToCenter)
            {
               annotate->annotateAvoidCloseNeighbor(*this, other, minSeparationDistance);
               return (-offset).perpendicularComponent(space.forward());
            }
         }
      }

      // otherwise return zero
      return Vec3::zero;
   }


   // ----------------------------------------------------------------------------
   // used by boid behaviors: is a given vehicle within this boid's neighborhood?
   bool SimpleSteer::inBoidNeighborhood(const SimpleSteer& otherVehicle,
         const float minDistance,
         const float maxDistance,
         const float cosMaxAngle)
   {
      if (&otherVehicle == this)
      {
         return false;
      }
      else
      {
         const Vec3 offset = otherVehicle.space.position() - space.position();
         const float distanceSquared = offset.lengthSquared();

         // definitely in neighborhood if inside minDistance sphere
         if (distanceSquared < (minDistance * minDistance))
         {
            return true;
         }
         else
         {
            // definitely not in neighborhood if outside maxDistance sphere
            if (distanceSquared > (maxDistance * maxDistance))
            {
               return false;
            }
            else
            {
               // otherwise, test angular offset from forward axis
               const Vec3 unitOffset = offset / sqrt(distanceSquared);
               const float forwardness = space.forward().dot(unitOffset);
               return forwardness > cosMaxAngle;
            }
         }
      }
   }


   // ----------------------------------------------------------------------------
   // Separation behavior: steer away from neighbors
   Vec3 SimpleSteer::steerForSeparation(const float maxDistance,
         const float cosMaxAngle,
         const std::vector<SimpleSteer*>& flock)
   {
      // steering accumulator and count of neighbors, both initially zero
      Vec3 steering;
      int neighbors = 0;

      // for each of the other vehicles...
      std::vector<SimpleSteer*>::const_iterator flockEndIter = flock.end();
      for (std::vector<SimpleSteer*>::const_iterator otherVehicle = flock.begin(); otherVehicle != flockEndIter; ++otherVehicle)
      {
         if (inBoidNeighborhood(**otherVehicle, radius() * 3, maxDistance, cosMaxAngle))
         {
            // add in steering contribution
            // (opposite of the offset direction, divided once by distance
            // to normalize, divided another time to get 1/d falloff)
            const Vec3 offset = (**otherVehicle).space.position() - space.position();
            const float distanceSquared = offset.dot(offset);
            steering += (offset / -distanceSquared);

            // count neighbors
            ++neighbors;
         }
      }

      // divide by neighbors, then normalize to pure direction
      // bk: Why dividing if you normalize afterwards?
      //     As long as normilization tests for @c 0 we can just call normalize
      //     and safe the branching if.
      /*
      if (neighbors > 0) {
          steering /= neighbors;
          steering = steering.normalize();
      }
      */
      steering = steering.normalize();

      return steering;
   }


   // ----------------------------------------------------------------------------
   // Alignment behavior: steer to head in same direction as neighbors
   Vec3 SimpleSteer::steerForAlignment(const float maxDistance,
         const float cosMaxAngle,
         const std::vector<SimpleSteer*>& flock)
   {
      // steering accumulator and count of neighbors, both initially zero
      Vec3 steering;
      int neighbors = 0;

      // for each of the other vehicles...
      for (std::vector<SimpleSteer*>::const_iterator otherVehicle = flock.begin(); otherVehicle != flock.end(); otherVehicle++)
      {
         if (inBoidNeighborhood(**otherVehicle, radius() * 3, maxDistance, cosMaxAngle))
         {
            // accumulate sum of neighbor's heading
            steering += (**otherVehicle).space.forward();

            // count neighbors
            neighbors++;
         }
      }

      // divide by neighbors, subtract off current heading to get error-
      // correcting direction, then normalize to pure direction
      if (neighbors > 0) steering = ((steering / (float)neighbors) - space.forward()).normalize();

      return steering;
   }


   // ----------------------------------------------------------------------------
   // Cohesion behavior: to to move toward center of neighbors
   Vec3 SimpleSteer::steerForCohesion(const float maxDistance,
         const float cosMaxAngle,
         const std::vector<SimpleSteer*>& flock)
   {
      // steering accumulator and count of neighbors, both initially zero
      Vec3 steering;
      int neighbors = 0;

      // for each of the other vehicles...
      for (std::vector<SimpleSteer*>::const_iterator otherVehicle = flock.begin(); otherVehicle != flock.end(); otherVehicle++)
      {
         if (inBoidNeighborhood(**otherVehicle, radius() * 3, maxDistance, cosMaxAngle))
         {
            // accumulate sum of neighbor's positions
            steering += (**otherVehicle).space.position();

            // count neighbors
            neighbors++;
         }
      }

      // divide by neighbors, subtract off current position to get error-
      // correcting direction, then normalize to pure direction
      if (neighbors > 0) steering = ((steering / (float)neighbors) - space.position()).normalize();

      return steering;
   }


   // ----------------------------------------------------------------------------
   // pursuit of another vehicle (& version with ceiling on prediction time)
   Vec3 SimpleSteer::steerForPursuit(const SimpleSteer& quarry, SimpleAnnotate* annotate)
   {
      return steerForPursuit(quarry, FLT_MAX, annotate);
   }


   Vec3 SimpleSteer::steerForPursuit(const SimpleSteer& quarry,
         const float maxPredictionTime, SimpleAnnotate* annotate)
   {
      // offset from this to quarry, that distance, unit vector toward quarry
      const Vec3 offset = quarry.space.position() - space.position();
      const float distance = offset.length();
      const Vec3 unitOffset = offset / distance;

      // how parallel are the paths of "this" and the quarry
      // (1 means parallel, 0 is pependicular, -1 is anti-parallel)
      const float parallelness = space.forward().dot(quarry.space.forward());

      // how "forward" is the direction to the quarry
      // (1 means dead ahead, 0 is directly to the side, -1 is straight back)
      const float forwardness = space.forward().dot(unitOffset);

      const float directTravelTime = distance / speed();
      const int f = intervalComparison(forwardness, -0.707f, 0.707f);
      const int p = intervalComparison(parallelness, -0.707f, 0.707f);

      float timeFactor = 0; // to be filled in below
      Color color;           // to be filled in below (xxx just for debugging)

      // Break the pursuit into nine cases, the cross product of the
      // quarry being [ahead, aside, or behind] us and heading
      // [parallel, perpendicular, or anti-parallel] to us.
      switch (f)
      {
      case +1:
         switch (p)
         {
         case +1:          // ahead, parallel
            timeFactor = 4;
            color = gBlack;
            break;
         case 0:           // ahead, perpendicular
            timeFactor = 1.8f;
            color = gGray50;
            break;
         case -1:          // ahead, anti-parallel
            timeFactor = 0.85f;
            color = gWhite;
            break;
         }
         break;
      case 0:
         switch (p)
         {
         case +1:          // aside, parallel
            timeFactor = 1;
            color = gRed;
            break;
         case 0:           // aside, perpendicular
            timeFactor = 0.8f;
            color = gYellow;
            break;
         case -1:          // aside, anti-parallel
            timeFactor = 4;
            color = gGreen;
            break;
         }
         break;
      case -1:
         switch (p)
         {
         case +1:          // behind, parallel
            timeFactor = 0.5f;
            color = gCyan;
            break;
         case 0:           // behind, perpendicular
            timeFactor = 2;
            color = gBlue;
            break;
         case -1:          // behind, anti-parallel
            timeFactor = 2;
            color = gMagenta;
            break;
         }
         break;
      }

      // estimated time until intercept of quarry
      const float et = directTravelTime * timeFactor;

      // xxx experiment, if kept, this limit should be an argument
      const float etl = (et > maxPredictionTime) ? maxPredictionTime : et;

      // estimated position of quarry at intercept
      const Vec3 target = quarry.predictFuturePosition(etl);

      // annotation
      annotate->annotationLine(space.position(),
         target,
         (gaudyPursuitAnnotation ? color : gGray40));

      return steerForSeek(target);
   }

   // ----------------------------------------------------------------------------
   // evasion of another vehicle
   Vec3 SimpleSteer::steerForEvasion(const SimpleSteer& menace,
         const float maxPredictionTime)
   {
      // offset from this to menace, that distance, unit vector toward menace
      const Vec3 offset = menace.space.position() - space.position();
      const float distance = offset.length();

      const float roughTime = distance / menace.speed();
      const float predictionTime = ((roughTime > maxPredictionTime) ?
         maxPredictionTime :
         roughTime);

      const Vec3 target = menace.predictFuturePosition(predictionTime);

      return steerForFlee(target);
   }


   // ----------------------------------------------------------------------------
   // tries to maintain a given speed, returns a maxForce-clipped steering
   // force along the forward/backward axis
   Vec3 SimpleSteer::steerForTargetSpeed(const float targetSpeed)
   {
      const float mf = maxForce();
      const float speedError = targetSpeed - speed();
      return space.forward() * clip(speedError, -mf, +mf);
   }
   // ----------------------------------------------------------------------------
   // adjust the steering force passed to applySteeringForce.
   //
   // allows a specific vehicle class to redefine this adjustment.
   // default is to disallow backward-facing steering at low speed.
   //
   // xxx should the default be this ad-hocery, or no adjustment?
   // xxx experimental 8-20-02
   //
   // parameter names commented out to prevent compiler warning from "-W"


   Vec3 SimpleSteer::adjustRawSteeringForce(const Vec3& force,
         const float /* deltaTime */)
   {
      const float maxAdjustedSpeed = 0.2f * maxSpeed();

      if ((speed() > maxAdjustedSpeed) || (force == Vec3::zero))
      {
         return force;
      }
      else
      {
         const float range = speed() / maxAdjustedSpeed;
         // const float cosine = interpolate (pow (range, 6), 1.0f, -1.0f);
         // const float cosine = interpolate (pow (range, 10), 1.0f, -1.0f);
         // const float cosine = interpolate (pow (range, 20), 1.0f, -1.0f);
         // const float cosine = interpolate (pow (range, 100), 1.0f, -1.0f);
         // const float cosine = interpolate (pow (range, 50), 1.0f, -1.0f);
         const float cosine = OpenSteer::interpolate(pow(range, 20), 1.0f, -1.0f);
         return limitMaxDeviationAngle(force, cosine, space.forward());
      }
   }


   // ----------------------------------------------------------------------------
   // xxx experimental 9-6-02
   //
   // apply a given braking force (for a given dt) to our momentum.
   //
   // (this is intended as a companion to applySteeringForce, but I'm not sure how
   // well integrated it is.  It was motivated by the fact that "braking" (as in
   // "capture the flag" endgame) by using "forward * speed * -rate" as a steering
   // force was causing problems in adjustRawSteeringForce.  In fact it made it
   // get NAN, but even if it had worked it would have defeated the braking.
   //
   // maybe the guts of applySteeringForce should be split off into a subroutine
   // used by both applySteeringForce and applyBrakingForce?


   void SimpleSteer::applyBrakingForce(const float rate, const float deltaTime)
   {
      const float rawBraking = speed() * rate;
      const float clipBraking = ((rawBraking < maxForce()) ?
         rawBraking :
         maxForce());

      setSpeed(speed() - (clipBraking * deltaTime));
   }


   // ----------------------------------------------------------------------------
   // apply a given steering force to our momentum,
   // adjusting our orientation to maintain velocity-alignment.


   void SimpleSteer::applySteeringForce(const Vec3& force,
         const float elapsedTime)
   {

      const Vec3 adjustedForce = adjustRawSteeringForce(force, elapsedTime);

      // enforce limit on magnitude of steering force
      const Vec3 clippedForce = adjustedForce.truncateLength(maxForce());

      // compute acceleration and velocity
      Vec3 newAcceleration = (clippedForce / mass());
      Vec3 newVelocity = velocity();

      // damp out abrupt changes and oscillations in steering acceleration
      // (rate is proportional to time step, then clipped into useful range)
      if (elapsedTime > 0)
      {
         const float smoothRate = clip(9 * elapsedTime, 0.15f, 0.4f);
         blendIntoAccumulator(smoothRate,
            newAcceleration,
            _smoothedAcceleration);
      }

      // Euler integrate (per frame) acceleration into velocity
      newVelocity += _smoothedAcceleration * elapsedTime;

      // enforce speed limit
      newVelocity = newVelocity.truncateLength(maxSpeed());

      // update Speed
      setSpeed(newVelocity.length());

      // Euler integrate (per frame) velocity into position
      space.setPosition(space.position() + (newVelocity * elapsedTime));

      // regenerate local space (by default: align vehicle's forward axis with
      // new velocity, but this behavior may be overridden by derived classes.)
      regenerateLocalSpace(newVelocity, elapsedTime);

      // maintain path curvature information
      measurePathCurvature(elapsedTime);

      // running average of recent positions
      //blendIntoAccumulator(elapsedTime * 0.06f, // QQQ
      //   position(),
      //   _smoothedPosition);
   }


   // ----------------------------------------------------------------------------
   // the default version: keep FORWARD parallel to velocity, change UP as
   // little as possible.
   //
   // parameter names commented out to prevent compiler warning from "-W"


   void SimpleSteer::regenerateLocalSpace(const OpenSteer::Vec3& newVelocity,
         const float /* elapsedTime */)
   {
      // adjust orthonormal basis vectors to be aligned with new velocity
      if (speed() > 0) space.regenerateOrthonormalBasisUF(newVelocity / speed());
   }


   // ----------------------------------------------------------------------------
   // alternate version: keep FORWARD parallel to velocity, adjust UP according
   // to a no-basis-in-reality "banking" behavior, something like what birds and
   // airplanes do

   // XXX experimental cwr 6-5-03


   void SimpleSteer::regenerateLocalSpaceForBanking(const Vec3& newVelocity,
         const float elapsedTime, SimpleAnnotate* annotate)
   {
      // the length of this global-upward-pointing vector controls the vehicle's
      // tendency to right itself as it is rolled over from turning acceleration
      const Vec3 globalUp(0, 0.2f, 0);

      // acceleration points toward the center of local path curvature, the
      // length determines how much the vehicle will roll while turning
      const Vec3 accelUp = _smoothedAcceleration * 0.05f;

      // combined banking, sum of UP due to turning and global UP
      const Vec3 bankUp = accelUp + globalUp;

      // blend bankUp into vehicle's UP basis vector
      const float smoothRate = elapsedTime * 3;
      Vec3 tempUp = space.up();
      blendIntoAccumulator(smoothRate, bankUp, tempUp);
      space.setUp(tempUp.normalize());

      annotate->annotationLine (space.position(), space.position() + (globalUp * 4), gWhite);  // XXX
      annotate->annotationLine (space.position(), space.position() + (bankUp   * 4), gOrange); // XXX
      annotate->annotationLine (space.position(), space.position() + (accelUp  * 4), gRed);    // XXX
      annotate->annotationLine (space.position(), space.position() + (space.up ()    * 1), gYellow); // XXX

          // adjust orthonormal basis vectors to be aligned with new velocity
      if (speed() > 0) space.regenerateOrthonormalBasisUF(newVelocity / speed());
   }


   // ----------------------------------------------------------------------------
   // measure path curvature (1/turning-radius), maintain smoothed version


   void SimpleSteer::measurePathCurvature(const float elapsedTime)
   {
      if (elapsedTime > 0)
      {
         const Vec3 dP = _lastPosition - space.position();
         const Vec3 dF = (_lastForward - space.forward()) / dP.length();
         const Vec3 lateral = dF.perpendicularComponent(space.forward());
         const float sign = (lateral.dot(space.side()) < 0) ? 1.0f : -1.0f;
         _curvature = lateral.length() * sign;
        // OpenSteer::blendIntoAccumulator(elapsedTime * 4.0f,
        //    _curvature,
        //    _smoothedCurvature);
         _lastForward = space.forward();
         _lastPosition = space.position();
      }
   }


   // ----------------------------------------------------------------------------
   // draw lines from vehicle's position showing its velocity and acceleration


   void SimpleSteer::annotationVelocityAcceleration(float maxLengthA,
         float maxLengthV)
   {
      /*
      const float desat = 0.4f;
      const float aScale = maxLengthA / maxForce();
      const float vScale = maxLengthV / maxSpeed();
      const Vec3& p = space.position();
      const Color aColor(desat, desat, 1); // bluish
      const Color vColor(1, desat, 1); // pinkish

      annotationLine(p, p + (velocity() * vScale), vColor);
      annotationLine(p, p + (_smoothedAcceleration * aScale), aColor);
      */
   }


   // ----------------------------------------------------------------------------
   // predict position of this vehicle at some time in the future
   // (assumes velocity remains constant, hence path is a straight line)
   //
   // XXX Want to encapsulate this since eventually I want to investigate
   // XXX non-linear predictors.  Maybe predictFutureLocalSpace ?
   //
   // XXX move to a vehicle utility mixin?


   Vec3 SimpleSteer::predictFuturePosition(const float predictionTime) const
   {
      return space.position() + (velocity() * predictionTime);
   }

}