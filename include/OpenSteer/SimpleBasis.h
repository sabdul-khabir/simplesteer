#ifndef OPENSTEER_SIMPLEBASIS_H
#define OPENSTEER_SIMPLEBASIS_H

#include "OpenSteer/Vec3.h"
// ----------------------------------------------------------------------------


namespace OpenSteer {
	class SimpleBasis
	{
      // transformation as three orthonormal unit basis vectors and the
      // origin of the local space.  These correspond to the "rows" of
      // a 3x4 transformation matrix with [0 0 0 1] as the final column

   private:

      Vec3 _side;     //    side-pointing unit basis vector
      Vec3 _up;       //  upward-pointing unit basis vector
      Vec3 _forward;  // forward-pointing unit basis vector
      Vec3 _position; // origin of local space

   public:

      // accessors (get and set) for side, up, forward and position
      Vec3 side(void) const { return _side; };
      Vec3 up(void) const { return _up; };
      Vec3 forward(void) const { return _forward; };
      Vec3 position(void) const { return _position; };
      Vec3 setSide(Vec3 s) { return _side = s; };
      Vec3 setUp(Vec3 u) { return _up = u; };
      Vec3 setForward(Vec3 f) { return _forward = f; };
      Vec3 setPosition(Vec3 p) { return _position = p; };
      Vec3 setSide(float x, float y, float z) { return _side.set(x, y, z); };
      Vec3 setUp(float x, float y, float z) { return _up.set(x, y, z); };
      Vec3 setForward(float x, float y, float z) { return _forward.set(x, y, z); };
      Vec3 setPosition(float x, float y, float z) { return _position.set(x, y, z); };


      // ------------------------------------------------------------------------
      // Global compile-time switch to control handedness/chirality: should
      // LocalSpace use a left- or right-handed coordinate system?  This can be
      // overloaded in derived types (e.g. vehicles) to change handedness.

      bool rightHanded(void) const { return true; }

      // ------------------------------------------------------------------------
      // constructors


      SimpleBasis(void)
      {
         resetLocalSpace();
      };

      SimpleBasis(const Vec3& Side,
         const Vec3& Up,
         const Vec3& Forward,
         const Vec3& Position)
         : _side(Side), _up(Up), _forward(Forward), _position(Position) {
      }


      SimpleBasis(const Vec3& Up,
         const Vec3& Forward,
         const Vec3& Position)
         : _side(), _up(Up), _forward(Forward), _position(Position)
      {
         setUnitSideFromForwardAndUp();
      }


      virtual ~SimpleBasis() { /* Nothing to do. */ }
      // ------------------------------------------------------------------------
      // reset transform: set local space to its identity state, equivalent to a
      // 4x4 homogeneous transform like this:
      //
      //     [ X 0 0 0 ]
      //     [ 0 1 0 0 ]
      //     [ 0 0 1 0 ]
      //     [ 0 0 0 1 ]
      //
      // where X is 1 for a left-handed system and -1 for a right-handed system.

      void resetLocalSpace(void)
      {
         _forward.set(0, 0, 1);
         _side = localRotateForwardToSide(_forward);
         _up.set(0, 1, 0);
         _position.set(0, 0, 0);
      };

      // ------------------------------------------------------------------------
      // transform a direction in global space to its equivalent in local space


      Vec3 localizeDirection(const Vec3& globalDirection) const
      {
         // dot offset with local basis vectors to obtain local coordiantes
         return Vec3(globalDirection.dot(_side),
            globalDirection.dot(_up),
            globalDirection.dot(_forward));
      };


      // ------------------------------------------------------------------------
      // transform a point in global space to its equivalent in local space


      Vec3 localizePosition(const Vec3& globalPosition) const
      {
         // global offset from local origin
         Vec3 globalOffset = globalPosition - _position;

         // dot offset with local basis vectors to obtain local coordiantes
         return localizeDirection(globalOffset);
      };


      // ------------------------------------------------------------------------
      // transform a point in local space to its equivalent in global space


      Vec3 globalizePosition(const Vec3& localPosition) const
      {
         return _position + globalizeDirection(localPosition);
      };


      // ------------------------------------------------------------------------
      // transform a direction in local space to its equivalent in global space


      Vec3 globalizeDirection(const Vec3& localDirection) const
      {
         return ((_side * localDirection.x) +
            (_up * localDirection.y) +
            (_forward * localDirection.z));
      };


      // ------------------------------------------------------------------------
      // set "side" basis vector to normalized cross product of forward and up


      void setUnitSideFromForwardAndUp(void)
      {
         // derive new unit side basis vector from forward and up
         if (rightHanded())
            _side.cross(_forward, _up);
         else
            _side.cross(_up, _forward);
         _side = _side.normalize();
      }


      // ------------------------------------------------------------------------
      // regenerate the orthonormal basis vectors given a new forward
      // (which is expected to have unit length)


      void regenerateOrthonormalBasisUF(const Vec3& newUnitForward)
      {
         _forward = newUnitForward;

         // derive new side basis vector from NEW forward and OLD up
         setUnitSideFromForwardAndUp();

         // derive new Up basis vector from new Side and new Forward
         // (should have unit length since Side and Forward are
         // perpendicular and unit length)
         if (rightHanded())
            _up.cross(_side, _forward);
         else
            _up.cross(_forward, _side);
      }


      // for when the new forward is NOT know to have unit length

      void regenerateOrthonormalBasis(const Vec3& newForward)
      {
         regenerateOrthonormalBasisUF(newForward.normalize());
      }


      // for supplying both a new forward and and new up

      void regenerateOrthonormalBasis(const Vec3& newForward,
         const Vec3& newUp)
      {
         _up = newUp;
         regenerateOrthonormalBasis(newForward.normalize());
      }


      // ------------------------------------------------------------------------
      // rotate, in the canonical direction, a vector pointing in the
      // "forward" (+Z) direction to the "side" (+/-X) direction


      Vec3 localRotateForwardToSide(const Vec3& v) const
      {
         return Vec3(rightHanded() ? -v.z : +v.z,
            v.y,
            v.x);
      }

      // not currently used, just added for completeness

      Vec3 globalRotateForwardToSide(const Vec3& globalForward) const
      {
         const Vec3 localForward = localizeDirection(globalForward);
         const Vec3 localSide = localRotateForwardToSide(localForward);
         return globalizeDirection(localSide);
      }
	};
}
#endif //OPENSTEER_SIMPLEBASIS_H