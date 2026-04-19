#pragma once
#include "OpenSteer/Vec3.h"
// ----------------------------------------------------------------------------
// FlowField: an abstract class for a vector field.
//
// Subclasses of FlowField can be used to represent wind, water currents,
// or other vector fields that affect character movement.
namespace OpenSteer {

   class FlowField {
   public:
      virtual ~FlowField() {}
      virtual Vec3 lookup(const Vec3& position) const = 0;
   };

}