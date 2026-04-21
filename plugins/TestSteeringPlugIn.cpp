// ----------------------------------------------------------------------------
//
// TestSteeringPlugIn.cpp
//
// A simple PlugIn that exercises many of the steering functions provided by
// OpenSteer::SimpleSteer.  It is modeled on the style of the sample plugins
// included with OpenSteerDemo.
//
// - Creates a small flock of test vehicles
// - Provides a set of behavior modes that exercise different steering calls
// - Provides function-key handlers (F1..F8) to switch modes and tweak
//   parameters for steering functions that accept tunable arguments.
//
// ----------------------------------------------------------------------------

#include "PlugIn.h"
#include "Annotation.h"
#include "OpenSteer/SimpleSteer.h"
#include "OpenSteer/Vec3.h"
#include "Utils/Color.h"
#include "OpenSteerDemo.h"
#include "Path/PolylineSegmentedPathwaySingleRadius.h"
#include "utils/Utilities.h"

#include <vector>
#include <iostream>
#include <sstream>
#include <cstdlib> // rand()
#include <cmath>
#include <algorithm>
#include <complex>

using namespace ::OpenSteer;

/// Forward declarations for global helpers and data defined at the end sof this file
PolylineSegmentedPathwaySingleRadius* getTestPath(void);
void drawPathAndObstacles(void);
extern ObstacleGroup gObstacles;

// A simple flow field implementation for bmFlowField
struct SimpleFlowField : public FlowField {
   //Doesn't work yet
   struct PointFlow
   {
      std::complex<double> z;
      std::complex<double> v;
      std::complex<double> znew;
   };
   std::vector<PointFlow> flowfield;

    virtual Vec3 lookup(const Vec3& position) const override {
        return Vec3(-position.z, 0.0f, position.x).normalize() * 2.0f;
    }

    Vec3 LookupNearest(double x, double y)//, const std::vector<PointFlow>& flowfield)
    {
       double bestDist = 1e30;
       Vec3 best = { 0,0,0 };

       for (const auto& p : flowfield)
       {
          double dx = x - p.z.real();
          double dy = y - p.z.imag();

          double d2 = dx * dx + dy * dy;

          if (d2 < bestDist)
          {
             bestDist = d2;

             best = {
                 (float)p.v.real(),
                 (float)p.v.imag(),
                 0.0f
             };
          }
       }

       return best;
    }
      // --------------------------------------------
      // Compute flow vector at arbitrary position
      // --------------------------------------------
    Vec3 LookupFlow(double x, double y)
    {
       // Position as complex number
       std::complex<double> z(x, y);

       // Same rotation as original field
       std::complex<double> rotation =
          std::exp(std::complex<double>(0.0, 3.0 * OPENSTEER_M_PI / 5.0));

       // v := z * exp(i*3*pi/5)
       std::complex<double> v = z * rotation;

       // Normalize
       double mag = std::abs(v);

       if (mag > 1e-10)
          v /= mag;
       else
          v = std::complex<double>(0.0, 0.0);

       // Return as vec3
       return {
           (float)v.real(),   // x component
           (float)v.imag(),   // y component
           0.0f         // z component (2D field)
       };
    }
    void Setup(double xmin, double ymin, double xmax, double ymax, int N)
    {
       const double stepSize = 0.1;
       // Equivalent to exp(i * 3*pi/5) in R
       std::complex<double> rotation = std::exp(
          std::complex<double>(0.0, 3.0 * OPENSTEER_M_PI / 5.0)
       );

       // expand.grid(x,y)
       for (int j = 0; j < N; j++)
       {
          for (int i = 0; i < N; i++)
          {
             double x = xmin + i * (xmax - xmin) / (N - 1);
             double y = ymin + j * (ymax - ymin) / (N - 1);

             std::complex<double> z(x, y);

             // v := z * exp(i*3*pi/5)
             std::complex<double> v = z * rotation;

             // Normalize: v := v / Mod(v)
             double mag = std::abs(v);

             // Avoid division by zero at origin
             if (mag > 1e-10)
                v /= mag;
             else
                v = std::complex<double>(0.0, 0.0);

             // znew := z + .1*v
             std::complex<double> znew = z + stepSize * v;

             flowfield.push_back({ z, v, znew });
          }
       }
    }
};

// ---------------------------------------------------------------------------
// TestSteeringPlugIn : public PlugIn
//
// This plugin creates several instances of SimpleSteer (TestVehicle) and
// in its update loop calls the steering functions in SimpleSteer with
// various parameters.  Function keys (F1..F8) change modes and parameters.
//
// NOTE: a single global instance of the plugin is created at the end of
//       this file, matching the pattern used by other plugins.
//

class TestSteeringPlugIn : public PlugIn
{
public:
    TestSteeringPlugIn (void);
    virtual ~TestSteeringPlugIn ();

    // AbstractPlugIn required methods
    virtual void open (void) override;
    virtual void update (const float currentTime, const float elapsedTime) override;
    virtual void redraw (const float currentTime, const float elapsedTime) override;
    virtual void close (void) override;
    virtual void reset (void) override;

    virtual const char* name (void) override { return "TestSteering"; }

    virtual const char* description(void) override
    {
        return &_descBuffer[0];
	 }
    // selection order (after built-ins)
    virtual float selectionOrderSortKey (void) override { return 10.0f; }

    // allow request for initial selection (default false)
    virtual bool requestInitialSelection (void) override { return false; }

    // function keys for changing mode and parameters
    virtual void handleFunctionKeys (int keyNumber) override;
    virtual void printMiniHelpForFunctionKeys (void) override;
    virtual const char* getFunctionKeyHelp(int keyNumber) override;
    // return vehicles created by this plugin
    virtual const std::vector<SimpleSteer*>& allVehicles (void) override { return _vehicles; }

private:
   void UpdateTarget(const float currentTime, const float elapsedTime);
   void setupMode(void);

    // simple test vehicle (uses SimpleSteer directly)
    struct TestVehicle : public SimpleSteer
    {
       TestVehicle(void) { reset();
         // 10 seconds with 200 points along the trail
         annotate.setTrailParameters(10, 200);
       }

        AnnotationMixin annotate;
    };

    std::vector<SimpleSteer*> _vehicles;
    Vec3 _globalTarget; // a movable target point used by some steering methods

    enum TargetBehavior
    {
       Circle,
       Stationary,
       Sine,
       Circular,
       ZigZag,
       StraightLine,
	    RandomWalk,
       Figure8,
       PingPong,
       Drift,
	    TargetBehaviorCount
    };
    TargetBehavior _targetMode;
	 AnnotationMixin _targetAnnotate; // for visualizing the target's position and trail
    // behavior modes that exercise different steering methods
    enum BehaviorMode
    {
       bmWander = 0,
       bmSeek,
       bmFlee,
       bmxxxSeek,
       bmxxxFlee,
       bmFollowPath,
       bmStayOnPath,
       bmAvoidObstacles,
       bmPursuit,
       bmEvasion,
       bmSeparation,
       bmAlignment,
       bmCohesion,
       bmBoidsCombine,
       bmAvoidNeighbors,
       bmTargetSpeed,
       bmArrival,
       bmOffsetPursuit,
       bmLeaderFollowing,
       bmWallFollowing,
       bmContainment,
       bmFlowField,
       bmExplore,
       bmForage,
       bmInterpose,
       bmShadow,
       bmDocking,
       bmHide,
       bmCount
    };

    int _mode;
    // parameters tunable via function keys (F2..F7)
    float _minTimeToCollision;   // used by avoid-neighbors
    float _maxPredictionTime;    // used by pursuit/evasion
    float _targetSpeed;          // used by steerForTargetSpeed
    Vec3  _pursuitOffset;         // used by steerForOffsetPursuit

    SimpleFlowField _flowField;
    std::vector<Vec3> _foodPositions;

	 char _descBuffer[2048]; // for assembling description string with current parameter values
};

// ---------------------------------------------------------------------------

TestSteeringPlugIn::TestSteeringPlugIn (void)
    : _globalTarget (0,0,0),
      _mode (bmWander),
      _minTimeToCollision (2.0f),
      _maxPredictionTime (5.0f),
      _targetSpeed (1.0f),
      _targetMode(Circle),
      _pursuitOffset(5, 0, 0)
{
	memset(_descBuffer, 0, sizeof(_descBuffer));
    // register plugin instance in the registry (via PlugIn ctor)
   // addToRegistry(); // Note: PlugIn::addToRegistry is private; this call is only
                     // symbolic to match single-instance pattern. The global
                     // instance below will be constructed and registered.
}

TestSteeringPlugIn::~TestSteeringPlugIn ()
{
    close();
}

// ---------------------------------------------------------------------------

void TestSteeringPlugIn::open (void)
{
    // create a small flock (10 vehicles) arranged roughly in a circle
    const int count = 12;
    const float radius = 6.0f;
    _vehicles.clear();
    for (int i = 0; i < count; ++i)
    {
        TestVehicle* v = new TestVehicle();
        const float ang = (OPENSTEER_M_PI * 2.0f * float(i)) / float(count);
        const Vec3 pos(radius * cosf(ang), 0.0f, radius * sinf(ang));
        v->space.setPosition(pos);
        v->space.setForward((Vec3::zero - pos).normalize()); // initially point to center
        v->setRadius(0.5f);
        v->setMass(1.0f);
        v->setMaxForce(0.5f);
        v->setMaxSpeed(3.0f);
        v->setSpeed(1.0f);
        _vehicles.push_back(v);
    }

    // set a target a short distance in front of the origin
    _globalTarget = Vec3(0.0f, 0.0f, 0.0f);

    // initialize food positions for foraging
    _foodPositions.clear();
    for (int i = 0; i < 20; ++i)
        _foodPositions.push_back(Vec3(frandom2(-15, 15), 0, frandom2(-15, 15)));

    setupMode();

    // initialize camera
    OpenSteerDemo::init2dCamera(_vehicles[0]);
    OpenSteerDemo::camera.mode = Camera::cmFixedDistanceOffset;
    OpenSteerDemo::camera.fixedTarget.set(15, 0, 0);
    OpenSteerDemo::camera.fixedPosition.set(80, 60, 0);

    std::cout << "[TestSteering] opened with " << _vehicles.size() << " vehicles\n";
    std::cout << "[TestSteering] starting mode: Wander (F1 to cycle modes)\n";
}

void TestSteeringPlugIn::close (void)
{
    for (size_t i = 0; i < _vehicles.size(); ++i)
    {
        delete _vehicles[i];
    }
    _vehicles.clear();
}

void TestSteeringPlugIn::reset (void)
{
    close();
    open();
}

void TestSteeringPlugIn::setupMode(void)
{
    // Reset target behavior defaults
    _targetMode = Circle;

    switch (_mode)
    {
    case bmWander:
    case bmExplore:
        _targetMode = Stationary;
        break;

    case bmFollowPath:
    case bmStayOnPath:
    case bmShadow:
        _targetMode = Stationary;
        // Position vehicles near path start
        if (getTestPath())
        {
            Vec3 startPos = getTestPath()->point(0);
            for (size_t i = 0; i < _vehicles.size(); ++i)
                _vehicles[i]->space.setPosition(startPos + Vec3(frandom2(-2, 2), 0, frandom2(-2, 2)));
        }
        break;

    case bmAvoidObstacles:
    case bmWallFollowing:
        _targetMode = StraightLine;
        // Reset vehicles to face the obstacle course from a distance
        for (size_t i = 0; i < _vehicles.size(); ++i)
            _vehicles[i]->space.setPosition(Vec3(-30, 0, frandom2(-5, 5)));
        break;

    case bmContainment:
        _targetMode = Stationary;
        _globalTarget = Vec3::zero;
        // Ensure vehicles are inside the containment radius
        for (size_t i = 0; i < _vehicles.size(); ++i)
            _vehicles[i]->space.setPosition(Vec3(frandom2(-5, 5), 0, frandom2(-5, 5)));
        break;

    case bmSeparation:
    case bmAlignment:
    case bmCohesion:
    case bmBoidsCombine:
        // Start in a tight cluster to see boid behavior clearly
        for (size_t i = 0; i < _vehicles.size(); ++i)
            _vehicles[i]->space.setPosition(Vec3(frandom2(-2, 2), 0, frandom2(-2, 2)));
        break;

    case bmTargetSpeed:
        _targetMode = Stationary;
        break;

    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// update:
//   For each vehicle compute a steering vector by calling the corresponding
//   SimpleSteer steering function(s) and apply the steering using
//   SimpleSteer::applySteeringForce.
// ---------------------------------------------------------------------------

void TestSteeringPlugIn::update (const float currentTime, const float elapsedTime)
{

    // convenience ref to all vehicles for neighborhood-based methods
    std::vector<SimpleSteer*>& others = _vehicles;

    for (size_t i = 0; i < _vehicles.size(); ++i)
    {
        SimpleSteer* v = _vehicles[i];
        Vec3 steering = Vec3::zero;

        switch (_mode)
        {
        case bmWander:
            steering = v->steerForWander(elapsedTime);
            break;

        case bmSeek:
            steering = v->steerForSeek(_globalTarget);
            break;

        case bmFlee:
            steering = v->steerForFlee(_globalTarget);
            break;

        case bmxxxSeek:
           steering = v->xxxsteerForSeek(_globalTarget);
           break;

        case bmxxxFlee:
           steering = v->xxxsteerForFlee(_globalTarget);
           break;

        case bmFollowPath:
           steering = v->steerToFollowPath(1, 3.0f, *getTestPath(), &((TestVehicle*)v)->annotate);
           break;

        case bmStayOnPath:
           steering = v->steerToStayOnPath(3.0f, *getTestPath());
           break;

        case bmAvoidObstacles:
           steering = v->steerToAvoidObstacles(_minTimeToCollision, gObstacles, &((TestVehicle*)v)->annotate);
           break;

        case bmPursuit:
            {
                // pick another vehicle as quarry (next in list)
                SimpleSteer& quarry = *(*(&others[(i+1) % others.size()]));
                steering = v->steerForPursuit(quarry, _maxPredictionTime, &((TestVehicle*)v)->annotate);
            }
            break;

        case bmEvasion:
            {
                SimpleSteer& menace = *(*(&others[(i+1) % others.size()]));
                steering = v->steerForEvasion(menace, _maxPredictionTime);
            }
            break;

        case bmSeparation:
            steering = v->steerForSeparation(5.0f, 0.707f, others);
            break;

        case bmAlignment:
            steering = v->steerForAlignment(5.0f, 0.707f, others);
            break;

        case bmCohesion:
            steering = v->steerForCohesion(5.0f, 0.707f, others);
            break;

        case bmBoidsCombine:
            {
                Vec3 sSep = v->steerForSeparation(3.0f, 0.707f, others);
                Vec3 sAli = v->steerForAlignment(6.0f, 0.707f, others);
                Vec3 sCoh = v->steerForCohesion(6.0f, 0.707f, others);
                // simple weighted blend
                steering = sSep * 1.5f + sAli * 1.0f + sCoh * 1.0f;
            }
            break;

        case bmAvoidNeighbors:
            steering = v->steerToAvoidNeighbors(_minTimeToCollision, others, &((TestVehicle*)v)->annotate);
            break;
        case bmTargetSpeed:
            steering = v->steerForTargetSpeed(_targetSpeed);
            break;
        case bmArrival:
           steering = v->steerForArrival(_globalTarget);
           break;
        case bmOffsetPursuit:
        {
           // pick another vehicle as quarry (next in list)
           SimpleSteer& quarry = *(*(&others[(i + 1) % others.size()]));
           steering = v->steerForOffsetPursuit(quarry, _pursuitOffset);
        }
            break;
        case bmLeaderFollowing:
        {
           // pick another vehicle as quarry (next in list)
           SimpleSteer& quarry = *(*(&others[(i + 1) % others.size()]));
           steering = v->steerForLeaderFollowing(quarry, 5.0f);
        }
            break;
        case bmWallFollowing:
        {
           steering = v->steerForWallFollowing(_minTimeToCollision, gObstacles, 2.0f, &((TestVehicle*)v)->annotate);
        }
            break;
        case bmContainment:
        {
           steering = v->steerForContainment(Vec3::zero, 7.0f, 1.2f);
        }
            break;
        case bmFlowField:
        {
           steering = v->steerToFollowFlowField(_flowField);
        }
            break;
        case bmExplore:
        {
           steering = v->steerForExplore(elapsedTime, 3.0f, 20.0f, _globalTarget);
        }
            break;
        case bmForage:
        {
           steering = v->steerForForage(_foodPositions, elapsedTime);
        }
            break;
        case bmInterpose:
        {
           steering = v->steerForInterpose(*others[0], *others[1]);
        }
            break;
        case bmShadow:
        {
           steering = v->steerForShadow(*getTestPath(), 3.0f, 2.0f);
        }
            break;
        case bmDocking:
        {
           // pick another vehicle as quarry (next in list)
           SimpleSteer& quarry = *(*(&others[(i + 1) % others.size()]));
           steering = v->steerForDocking(quarry);
        }
            break;
        case bmHide:
        {
           steering = v->steerForHide(*others[0], others, 2.0f, _maxPredictionTime);
        }
            break;
        default:
            steering = Vec3::zero;
            break;
        }

        // Clip steering to maxForce already in applySteeringForce
        v->applySteeringForce(steering, elapsedTime);

        // record trail for annotation if enabled
        if (annotationIsOn())
        {
            // record trail vertex using global clock time

            // use global procedural function if available
            ((TestVehicle*)v)->annotate.recordTrailVertex(currentTime, v->space.position());
        }
    }

    UpdateTarget(currentTime, elapsedTime);

    // selected vehicle (user can mouse click to select another)
    const SimpleSteer* selected = OpenSteerDemo::selectedVehicle;

    // vehicle nearest mouse (to be highlighted)
    const SimpleSteer* nearMouse = OpenSteerDemo::vehicleNearestToMouse();

    // update camera
    OpenSteerDemo::updateCamera(currentTime, elapsedTime, selected);

    // highlight vehicle nearest mouse
    OpenSteerDemo::highlightVehicleUtility(nearMouse);
}

// ---------------------------------------------------------------------------
// redraw:
//   draw each vehicle as a small disk and annotate steering vectors and
//   parameters. Uses the global deferred annotation routines provided by
//   Annotation.h
// ---------------------------------------------------------------------------

void TestSteeringPlugIn::redraw (const float currentTime, const float elapsedTime)
{
    // draw each vehicle as a small disk on XZ plane and a forward vector
    const Color bodyColor(0.2f, 0.6f, 1.0f);
    const Color selectedColor(1.0f, 0.2f, 0.2f);
    const float diskRadius = 0.4f;

    for (size_t i = 0; i < _vehicles.size(); ++i)
    {
        const SimpleSteer* v = _vehicles[i];
        drawXZDisk(diskRadius, v->space.position(), bodyColor, 8);

        // draw forward vector
        const Vec3 fw = v->space.forward() * (v->radius() * 2.0f);
        drawLine(v->space.position(), v->space.position() + fw, selectedColor);

        ((TestVehicle*)v)->annotate.drawTrail();
    }

    // Draw environment visuals based on the current mode
    if (_mode == bmFollowPath || _mode == bmStayOnPath || _mode == bmShadow)
        drawPathAndObstacles();
    else if (_mode == bmAvoidObstacles || _mode == bmWallFollowing)
        drawPathAndObstacles();
    else if (_mode == bmContainment)
        drawXZCircle(7.0f, Vec3::zero, gWhite, 40);
    else if (_mode == bmForage)
    {
        for (const auto& pos : _foodPositions)
            drawXZDisk(0.1f, pos, Color(1, 1, 0), 6);
    }

    // draw the target
    drawXZDisk(0.2f, _globalTarget, Color(1,0,0), 8);

	 _targetAnnotate.drawTrail(gRed, gDarkRed);
    // draw text annotation for current mode and parameters
    std::ostringstream msg;
    msg << "[TestSteering] Mode: ";
    switch (_mode)
    {
    case bmWander: msg << "Wander (steerForWander)"; break;
    case bmSeek: msg << "Seek (steerForSeek)"; break;
    case bmFlee: msg << "Flee (steerForFlee)"; break;
    case bmxxxSeek: msg << "xxxSeek (xxxsteerForSeek)"; break;
    case bmxxxFlee: msg << "xxxFlee (xxxsteerForFlee)"; break;
    case bmFollowPath: msg << "Follow Path (steerToFollowPath)"; break;
    case bmStayOnPath: msg << "Stay On Path (steerToStayOnPath)"; break;
    case bmAvoidObstacles: msg << "Avoid Obstacles (steerToAvoidObstacles)"; break;
    case bmPursuit: msg << "Pursuit (steerForPursuit)"; break;
    case bmEvasion: msg << "Evasion (steerForEvasion)"; break;
    case bmSeparation: msg << "Separation (steerForSeparation)"; break;
    case bmAlignment: msg << "Alignment (steerForAlignment)"; break;
    case bmCohesion: msg << "Cohesion (steerForCohesion)"; break;
    case bmBoidsCombine: msg << "Boids Combine (Sep+Ali+Coh)"; break;
    case bmAvoidNeighbors: msg << "Avoid Neighbors (steerToAvoidNeighbors)"; break;
    case bmTargetSpeed: msg << "Target Speed (steerForTargetSpeed)"; break;
    case bmArrival: msg << "Arrival (steerForArrival)"; break;
    case bmOffsetPursuit: msg << "Offset Pursuit (steerForOffsetPursuit)"; break;
    case bmLeaderFollowing: msg << "Leader Following (steerForLeaderFollowing)"; break;
    case bmWallFollowing: msg << "Wall Following (steerForWallFollowing)"; break;
    case bmContainment: msg << "Containment (steerForContainment)"; break;
    case bmFlowField: msg << "FlowField (steerForFlowField)"; break;
    case bmExplore: msg << "Explore (steerForExplore)"; break;
    case bmForage: msg << "Forage (steerForForage)"; break;
    case bmInterpose: msg << "Interpose (steerForInterpose)"; break;
    case bmShadow: msg << "Shadow (steerForShadow)"; break;
    case bmDocking: msg << "Docking (steerForDocking)"; break;
    case bmHide: msg << "Hide (steerForHide)"; break;
    default: msg << "Unknown"; break;
    }

    msg << std::endl << "  | minTimeToCollision=" << _minTimeToCollision
        << "  maxPrediction=" << _maxPredictionTime
        << "  targetSpeed=" << _targetSpeed;

    //OpenSteerDemo::printMessage(msg.str().c_str());
	 strncpy(_descBuffer, msg.str().c_str(), sizeof(_descBuffer) - 1);
	 _descBuffer[sizeof(_descBuffer) - 1] = '\0';
}

// ---------------------------------------------------------------------------
// handleFunctionKeys:
//   Interpret F1..F8 to control mode and tuning parameters
// ---------------------------------------------------------------------------

void TestSteeringPlugIn::handleFunctionKeys (int keyNumber)
{
    // OpenSteerDemo typically uses 1..12 for F1..F12; plugin receives that index.
    switch (keyNumber)
    {
    case 1: // F1: cycle behavior mode
        _mode = (_mode + 1) % bmCount;
        setupMode();
        std::cout << "[TestSteering] mode -> " << _mode << std::endl;
        break;

    case 2: // F2: decrease minTimeToCollision
        _minTimeToCollision = max(0.1f, _minTimeToCollision - 0.5f);
        std::cout << "[TestSteering] minTimeToCollision -> " << _minTimeToCollision << std::endl;
        break;

    case 3: // F3: increase minTimeToCollision
        _minTimeToCollision += 0.5f;
        std::cout << "[TestSteering] minTimeToCollision -> " << _minTimeToCollision << std::endl;
        break;

    case 4: // F4: decrease maxPredictionTime
        _maxPredictionTime = max(0.1f, _maxPredictionTime - 0.5f);
        std::cout << "[TestSteering] maxPredictionTime -> " << _maxPredictionTime << std::endl;
        break;

    case 5: // F5: increase maxPredictionTime
        _maxPredictionTime += 0.5f;
        std::cout << "[TestSteering] maxPredictionTime -> " << _maxPredictionTime << std::endl;
        break;

    case 6: // F6: decrease targetSpeed
        _targetSpeed = max(0.0f, _targetSpeed - 0.1f);
        std::cout << "[TestSteering] targetSpeed -> " << _targetSpeed << std::endl;
        break;

    case 7: // F7: increase targetSpeed
        _targetSpeed += 0.1f;
        std::cout << "[TestSteering] targetSpeed -> " << _targetSpeed << std::endl;
        break;

    case 8: // F8: teleport global target to random location (useful to test Seek/Flee)
        _globalTarget.x = (rand() % 200 - 100) / 10.0f;
        _globalTarget.z = (rand() % 200 - 100) / 10.0f;
        _globalTarget.y = 0.0f;
        std::cout << "[TestSteering] globalTarget -> " << _globalTarget.x << "," << _globalTarget.y << "," << _globalTarget.z << std::endl;
        break;

    case 9: // F9: cycle target behavior mode
        _targetMode = static_cast<TargetBehavior>((_targetMode + 1) % TargetBehaviorCount);
        std::cout << "[TestSteering] targetMode -> " << _targetMode << std::endl;
		  break;
    case 10: // F10:
       break;
    case 11: // F11:
       break;
    case 12: // F12:
       break;
    default:
        // ignore other function keys
        break;
    }
}

void TestSteeringPlugIn::printMiniHelpForFunctionKeys (void)
{
    OpenSteerDemo::printMessage("TestSteering PlugIn F-keys:");
    OpenSteerDemo::printMessage("F1 : cycle behavior mode");
    OpenSteerDemo::printMessage("F2 : dec minTimeToCollision (avoidNeighbors)");
    OpenSteerDemo::printMessage("F3 : inc minTimeToCollision (avoidNeighbors)");
    OpenSteerDemo::printMessage("F4 : dec maxPredictionTime (pursuit/evasion)");
    OpenSteerDemo::printMessage("F5 : inc maxPredictionTime (pursuit/evasion)");
    OpenSteerDemo::printMessage("F6 : dec targetSpeed (steerForTargetSpeed)");
    OpenSteerDemo::printMessage("F7 : inc targetSpeed (steerForTargetSpeed)");
    OpenSteerDemo::printMessage("F8 : move global test target to random location (seek/flee)");
    OpenSteerDemo::printMessage("F9 : change motion of target");
    OpenSteerDemo::printMessage("F10: ");
    OpenSteerDemo::printMessage("F11: ");
    OpenSteerDemo::printMessage("F12: ");
}

const char* TestSteeringPlugIn::getFunctionKeyHelp(int keyNumber)
{
   switch (keyNumber)
    {
    case 1: return "F1 : cycle behavior mode";
    case 2: return "F2 : dec minTimeToCollision (avoidNeighbors)";
    case 3: return "F3 : inc minTimeToCollision (avoidNeighbors)";
    case 4: return "F4 : dec maxPredictionTime (pursuit/evasion)";
    case 5: return "F5 : inc maxPredictionTime (pursuit/evasion)";
    case 6: return "F6 : dec targetSpeed (steerForTargetSpeed)";
    case 7: return "F7 : inc targetSpeed (steerForTargetSpeed)";
    case 8: return "F8 : move global test target to random location (seek/flee)";
    case 9: return "F9 : change motion of target";
    case 10:return "";
    case 11:return "";
    case 12:return "";
    default: return NULL;
	}
}

void TestSteeringPlugIn::UpdateTarget(const float currentTime, const float elapsedTime)
{
   char buf[1024];
   snprintf(buf, 1024, "time:%f elasped:%f", currentTime, elapsedTime);

      switch (_targetMode)
      {
         case Circle:
         {
            // move the global target slowly in a circle for dynamic tests
            const float t = currentTime;
            _globalTarget.x = 4.0f * cosf(t * 0.3f);
            _globalTarget.z = 4.0f * sinf(t * 0.3f);
            _globalTarget.y = 0.0f;
         }
			break;
         case Stationary:
         // do nothing
			break;
         case Sine:
         {
            const float vel = 4.0f;
			   const float angularSpeed = 0.3f;
			   const float amplitude = 4.0f;
			   _globalTarget.x = vel * currentTime;
			   _globalTarget.z = amplitude * sinf(currentTime * angularSpeed);
            _globalTarget.y = 0.0f;
         }
         break;
         case Circular:
         {
            const float t = currentTime;
            const float radius = 1.1f * t;//growth
				const float angularSpeed = 0.3f;
            _globalTarget.x = radius * cosf(t * angularSpeed);
            _globalTarget.z = radius * sinf(t * angularSpeed);
            _globalTarget.y = 0.0f;
         }
			break;
         case ZigZag:
         {
            const float t = currentTime;
            const float vel = 4.0f;
            const float amplitude = 4.0f;
				const float w = 0.3f;//angular velocity of zigzag

            _globalTarget.x = amplitude * (2.0 / OPENSTEER_M_PI) * asinf(sinf(w * t));
            _globalTarget.z = vel * t;
            _globalTarget.y = 0.0f;
		   } 
         break;
         case StraightLine:
         {
            const float t = currentTime;
            const float vel = 4.0f;
            _globalTarget.x = vel * currentTime;
            _globalTarget.z = 0.0f;
            _globalTarget.y = 0.0f;
			}
         break;
         case RandomWalk:
         {
            //_globalTarget.x += (rand() % 200 - 100) / 10.0f * currentTime;
            //_globalTarget.z += (rand() % 200 - 100) / 10.0f * currentTime;
            _globalTarget.x += frandom01();
            _globalTarget.z += frandom01();
            _globalTarget.y = 0.0f;
			}
         break;
         case Figure8://Lissajous
         {
            const float A = 80.0f;
            const float B = 40.0f;
            const float Phase = 0.0;
            _globalTarget.x = A * sin(currentTime);
            _globalTarget.z = B * sin(2 * currentTime + Phase);
            _globalTarget.y = 0.0f;
         }
         break;
         case PingPong:
         {
            const float A = 100.0f;
            const float Freq = 0.5f;
            _globalTarget.x = A * (2.0f / OPENSTEER_M_PI) * asin(sin(Freq * currentTime));
            _globalTarget.z = 0;
            _globalTarget.y = 0.0f;
         }
         break;
         case Drift:
         {
            const float r = 80.0f;
            float xx = r * cos(currentTime);
            float yy = r * sin(currentTime);
            _globalTarget.x = xx + 8.0f * sin(7.0f * currentTime);
            _globalTarget.z = yy + 5.0f * cos(5.0f * currentTime);
            _globalTarget.y = 0.0f;
         }
         break;
         default:
            break;
      }
      _targetAnnotate.recordTrailVertex(currentTime, _globalTarget);
}
// ----------------------------------------------------------------------------
// create path for PlugIn 
//
//
//        | gap |
//
//        f      b
//        |\    /\        -
//        | \  /  \       ^
//        |  \/    \      |
//        |  /\     \     |
//        | /  \     c   top
//        |/    \g  /     |
//        /        /      |
//       /|       /       V      z     y=0
//      / |______/        -      ^
//     /  e      d               |
//   a/                          |
//    |<---out-->|               o----> x
//

PolylineSegmentedPathwaySingleRadius* gTestPath = NULL;
SphereObstacle gObstacle1;
SphereObstacle gObstacle2;
ObstacleGroup gObstacles;
Vec3 gEndpoint0;
Vec3 gEndpoint1;
bool gUseDirectedPathFollowing = true;
// ------------------------------------ xxxcwr11-1-04 fixing steerToAvoid
RectangleObstacle gObstacle3(7, 7);
// ------------------------------------ xxxcwr11-1-04 fixing steerToAvoid
PolylineSegmentedPathwaySingleRadius* getTestPath(void)
{
   if (gTestPath == NULL)
   {
      const float pathRadius = 2;

      const PolylineSegmentedPathwaySingleRadius::size_type pathPointCount = 7;
      const float size = 30;
      const float top = 2 * size;
      const float gap = 1.2f * size;
      const float out = 2 * size;
      const float h = 0.5;
      const Vec3 pathPoints[pathPointCount] =
      { Vec3(h + gap - out,     0,  h + top - out),  // 0 a
       Vec3(h + gap,         0,  h + top),      // 1 b
       Vec3(h + gap + (top / 2), 0,  h + top / 2),    // 2 c
       Vec3(h + gap,         0,  h),          // 3 d
       Vec3(h,             0,  h),          // 4 e
       Vec3(h,             0,  h + top),      // 5 f
       Vec3(h + gap,         0,  h + top / 2) };   // 6 g

      gObstacle1.center = interpolate<Vec3>(0.2f, pathPoints[0], pathPoints[1]);
      gObstacle2.center = interpolate<Vec3>(0.5f, pathPoints[2], pathPoints[3]);
      gObstacle1.radius = 3;
      gObstacle2.radius = 5;
      gObstacles.push_back(&gObstacle1);
      gObstacles.push_back(&gObstacle2);
      // ------------------------------------ xxxcwr11-1-04 fixing steerToAvoid

      gObstacles.push_back(&gObstacle3);

      //         // rotated to be perpendicular with path
      //         gObstacle3.setForward (1, 0, 0);
      //         gObstacle3.setSide (0, 0, 1);
      //         gObstacle3.setPosition (20, 0, h);

      //         // moved up to test off-center
      //         gObstacle3.setForward (1, 0, 0);
      //         gObstacle3.setSide (0, 0, 1);
      //         gObstacle3.setPosition (20, 3, h);

      //         // rotated 90 degrees around path to test other local axis
      //         gObstacle3.setForward (1, 0, 0);
      //         gObstacle3.setSide (0, -1, 0);
      //         gObstacle3.setUp (0, 0, -1);
      //         gObstacle3.setPosition (20, 0, h);

              // tilted 45 degrees
      gObstacle3.space.setForward(Vec3(1, 1, 0).normalize());
      gObstacle3.space.setSide(0, 0, 1);
      gObstacle3.space.setUp(Vec3(-1, 1, 0).normalize());
      gObstacle3.space.setPosition(20, 0, h);

      //         gObstacle3.setSeenFrom (Obstacle::outside);
      //         gObstacle3.setSeenFrom (Obstacle::inside);
      gObstacle3.setSeenFrom(Obstacle::both);

      // ------------------------------------ xxxcwr11-1-04 fixing steerToAvoid

      gEndpoint0 = pathPoints[0];
      gEndpoint1 = pathPoints[pathPointCount - 1];

      gTestPath = new PolylineSegmentedPathwaySingleRadius(pathPointCount,
         pathPoints,
         pathRadius,
         false);
   }
   return gTestPath;
}

void drawPathAndObstacles(void)
{
   // draw a line along each segment of path
   const PolylineSegmentedPathwaySingleRadius& path = *getTestPath();
   for (unsigned int i = 1; i < path.pointCount(); ++i) 
   {
      drawLine(path.point(i), path.point(i - 1), gRed);
   }

   // draw obstacles
   drawXZCircle(gObstacle1.radius, gObstacle1.center, gWhite, 40);
   drawXZCircle(gObstacle2.radius, gObstacle2.center, gWhite, 40);
   // ------------------------------------ xxxcwr11-1-04 fixing steerToAvoid
   {
      float w = gObstacle3.width * 0.5f;
      Vec3 p = gObstacle3.space.position();
      Vec3 s = gObstacle3.space.side();
      drawLine(p + (s * w), p + (s * -w), gWhite);

      Vec3 v1 = gObstacle3.space.globalizePosition(Vec3(w, w, 0));
      Vec3 v2 = gObstacle3.space.globalizePosition(Vec3(-w, w, 0));
      Vec3 v3 = gObstacle3.space.globalizePosition(Vec3(-w, -w, 0));
      Vec3 v4 = gObstacle3.space.globalizePosition(Vec3(w, -w, 0));

      drawLine(v1, v2, gWhite);
      drawLine(v2, v3, gWhite);
      drawLine(v3, v4, gWhite);
      drawLine(v4, v1, gWhite);
   }
   // ------------------------------------ xxxcwr11-1-04 fixing steerToAvoid
}
// ---------------------------------------------------------------------------
// instantiate the plugin (single global instance)
// ---------------------------------------------------------------------------

static TestSteeringPlugIn gTestSteeringPlugIn;  //register plugin
