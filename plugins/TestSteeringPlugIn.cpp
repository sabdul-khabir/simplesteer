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
#include "OpenSteer/Vec3Utilities.h"
#include "utils/Color.h"
#include "OpenSteerDemo.h"
#include "path/PolylineSegmentedPathwaySingleRadius.h"
#include "utils/Utilities.h"

#include <vector>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cstdlib> // rand()
#include <cmath>
#include <algorithm>
#include <complex>

using namespace ::OpenSteer;

/// Forward declarations for global helpers and data defined at the end of this file
PolylineSegmentedPathwaySingleRadius* getTestPath(void);
void drawTestPath(void);
void drawTestObstacles(void);
void drawPathAndObstacles(void);
extern ObstacleGroup gObstacles;

// A simple flow field implementation for bmFlowField.
//
// The field is defined in the complex plane as v(z) = z * exp(i*3*pi/5),
// normalized (an outward spiral).  The simulation runs on the XZ ground
// plane, so complex (re, im) maps to world (x, z): lookups take
// (position.x, position.z) and return Vec3(re, 0, im).
struct SimpleFlowField : public FlowField {
   struct PointFlow
   {
      std::complex<double> z;
      std::complex<double> v;
      std::complex<double> znew;
   };
   std::vector<PointFlow> flowfield;
   float flowSpeed = 2.0f; // magnitude of the returned desired velocity

    virtual Vec3 lookup(const Vec3& position) const override {
        // use the sampled grid when it has been set up, otherwise the
        // analytic field
        const Vec3 dir = flowfield.empty()
           ? LookupFlow(position.x, position.z)
           : LookupNearest(position.x, position.z);
        return dir * flowSpeed;
    }

    Vec3 LookupNearest(double x, double y) const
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
                 (float)p.v.real(), // x
                 0.0f,              // y (ground plane)
                 (float)p.v.imag()  // z
             };
          }
       }

       return best;
    }
      // --------------------------------------------
      // Compute flow vector at arbitrary position
      // --------------------------------------------
    Vec3 LookupFlow(double x, double y) const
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

       // Return as vec3 on the XZ ground plane
       return {
           (float)v.real(),   // x component
           0.0f,              // y component (ground plane)
           (float)v.imag()    // z component
       };
    }
    void Setup(double xmin, double ymin, double xmax, double ymax, int N)
    {
       flowfield.clear();
       if (N < 2) return;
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
// Visual test bench for OpenSteer::SimpleSteer.  Every steering behavior has
// its own mode (F1 / F10 to step forward / back).  Each mode:
//   - lays the vehicles out in a scenario chosen to make the behavior obvious
//     (setupMode),
//   - drives them with that behavior (update), and
//   - draws guides that show what the behavior is reacting to (redraw).
// The text in the upper left names the steering call under test and says
// what you should see.
//
// NOTE: a single global instance of the plugin is created at the end of
//       this file, matching the pattern used by other plugins.
//

namespace {
   const Color kBodyColor    (0.20f, 0.60f, 1.00f); // ordinary test vehicle
   const Color kHeadingColor (1.00f, 0.20f, 0.20f); // heading tick
   const Color kRoleColor    (1.00f, 0.25f, 0.20f); // quarry / leader / menace
   const Color kRoleColor2   (1.00f, 0.65f, 0.10f); // second special vehicle, slots
   const Color kFocusColor   (1.00f, 1.00f, 0.25f); // focus vehicle, targets
   const Color kGuideColor   (0.45f, 0.45f, 0.45f); // guide lines and circles
   const Color kStationColor (0.30f, 0.90f, 0.40f); // docking stations

   const float kCruiseSpeed           = 1.5f;  // forward speed for "driving" modes
   const float kObstacleCruiseSpeed   = 2.5f;  // obstacle field lanes (long course)
   const float kArrivalSlowingRadius  = 6.0f;  // drawn around the arrival target
   const float kCloseNeighborDistance = 1.0f;  // steerToAvoidCloseNeighbors gap
   const float kArenaRadius           = 18.0f; // containment for roaming roles
   const float kLeaderBehind          = 3.0f;  // steerForLeaderFollowing distance
   const float kHidePillarRadius      = 1.5f;
   const int   kHidePillarCount       = 5;

   float ringAngle(size_t i, size_t n)
   {
      return (float(OPENSTEER_M_PI) * 2.0f * float(i)) / float(n ? n : 1);
   }

   Vec3 ringPoint(size_t i, size_t n, float radius)
   {
      const float a = ringAngle(i, n);
      return Vec3(radius * cosf(a), 0.0f, radius * sinf(a));
   }

   Vec3 randomPointInDisk(float radius)
   {
      return RandomUnitVectorOnXZPlane() * (radius * sqrtf(frandom01()));
   }
}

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
    // simple test vehicle (uses SimpleSteer directly)
    struct TestVehicle : public SimpleSteer
    {
       TestVehicle(void) : color(kBodyColor), pathDirection(1)
       {
         // (SimpleSteer's constructor already calls reset())
         // 10 seconds with 200 points along the trail
         annotate.setTrailParameters(10, 200);
       }

        AnnotationMixin annotate;
        Vec3  exploreTarget; // per-vehicle target for steerForExplore
        Vec3  home;          // respawn point for modes that loop
        Color color;         // body color (marks special roles)
        int   pathDirection; // +1 / -1 for steerToFollowPath
    };

    // behavior modes: one visual test per steering behavior
    enum BehaviorMode
    {
       bmWander = 0,
       bmSeek,
       bmFlee,
       bmxxxSeek,
       bmxxxFlee,
       bmArrival,
       bmTargetSpeed,
       bmFollowPath,
       bmStayOnPath,
       bmShadow,
       bmAvoidObstacle,
       bmAvoidObstacles,
       bmWallFollowing,
       bmContainment,
       bmPursuit,
       bmEvasion,
       bmOffsetPursuit,
       bmLeaderFollowing,
       bmInterpose,
       bmHide,
       bmDocking,
       bmSeparation,
       bmAlignment,
       bmCohesion,
       bmBoidsCombine,
       bmAvoidNeighbors,
       bmAvoidCloseNeighbors,
       bmFlowField,
       bmExplore,
       bmForage,
       bmCount
    };

    struct ModeInfo
    {
       const char* name;   // the steering call(s) under test
       const char* expect; // what the viewer should see
    };
    static const ModeInfo& modeInfo(int mode);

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

    void UpdateTarget(const float currentTime, const float elapsedTime);
    void setupMode(void);
    bool usesGlobalTarget(void) const;
    void initVehicle(TestVehicle& v, const Vec3& pos, const Vec3& heading,
                     float speed, float maxSpeed);
    static void setHeading(SimpleSteer& v, const Vec3& heading);
    static void setCamera(const Vec3& target, float distance);
    Vec3 roam(SimpleSteer& v, float dt, float arenaRadius, float cruise);
    static Vec3 formationOffset(size_t i);
    void drawNeighborhood(SimpleSteer& v, float maxDistance, float cosMaxAngle);
    void drawFlowField(void) const;
    void drawTarget(void) const;

    // the same vehicles, viewed as SimpleSteer* (for allVehicles and the
    // neighborhood behaviors) and as TestVehicle* (owning, typed access)
    std::vector<SimpleSteer*> _vehicles;
    std::vector<TestVehicle*> _testVehicles;
    std::vector<SimpleSteer*> _pillars;  // static blockers for the Hide test (owned)
    SphereObstacle _soloObstacle;        // the single obstacle for steerToAvoidObstacle

    Vec3 _globalTarget; // a movable target point used by seek/flee/arrival
    TargetBehavior _targetMode;
    AnnotationMixin _targetAnnotate; // for visualizing the target's position and trail
    // target motions are driven by time since the target mode (or behavior
    // mode) last changed, so they start near the origin instead of drifting
    // off-screen as the absolute clock grows
    bool  _restartTargetClock;
    float _targetClockStart;

    int   _mode;
    float _hopTimer;             // arrival: time since the target last moved

    // parameters tunable via function keys (F2..F7)
    float _minTimeToCollision;   // obstacle / neighbor avoidance, wall following
    float _maxPredictionTime;    // pursuit / evasion / offset pursuit / hide
    float _targetSpeed;          // used by steerForTargetSpeed

    SimpleFlowField _flowField;
    std::vector<Vec3> _foodPositions;

    char _descBuffer[2048]; // for assembling description string with current parameter values
};

// ---------------------------------------------------------------------------

const TestSteeringPlugIn::ModeInfo& TestSteeringPlugIn::modeInfo(int mode)
{
   // order must match enum BehaviorMode
   static const ModeInfo kModes[bmCount] =
   {
      { "Wander (steerForWander)",
        "Each vehicle meanders on a smooth random path: trails show gentle, unpredictable curves." },
      { "Seek (steerForSeek)",
        "Vehicles turn toward the red target and chase it, overshooting and circling back (no slowing)." },
      { "Flee (steerForFlee)",
        "Vehicles turn away from the red target and run straight away from it (respawn near it when far)." },
      { "Seek, speed-capped (xxxsteerForSeek)",
        "Like Seek, but desired velocity is capped at maxSpeed: tighter, smoother pursuit of the target." },
      { "Flee, speed-capped (xxxsteerForFlee)",
        "Like Flee, but desired velocity is capped at maxSpeed: a steadier escape." },
      { "Arrival (steerForArrival)",
        "Vehicles head for the target, slow down inside the gray circle and stop on it. Target hops every 8s." },
      { "Target Speed (steerForTargetSpeed)",
        "Vehicles start at different speeds (labels) and all converge on targetSpeed (F6/F7)." },
      { "Follow Path (steerToFollowPath)",
        "Vehicles travel along the red path, turning around at each end." },
      { "Stay On Path (steerToStayOnPath)",
        "Vehicles drive straight and only steer when about to leave the path tube, zig-zagging along it." },
      { "Shadow (steerForShadow)",
        "Vehicles travel along the path while holding about 2 units off its center line." },
      { "Avoid One Obstacle (steerToAvoidObstacle)",
        "A column drives at the white sphere: vehicles on a collision course veer around it, the rest go straight." },
      { "Avoid Obstacles (steerToAvoidObstacles)",
        "Lanes drive through the obstacle field, swerving around the spheres and the flat wall (the line at x=20)." },
      { "Wall Following (steerForWallFollowing)",
        "Near an obstacle, vehicles slide along its surface instead of just bouncing away." },
      { "Containment (steerForContainment)",
        "Wandering vehicles turn back whenever they are about to leave the white circle." },
      { "Pursuit (steerForPursuit)",
        "Blue pursuers chase the red quarry, aiming at its predicted position (colored lines). Caught = respawn." },
      { "Evasion (steerForEvasion)",
        "The red menace hunts the nearest vehicle; the others flee its predicted position and turn back at the edge." },
      { "Offset Pursuit (steerForOffsetPursuit)",
        "Followers hold a V formation: each tracks its orange slot relative to the red leader." },
      { "Leader Following (steerForLeaderFollowing)",
        "Followers trail the red leader, gathering around the orange point behind it." },
      { "Interpose (steerForInterpose)",
        "Blue vehicles try to stay on the yellow midpoint between the red and orange wanderers." },
      { "Hide (steerForHide)",
        "Blue vehicles move into the shadows (gray lines) behind the gray pillars, away from the red menace." },
      { "Docking (steerForDocking)",
        "Each blue vehicle arrives at its green station and turns to match the station's heading." },
      { "Separation (steerForSeparation)",
        "A tight cluster spreads apart. Yellow lines show the yellow vehicle's neighbors." },
      { "Alignment (steerForAlignment)",
        "Randomly headed vehicles gradually turn until they share a common heading." },
      { "Cohesion (steerForCohesion)",
        "Scattered vehicles turn toward the center of their neighbors and converge." },
      { "Boids (separation + alignment + cohesion)",
        "Vehicles flock: spaced apart, aligned and staying together inside the arena." },
      { "Avoid Neighbors (steerToAvoidNeighbors)",
        "Vehicles cross the circle's center, sidestepping predicted collisions (annotated), and turn back at its edge." },
      { "Avoid Close Neighbors (steerToAvoidCloseNeighbors)",
        "Overlapping vehicles push sideways until their gray personal-space circles stop overlapping." },
      { "Flow Field (steerToFollowFlowField)",
        "Vehicles line up with the gray arrows and drift along the spiral field." },
      { "Explore (steerForExplore)",
        "Each vehicle arrives at its own random yellow target and picks a new one every 3s." },
      { "Forage (steerForForage)",
        "Vehicles go to the nearest yellow food and eat it; eaten food reappears elsewhere." },
   };
   static const ModeInfo kUnknown = { "Unknown", "" };
   return (mode >= 0 && mode < bmCount) ? kModes[mode] : kUnknown;
}

// ---------------------------------------------------------------------------

TestSteeringPlugIn::TestSteeringPlugIn (void)
    // (initializers listed in member declaration order)
    : _soloObstacle (4.0f, Vec3::zero),
      _globalTarget (0,0,0),
      _targetMode (Circle),
      _restartTargetClock (true),
      _targetClockStart (0.0f),
      _mode (bmWander),
      _hopTimer (0.0f),
      _minTimeToCollision (2.0f),
      _maxPredictionTime (5.0f),
      _targetSpeed (1.0f)
{
    memset(_descBuffer, 0, sizeof(_descBuffer));
    // the global instance at the end of this file is registered by the
    // PlugIn base-class constructor
}

TestSteeringPlugIn::~TestSteeringPlugIn ()
{
    close();
}

// ---------------------------------------------------------------------------

void TestSteeringPlugIn::open (void)
{
    const int count = 12;
    close(); // never leak vehicles if open() is called twice
    for (int i = 0; i < count; ++i)
    {
        TestVehicle* v = new TestVehicle();
        _vehicles.push_back(v);
        _testVehicles.push_back(v);
    }

    // static "blocker" vehicles for the Hide test
    for (int i = 0; i < kHidePillarCount; ++i)
    {
        SimpleSteer* p = new SimpleSteer();
        p->setRadius(kHidePillarRadius);
        p->setSpeed(0);
        p->space.setPosition(ringPoint(i, kHidePillarCount, 9.0f));
        _pillars.push_back(p);
    }

    // build the test path now: it also populates gObstacles, which the
    // obstacle modes read in update() before the first redraw
    getTestPath();

    // sample the flow field on a grid covering the visible area
    _flowField.Setup(-30, -30, 30, 30, 31);

    // initialize food positions for foraging
    _foodPositions.clear();
    for (int i = 0; i < 20; ++i)
        _foodPositions.push_back(randomPointInDisk(15.0f));

    // (sets selectedVehicle; setupMode then picks a per-mode fixed camera).
    // Select the last vehicle: vehicle 0 often plays a colored role
    // (quarry, leader, menace) that the selection highlight would hide.
    OpenSteerDemo::init2dCamera(_vehicles.back());

    setupMode();

    std::cout << "[TestSteering] opened with " << _vehicles.size() << " vehicles\n";
    std::cout << "[TestSteering] starting mode: " << modeInfo(_mode).name
              << " (F1 / F10 to step through modes)\n";
}

void TestSteeringPlugIn::close (void)
{
    for (size_t i = 0; i < _testVehicles.size(); ++i)
        delete _testVehicles[i];
    _testVehicles.clear();
    _vehicles.clear();

    for (size_t i = 0; i < _pillars.size(); ++i)
        delete _pillars[i];
    _pillars.clear();
}

void TestSteeringPlugIn::reset (void)
{
    close();
    open();
}

// ---------------------------------------------------------------------------
// helpers

bool TestSteeringPlugIn::usesGlobalTarget(void) const
{
    return _mode == bmSeek || _mode == bmFlee || _mode == bmxxxSeek ||
           _mode == bmxxxFlee || _mode == bmArrival;
}

void TestSteeringPlugIn::setHeading(SimpleSteer& v, const Vec3& heading)
{
    const Vec3 flat = heading.setYtoZero();
    if (flat == Vec3::zero) return;
    v.space.setUp(Vec3::up);
    v.space.regenerateOrthonormalBasisUF(flat.normalize());
}

void TestSteeringPlugIn::initVehicle(TestVehicle& v, const Vec3& pos,
                                     const Vec3& heading, float speed, float maxSpeed)
{
    v.reset(); // clears speed, smoothing state, wander and explore timers
    v.setRadius(0.5f);
    v.setMass(1.0f);
    v.setMaxForce(0.5f);
    v.setMaxSpeed(maxSpeed);
    v.space.setPosition(pos);
    setHeading(v, heading);
    v.setSpeed(speed);
    v.resetSmoothedPosition(pos);
    v.resetSmoothedCurvature();
    v.exploreTarget = pos;
    v.home = pos;
    v.color = kBodyColor;
    v.pathDirection = 1;
    v.annotate.clearTrailHistory();
}

void TestSteeringPlugIn::setCamera(const Vec3& target, float distance)
{
    // fixed, nearly top-down view centered on the test area, oriented so
    // world +x is screen right and +z is screen down
    OpenSteerDemo::camera.mode = Camera::cmFixed;
    OpenSteerDemo::camera.fixedTarget = target;
    OpenSteerDemo::camera.fixedPosition = target + Vec3(0.0f, distance, distance * 0.25f);
}

// wander around at cruise speed, turning back toward the origin whenever
// about to leave the arena (used for quarry / leader / menace roles)
Vec3 TestSteeringPlugIn::roam(SimpleSteer& v, float dt, float arenaRadius, float cruise)
{
    const Vec3 contain = v.steerForContainment(Vec3::zero, arenaRadius, 1.5f);
    if (contain != Vec3::zero) return contain;
    return v.steerForWander(dt) + v.steerForTargetSpeed(cruise);
}

// V formation slot (leader local space: x = side, z = forward) for follower i
Vec3 TestSteeringPlugIn::formationOffset(size_t i)
{
    const int row = int(i + 1) / 2;
    const float side = ((i % 2) ? 1.0f : -1.0f) * float(row) * 2.0f;
    return Vec3(side, 0.0f, -float(row) * 2.0f);
}

// ---------------------------------------------------------------------------

void TestSteeringPlugIn::setupMode(void)
{
    _targetMode = Stationary;
    _restartTargetClock = true;
    _hopTimer = 0.0f;
    _globalTarget = Vec3::zero;
    _targetAnnotate.clearTrailHistory();

    const size_t n = _testVehicles.size();
    if (n == 0) return;
    TestVehicle& lead = *_testVehicles[0];

    Vec3  cameraTarget = Vec3::zero;
    float cameraDistance = 40.0f;

    // default layout: ring of radius 6, facing the center
    for (size_t i = 0; i < n; ++i)
    {
        const Vec3 p = ringPoint(i, n, 6.0f);
        initVehicle(*_testVehicles[i], p, -p, 1.0f, 3.0f);
    }

    switch (_mode)
    {
    case bmWander:
        for (size_t i = 0; i < n; ++i)
            setHeading(*_testVehicles[i], _testVehicles[i]->space.position()); // face outward
        cameraDistance = 45.0f;
        break;

    case bmSeek:
    case bmxxxSeek:
        _targetMode = Circle;
        for (size_t i = 0; i < n; ++i)
        {
            const Vec3 p = ringPoint(i, n, 12.0f);
            initVehicle(*_testVehicles[i], p, crossProduct(p, Vec3::up), 1.0f, 3.0f); // tangent
        }
        cameraDistance = 40.0f;
        break;

    case bmFlee:
    case bmxxxFlee:
        _targetMode = Circle;
        for (size_t i = 0; i < n; ++i)
        {
            const Vec3 p = ringPoint(i, n, 2.5f) + Vec3(4.0f, 0.0f, 0.0f);
            initVehicle(*_testVehicles[i], p, crossProduct(p, Vec3::up), 0.5f, 3.0f);
        }
        cameraDistance = 50.0f;
        break;

    case bmArrival:
        for (size_t i = 0; i < n; ++i)
        {
            const Vec3 p = ringPoint(i, n, 14.0f);
            initVehicle(*_testVehicles[i], p, RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        }
        cameraDistance = 45.0f;
        break;

    case bmTargetSpeed:
        // a column of lanes, all heading +x, at speeds from 0 to maxSpeed.
        // A low maxForce makes the speed change gradual enough to watch.
        for (size_t i = 0; i < n; ++i)
        {
            const Vec3 p(-22.0f, 0.0f, -16.5f + 3.0f * float(i));
            const float s = 3.0f * float(i) / float(n > 1 ? n - 1 : 1);
            initVehicle(*_testVehicles[i], p, Vec3(1, 0, 0), s, 3.0f);
            _testVehicles[i]->setMaxForce(0.1f);
        }
        cameraDistance = 50.0f;
        break;

    case bmFollowPath:
    case bmStayOnPath:
    case bmShadow:
        {
            const PolylineSegmentedPathwaySingleRadius& path = *getTestPath();
            const Vec3 start = path.point(0);
            const Vec3 dir = (path.point(1) - start).normalize();
            const Vec3 across = crossProduct(dir, Vec3::up).normalize();
            for (size_t i = 0; i < n; ++i)
            {
                const Vec3 p = start + dir * (1.5f * float(i)) + across * frandom2(-1.5f, 1.5f);
                initVehicle(*_testVehicles[i], p, dir, kCruiseSpeed, 2.5f);
                _testVehicles[i]->home = start;
            }
            cameraTarget = Vec3(21.0f, 0.0f, 26.0f);
            cameraDistance = 95.0f;
        }
        break;

    case bmAvoidObstacle:
        // a column of lanes heading +x straight at the sphere
        for (size_t i = 0; i < n; ++i)
        {
            const float z = -7.0f + 14.0f * float(i) / float(n > 1 ? n - 1 : 1);
            initVehicle(*_testVehicles[i], Vec3(-16.0f, 0.0f, z), Vec3(1, 0, 0), kCruiseSpeed, 3.0f);
        }
        cameraDistance = 40.0f;
        break;

    case bmAvoidObstacles:
    case bmWallFollowing:
        // lanes heading +x through the box (z ~ 0) and sphere 1 (z ~ 12)
        for (size_t i = 0; i < n; ++i)
        {
            const float z = -4.0f + 18.0f * float(i) / float(n > 1 ? n - 1 : 1);
            initVehicle(*_testVehicles[i], Vec3(-25.0f, 0.0f, z), Vec3(1, 0, 0), kObstacleCruiseSpeed, 3.0f);
        }
        cameraTarget = Vec3(14.0f, 0.0f, 10.0f);
        cameraDistance = 70.0f;
        break;

    case bmContainment:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(4.0f), RandomUnitVectorOnXZPlane(), kCruiseSpeed, 3.0f);
        cameraDistance = 25.0f;
        break;

    case bmPursuit:
        initVehicle(lead, Vec3::zero, RandomUnitVectorOnXZPlane(), kCruiseSpeed, 2.2f);
        lead.color = kRoleColor;
        for (size_t i = 1; i < n; ++i)
        {
            const Vec3 p = ringPoint(i, n, 16.0f);
            initVehicle(*_testVehicles[i], p, -p, 1.0f, 3.0f);
            _testVehicles[i]->gaudyPursuitAnnotation = true;
        }
        cameraDistance = 50.0f;
        break;

    case bmEvasion:
        initVehicle(lead, Vec3(-14.0f, 0.0f, 0.0f), Vec3(1, 0, 0), 1.0f, 3.0f);
        lead.color = kRoleColor;
        for (size_t i = 1; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(5.0f), RandomUnitVectorOnXZPlane(), 1.0f, 2.2f);
        cameraDistance = 50.0f;
        break;

    case bmOffsetPursuit:
    case bmLeaderFollowing:
        initVehicle(lead, Vec3::zero, Vec3(1, 0, 0), 1.0f, 1.5f);
        lead.color = kRoleColor;
        // followers: modest top speed and a stronger steering force, so the
        // turning radius is small enough to settle into a slot instead of
        // orbiting it
        for (size_t i = 1; i < n; ++i)
        {
            initVehicle(*_testVehicles[i], randomPointInDisk(10.0f), RandomUnitVectorOnXZPlane(), 1.0f, 2.0f);
            _testVehicles[i]->setMaxForce(1.0f);
        }
        cameraDistance = 50.0f;
        break;

    case bmInterpose:
        initVehicle(*_testVehicles[0], Vec3(-8.0f, 0.0f, 0.0f), Vec3(0, 0, 1), 1.0f, 1.5f);
        _testVehicles[0]->color = kRoleColor;
        if (n > 1)
        {
            initVehicle(*_testVehicles[1], Vec3(8.0f, 0.0f, 0.0f), Vec3(0, 0, -1), 1.0f, 1.5f);
            _testVehicles[1]->color = kRoleColor2;
        }
        for (size_t i = 2; i < n; ++i)
        {
            const Vec3 p = ringPoint(i, n, 14.0f);
            initVehicle(*_testVehicles[i], p, -p, 1.0f, 3.0f);
        }
        cameraDistance = 45.0f;
        break;

    case bmHide:
        for (size_t i = 0; i < _pillars.size(); ++i)
            _pillars[i]->space.setPosition(ringPoint(i, _pillars.size(), 9.0f));
        initVehicle(lead, Vec3(0.0f, 0.0f, -16.0f), Vec3(0, 0, 1), 1.0f, 1.8f);
        lead.color = kRoleColor;
        for (size_t i = 1; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(5.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        cameraDistance = 45.0f;
        break;

    case bmDocking:
        // even vehicles are slowly roaming stations, odd ones dock to the
        // station just before them
        for (size_t i = 0; i < n; i += 2)
        {
            const Vec3 p = ringPoint(i, n, 12.0f);
            initVehicle(*_testVehicles[i], p, crossProduct(p, Vec3::up), 0.4f, 0.6f);
            _testVehicles[i]->color = kStationColor;
            if (i + 1 < n)
                initVehicle(*_testVehicles[i + 1], p + randomPointInDisk(6.0f),
                            RandomUnitVectorOnXZPlane(), 1.0f, 2.5f);
        }
        cameraDistance = 45.0f;
        break;

    case bmSeparation:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(1.5f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        // the focus vehicle starts in the middle, so it stays surrounded
        initVehicle(lead, Vec3::zero, RandomUnitVectorOnXZPlane(), 0.5f, 3.0f);
        lead.color = kFocusColor;
        cameraDistance = 30.0f;
        break;

    case bmAlignment:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(5.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        lead.color = kFocusColor;
        cameraDistance = 45.0f;
        break;

    case bmCohesion:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(14.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        lead.color = kFocusColor;
        cameraDistance = 45.0f;
        break;

    case bmBoidsCombine:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(4.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        lead.color = kFocusColor;
        cameraDistance = 50.0f;
        break;

    case bmAvoidNeighbors:
        // aim a little off-center so they don't all meet at one point
        for (size_t i = 0; i < n; ++i)
        {
            const Vec3 p = ringPoint(i, n, 11.0f);
            initVehicle(*_testVehicles[i], p, -p + randomPointInDisk(3.0f), kCruiseSpeed, 3.0f);
        }
        cameraDistance = 35.0f;
        break;

    case bmAvoidCloseNeighbors:
        // an overlapping clump, all heading +x
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], Vec3(-15.0f, 0.0f, 0.0f) + randomPointInDisk(2.0f),
                        Vec3(1, 0, 0), 1.2f, 3.0f);
        cameraDistance = 35.0f;
        break;

    case bmFlowField:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(20.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        cameraDistance = 55.0f;
        break;

    case bmExplore:
        cameraDistance = 55.0f;
        break;

    case bmForage:
        for (size_t i = 0; i < n; ++i)
            initVehicle(*_testVehicles[i], randomPointInDisk(10.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
        cameraDistance = 40.0f;
        break;

    default:
        break;
    }

    setCamera(cameraTarget, cameraDistance);
}

// ---------------------------------------------------------------------------
// update:
//   For each vehicle compute a steering vector by calling the steering
//   function under test and apply it with SimpleSteer::applySteeringForce.
//   Modes that would otherwise run out of things to show loop (respawn,
//   turn around, move the target, regrow food).
// ---------------------------------------------------------------------------

void TestSteeringPlugIn::update (const float currentTime, const float elapsedTime)
{
    // convenience ref to all vehicles for neighborhood-based methods
    std::vector<SimpleSteer*>& others = _vehicles;
    const size_t n = others.size();
    if (n == 0) return;
    TestVehicle& lead = *_testVehicles[0];

    // arrival: move the target every 8 seconds so the deceleration repeats
    if (_mode == bmArrival)
    {
        _hopTimer += elapsedTime;
        if (_hopTimer > 8.0f)
        {
            _hopTimer = 0.0f;
            _globalTarget = randomPointInDisk(15.0f);
        }
    }

    // evasion: the menace hunts whichever vehicle is nearest
    SimpleSteer* nearestToLead = (n > 1) ? others[1] : NULL;
    if (_mode == bmEvasion)
    {
        float best = FLT_MAX;
        for (size_t i = 1; i < n; ++i)
        {
            const float d = distanceSquared(others[i]->space.position(), lead.space.position());
            if (d < best) { best = d; nearestToLead = others[i]; }
        }
    }

    for (size_t i = 0; i < _testVehicles.size(); ++i)
    {
        TestVehicle* v = _testVehicles[i];
        AnnotationMixin* annotate = &v->annotate;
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

        case bmArrival:
            steering = v->steerForArrival(_globalTarget, kArrivalSlowingRadius);
            break;

        case bmTargetSpeed:
            steering = v->steerForTargetSpeed(_targetSpeed);
            break;

        case bmFollowPath:
            steering = v->steerToFollowPath(v->pathDirection, 3.0f, *getTestPath(), annotate);
            break;

        case bmStayOnPath:
            steering = v->steerToStayOnPath(3.0f, *getTestPath());
            break;

        case bmShadow:
            steering = v->steerForShadow(*getTestPath(), 3.0f, 2.0f);
            break;

        case bmAvoidObstacle:
            steering = v->steerToAvoidObstacle(_minTimeToCollision, _soloObstacle, annotate)
                     + v->steerForTargetSpeed(kCruiseSpeed);
            break;

        case bmAvoidObstacles:
            steering = v->steerToAvoidObstacles(_minTimeToCollision, gObstacles, annotate)
                     + v->steerForTargetSpeed(kObstacleCruiseSpeed);
            break;

        case bmWallFollowing:
            steering = v->steerForWallFollowing(_minTimeToCollision, gObstacles, 2.0f, annotate);
            break;

        case bmContainment:
            {
                const Vec3 contain = v->steerForContainment(Vec3::zero, 7.0f, 1.2f);
                steering = (contain != Vec3::zero)
                    ? contain
                    : v->steerForWander(elapsedTime) + v->steerForTargetSpeed(kCruiseSpeed);
            }
            break;

        case bmPursuit:
            if (i == 0)
                steering = roam(*v, elapsedTime, kArenaRadius, 2.0f);           // quarry
            else
                steering = v->steerForPursuit(lead, _maxPredictionTime, annotate);
            break;

        case bmEvasion:
            if (i == 0)
                steering = nearestToLead                                        // menace
                    ? v->steerForPursuit(*nearestToLead, annotate)
                    : v->steerForWander(elapsedTime);
            else
            {
                const Vec3 contain = v->steerForContainment(Vec3::zero, kArenaRadius, 1.5f);
                steering = (contain != Vec3::zero)
                    ? contain
                    : v->steerForEvasion(lead, _maxPredictionTime);
            }
            break;

        case bmOffsetPursuit:
            if (i == 0)
                steering = roam(*v, elapsedTime, kArenaRadius, 1.2f);           // leader
            else
                steering = v->steerForOffsetPursuit(lead, formationOffset(i));
            break;

        case bmLeaderFollowing:
            if (i == 0)
                steering = roam(*v, elapsedTime, kArenaRadius, 1.2f);           // leader
            else
                steering = v->steerForLeaderFollowing(lead, kLeaderBehind, _maxPredictionTime)
                         + v->steerForSeparation(2.5f, -1.0f, others) * 2.0f;
            break;

        case bmInterpose:
            // vehicles 0 and 1 are the pair being interposed: they roam,
            // everyone else tries to get between them
            if (i < 2 || n < 3)
                steering = roam(*v, elapsedTime, 14.0f, 1.2f);
            else
                steering = v->steerForInterpose(*others[0], *others[1]);
            break;

        case bmHide:
            if (i == 0)
                steering = roam(*v, elapsedTime, 16.0f, 1.5f);                  // menace
            else
                steering = v->steerForHide(lead, _pillars, 1.5f, _maxPredictionTime);
            break;

        case bmDocking:
            if (i % 2 == 0)
                steering = roam(*v, elapsedTime, kArenaRadius, 0.4f);           // station
            else
                steering = v->steerForDocking(*others[i - 1]);
            break;

        case bmSeparation:
            steering = v->steerForSeparation(5.0f, -0.5f, others);
            break;

        case bmAlignment:
            steering = v->steerForAlignment(8.0f, -0.5f, others);
            break;

        case bmCohesion:
            steering = v->steerForCohesion(20.0f, -1.0f, others);
            break;

        case bmBoidsCombine:
            {
                const Vec3 contain = v->steerForContainment(Vec3::zero, 20.0f, 2.0f);
                if (contain != Vec3::zero)
                    steering = contain;
                else
                {
                    const Vec3 sSep = v->steerForSeparation(3.0f, 0.707f, others);
                    const Vec3 sAli = v->steerForAlignment(6.0f, 0.707f, others);
                    const Vec3 sCoh = v->steerForCohesion(6.0f, 0.707f, others);
                    steering = sSep * 1.5f + sAli * 1.0f + sCoh * 1.0f;
                }
            }
            break;

        case bmAvoidNeighbors:
            // (target speed keeps them moving through the crossing)
            steering = v->steerToAvoidNeighbors(_minTimeToCollision, others, annotate)
                     + v->steerForTargetSpeed(kCruiseSpeed);
            break;

        case bmAvoidCloseNeighbors:
            steering = v->steerToAvoidCloseNeighbors(kCloseNeighborDistance, others, annotate);
            break;

        case bmFlowField:
            steering = v->steerToFollowFlowField(_flowField);
            break;

        case bmExplore:
            // each vehicle explores toward its own target
            steering = v->steerForExplore(elapsedTime, 3.0f, 20.0f, v->exploreTarget);
            break;

        case bmForage:
            steering = v->steerForForage(_foodPositions, elapsedTime);
            break;

        default:
            steering = Vec3::zero;
            break;
        }

        // these tests all live on the XZ ground plane (wander, for example,
        // also produces an "up" component)
        steering = steering.setYtoZero();

        // Clip steering to maxForce already in applySteeringForce
        v->applySteeringForce(steering, elapsedTime);

        // -------------------------------------------- keep each test looping
        const Vec3 pos = v->space.position();
        switch (_mode)
        {
        case bmFlee:
        case bmxxxFlee:
            if (Vec3::distance(pos, _globalTarget) > 25.0f)
                initVehicle(*v, _globalTarget + randomPointInDisk(2.5f), RandomUnitVectorOnXZPlane(), 0.5f, 3.0f);
            break;

        case bmTargetSpeed:
            // wrap around with a new random speed, so convergence repeats
            if (pos.x > 22.0f)
            {
                v->space.setPosition(pos - Vec3(44.0f, 0.0f, 0.0f));
                v->setSpeed(frandom2(0.0f, v->maxSpeed()));
            }
            break;

        case bmFollowPath:
            {
                const PolylineSegmentedPathwaySingleRadius& path = *getTestPath();
                if (Vec3::distance(pos, path.point(path.pointCount() - 1)) < 4.0f) v->pathDirection = -1;
                if (Vec3::distance(pos, path.point(0)) < 4.0f)                     v->pathDirection = +1;
            }
            break;

        case bmStayOnPath:
        case bmShadow:
            {
                const PolylineSegmentedPathwaySingleRadius& path = *getTestPath();
                if (Vec3::distance(pos, path.point(path.pointCount() - 1)) < 4.0f)
                {
                    const Vec3 dir = (path.point(1) - path.point(0)).normalize();
                    initVehicle(*v, v->home + randomPointInDisk(1.5f), dir, kCruiseSpeed, 2.5f);
                    v->home = path.point(0);
                }
            }
            break;

        case bmAvoidObstacle:
            if (pos.x > 16.0f) initVehicle(*v, v->home, Vec3(1, 0, 0), kCruiseSpeed, 3.0f);
            break;

        case bmAvoidObstacles:
        case bmWallFollowing:
            if (pos.x > 60.0f || pos.length() > 100.0f)
                initVehicle(*v, v->home, Vec3(1, 0, 0), kObstacleCruiseSpeed, 3.0f);
            break;

        case bmPursuit:
            if (i > 0 && Vec3::distance(pos, lead.space.position()) < v->radius() + lead.radius())
            {
                // caught: respawn on the far ring
                const Vec3 p = RandomUnitVectorOnXZPlane() * 16.0f;
                initVehicle(*v, p, -p, 1.0f, 3.0f);
                v->gaudyPursuitAnnotation = true;
            }
            break;

        case bmEvasion:
            if (i > 0 && Vec3::distance(pos, lead.space.position()) < v->radius() + lead.radius())
            {
                // caught: respawn across the arena from the menace
                const Vec3 away = (-lead.space.position()).normalize();
                const Vec3 p = ((away == Vec3::zero) ? RandomUnitVectorOnXZPlane() : away) * 12.0f;
                initVehicle(*v, p, RandomUnitVectorOnXZPlane(), 1.0f, 2.2f);
            }
            break;

        case bmAvoidNeighbors:
            // past the circle and heading outward: turn back toward the center
            if (pos.length() > 11.5f && v->space.forward().dot(pos) > 0)
                setHeading(*v, -pos + randomPointInDisk(3.0f));
            break;

        case bmAvoidCloseNeighbors:
            if (pos.x > 15.0f) v->space.setPosition(pos - Vec3(30.0f, 0.0f, 0.0f));
            break;

        case bmFlowField:
            if (pos.length() > 28.0f)
                initVehicle(*v, randomPointInDisk(4.0f), RandomUnitVectorOnXZPlane(), 1.0f, 3.0f);
            break;

        case bmForage:
            for (size_t f = 0; f < _foodPositions.size(); ++f)
                if (Vec3::distance(pos, _foodPositions[f]) < v->radius() * 2.0f)
                    _foodPositions[f] = randomPointInDisk(15.0f); // eaten: regrow elsewhere
            break;

        default:
            break;
        }

        // record trail for annotation if enabled
        if (annotationIsOn())
            v->annotate.recordTrailVertex(currentTime, v->space.position());
    }

    if (usesGlobalTarget())
        UpdateTarget(currentTime, elapsedTime);

    // NOTE: no drawing here.  Camera update and the mouse highlight (which
    // draws a disk) happen in redraw(), like the other plugins: drawing
    // during the simulation update phase triggers the demo's "use
    // annotation" warning and GL errors.
}

// ---------------------------------------------------------------------------
// redraw:
//   draw the per-mode guides, then each vehicle as a disk with a heading
//   tick and trail, then the description text.
// ---------------------------------------------------------------------------

void TestSteeringPlugIn::drawTarget(void) const
{
    drawXZDisk(0.3f, _globalTarget, gRed, 12);
}

// focus vehicle's neighborhood: radius circle plus a line to each neighbor
void TestSteeringPlugIn::drawNeighborhood(SimpleSteer& v, float maxDistance, float cosMaxAngle)
{
    const Vec3 p = v.space.position();
    drawXZCircle(maxDistance, p, kFocusColor, 48);
    for (size_t i = 0; i < _vehicles.size(); ++i)
        if (v.inBoidNeighborhood(*_vehicles[i], v.radius() * 3, maxDistance, cosMaxAngle))
            drawLine(p, _vehicles[i]->space.position(), kFocusColor);
}

// gray arrows sampling the flow field
void TestSteeringPlugIn::drawFlowField(void) const
{
    for (float x = -24.0f; x <= 24.0f; x += 4.0f)
        for (float z = -24.0f; z <= 24.0f; z += 4.0f)
        {
            const Vec3 p(x, 0.0f, z);
            const Vec3 tip = p + _flowField.lookup(p).normalize() * 1.5f;
            drawLine(p, tip, kGuideColor);
            drawXZDisk(0.12f, tip, kGuideColor, 6);
        }
}

void TestSteeringPlugIn::redraw (const float currentTime, const float elapsedTime)
{
    // update camera (selected vehicle: user can mouse click to select another)
    OpenSteerDemo::updateCamera(currentTime, elapsedTime, OpenSteerDemo::selectedVehicle);

    const size_t n = _testVehicles.size();
    if (n == 0) return;
    TestVehicle& lead = *_testVehicles[0];
    const float w = OpenSteerDemo::drawGetWindowWidth();
    const float h = OpenSteerDemo::drawGetWindowHeight();

    // ------------------------------------------------ per-mode guides
    switch (_mode)
    {
    case bmSeek:
    case bmFlee:
    case bmxxxSeek:
    case bmxxxFlee:
        for (size_t i = 0; i < n; ++i)
            drawLine(_testVehicles[i]->space.position(), _globalTarget, kGuideColor);
        drawTarget();
        break;

    case bmArrival:
        drawXZCircle(kArrivalSlowingRadius, _globalTarget, kGuideColor, 48);
        for (size_t i = 0; i < n; ++i)
            drawLine(_testVehicles[i]->space.position(), _globalTarget, kGuideColor);
        drawTarget();
        break;

    case bmTargetSpeed:
        for (size_t i = 0; i < n; ++i)
        {
            std::ostringstream label;
            label << std::setprecision(2) << std::fixed << _testVehicles[i]->speed() << std::ends;
            draw2dTextAt3dLocation(label, _testVehicles[i]->space.position() + Vec3(0.0f, 0.0f, 0.7f),
                                   gWhite, w, h);
        }
        break;

    case bmFollowPath:
    case bmStayOnPath:
    case bmShadow:
        drawTestPath();
        break;

    case bmAvoidObstacle:
        drawXZCircle(_soloObstacle.radius, _soloObstacle.center, gWhite, 48);
        break;

    case bmAvoidObstacles:
    case bmWallFollowing:
        drawTestObstacles();
        break;

    case bmContainment:
        drawXZCircle(7.0f, Vec3::zero, gWhite, 48);
        break;

    case bmPursuit:
    case bmEvasion:
    case bmOffsetPursuit:
    case bmLeaderFollowing:
        drawXZCircle(kArenaRadius, Vec3::zero, kGuideColor, 64);
        if (_mode == bmOffsetPursuit)
            for (size_t i = 1; i < n; ++i)
            {
                const Vec3 slot = lead.space.globalizePosition(formationOffset(i));
                drawXZCircle(0.3f, slot, kRoleColor2, 12);
                drawLine(_testVehicles[i]->space.position(), slot, kGuideColor);
            }
        if (_mode == bmLeaderFollowing)
            drawXZDisk(0.4f, lead.space.globalizePosition(Vec3(0.0f, 0.0f, -kLeaderBehind)), kRoleColor2, 12);
        break;

    case bmInterpose:
        if (n > 1)
        {
            const Vec3 a = _testVehicles[0]->space.position();
            const Vec3 b = _testVehicles[1]->space.position();
            drawLine(a, b, kGuideColor);
            drawXZDisk(0.35f, (a + b) / 2.0f, kFocusColor, 12);
        }
        break;

    case bmHide:
        drawXZCircle(16.0f, Vec3::zero, kGuideColor, 64);
        for (size_t i = 0; i < _pillars.size(); ++i)
        {
            const Vec3 p = _pillars[i]->space.position();
            const float r = _pillars[i]->radius();
            drawXZDisk(r, p, gGray50, 24);
            // the "shadow" on the far side of the pillar from the menace
            const Vec3 away = (p - lead.space.position()).normalize();
            drawLine(p + away * r, p + away * (r + 4.0f), kGuideColor);
        }
        break;

    case bmDocking:
        for (size_t i = 1; i < n; i += 2)
            drawLine(_testVehicles[i]->space.position(), _testVehicles[i - 1]->space.position(), kGuideColor);
        break;

    case bmSeparation:
        drawNeighborhood(lead, 5.0f, -0.5f);
        break;

    case bmAlignment:
        drawNeighborhood(lead, 8.0f, -0.5f);
        break;

    case bmCohesion:
        drawNeighborhood(lead, 20.0f, -1.0f);
        break;

    case bmBoidsCombine:
        drawXZCircle(20.0f, Vec3::zero, kGuideColor, 64);
        drawNeighborhood(lead, 6.0f, 0.707f);
        break;

    case bmAvoidNeighbors:
        drawXZCircle(11.5f, Vec3::zero, kGuideColor, 64);
        break;

    case bmAvoidCloseNeighbors:
        // personal space: two circles overlap exactly when the vehicles are
        // closer than kCloseNeighborDistance + both radii
        for (size_t i = 0; i < n; ++i)
            drawXZCircle(_testVehicles[i]->radius() + kCloseNeighborDistance * 0.5f,
                         _testVehicles[i]->space.position(), kGuideColor, 20);
        break;

    case bmFlowField:
        drawFlowField();
        break;

    case bmExplore:
        for (size_t i = 0; i < n; ++i)
        {
            drawLine(_testVehicles[i]->space.position(), _testVehicles[i]->exploreTarget, kGuideColor);
            drawXZDisk(0.25f, _testVehicles[i]->exploreTarget, kFocusColor, 8);
        }
        break;

    case bmForage:
        for (size_t f = 0; f < _foodPositions.size(); ++f)
            drawXZDisk(0.2f, _foodPositions[f], kFocusColor, 8);
        break;

    default:
        break;
    }

    // ------------------------------------------------ vehicles
    for (size_t i = 0; i < n; ++i)
    {
        TestVehicle* v = _testVehicles[i];
        drawXZDisk(v->radius(), v->space.position(), v->color, 12);

        // heading tick
        const Vec3 fw = v->space.forward() * (v->radius() * 2.0f);
        drawLine(v->space.position(), v->space.position() + fw, kHeadingColor);

        v->annotate.drawTrail();
    }

    if (usesGlobalTarget())
        _targetAnnotate.drawTrail(gRed, gDarkRed);

    // highlight vehicle nearest mouse
    OpenSteerDemo::highlightVehicleUtility(OpenSteerDemo::vehicleNearestToMouse());

    // ------------------------------------------------ description text
    const ModeInfo& info = modeInfo(_mode);
    std::ostringstream msg;
    msg << "[TestSteering " << (_mode + 1) << "/" << int(bmCount) << "] " << info.name
        << "   (F1/F10 next/prev mode)" << std::endl;

    // word-wrap the expectation so it stays clear of the key help on the right
    {
        const size_t wrapAt = 70;
        std::istringstream words(info.expect);
        std::string word, line;
        while (words >> word)
        {
            if (!line.empty() && line.size() + 1 + word.size() > wrapAt)
            {
                msg << "  " << line << std::endl;
                line.clear();
            }
            line += (line.empty() ? "" : " ") + word;
        }
        if (!line.empty()) msg << "  " << line << std::endl;
    }

    msg << "  minTimeToCollision=" << _minTimeToCollision
        << "  maxPrediction=" << _maxPredictionTime
        << "  targetSpeed=" << _targetSpeed;

    strncpy(_descBuffer, msg.str().c_str(), sizeof(_descBuffer) - 1);
    _descBuffer[sizeof(_descBuffer) - 1] = '\0';
}

// ---------------------------------------------------------------------------
// handleFunctionKeys:
//   Interpret F1..F10 to control mode and tuning parameters
// ---------------------------------------------------------------------------

void TestSteeringPlugIn::handleFunctionKeys (int keyNumber)
{
    // OpenSteerDemo typically uses 1..12 for F1..F12; plugin receives that index.
    switch (keyNumber)
    {
    case 1: // F1: next behavior mode
        _mode = (_mode + 1) % bmCount;
        setupMode();
        std::cout << "[TestSteering] mode -> " << modeInfo(_mode).name << std::endl;
        break;

    case 2: // F2: decrease minTimeToCollision
        _minTimeToCollision = (std::max)(0.1f, _minTimeToCollision - 0.5f);
        std::cout << "[TestSteering] minTimeToCollision -> " << _minTimeToCollision << std::endl;
        break;

    case 3: // F3: increase minTimeToCollision
        _minTimeToCollision += 0.5f;
        std::cout << "[TestSteering] minTimeToCollision -> " << _minTimeToCollision << std::endl;
        break;

    case 4: // F4: decrease maxPredictionTime
        _maxPredictionTime = (std::max)(0.1f, _maxPredictionTime - 0.5f);
        std::cout << "[TestSteering] maxPredictionTime -> " << _maxPredictionTime << std::endl;
        break;

    case 5: // F5: increase maxPredictionTime
        _maxPredictionTime += 0.5f;
        std::cout << "[TestSteering] maxPredictionTime -> " << _maxPredictionTime << std::endl;
        break;

    case 6: // F6: decrease targetSpeed
        _targetSpeed = (std::max)(0.0f, _targetSpeed - 0.1f);
        std::cout << "[TestSteering] targetSpeed -> " << _targetSpeed << std::endl;
        break;

    case 7: // F7: increase targetSpeed
        _targetSpeed += 0.1f;
        std::cout << "[TestSteering] targetSpeed -> " << _targetSpeed << std::endl;
        break;

    case 8: // F8: teleport global target to random location (seek/flee/arrival)
        _globalTarget = randomPointInDisk(10.0f);
        _hopTimer = 0.0f;
        std::cout << "[TestSteering] globalTarget -> " << _globalTarget.x << "," << _globalTarget.y << "," << _globalTarget.z << std::endl;
        break;

    case 9: // F9: cycle target behavior mode
        _targetMode = static_cast<TargetBehavior>((_targetMode + 1) % TargetBehaviorCount);
        _restartTargetClock = true;
        std::cout << "[TestSteering] targetMode -> " << _targetMode << std::endl;
        break;

    case 10: // F10: previous behavior mode
        _mode = (_mode + bmCount - 1) % bmCount;
        setupMode();
        std::cout << "[TestSteering] mode -> " << modeInfo(_mode).name << std::endl;
        break;

    default:
        // ignore other function keys
        break;
    }
}

void TestSteeringPlugIn::printMiniHelpForFunctionKeys (void)
{
    OpenSteerDemo::printMessage("TestSteering PlugIn F-keys:");
    for (int k = 1; k <= 12; ++k)
    {
        const char* line = getFunctionKeyHelp(k);
        if (line && *line) OpenSteerDemo::printMessage(line);
    }
}

const char* TestSteeringPlugIn::getFunctionKeyHelp(int keyNumber)
{
    switch (keyNumber)
    {
    // (kept short: drawn in a column at the right edge of the window)
    case 1:  return "F1 : next behavior mode";
    case 2:  return "F2 : dec minTimeToCollision";
    case 3:  return "F3 : inc minTimeToCollision";
    case 4:  return "F4 : dec maxPredictionTime";
    case 5:  return "F5 : inc maxPredictionTime";
    case 6:  return "F6 : dec targetSpeed";
    case 7:  return "F7 : inc targetSpeed";
    case 8:  return "F8 : move the target";
    case 9:  return "F9 : change target motion";
    case 10: return "F10: previous behavior mode";
    case 11: return "";
    case 12: return "";
    default: return NULL;
    }
}

void TestSteeringPlugIn::UpdateTarget(const float currentTime, const float elapsedTime)
{
   // drive target motion from time since the mode changed (see setupMode/F9)
   if (_restartTargetClock)
   {
      _targetClockStart = currentTime;
      _restartTargetClock = false;
   }
   const float modeTime = currentTime - _targetClockStart;

      switch (_targetMode)
      {
         case Circle:
         {
            // move the global target slowly in a circle for dynamic tests
            _globalTarget.x = 4.0f * cosf(modeTime * 0.3f);
            _globalTarget.z = 4.0f * sinf(modeTime * 0.3f);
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
			   _globalTarget.x = vel * modeTime;
			   _globalTarget.z = amplitude * sinf(modeTime * angularSpeed);
            _globalTarget.y = 0.0f;
         }
         break;
         case Circular:
         {
            const float radius = 1.1f * modeTime;//growth
				const float angularSpeed = 0.3f;
            _globalTarget.x = radius * cosf(modeTime * angularSpeed);
            _globalTarget.z = radius * sinf(modeTime * angularSpeed);
            _globalTarget.y = 0.0f;
         }
			break;
         case ZigZag:
         {
            const float vel = 4.0f;
            const float amplitude = 4.0f;
				const float w = 0.3f;//angular velocity of zigzag

            _globalTarget.x = amplitude * (2.0f / float(OPENSTEER_M_PI)) * asinf(sinf(w * modeTime));
            _globalTarget.z = vel * modeTime;
            _globalTarget.y = 0.0f;
		   } 
         break;
         case StraightLine:
         {
            const float vel = 4.0f;
            _globalTarget.x = vel * modeTime;
            _globalTarget.z = 0.0f;
            _globalTarget.y = 0.0f;
			}
         break;
         case RandomWalk:
         {
            // unbiased step in [-1,+1] per axis, scaled by frame time
            const float stepRate = 10.0f; // units per second
            _globalTarget.x += frandom2(-1.0f, 1.0f) * stepRate * elapsedTime;
            _globalTarget.z += frandom2(-1.0f, 1.0f) * stepRate * elapsedTime;
            _globalTarget.y = 0.0f;
			}
         break;
         case Figure8://Lissajous
         {
            const float A = 80.0f;
            const float B = 40.0f;
            const float Phase = 0.0;
            _globalTarget.x = A * sin(modeTime);
            _globalTarget.z = B * sin(2 * modeTime + Phase);
            _globalTarget.y = 0.0f;
         }
         break;
         case PingPong:
         {
            const float A = 100.0f;
            const float Freq = 0.5f;
            _globalTarget.x = A * (2.0f / OPENSTEER_M_PI) * asin(sin(Freq * modeTime));
            _globalTarget.z = 0;
            _globalTarget.y = 0.0f;
         }
         break;
         case Drift:
         {
            const float r = 80.0f;
            float xx = r * cos(modeTime);
            float yy = r * sin(modeTime);
            _globalTarget.x = xx + 8.0f * sin(7.0f * modeTime);
            _globalTarget.z = yy + 5.0f * cos(5.0f * modeTime);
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

      // upright, facing the -x approach: the steering tests are all on the
      // XZ ground plane, and the old 45-degree tilt made the box's avoidance
      // force point vertically (which planar vehicles cannot use, so they
      // piled up against it).
      //         // tilted 45 degrees
      //         gObstacle3.space.setForward(Vec3(1, 1, 0).normalize());
      //         gObstacle3.space.setSide(0, 0, 1);
      //         gObstacle3.space.setUp(Vec3(-1, 1, 0).normalize());
      gObstacle3.space.setForward(Vec3(1, 0, 0));
      gObstacle3.space.setSide(Vec3(0, 0, 1));
      gObstacle3.space.setUp(Vec3(0, 1, 0));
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
   drawTestPath();
   drawTestObstacles();
}

void drawTestPath(void)
{
   // draw a line along each segment of path, plus its tube edges
   const PolylineSegmentedPathwaySingleRadius& path = *getTestPath();
   const float r = path.radius();
   for (unsigned int i = 1; i < path.pointCount(); ++i)
   {
      const Vec3 a = path.point(i - 1);
      const Vec3 b = path.point(i);
      drawLine(a, b, gRed);
      const Vec3 across = crossProduct((b - a).normalize(), Vec3::up) * r;
      drawLine(a + across, b + across, gDarkRed);
      drawLine(a - across, b - across, gDarkRed);
   }
}

void drawTestObstacles(void)
{
   getTestPath(); // obstacles are created along with the path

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
