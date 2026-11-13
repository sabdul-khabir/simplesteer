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
// Draw
//
// This is a first stab at a graphics module for OpenSteerDemo.  It is intended
// to encapsulate all functionality related to 3d graphics as well as windows
// and graphics input devices such as the mouse.
//
// However this is purely an OpenGL-based implementation.  No special effort
// has been made to keep the "OpenGL way" from leaking through.  Attempting to
// port this to another graphics substrate may run into modularity problems.
//
// In any case, all calls to the underlying graphics substrate should be made
// from this module only.
//
// 10-04-04 bk:  put everything into the OpenSteer namespace
// 06-25-02 cwr: created 
//
//
// ----------------------------------------------------------------------------


#ifndef OPENSTEER_DRAW_H
#define OPENSTEER_DRAW_H


#include "OpenSteer/Vec3.h"
#include "utils/Color.h"
//#include "OpenSteer/SimpleSteer.h"
#include "OpenSteer/Obstacle.h"

    // ------------------------------------------------------------------------
    // warn when draw functions are called during OpenSteerDemo's update phase
    //
    // XXX perhaps this should be made to "melt away" when not in debug mode?

    void warnIfInUpdatePhase2( const char* name);

    // hosting application must provide this bool. It's true when updating and not drawing,
    // false otherwise.
    // it has been externed as a first step in making the Draw library useful from
    // other applications besides OpenSteerDemo
    extern bool updatePhaseActive;

    inline void warnIfInUpdatePhase (const char* name)
    {
        if (updatePhaseActive)
        {
            warnIfInUpdatePhase2 (name);
        }
    }

    // ----------------------------------------------------------------------------
    // this is a typedef for a triangle draw routine which can be passed in
    // when using rendering API's of the user's choice.
    typedef void (*drawTriangleRoutine) (const OpenSteer::Vec3& a,
                                         const OpenSteer::Vec3& b,
                                         const OpenSteer::Vec3& c,
                                         const OpenSteer::Color& color);

    // ------------------------------------------------------------------------
    // draw the three axes of a LocalSpace: three lines parallel to the
    // basis vectors of the space, centered at its origin, of lengths
    // given by the coordinates of "size".


    void drawAxes  (const OpenSteer::SimpleBasis& localSpace,
                    const OpenSteer::Vec3& size,
                    const OpenSteer::Color& color);


    // ------------------------------------------------------------------------
    // draw the edges of a box with a given position, orientation, size
    // and color.  The box edges are aligned with the axes of the given
    // LocalSpace, and it is centered at the origin of that LocalSpace.
    // "size" is the main diagonal of the box.


    void drawBoxOutline  (const OpenSteer::SimpleBasis& localSpace,
                          const OpenSteer::Vec3& size,
                          const OpenSteer::Color& color);


    // ------------------------------------------------------------------------
    // draw a (filled-in, polygon-based) square checkerboard grid on the XZ
    // (horizontal) plane.
    //
    // ("size" is the length of a side of the overall checkerboard, "subsquares"
    // is the number of subsquares along each edge (for example a standard
    // checkboard has eight), "center" is the 3d position of the center of the
    // grid, color1 and color2 are used for alternating subsquares.)


    void drawXZCheckerboardGrid (const float size,
                                 const int subsquares,
                                 const OpenSteer::Vec3& center,
                                 const OpenSteer::Color& color1,
                                 const OpenSteer::Color& color2);


    // ------------------------------------------------------------------------
    // draw a square grid of lines on the XZ (horizontal) plane.
    //
    // ("size" is the length of a side of the overall grid, "subsquares" is the
    // number of subsquares along each edge (for example a standard checkboard
    // has eight), "center" is the 3d position of the center of the grid, lines
    // are drawn in the specified "color".)


    void drawXZLineGrid (const float size,
                         const int subsquares,
                         const OpenSteer::Vec3& center,
                         const OpenSteer::Color& color);


    // ------------------------------------------------------------------------
    // Circle/disk drawing utilities


    void drawCircleOrDisk (const float radius,
                           const OpenSteer::Vec3& axis,
                           const OpenSteer::Vec3& center,
                           const OpenSteer::Color& color,
                           const int segments,
                           const bool filled,
                           const bool in3d);

    void drawXZCircleOrDisk (const float radius,
                             const OpenSteer::Vec3& center,
                             const OpenSteer::Color& color,
                             const int segments,
                             const bool filled);

    void draw3dCircleOrDisk (const float radius,
                             const OpenSteer::Vec3& center,
                             const OpenSteer::Vec3& axis,
                             const OpenSteer::Color& color,
                             const int segments,
                             const bool filled);

    inline void drawXZCircle (const float radius,
                              const OpenSteer::Vec3& center,
                              const OpenSteer::Color& color,
                              const int segments)
    {
        warnIfInUpdatePhase ("drawXZCircle");
        drawXZCircleOrDisk (radius, center, color, segments, false);
    }

    inline void drawXZDisk (const float radius,
                            const OpenSteer::Vec3& center,
                            const OpenSteer::Color& color,
                            const int segments)
    {
        warnIfInUpdatePhase ("drawXZDisk");
        drawXZCircleOrDisk (radius, center, color, segments, true);
    }

    inline void draw3dCircle (const float radius,
                              const OpenSteer::Vec3& center,
                              const OpenSteer::Vec3& axis,
                              const OpenSteer::Color& color,
                              const int segments)
    {
        warnIfInUpdatePhase ("draw3dCircle");
        draw3dCircleOrDisk (radius, center, axis, color, segments, false);
    }

    inline void draw3dDisk (const float radius,
                            const OpenSteer::Vec3& center,
                            const OpenSteer::Vec3& axis,
                            const OpenSteer::Color& color,
                            const int segments)
    {
        warnIfInUpdatePhase ("draw3dDisk");
        draw3dCircleOrDisk (radius, center, axis, color, segments, true);
    }


    // draw a circular arc on the XZ plane, from a start point, around a center,
    // for a given arc length, in a given number of segments and color.  The
    // sign of arcLength determines the direction in which the arc is drawn.

    void drawXZArc (const OpenSteer::Vec3& start,
                    const OpenSteer::Vec3& center,
                    const float arcLength,
                    const int segments,
                    const OpenSteer::Color& color);


    // ------------------------------------------------------------------------
    // Sphere drawing utilities


    // draw a sphere (wireframe or opaque, with front/back/both culling)
    void drawSphere (const OpenSteer::Vec3 center,
                     const float radius,
                     const float maxEdgeLength,
                     const bool filled,
                     const OpenSteer::Color& color,
                     const bool drawFrontFacing = true,
                     const bool drawBackFacing = true,
                     const OpenSteer::Vec3& viewpoint = OpenSteer::Vec3::zero);

    // draw a SphereObstacle
    void drawSphereObstacle (const OpenSteer::SphereObstacle& so,
                             const float maxEdgeLength,
                             const bool filled,
                             const OpenSteer::Color& color,
                             const OpenSteer::Vec3& viewpoint);


    // ------------------------------------------------------------------------
    // draw a reticle at the center of the window.  Currently it is small
    // crosshair with a gap at the center, drawn in white with black borders
    // width and height of screen are passed in


    void drawReticle (float w, float h);


    // ------------------------------------------------------------------------


    void drawBasic2dCircularVehicle (const OpenSteer::SimpleSteer& bv,
                                     const OpenSteer::Color& color);

    void drawBasic3dSphericalVehicle (const OpenSteer::SimpleSteer& bv,
                                      const OpenSteer::Color& color);

    void drawBasic3dSphericalVehicle (drawTriangleRoutine, const OpenSteer::SimpleSteer& bv,
                                      const OpenSteer::Color& color);

    // ------------------------------------------------------------------------
    // 2d text drawing requires w, h since retrieving viewport w and h differs
    // for every graphics API

    void draw2dTextAt3dLocation (const char& text,
                                 const OpenSteer::Vec3& location,
                                 const OpenSteer::Color& color, float w, float h);

    void draw2dTextAt3dLocation (const std::ostringstream& text,
                                 const OpenSteer::Vec3& location,
                                 const OpenSteer::Color& color, float w, float h);

    void draw2dTextAt2dLocation (const char& text,
                                 const OpenSteer::Vec3 location,
                                 const OpenSteer::Color& color, float w, float h);

    void draw2dTextAt2dLocation (const std::ostringstream& text,
                                 const OpenSteer::Vec3 location,
                                 const OpenSteer::Color& color, float w, float h);

    // ------------------------------------------------------------------------
    // emit an OpenGL vertex based on a OpenSteer::Vec3


    void glVertexVec3 (const OpenSteer::Vec3& v);


    // ----------------------------------------------------------------------------
    // draw 3d "graphical annotation" lines, used for debugging


    void drawLine (const OpenSteer::Vec3& startPoint,
                   const OpenSteer::Vec3& endPoint,
                   const OpenSteer::Color& color);


    // ----------------------------------------------------------------------------
    // draw 2d lines in screen space: x and y are the relevant coordinates
    // w and h are the dimensions of the viewport in pixels
    void draw2dLine (const OpenSteer::Vec3& startPoint,
                    const OpenSteer::Vec3& endPoint,
                    const OpenSteer::Color& color,
                    float w, float h);


    // ----------------------------------------------------------------------------
    // draw a line with alpha blending

    void drawLineAlpha (const OpenSteer::Vec3& startPoint,
                        const OpenSteer::Vec3& endPoint,
                        const OpenSteer::Color& color,
                        const float alpha);


    // ------------------------------------------------------------------------
    // deferred drawing of lines, circles and (filled) disks


    void deferredDrawLine (const OpenSteer::Vec3& startPoint,
                           const OpenSteer::Vec3& endPoint,
                           const OpenSteer::Color& color);

    void deferredDrawCircleOrDisk (const float radius,
                                   const OpenSteer::Vec3& axis,
                                   const OpenSteer::Vec3& center,
                                   const OpenSteer::Color& color,
                                   const int segments,
                                   const bool filled,
                                   const bool in3d);

    void drawAllDeferredLines (void);
    void drawAllDeferredCirclesOrDisks (void);

    // deferred 2d text at a 3d location (text cannot be drawn during the
    // simulation update phase); drawAllDeferredText takes the window size
    void deferredDraw2dTextAt3dLocation (const char* text,
                                         const OpenSteer::Vec3& location,
                                         const OpenSteer::Color& color);
    void drawAllDeferredText (float w, float h);


    // ------------------------------------------------------------------------
    // Draw a single OpenGL triangle given three OpenSteer::Vec3 vertices.


    void drawTriangle (const OpenSteer::Vec3& a,
                       const OpenSteer::Vec3& b,
                       const OpenSteer::Vec3& c,
                       const OpenSteer::Color& color);


    // ------------------------------------------------------------------------
    // Draw a single OpenGL quadrangle given four OpenSteer::Vec3 vertices, and color.


    void drawQuadrangle (const OpenSteer::Vec3& a,
                         const OpenSteer::Vec3& b,
                         const OpenSteer::Vec3& c,
                         const OpenSteer::Vec3& d,
                         const OpenSteer::Color& color);


    // ----------------------------------------------------------------------------
    // draws a "wide line segment": a rectangle of the given width and color
    // whose mid-line connects two given endpoints


    void drawXZWideLine (const OpenSteer::Vec3& startPoint,
                         const OpenSteer::Vec3& endPoint,
                         const OpenSteer::Color& color,
                         float width);


    // ----------------------------------------------------------------------------


    void drawCameraLookAt (const OpenSteer::Vec3& cameraPosition,
                           const OpenSteer::Vec3& pointToLookAt,
                           const OpenSteer::Vec3& up);


    // ----------------------------------------------------------------------------
    // check for errors during redraw, report any and then exit


    void checkForDrawError (const char * locationDescription);



    // ----------------------------------------------------------------------------
    // return a normalized direction vector pointing from the camera towards a
    // given point on the screen: the ray that would be traced for that pixel


    OpenSteer::Vec3 directionFromCameraToScreenPosition (int x, int y, int h);

	 extern OpenSteer::SimpleBasis gGlobalSpace; // global space for OpenSteerDemo, used for drawing
// ----------------------------------------------------------------------------
#endif // OPENSTEER_DRAW_H
