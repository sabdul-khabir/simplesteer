
# Simple~~Open~~Steer

Steering Behaviors for Autonomous Characters 

## Description

Simple~~Open~~Steer is a C++ library to help build steering behaviors for autonomous characters in games and animation. Simple~~Open~~Steer provides an app which displays predefined demos of steering behaviors. You can prototype, visualize and debug your own as a plug-in.

## This Fork

This repo contains a fork([revision 190](https://sourceforge.net/p/opensteer/code/190/)) of the OpenSteer project. You can learn more about OpenSteer at [https://opensteer.sourceforge.net/](https://opensteer.sourceforge.net/).
I changed the name to SimpleSteer with the removal of the mixin pattern.

## Changes From r190

The purpose of this fork was to completely separate the OpenSteer library from the demo program. The 'src' directory now only contains library source files and the 'demo' folder only contains source for the demo program. The other big change was the removal of the 'mixin' pattern.

## Major Changes

- Adds an on-screen command key list for the demo program.
- Removes the demo program source code from the library's namespace.
- Refactors glut code into their own files.
- Removes mixin pattern
- Adds suggested behaviors and implements some of the 'TODOs' found in the code
    
## New Behaviors
- Wander
- Seek
- Flee
- FollowPath
- StayOnPath
- AvoidObstacles
- Pursuit
- Evasion
- Separation
- Alignment
- Cohesion
- BoidsCombine
- AvoidNeighbors
- TargetSpeed
- Arrival
- OffsetPursuit
- LeaderFollowing
- WallFollowing
- Containment
- FlowField
- Explore
- Forage
- Interpose
- Shadow
- Docking
- Hide
  
## Demo Images
![demo-steering](https://github.com/user-attachments/assets/975c1a5a-b6fa-411f-81ee-0e37433cf43c)
![demo-boids](https://github.com/user-attachments/assets/d1b76cf4-cc17-4b59-87b4-b3d99ec5c962)
![demo-cap-flag](https://github.com/user-attachments/assets/479e98d0-10f9-4d3b-9405-35735b93d6a0)
![demo-driving](https://github.com/user-attachments/assets/a9cea1cd-7e07-426a-8996-8b73e2542d09)
![demo-football](https://github.com/user-attachments/assets/aca412a0-d447-4261-a51c-ebe6a0b4fac3)
![demo-low-spd-turn](https://github.com/user-attachments/assets/3c48e1ad-2052-4604-aee9-7f44f22ca385)
![demo-mult-pursuit](https://github.com/user-attachments/assets/512147f0-137f-4033-ad17-b5c9ac15e0a8)
![demo-one-turn-away](https://github.com/user-attachments/assets/20ee7334-1611-4d81-b120-5bb367f14877)
![demo-ped](https://github.com/user-attachments/assets/afe280e1-2ef6-479d-8c12-8b2287cab28d)
