// SPDX-License-Identifier: Apache-2.0
// Standalone tests of the real controller math (no ROS or robot required).
#include "opennav_docking/pallet_axis_feedback.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>
using namespace opennav_docking::pallet_axis;

constexpr double deg = 3.14159265358979323846 / 180.0;
const Config cfg{.60,.35,.22,.15,.065,.035,.035,.14,.10,
  1.35,.98,.18,.01,1.*deg,.020,.65,.035,.010};

void check_geometry()
{
  // The observed 11 mm / 2.33 deg errors still fit the 360 mm opening.
  assert(entryFits(.011,2.33*deg,cfg));
  assert(front(nearEntry(cfg),.011,2.33*deg,Phase::ALIGN,cfg).phase==Phase::INSERT);
  assert(front(nearEntry(cfg),-.011,-2.33*deg,Phase::ALIGN,cfg).phase==Phase::INSERT);
  assert(front(.38,-.04,5.01*deg,Phase::ALIGN,cfg).v>0);
  assert(front(.35,0,3*deg,Phase::ALIGN,cfg).v>0);
  assert(front(nearEntry(cfg),.042,5*deg,Phase::ALIGN,cfg).phase==Phase::RETREAT);
  assert(!needsRecovery(.38,.04,5*deg,cfg));
  assert(needsRecovery(.16,.042,5*deg,cfg));
  assert(!needsRecovery(-.01,.025,6*deg,cfg));
  assert(std::abs(retreatTarget(.16,cfg)-.38)<1e-12);
  assert(std::abs(retreatTarget(.11,cfg)-.33)<1e-12);
  assert(recover(.16,.04,0,.38,cfg).v<0);
  assert(recover(.16,.04,0,.38,cfg).w==0);
  assert(recover(.30,.025,0,.38,cfg).w>0);
  assert(recover(.30,-.025,0,.38,cfg).w<0);
  assert(recover(.38,.04,0,.38,cfg).phase==Phase::ALIGN);
  assert(insideSteering(.025,0,.035,cfg)<0);
  assert(insideSteering(-.025,0,.035,cfg)>0);
  assert(straight(.017,0,0,.005,Phase::REAR,cfg).v>0);
  assert(straight(.003,.025,6*deg,.005,Phase::REAR,cfg).v==0);
  assert(straight(-.010,0,0,.005,Phase::REAR,cfg).v==0);
  assert(straight(.050,.025,6*deg,.005,Phase::REAR,cfg).v>0);
  int n=0;
  for(double along=-.30;along<=.60;along+=.005) {
    for(double h=-.4;h<=.4;h+=.025) {
      for(auto phase:{Phase::ALIGN,Phase::RETREAT,Phase::INSERT,Phase::REAR}) {
        assert(rearAllowed(phase,along,h,.105)==
          ((phase==Phase::INSERT||phase==Phase::REAR)&&along-.105*std::cos(h)<0));
        ++n;
      }
    }
  }
  // Feed a biased rear angle for arbitrarily many updates. Retain the
  // original heading and axial reference; converge only in transverse y.
  for(double yaw:{-.7,0.,.7}) {
    const double c=std::cos(yaw),s=std::sin(yaw);
    for(double d:{-.025,.025}) {
      Axis p{1.,2.,yaw};
      const Axis m{1.+.30*c-d*s,2.+.30*s+d*c,yaw+7*deg};
      for(int i=0;i<100;++i)p=blendLateral(p,m,.30);
      assert(p.yaw==yaw);
      assert(std::abs(c*(p.x-1.)+s*(p.y-2.))<1e-12);
      assert(std::abs(-s*(p.x-1.)+c*(p.y-2.)-d)<1e-12);
    }
  }
  std::cout << n << " physical rear-gate assertions; 22 geometry/control assertions; 6 repeated-bias cases passed\n";
}

// Ideal kinematics only: exact observations, no friction or scan latency.
// Mirrors phase transitions, angular rate cap and acceleration limit.
// Not a substitute for full controller.cpp compilation/real ROS integration.
void check_ideal_approaches(bool near)
{
  int total=0;
  double lo=1e9, hi=0, max_y=0, max_h=0;
  int max_reversals=0;
  const std::vector<double> offsets=near ? std::vector<double>{-.06,-.042,.042,.06} :
    std::vector<double>{-.06,-.042,-.025,-.011,0.,.011,.025,.042,.06};
  const std::vector<double> headings=near ? std::vector<double>{-.15,0.,.15} :
    std::vector<double>{-.15,-.05,0.,.05,.15};
  for(double y0:offsets) {
    for(double h0:headings) {
      double x=near?-.16:-.62,y=y0,t=h0,w=0,ret=0;
      Phase phase=Phase::ALIGN; int reversals=0; bool done=false;
      for(int i=0;i<1900;++i) {
        const double along=-x,heading=-t;
        const bool gate=rearAllowed(phase,along,heading,.105);
        Command u{phase};
        if(phase==Phase::RETREAT) u=recover(along,y,heading,ret,cfg);
        else if(phase==Phase::REAR||gate) {
          phase=Phase::REAR;
          u=straight(.30-x-.105*std::cos(t),y,heading,.005,phase,cfg);
        } else if(phase==Phase::INSERT&&needsRecovery(along,y,heading,cfg)) {
          u={Phase::RETREAT};
        } else u=front(along,y,heading,phase,cfg);
        if(u.phase==Phase::RETREAT&&phase!=Phase::RETREAT) {
          ret=retreatTarget(along,cfg); ++reversals;
        }
        phase=u.phase;
        if(phase==Phase::REAR&&u.v==0) {
          assert(std::abs(y)<=.020&&std::abs(t)<=2*deg);
          assert(std::abs(.30-x-.105*std::cos(t))<=.005);
          lo=std::min(lo,i*.05); hi=std::max(hi,i*.05);
          max_y=std::max(max_y,std::abs(y)); max_h=std::max(max_h,std::abs(t));
          done=true; break;
        }
        const double limit=phase==Phase::ALIGN?cfg.align_w:
          phase==Phase::RETREAT?std::min(cfg.align_w,cfg.insert_w):cfg.hold_w;
        const double wanted=bound(u.w-.18*w,limit);
        w=bound(std::clamp(wanted,w-.25*.05,w+.25*.05),limit);
        if(u.v==0&&u.w==0) w=0;
        x+=u.v*std::cos(t)*.05; y+=u.v*std::sin(t)*.05; t+=w*.05;
      }
      assert(done); assert(near ? (reversals>=1&&reversals<=2) : reversals==0);
      max_reversals=std::max(max_reversals,reversals); ++total;
    }
  }
  std::cout << total << " ideal approaches passed; time range " << lo << ".." << hi
    << " s; max final |y|=" << max_y << " m, |yaw|=" << max_h/deg << " deg; max retreats=" << max_reversals << "\n";
}

void check_exterior_correction()
{
  const auto clear = [](double) { return true; };
  const auto blocked = [](double) { return false; };
  const auto left = chooseExteriorCorrection(.28, .01, .02, .035, 0.0, -.009, .004, 3.0, cfg,
    [](double w) { return w > 0.0; });
  assert(left && std::abs(*left - .004) < 1e-12);
  const auto right = chooseExteriorCorrection(.28, -.01, -.02, .035, 0.0, -.004, .009, 3.0, cfg,
    [](double w) { return w < 0.0; });
  assert(right && std::abs(*right + .004) < 1e-12);
  const auto straight = chooseExteriorCorrection(.28, .01, .02, .035, .002, -.009, .004, 3.0, cfg,
    [](double w) { return w == 0.0; });
  assert(straight && *straight == 0.0);
  assert(!chooseExteriorCorrection(.28, .01, .02, .035, 0.0, -.009, .004, 3.0, cfg, blocked));
  assert(!chooseExteriorCorrection(.28, 0.0, 0.0, .035, 0.0, -.02, .02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(nearEntry(cfg), .01, .02, .035, 0.0, -.02, .02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .04, .02, .035, 0.0, -.02, .02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .01, .02, -.035, 0.0, -.02, .02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .01, .02, .035, 0.0, .02, -.02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .01, .02, .035, .03, -.02, .02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .01, .02, .035, 0.0, -.02, .02, 3.1, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .01, std::nan(""), .035, 0.0, -.02, .02, 3.0, cfg, clear));
  assert(!chooseExteriorCorrection(.28, .01, .02, .035, 0.0, -.1, .2, 3.0, cfg, clear));
  // This arc reduces final lateral/yaw error but touches the corridor margin
  // during the motion. Reject it before consulting obstacle clearance.
  bool called = false;
  const auto exits_aperture = chooseExteriorCorrection(
    .28, .0102, -.1445, .035, 0.0, -.0256, 0.0, 3.0, cfg,
    [&](double) { called = true; return true; });
  assert(!exits_aperture && !called);
  std::cout << "14 exterior correction cases passed\n";
}

int main() {check_geometry();check_ideal_approaches(false);check_ideal_approaches(true);check_exterior_correction();}
