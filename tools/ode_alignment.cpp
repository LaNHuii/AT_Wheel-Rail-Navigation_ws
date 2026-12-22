// Offline concrete-only rig for the 26 mm model. No rail contacts, ROS or pose resets.
#ifdef GAZEBO_ODE
#include <gazebo/ode/ode.h>
#else
#include <ode/ode.h>
#endif
#include <algorithm>
#include <cmath>

namespace {
dBodyID body(dWorldID world,double x,double y,double z,double mass,double xx,double yy,double zz) {
  dBodyID b=dBodyCreate(world);
  dMass m;
  dMassSetParameters(&m,mass,0,0,0,xx,yy,zz,0,0,0);
  dBodySetMass(b,&m);
  dBodySetPosition(b,x,y,z);
  return b;
}

struct Rig {
  dWorldID world=dWorldCreate();
  dJointGroupID group=dJointGroupCreate(0);
  dGeomID floor=dCreatePlane(nullptr,0,0,1,0);
  dBodyID base=body(world,0,0,.4022,8.93,.617,.708,1.04);
  dBodyID wheels[4];
  dGeomID tire[4];
  dJointID steer[4],drive[4];

  bool velocity_mode;
  explicit Rig(bool direct=false):velocity_mode(direct) {
    dRandSetSeed(0);  // One deterministic solver sequence per trial.
    dWorldSetGravity(world,0,0,-9.80665);
    dWorldSetQuickStepNumIterations(world,100);
    dWorldSetContactMaxCorrectingVel(world,.08);
    dWorldSetContactSurfaceLayer(world,.0005);
    dMatrix3 rot;
    dRFromAxisAndAngle(rot,1,0,0,-M_PI/2);
    for(int i=0;i<4;i++) {
      const double side=(i==0 || i==3) ? 1. : -1.;
      const double x=i<2 ? .355 : -.355, y=side*.361;
      const double cx=x+side*.02232944, cy=y+(i==2 ? .0004 : -.0001);
      dBodyID arm=body(world,x+side*.0177,y+side*.031,.184,.714,.00218,.00359,.0026);
      steer[i]=dJointCreateHinge(world,nullptr);
      dJointAttach(steer[i],arm,base);
      dJointSetHingeAnchor(steer[i],x,y,.255);
      dJointSetHingeAxis(steer[i],0,0,1);
      wheels[i]=body(world,cx,cy-side*.003,.0936,2.054,.00452,.00706,.00452);
      drive[i]=dJointCreateHinge(world,nullptr);
      dJointAttach(drive[i],wheels[i],arm);
      dJointSetHingeAnchor(drive[i],cx,cy,.0936);
      dJointSetHingeAxis(drive[i],0,1,0);
      dJointSetHingeParam(drive[i],dParamFMax,velocity_mode?.02:30.);
      tire[i]=dCreateCylinder(nullptr,.0935,.015);
      dGeomSetBody(tire[i],wheels[i]);
      dGeomSetOffsetPosition(tire[i],0,side*.003,0);
      dGeomSetOffsetRotation(tire[i],rot);
    }
  }
  ~Rig() {
    for(auto t:tire) dGeomDestroy(t);
    dGeomDestroy(floor);
    dJointGroupDestroy(group);
    dWorldDestroy(world);
  }
  void tick(const double* cmd) {
    for(int i=0;i<4;i++) {
      double rate=dJointGetHingeAngleRate(steer[i]);
      double torque=120.*(cmd[i]-dJointGetHingeAngle(steer[i]))-6.*rate;
      dJointAddHingeTorque(steer[i],std::clamp(torque,-36.,36.)-.2*rate);
      if(velocity_mode) {
        // Approximate direct joint velocity actuation with contact forces applied afterwards.
        dVector3 axis;
        dJointGetHingeAxis(drive[i],axis);
        double dw=cmd[4+i]-dJointGetHingeAngleRate(drive[i]);
        auto v=dBodyGetAngularVel(wheels[i]);
        dBodySetAngularVel(wheels[i],v[0]+dw*axis[0],v[1]+dw*axis[1],v[2]+dw*axis[2]);
      } else {
        dJointSetHingeParam(drive[i],dParamVel,cmd[4+i]);
      }
      dContact ct[8]{};
      int count=dCollide(tire[i],floor,8,&ct[0].geom,sizeof(dContact));
      for(int j=0;j<count;j++) {
        auto& s=ct[j].surface;
        s.mode=dContactApprox1|dContactSoftERP|dContactSoftCFM;
        s.mu=1.;
        s.soft_erp=1000./1100.;
        s.soft_cfm=1./1100.;
        auto joint=dJointCreateContact(world,group,&ct[j]);
        dJointAttach(joint,wheels[i],nullptr);
      }
    }
    dWorldQuickStep(world,.001);
    dJointGroupEmpty(group);
  }
};
}
extern "C" void* make_rig(int direct) {
  static const int ok=dInitODE2(0);
  return ok ? new Rig(direct!=0) : nullptr;
}
extern "C" void drop_rig(Rig* r){delete r;}
extern "C" void run_rig(Rig* r,const double* cmd,double* state) {
  for(int k=0;k<10;k++) r->tick(cmd);
  for(int i=0;i<4;i++) {
    state[i]=dJointGetHingeAngle(r->steer[i]);
    state[i+4]=dJointGetHingeAngleRate(r->drive[i]);
  }
  dVector3 pos;
  dBodyGetRelPointPos(r->base,0,0,-.1492,pos);
  auto rot=dBodyGetRotation(r->base);
  state[8]=pos[0]; state[9]=pos[1]; state[10]=std::atan2(rot[4],rot[0]);
}
