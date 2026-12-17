// Three closed spherical RRR paths, three spring jaws, compliant cam contact.
// All forces and mechanism events are evaluated on Gazebo's physics thread.
#include <gazebo/gazebo.hh>
#include <gazebo/sensors/SensorManager.hh>
#include <gazebo/sensors/Sensor.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <mutex>
#include <fstream>
#include <algorithm>
#include <cmath>

namespace gazebo {
class InspectionLatch final : public WorldPlugin {
  using Flag=std_msgs::msg::Bool;
  using Msg=std_msgs::msg::Float64MultiArray;
  using V=ignition::math::Vector3d;
  physics::WorldPtr world;
  bool fast=false;
  void gaitRate(bool walking){
    if(!fast)return;
    for(const auto &sensor:sensors::SensorManager::Instance()->GetSensors()){
      if(sensor->Type()=="camera")
        sensor->SetUpdateRate(walking?1.0:(sensor->Name()=="side_camera"?3.:10.));
    }
    world->Physics()->SetRealTimeUpdateRate(walking?1500:500);
  }
  physics::JointPtr brace;
  std::atomic<int> setting{0};
  rclcpp::Subscription<Msg>::SharedPtr stiffness;
  physics::JointPtr joint,drive[3],jaw[3];
  physics::LinkPtr head,body,socket;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<Flag>::SharedPtr status;
  rclcpp::Publisher<Msg>::SharedPtr feedback;
  rclcpp::Subscription<Msg>::SharedPtr request;
  std::mutex mutex;
  double cmd[3]={},target[3]={},q[3]={},peak[3]={},z=.29,prev=-1;
  bool released=false,reverse=false;
  void selectEnds(bool swap){
    reverse=swap;
    auto a=world->ModelByName(swap?"peer":"survey");
    auto b=world->ModelByName(swap?"survey":"peer");
    body=a->GetLink("base_footprint");head=a->GetLink("tool");
    socket=b->GetLink("base_footprint");
    for(int i=0;i<3;i++){
      drive[i]=a->GetJoint("motor"+std::to_string(i));
      jaw[i]=b->GetJoint("spring"+std::to_string(i));
      peak[i]=target[i]=0.;
    }
    released=false;dwell=0;
  }
  int dwell=0;
  std::ofstream csv;
  event::ConnectionPtr connection;
  static double clip(double x,double b){return std::clamp(x,-b,b);}
 public:
  void Load(physics::WorldPtr w,sdf::ElementPtr sdf) override {
    world=w;
    fast=std::getenv("FULL_CAMERA_RATE")==nullptr;
    z=sdf->Get<double>("socket_z");
    csv.open(sdf->Get<std::string>("trace"));
    csv<<"time,q1,q2,q3,target1,target2,target3,roll,pitch,yaw,depth,ey,ez,angle,phase,j1,j2,j3,force,linked,released,braced,comx,comy,comz,reverse\n";
    node=gazebo_ros::Node::Get(sdf);
    stiffness=node->create_subscription<Msg>("/brace",1,[this](Msg::SharedPtr m){
      if(m->data.size()==1)setting=m->data[0];
    });
    status=node->create_publisher<Flag>("/coupled",5);
    feedback=node->create_publisher<Msg>("/mechanism",5);
    request=node->create_subscription<Msg>("/servo_targets",5,[this](Msg::SharedPtr m){
      if(m->data.size()!=3) return;
      std::lock_guard<std::mutex> guard(mutex);
      for(int i=0;i<3;i++) if(std::isfinite(m->data[i])) cmd[i]=clip(m->data[i],1.05);
    });
    connection=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &u){step(u.simTime.Double());});
  }
  void step(double t){
    auto A=world->ModelByName("survey"),B=world->ModelByName("peer");
    if(!A)return;
    if(!head){
      body=A->GetLink("base_footprint");head=A->GetLink("tool");
      for(int i=0;i<3;i++)drive[i]=A->GetJoint("motor"+std::to_string(i));
      if(!head)return;
    }
    if(B&&!socket) selectEnds(false);
    if(socket && !reverse && setting==2 && released && !joint){
      selectEnds(true);
      setting=0;
    }
    // Each module carries both ends. Centre the unused tripod and preload
    // the idle spring latches even when their mates are out of range.
    for(int i=0;i<3;i++){
      auto passive=(reverse?B:A)->GetJoint("spring"+std::to_string(i));
      if(passive)passive->SetForce(0,-.009-4*passive->Position(0)-.09*passive->GetVelocity(0));
      if(B){
        auto spare=(reverse?A:B)->GetJoint("motor"+std::to_string(i));
        if(spare)spare->SetForce(0,clip(-2.4*spare->Position(0)-.045*spare->GetVelocity(0),.32));
      }
    }
    {
      std::lock_guard<std::mutex> guard(mutex);
      for(int i=0;i<3;i++){
        q[i]=drive[i]->Position(0);
        target[i]+=clip(cmd[i]-target[i],.0024);
        drive[i]->SetForce(0,clip(2.4*(target[i]-q[i])-.045*drive[i]->GetVelocity(0),.32));
      }
    }
    if(!socket)return;
    const auto a=head->WorldPose(), b=socket->WorldPose();
    auto rot=b.Rot().Inverse()*a.Rot();
    V axis=rot.RotateVector(V::UnitX);
    auto tip=a.CoordPositionAdd(V(.116,0,0));
    auto p=b.Rot().RotateVectorReverse(tip-b.Pos())-V(-.30,0,z);
    double depth=p.X(), angle=acos(clip(axis.X(),1)),phase=std::remainder(rot.Roll(),2*M_PI/3);
    double force=0,j[3];
    bool reset=true,opened=true;
    const bool slots=std::abs(phase-.524)<.045;
    for(int i=0;i<3;i++){
      double h=2*M_PI*i/3;
      V radial(0,cos(h),sin(h));
      j[i]=jaw[i]->Position(0);
      double speed=jaw[i]->GetVelocity(0);
      // Spring preload, linear stiffness and viscous loss. Cam grows from
      // 0 to 32 mm over 26 mm travel, then falls behind a 15 mm neck.
      double load=0;
      if(!slots && depth>0 && depth<.045 && p.Y()*p.Y()+p.Z()*p.Z()<.024*.024){
        double d=depth-.028*axis.Dot(radial);
        double offset=(p-axis*depth).Dot(radial);
        double slope=.032/.026;
        double radius=(d<.029?std::clamp(d*slope,0.,.032):.015);
        double compression=radius+offset-.021-j[i];
        if(compression>0){
          load=std::clamp(60*compression-.036*speed,0.,2.);
          V F=b.Rot().RotateVector((-radial-V(d<.026?slope:0.,0,0))*load);
          auto contact=b.CoordPositionAdd(V(-.30,0,z)+radial*(.021+j[i]));
          head->AddForceAtWorldPosition(F,contact);
          jaw[i]->GetChild()->AddForceAtWorldPosition(-F,contact);
          force+=F.Length();
        }
        peak[i]=std::max(peak[i],j[i]);
      }else if(depth<0) peak[i]=0;
      jaw[i]->SetForce(0,-.009-4*j[i]-.09*speed);
      opened &= peak[i]>.002;
      reset &= j[i]<.0025;
    }
    // The retaining ring restrains translation and tilt but allows axial roll.
    if(!joint && !released && !slots && opened && reset && depth>.029 && depth<.043 &&
       hypot(p.Y(),p.Z())<.009 && angle<.135 &&
       (head->WorldLinearVel(V(.086,0,0))-socket->WorldLinearVel(V(-.30,0,z))).Length()<.105){
      if(++dwell>=6){
        auto model=world->ModelByName("peer");
        joint=world->Physics()->CreateJoint("revolute",model);
        joint->SetName("retainer");
        joint->Load(socket,head,ignition::math::Pose3d(.086,0,0,0,0,0));
        joint->Init();
        joint->SetAxis(0,b.Rot().RotateVector(V::UnitX));
      }
    }else dwell=0;
    // Ideal mechanical brake across the two mounting flanges, only after capture.
    if(brace && (setting!=1 || slots || !joint)){
      brace->Detach();brace->Fini();brace.reset();gaitRate(false);
    }
    if(joint && !slots && setting==1 && !brace){
      brace=world->Physics()->CreateJoint("fixed",world->ModelByName("peer"));
      brace->SetName("flange_brake");
      brace->Load(socket,body,ignition::math::Pose3d(.20,0,.29,0,0,0));
      brace->Init();gaitRate(true);
    }
    if(joint && slots){
      joint->Detach();joint->Fini();joint.reset();released=true;
    }
    if(t-prev<.00999) return;
    prev=t;
    auto e=(body->WorldPose().Rot().Inverse()*a.Rot()).Euler();
    csv<<t;
    for(double n:{q[0],q[1],q[2],target[0],target[1],target[2],e.X(),e.Y(),e.Z(),
        depth,p.Y(),p.Z(),angle,phase,j[0],j[1],j[2],force,double(bool(joint)),double(released),double(bool(brace))}) csv<<','<<n;
    double mass=0;
    V com(0,0,0);
    for(auto link:{body,socket})for(auto &part:link->GetModel()->GetLinks()){
      double m=part->GetInertial()->Mass();
      mass+=m; com+=part->WorldCoGPose().Pos()*m;
    }
    csv<<','<<com.X()/mass<<','<<com.Y()/mass<<','<<com.Z()/mass<<','<<reverse<<std::endl;
    Flag f;f.data=bool(joint);status->publish(f);
    Msg m;m.data={t,q[0],q[1],q[2],j[0],j[1],j[2],double(bool(joint)),double(released),double(bool(brace)),double(reverse)};
    feedback->publish(m);
  }
};
GZ_REGISTER_WORLD_PLUGIN(InspectionLatch)
}
