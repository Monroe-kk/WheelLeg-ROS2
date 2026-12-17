// Torque-only differential inverted pendulum. No pose, velocity or gravity overrides.
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <fstream>
#include <random>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <mutex>

namespace gazebo {
class WheelLQR final : public ModelPlugin {
  using Twist=geometry_msgs::msg::Twist;
  using Odom=nav_msgs::msg::Odometry;
  using Bool=std_msgs::msg::Bool;
  gazebo_ros::Node::SharedPtr node;
  physics::LinkPtr base;
  physics::JointPtr left,right;
  rclcpp::Subscription<Twist>::SharedPtr command;
  rclcpp::Subscription<Bool>::SharedPtr lock;
  rclcpp::Publisher<Odom>::SharedPtr odom;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
  using Vec=ignition::math::Vector3d;
  using Packet=std_msgs::msg::Float64MultiArray;
  rclcpp::Publisher<Packet>::SharedPtr imu;
  rclcpp::Subscription<Packet>::SharedPtr vision;
  std::mt19937 rng;
  std::normal_distribution<double> noise{0,1};
  Vec prior;
  double theta=0,bias=0,P=.003,C=0,B=.000004,v0=0;
  double voTime=-1,voV=0,voW=0,voDt=0,voN=0;
  physics::JointPtr hips[2][2],knees[2];
  double coeff[8][5],goal[4]={0,.19,0,.19},zleg[2]={.19,.19},xleg[2]={};
  double length=.19,integralGy=0,gyroDuration=0;
  rclcpp::Subscription<Packet>::SharedPtr legs;
  bool brake=false;
  double K[2][4],radius=.065, track=.349;
  double vcmd=0,wcmd=0,stamp=-10,x=0,y=0,yaw=0,err=0,ref=0,omega=0;
  double last=-1,tl=0,tr=0,previous=0,gyro0=0,turnI=0;
  bool peer=false,connected=false;
  std::mutex mutex;
  std::ofstream csv;
  event::ConnectionPtr update;
  static double clip(double v,double a){return std::clamp(v,-a,a);}
 public:
  void Load(physics::ModelPtr model,sdf::ElementPtr sdf) override {
    node=gazebo_ros::Node::Get(sdf);
    peer=model->GetName()=="peer";
    rng.seed(peer?2026:2025);
    imu=node->create_publisher<Packet>("inertial",5);
    if(!peer) vision=node->create_subscription<Packet>("vo_twist",3,[this](Packet::SharedPtr m){
      std::lock_guard<std::mutex> guard(mutex);
      if(m->data.size()!=4) return;
      voTime=m->data[0];voV=m->data[1];voW=m->data[2];voDt=m->data[3];
    });
    base=model->GetLink("base_footprint");
    left=model->GetJoint("wheell_drive");
    right=model->GetJoint("wheelr_drive");
    if (!base||!left||!right) gzthrow("Missing drive joints");
    auto file=sdf->Get<std::string>("gains");
    std::ifstream input(file);
    for(auto &row:coeff){
      std::string line;
      if(!std::getline(input,line)) gzthrow("Cannot read gain table");
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream in(line);
      for(double &a:row) if(!(in>>a))gzthrow("Bad coefficient");
    }
    for(int i=0;i<2;i++){
      std::string side=i?"r":"l";
      hips[i][0]=model->GetJoint(side+"_theta");
      hips[i][1]=model->GetJoint(side+"_beta");
      knees[i]=model->GetJoint(side+"_knee");
      if(!hips[i][0]||!hips[i][1]||!knees[i])gzthrow("Missing leg");
    }
    legs=node->create_subscription<Packet>("leg_targets",1,[this](Packet::SharedPtr m){
      if(m->data.size()!=5)return;
      std::lock_guard<std::mutex> guard(mutex);
      for(int i=0;i<4;i++) if(std::isfinite(m->data[i]))goal[i]=m->data[i];
      brake=m->data[4]>.5;
    });
    csv.open(sdf->Get<std::string>("logdir")+"/"+model->GetName()+"_lqr.csv");
    csv<<"sim_s,pitch,rate,v,cmd_v,gyro,cmd_w,error,tl,tr,linked,z,true_pitch,gyro_y,acc_x,acc_z,encL,encR,bias,vo_count,dx_vo,dyaw_vo,ref,length,k_pitch,xL,hL,xR,hR,brake,wxL,wzL,wxR,wzR,roll,bx,by,yaw,wyL,wyR\n";
    command=node->create_subscription<Twist>("cmd_vel",1,[this](Twist::SharedPtr m){
      std::lock_guard<std::mutex> guard(mutex);
      vcmd=clip(m->linear.x,.5); wcmd=clip(m->angular.z,1.2);
      stamp=node->now().seconds();
    });
    lock=node->create_subscription<Bool>("/coupled",5,[this](Bool::SharedPtr m){
      std::lock_guard<std::mutex> guard(mutex); connected=m->data;
    });
    odom=node->create_publisher<Odom>("odom",10);
    if(!peer) tf=std::make_unique<tf2_ros::TransformBroadcaster>(node);
    update=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &u){
      const double t=u.simTime.Double();
      if(last<0) last=t;
      // Integrate body rate at the actual physics rate. Short impact pulses
      // between two control ticks are otherwise lost to aliasing.
      double elapsed=t-last-gyroDuration;
      integralGy+=base->RelativeAngularVel().Y()*elapsed;
      gyroDuration+=elapsed;
      if(t-last>=.00999){
        step(t,t-last);
        last=t;integralGy=gyroDuration=0;
      }
      actuate();
    });
  }

  // ICMA Fig.4: AD + DE. AB is opposite CD. The constant 20 deg
  // bend CD-DE cancels in the motor angle increment from the SDF zero.
  // Effective two-link inverse kinematics, including the distal wheel extension.
  static double bend(double d,int k){
    double a=k?.144:.154,b=k?.154:.144;
    return (k?-1:1)*acos(clip((d*d+a*a-b*b)/(2*a*d),1));
  }
  void actuate(){
    std::lock_guard<std::mutex> guard(mutex);
    for(int i=0;i<2;i++){
      const bool walk=brake&&connected;
      auto wheel=i?right:left;
      double x=walk?goal[2*i]:0;
      double h=std::clamp(goal[2*i+1],walk?.076:.15,.26);
      double dx=x-xleg[i],dz=h-zleg[i],f=std::min(1.,(walk?.0019:.000064)/(hypot(dx,dz)+1e-12));
      xleg[i]+=dx*f; zleg[i]+=dz*f;
      double d=std::clamp(hypot(xleg[i],zleg[i]),.078,.294);
      for(int k=0;k<2;k++){
        double set=atan2(-xleg[i],zleg[i])+bend(d,k)-bend(.19,k);
        auto j=hips[i][k];
        j->SetParam("fmax",0,12.);
        j->SetParam("vel",0,clip(95*(set-j->Position(0)),8));
      }
      // Counter-rotate relative to the moving shank to brake at the ground.
      wheel->SetParam("fmax",0,walk?4.:0.);
      if(walk) wheel->SetParam("vel",0,-wheel->GetParent()->RelativeAngularVel().Y());
      else wheel->SetForce(0,i?tr:tl);
    }
  }
  void measure(double *coords){
    for(int i=0;i<2;i++){
      double a=hips[i][0]->Position(0)+bend(.19,0),b=hips[i][1]->Position(0)+bend(.19,1);
      coords[2*i]=-.154*sin(a)-.144*sin(b);
      coords[2*i+1]=.154*cos(a)+.144*cos(b);
    }
    length=std::clamp(.5*(hypot(coords[0],coords[1])+hypot(coords[2],coords[3])),.10,.28);
    // Same row order and quartic as ctrl_blc_2 gain_k_calculate.
    for(int i=0;i<8;i++){
      double v=0;for(auto c:coeff[i]) v=v*length+c;
      K[i/4][i%4]=v;
    }
  }
  void step(double t,double dt){
    std::lock_guard<std::mutex> guard(mutex);
    if(t-stamp>.45) vcmd=wcmd=0;
    // Simulated six-axis sensor at the axle. Differentiate the offset point
    // velocity, project specific force in body coordinates and add sensor errors.
    const auto pose=base->WorldPose();
    auto vel=base->WorldLinearVel(Vec(0,0,.065));
    auto acc=pose.Rot().RotateVectorReverse(Vec(0,0,9.81)+(previous?(vel-prior)/dt:Vec::Zero));
    prior=vel;
    const auto gyro=base->RelativeAngularVel();
    double gy=(brake&&connected?integralGy/dt:gyro.Y())+.00045+.00055*noise(rng), gz=gyro.Z()+.00045*noise(rng);
    double ax=acc.X()+.003*noise(rng),az=acc.Z()+.004*noise(rng);
    double L=left->GetVelocity(0)+.001*noise(rng), R=right->GetVelocity(0)+.001*noise(rng);
    double real[4]; measure(real);
    L+=hips[0][0]->GetVelocity(0)+knees[0]->GetVelocity(0);
    R+=hips[1][0]->GetVelocity(0)+knees[1]->GetVelocity(0);
    double v=radius*(.5*(L+R)+gy-bias);
    double dv=previous?(v-v0)/dt:0;
    v0=v;
    // Two-state pitch/gyro-bias Kalman filter. Subtract wheel acceleration
    // before gravity correction. Reject impacts/free fall. Accelerometer zero
    // is factory-calibrated in this simulation.
    theta+=(gy-bias)*dt;
    P+=dt*(dt*B-2*C)+9e-9; C-=dt*B; B+=1e-12;
    double a=atan2(-ax,az)+atan2(dv,9.81);
    if(!previous || (std::abs(az-9.81)<1.5 && std::abs(a-theta)<.22)){
      // Braked wheels do not measure translation from leg motion. During
      // weight transfer rely more on the gyro than on apparent gravity.
      const double S=P+(previous?((brake&&connected)?.0025:.0001):1e-6), k=P/S,l=C/S;
      bias+=l*(a-theta); theta+=k*(a-theta);
      B-=l*C; C-=k*C; P-=k*P;
    }
    double pitch=theta,rate=gy-bias;
    double w=.96*gz/cos(clip(theta,.5))+.04*radius*(R-L)/track;
    // Independently accepted stereo velocity innovations, consumed once.
    double dx=0,dh=0;
    if(voTime>0 && t>=voTime && t-voTime<.32){
      if(std::abs(voV-v)<.12 && std::abs(voW-w)<.17 && (std::abs(v)>.04||std::abs(w)>.09)){
        dx=.16*(voV-v)*voDt; dh=.09*(voW-w)*voDt;voN++;
      }
      voTime=-1;
    }
    double h=yaw+.5*(w*dt+dh);
    x+=(v*dt+dx)*cos(h); y+=(v*dt+dx)*sin(h); yaw+=w*dt+dh;
    ref+=clip(vcmd-ref,.55*dt);
    omega+=clip(wcmd-omega,2.5*dt);
    err=clip(err+(v-ref)*dt,.22);
    double state[]={err,pitch,v-ref,rate};
    auto lqr=[&](int j){
      double tau=0;
      for(int i=0;i<4;i++) tau-=K[j][i]*state[i];
      return tau;
    };
    turnI=clip(turnI+(omega-w)*dt,.18);
    double turn=clip(.19*(omega-w)+.26*turnI,.24);
    tl=clip(lqr(0)-turn,12); tr=clip(lqr(1)+turn,12);
    // Retain tilt stiffness and damping for the articulated pair, plus wheel speed control.
    if(connected){tl=tr=clip(.85*(ref-v)+2.6*pitch+.13*rate,.65); err=turnI=0;}
    if(std::abs(pitch)>.65) tl=tr=0;
    auto wl=left->GetChild()->WorldPose().Pos(),wr=right->GetChild()->WorldPose().Pos();
    if(brake&&connected)tl=tr=0;
    csv<<t<<','<<pitch<<','<<rate<<','<<v<<','<<vcmd<<','<<w<<','<<wcmd<<','<<err<<','<<tl<<','<<tr<<','<<connected<<','<<pose.Pos().Z()<<','<<pose.Rot().Pitch()<<','<<gy<<','<<ax<<','<<az<<','<<L<<','<<R<<','<<bias<<','<<voN<<','<<dx<<','<<dh<<','<<ref
      <<','<<length<<','<<K[0][1]<<','<<real[0]<<','<<real[1]<<','<<real[2]<<','<<real[3]<<','<<(brake&&connected)
      <<','<<wl.X()<<','<<wl.Z()<<','<<wr.X()<<','<<wr.Z()<<','<<pose.Rot().Roll()<<','<<pose.Pos().X()<<','<<pose.Pos().Y()<<','<<pose.Rot().Yaw()<<','<<wl.Y()<<','<<wr.Y()<<'\n';
    if(t-previous<.01999) return;
    previous=t;
    Packet m;
    m.data={t,theta,rate,v,w,ax,az,gy,gz,L,R,bias,P,length,real[0],real[1],real[2],real[3]};imu->publish(m);
    csv.flush();
    Odom o;
    o.header.stamp=rclcpp::Time(static_cast<int64_t>(t*1e9));
    o.header.frame_id=peer?"peer/odom":"odom";o.child_frame_id=peer?"peer/base_footprint":"base_footprint";
    o.pose.pose.position.x=x;o.pose.pose.position.y=y;
    o.pose.pose.orientation.z=sin(yaw/2);o.pose.pose.orientation.w=cos(yaw/2);
    o.twist.twist.linear.x=v;o.twist.twist.angular.z=w;
    odom->publish(o);
    if(tf){
      geometry_msgs::msg::TransformStamped a;
      a.header=o.header;a.child_frame_id=o.child_frame_id;
      a.transform.translation.x=x;a.transform.translation.y=y;
      a.transform.rotation=o.pose.pose.orientation;tf->sendTransform(a);
      for(auto j:{left,right}){
        a.header.frame_id="base_link";a.child_frame_id=j==left?"wheell":"wheelr";
        a.transform.translation.x=real[j==left?0:2];a.transform.translation.z=.19-real[j==left?1:3];a.transform.translation.y=(j==left?.5:-.5)*track;
        a.transform.rotation.z=0;a.transform.rotation.y=sin(j->Position(0)/2);a.transform.rotation.w=cos(j->Position(0)/2);
        tf->sendTransform(a);
      }
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(WheelLQR)
}
