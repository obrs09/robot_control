// Free chassis: only wheel torques are commanded. No base pose/velocity resets.
#include <ignition/gazebo/Server.hh>
#include <ignition/gazebo/ServerConfig.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Joint.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace sim=ignition::gazebo;
namespace comp=sim::components;
class Experiment final: public sim::System, public sim::ISystemPreUpdate,
                        public sim::ISystemPostUpdate {
 public:
  Experiment(const std::string &path, const std::string &mode, double speed)
      : motion(path+".motion"), file(path), mode(mode), speed(speed) {
    motion<<std::setprecision(12);
    if(!file) throw std::runtime_error("Cannot write output");
    file << "t,v_ref,w_ref,left_torque,right_torque,base_x,base_y,base_z,base_roll,base_pitch,base_yaw,base_vx,base_vy,base_vz,lamp_x,lamp_y,lamp_z,lamp_roll,lamp_pitch,lamp_yaw,camera_x,camera_y,camera_z,camera_roll,camera_pitch,camera_yaw,left_gap,right_gap,front_gap,rear_gap,left_contacts,right_contacts,front_contacts,rear_contacts,left_force_z,right_force_z,front_force_z,rear_force_z\n";
    file<<std::setprecision(12);
  }
  void PreUpdate(const sim::UpdateInfo &info,sim::EntityComponentManager &ecm) override {
    if(!ready) {
      auto entity=ecm.EntityByComponents(comp::Model(),comp::Name("lighting_robot"));
      if(entity==sim::kNullEntity)return;
      sim::Model model(entity);
      std::array<std::string,7> names={"base","lamp","camera","left_wheel","right_wheel","front_caster","rear_caster"};
      for(size_t i=0;i<names.size();++i) {
        links[i]=model.LinkByName(ecm,names[i]);
        if(links[i]==sim::kNullEntity)throw std::runtime_error("Missing link "+names[i]);
        if(!ecm.Component<comp::WorldPose>(links[i]))ecm.CreateComponent(links[i],comp::WorldPose());
        sim::Link(links[i]).EnableVelocityChecks(ecm);
      }
      for(int i=0;i<2;++i) {
        joints[i]=model.JointByName(ecm,i==0?"left_drive":"right_drive");
        sim::Joint(joints[i]).EnableVelocityCheck(ecm);
      }
      // Gazebo stores ContactSensorData on the observed collision, not sensor.
      for(int i=0;i<4;++i)contacts[i]=ecm.EntityByComponents(
        comp::Collision(),comp::Name(i<2?"wheel_collision":"caster_collision"),comp::ParentEntity(links[i+3]));
      for(int i=0;i<6;++i) poles[i]=model.LinkByName(ecm,"pole_"+std::to_string(i));
      ready=true;
    }
    double t=std::chrono::duration<double>(info.simTime).count();
    double scale=0;
    if(t>=20 && t<22)scale=(t-20)/2;
    else if(t>=22 && t<25)scale=1;
    else if(t>=25 && t<25.5)scale=(25.5-t)/.5;
    vref=mode=="settle"?0:speed*scale;
    wref=mode=="turn"?vref/2.:0;
    double dt=std::chrono::duration<double>(info.dt).count();
    for(int i=0;i<2;++i) {
      auto vel=sim::Joint(joints[i]).Velocity(ecm);
      double measured=(vel && !vel->empty())?(*vel)[0]:0;
      double target=(vref+(i==0?-1:1)*wref*.46/2)/.12;
      double error=target-measured;
      integral[i]=std::clamp(integral[i]+error*dt,-2.,2.);
      torque[i]=std::clamp(.8*error+2.*integral[i],-4.,4.);
      sim::Joint(joints[i]).SetForce(ecm,{torque[i]});
    }
  }
  void PostUpdate(const sim::UpdateInfo &info,const sim::EntityComponentManager &ecm) override {
    if(!ready)return;
    double t=std::chrono::duration<double>(info.simTime).count();
    if(t+1e-10<next)return;
    next=t+.002;
    std::array<ignition::math::Pose3d,7> poses;
    for(size_t i=0;i<links.size();++i)poses[i]=sim::worldPose(links[i],ecm);
    auto v=sim::Link(links[0]).WorldLinearVelocity(ecm).value_or(ignition::math::Vector3d::Zero);
    file<<t<<','<<vref<<','<<wref<<','<<torque[0]<<','<<torque[1];
    auto poseOut=[&](auto &p){file<<','<<p.Pos().X()<<','<<p.Pos().Y()<<','<<p.Pos().Z()<<','<<p.Rot().Roll()<<','<<p.Rot().Pitch()<<','<<p.Rot().Yaw();};
    poseOut(poses[0]);file<<','<<v.X()<<','<<v.Y()<<','<<v.Z();
    poseOut(poses[1]);poseOut(poses[2]);
    for(int i=0;i<4;++i) {
      double extent=.04;
      if(i<2) {
        auto axis=poses[i+3].Rot().RotateVector(ignition::math::Vector3d::UnitY);
        extent=.12*std::sqrt(std::max(0.,1-axis.Z()*axis.Z()))+.025*std::abs(axis.Z());
      }
      file<<','<<poses[i+3].Pos().Z()-extent;
    }
    std::array<int,4> count{};std::array<double,4> force{};
    for(int i=0;i<4;++i) {
      auto data=ecm.Component<comp::ContactSensorData>(contacts[i]);
      if(data) {
        count[i]=data->Data().contact_size();
        for(const auto &c:data->Data().contact())for(const auto &w:c.wrench())force[i]+=std::abs(w.body_1_wrench().force().z());
      }
    }
    for(auto c:count)file<<','<<c;
    for(auto f:force)file<<','<<f;
    file<<'\n';
    if(t>=22 && t<=28) {
      motion<<t;
      for(auto &p:poses) motion<<','<<p.Pos().X()<<','<<p.Pos().Y()<<','<<p.Pos().Z()<<','<<p.Rot().Roll()<<','<<p.Rot().Pitch()<<','<<p.Rot().Yaw();
      for(auto e:poles){auto p=sim::worldPose(e,ecm);motion<<','<<p.Pos().X()<<','<<p.Pos().Y()<<','<<p.Pos().Z()<<','<<p.Rot().Roll()<<','<<p.Rot().Pitch()<<','<<p.Rot().Yaw();}
      motion<<'\n';
    }
    if(!std::isfinite(poses[1].Pos().X()))throw std::runtime_error("Nonfinite physics state");
  }
 private:
  std::ofstream motion;
  std::array<sim::Entity,6> poles{};
  std::ofstream file;std::string mode;double speed;
  bool ready=false;double vref=0,wref=0,next=0;
  std::array<sim::Entity,7> links{};
  std::array<sim::Entity,2> joints{};
  std::array<sim::Entity,4> contacts{};
  std::array<double,2> integral{},torque{};
};
int main(int argc,char**argv) {
  if(argc!=7){std::cerr<<"world.sdf output.csv mode speed dt duration\n";return 2;}
  sim::ServerConfig cfg;cfg.SetSdfFile(argv[1]);cfg.SetUseLevels(false);
  sim::Server server(cfg);
  auto system=std::make_shared<Experiment>(argv[2],argv[3],std::stod(argv[4]));
  server.AddSystem(system);
  uint64_t steps=std::llround(std::stod(argv[6])/std::stod(argv[5]));
  bool okay=server.Run(true,steps,false);
  std::cout<<"Finished "<<steps<<" physics iterations\n";
  return okay?0:1;
}
