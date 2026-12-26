#include <atomic>
#include <fstream>
#include <iomanip>
#include <thread>
#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/transform/transform.h"
using namespace cartographer;
using namespace mapping;
using namespace std;
void pose(ostream& o, const transform::Rigid3d& p) {
  o<<','<<p.translation().x()<<','<<p.translation().y()<<','<<transform::GetYaw(p.rotation());
}
int main(int argc,char** argv){
  google::InitGoogleLogging(argv[0]);
  auto resolver=make_unique<common::ConfigurationFileResolver>(vector<string>{".","/opt/ros/humble/share/cartographer/configuration_files"});
  auto code=resolver->GetFileContentOrDie("run.lua");
  common::LuaParameterDictionary dict(code,move(resolver));
  auto opt=CreateMapBuilderOptions(dict.GetDictionary("map_builder").get());
  auto tr=CreateTrajectoryBuilderOptions(dict.GetDictionary("trajectory_builder").get());
  ofstream("effective.txt")<<opt.DebugString()<<tr.DebugString();
  const int period=opt.pose_graph_options().optimize_every_n_nodes();
  atomic<int> solved{0};
  int count=0;
  MapBuilder builder(opt);
  auto g=builder.pose_graph();
  g->SetGlobalSlamOptimizationCallback([&](auto&,auto& nodes){solved=nodes.at(0).node_index+1;});
  using S=TrajectoryBuilderInterface::SensorId;
  builder.AddTrajectoryBuilder({{S::SensorType::RANGE,"scan"},{S::SensorType::ODOMETRY,"wheel"}},tr,
      [&](int,auto,auto,auto,auto result){if(result)count=result->node_id.node_index+1;});
  auto tb=builder.GetTrajectoryBuilder(0);
  ofstream out("nodes.csv"),edges("edges.csv");
  out<<setprecision(15)<<"snapshot,node_id,stamp_ns,x,y,yaw,lx,ly,la\n";
  edges<<setprecision(15)<<"snapshot,node_id,submap_id,inter,x,y,yaw,sx,sy,sa,finished\n";
  auto snap=[&](string label,bool graph){
    for(auto n:g->GetTrajectoryNodes()){
      out<<label<<','<<n.id.node_index<<','<<common::ToUniversal(n.data.time())*100;
      pose(out,n.data.global_pose);pose(out,n.data.constant_data->local_pose);out<<'\n';
    }
    if(graph){
      auto sub=g->GetAllSubmapData();
      for(auto& e:g->constraints()){
        edges<<label<<','<<e.node_id.node_index<<','<<e.submap_id.submap_index<<','<<int(e.tag);
        pose(edges,e.pose.zbar_ij);pose(edges,sub.at(e.submap_id).pose);
        edges<<','<<sub.at(e.submap_id).submap->insertion_finished()<<'\n';
      }
    }
  };
  char type; long long ns; int scans=0,wheels=0;
  while(cin>>type>>ns){
    auto t=common::FromUniversal(ns/100);
    int old=count;
    if(type=='W'){
      double x,y,a;cin>>x>>y>>a;
      tb->AddSensorData("wheel",sensor::OdometryData{t,transform::Embed3D(transform::Rigid2d({x,y},a))});++wheels;
    }else{
      sensor::TimedPointCloudData scan;
      scan.time=t; scan.origin={-.032f,0,.182f};
      int size;cin>>size;
      for(int j=0;j<size;j++){
        float x,y;cin>>x>>y;
        scan.ranges.push_back({{x-.032f,y,.182f},0.f});
      }
      tb->AddSensorData("scan",scan);++scans;
    }
    // Humble queues optimization when the number of new nodes exceeds N.
    if(period && old!=count){
      if(count%(period+1)==period)snap("pre"+to_string(count+1),false);
      if(count%(period+1)==0){
        for(int i=0;i<3000 && solved<count;i++)this_thread::sleep_for(chrono::milliseconds(10));
        CHECK_EQ(solved.load(),count);
        snap("post"+to_string(count),true);
      }
    }
  }
  cout<<"scans "<<scans<<" wheels "<<wheels<<" nodes "<<count<<endl;
  snap("end",false);
  CHECK(builder.SerializeStateToFile(true,"end.pbstream"));
  builder.FinishTrajectory(0);
  if(period){
    g->RunFinalOptimization();
    snap("final",true);
    CHECK(builder.SerializeStateToFile(true,"final.pbstream"));
  }
}
