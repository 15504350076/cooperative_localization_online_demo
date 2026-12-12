// Experiment adapter only: calls the unchanged published SDK; excludes GNSS/AHRS.
#include "zju_coop/c_api.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs=std::filesystem;
struct ImuRow {std::uint64_t t,received;double gyro[3],accel[3];};
struct RangeRow {std::uint64_t t,received;std::uint32_t from,to,rolling,reserved;double distance;};
struct Event {std::uint64_t t,index;std::uint32_t kind,node;};
static_assert(sizeof(ImuRow)==64 && sizeof(RangeRow)==40);
void check(zju_coop_error_code_t e,const char* operation){
 if(e!=ZJU_COOP_OK)throw std::runtime_error(std::string(operation)+": "+zju_coop_error_string(e));
}
template<class T>std::vector<T> read_binary(const fs::path& p){
 std::ifstream f(p,std::ios::binary|std::ios::ate);if(!f)throw std::runtime_error("open "+p.string());
 auto bytes=f.tellg();if(static_cast<std::size_t>(bytes)%sizeof(T))throw std::runtime_error("binary record layout mismatch");
 std::vector<T> a(static_cast<std::size_t>(bytes)/sizeof(T));f.seekg(0);f.read(reinterpret_cast<char*>(a.data()),bytes);
 if(!f){throw std::runtime_error("short read");}
 return a;
}
zju_coop_handle_t* create_handle(const std::vector<int>& ids,const std::array<std::array<double,3>,3>& positions,
                                const std::array<zju_coop_static_imu_result_t,3>& initial){
 std::vector<zju_coop_node_initialization_t> nodes(ids.size());
 std::vector<zju_coop_inertial_node_initialization_t> inertial(ids.size());
 for(std::size_t j=0;j<ids.size();++j){int i=ids[j]-1;
  check(zju_coop_node_initialization_init(&nodes[j]),"node init");nodes[j].node_id=ids[j];
  nodes[j].x=positions[i][0];nodes[j].y=positions[i][1];
  check(zju_coop_inertial_node_initialization_init(&inertial[j]),"inertial node init");
  inertial[j].node_id=ids[j];
  for(int k=0;k<3;++k){inertial[j].position_n_m[k]=positions[i][k];inertial[j].gyro_bias_rad_s[k]=initial[i].gyro_bias_flu_rad_s[k];}
  for(int k=0;k<4;++k)inertial[j].orientation_xyzw[k]=initial[i].orientation_flu_to_enu_xyzw[k];
 }
 zju_coop_config_t config{};check(zju_coop_config_init(&config),"config init");
 config.reference_node_id=ids[0];config.node_count=static_cast<std::uint32_t>(nodes.size());config.nodes=nodes.data();
 zju_coop_handle_t* h{};check(zju_coop_create(&config,&h),"create");
 zju_coop_inertial_config_t c{};check(zju_coop_inertial_config_init(&c),"inertial config init");
 c.node_count=static_cast<std::uint32_t>(inertial.size());c.nodes=inertial.data();
 c.use_message_covariance=ZJU_COOP_FALSE;c.use_orientation_for_initialization=ZJU_COOP_FALSE;
 check(zju_coop_configure_inertial(h,&c),"configure inertial");return h;
}
int main(int argc,char** argv){try{
 if(argc!=5)throw std::runtime_error("usage: replay_imu_uwb output raw|200hz duration_after_init_s nominal|rotated");
 fs::path base=argv[1];std::string rate=argv[2],yawcase=argv[4];double duration=std::stod(argv[3]);
 const fs::path output=base/("fusion_"+rate+"_"+yawcase+"_"+(duration<0?"full":std::to_string(static_cast<int>(duration))+"s"));
 if(!fs::create_directory(output))throw std::runtime_error("refusing to overwrite "+output.string());
 auto began=std::chrono::steady_clock::now();std::uint64_t start{},calend{},end{};
 std::array<std::array<double,3>,3> positions{};
 std::ifstream settings(base/"inputs/initialization.txt");settings>>start>>calend>>end;
 for(int i=0;i<3;++i){int id;settings>>id>>positions[i][0]>>positions[i][1]>>positions[i][2];if(id!=i+1)throw std::runtime_error("node order");}
 if(!settings)throw std::runtime_error("initial settings");
 if(duration>=0)end=std::min(end,calend+static_cast<std::uint64_t>(duration*1e9));
 std::array<zju_coop_static_imu_result_t,3> initialization{};
 std::array<std::vector<ImuRow>,3> imu;
 std::ofstream initlog(output/"initialization.csv");initlog<<std::setprecision(17)<<"node,qx,qy,qz,qw,bgx,bgy,bgz,calibration_n,disposition\n";
 for(int i=0;i<3;++i){
  auto raw=read_binary<ImuRow>(base/("inputs/imu_"+std::to_string(201+i)+"_calibration.bin"));
  std::vector<zju_coop_static_imu_sample_t> samples(raw.size());
  for(std::size_t j=0;j<raw.size();++j){check(zju_coop_static_imu_sample_init(&samples[j]),"sample init");
   for(int k=0;k<3;++k){samples[j].angular_velocity_rad_s[k]=raw[j].gyro[k];samples[j].specific_force_m_s2[k]=raw[j].accel[k];}}
  zju_coop_static_imu_config_t config{};check(zju_coop_static_imu_config_init(&config),"static config");
  config.initial_yaw_rad=yawcase=="rotated"?(i==1?1.5707963267948966:(i==2?-1.5707963267948966:0.)):0.;
  check(zju_coop_static_imu_result_init(&initialization[i]),"static result");
  check(zju_coop_initialize_static_imu(&config,samples.data(),static_cast<std::uint32_t>(samples.size()),sizeof(samples[0]),&initialization[i]),"static calibration");
  if(initialization[i].disposition!=ZJU_COOP_STATIC_IMU_READY)throw std::runtime_error("static initialization rejected for node "+std::to_string(i+1));
  initlog<<i+1;for(double q:initialization[i].orientation_flu_to_enu_xyzw)initlog<<','<<q;
  for(double b:initialization[i].gyro_bias_flu_rad_s){initlog<<','<<b;}
  initlog<<','<<raw.size()<<','<<initialization[i].disposition<<'\n';
  imu[i]=read_binary<ImuRow>(base/("inputs/imu_"+std::to_string(201+i)+"_"+rate+".bin"));
 }
 auto ranges=read_binary<RangeRow>(base/"inputs/ranges.bin");
 std::vector<Event> events;
 for(int i=0;i<3;++i)for(std::size_t j=0;j<imu[i].size();++j)if(imu[i][j].t>=calend&&imu[i][j].t<=end)events.push_back({imu[i][j].t,j,0,static_cast<std::uint32_t>(i)});
 for(std::size_t j=0;j<ranges.size();++j)if(ranges[j].t>=calend&&ranges[j].t<=end)events.push_back({ranges[j].t,j,1,0});
 std::stable_sort(events.begin(),events.end(),[](const auto& a,const auto& b){return a.t!=b.t?a.t<b.t:(a.kind!=b.kind?a.kind<b.kind:a.node<b.node);});
 std::array<zju_coop_handle_t*,3> ins{};
 for(int i=0;i<3;++i)ins[i]=create_handle({i+1},positions,initialization);
 auto fused=create_handle({1,2,3},positions,initialization);
 std::map<int,std::uint64_t> imu_status,range_status;
 std::uint64_t imu_count=0,range_count=0,accepted=0,frames=0,valid_frames=0;
 std::map<std::pair<int,int>,std::uint64_t> sequences;
 std::ofstream csv(output/"state_records.csv");csv<<std::setprecision(17);
 csv<<"stamp_ns,time_s,node_id,ins_x_m,ins_y_m,ins_z_m,fused_abs_x_m,fused_abs_y_m,fused_abs_z_m,fused_rel_x_m,fused_rel_y_m,position_valid,yaw_valid\n";
 std::ofstream diagnostics(output/"range_diagnostics.csv");diagnostics<<std::setprecision(17)<<"stamp_ns,src,dst,rolling,range_m,processing,update,filter_updated,innovation_m,nis\n";
 auto next=calend+100000000ULL;std::uint64_t previous_progress=calend;
 for(std::size_t event_index=0;event_index<events.size();++event_index){
  const auto& e=events[event_index];
  if(e.kind==0){const auto& row=imu[e.node][e.index];
   zju_coop_imu_packet_t p{};check(zju_coop_imu_packet_init(&p),"imu packet");
   p.node_id=e.node+1;p.sequence=e.index+1;p.timestamp_ns=row.t;p.receive_timestamp_ns=row.t;
   p.valid=ZJU_COOP_TRUE;p.orientation_valid=ZJU_COOP_FALSE;std::memcpy(p.frame_id,"imu_link",9);
   for(int k=0;k<3;++k){p.angular_velocity_rad_s[k]=row.gyro[k];p.linear_acceleration_m_s2[k]=row.accel[k];}
   zju_coop_imu_processing_result_t r{};check(zju_coop_imu_processing_result_init(&r),"imu result");
   check(zju_coop_push_imu(ins[e.node],&p,&r),"INS push imu");
   check(zju_coop_imu_processing_result_init(&r),"imu result");check(zju_coop_push_imu(fused,&p,&r),"fused push imu");
   ++imu_status[r.disposition];++imu_count;
  }else{const auto& row=ranges[e.index];
   zju_coop_range_packet_t p{};check(zju_coop_range_packet_init(&p),"range packet");
   p.from_node=static_cast<std::uint16_t>(row.from);p.to_node=static_cast<std::uint16_t>(row.to);
   p.sequence=++sequences[{row.from,row.to}];p.timestamp_ns=row.t;p.receive_timestamp_ns=row.t;
   p.range_m=row.distance;p.valid=ZJU_COOP_TRUE;
   zju_coop_range_processing_result_t r{};check(zju_coop_range_processing_result_init(&r),"range result");
   check(zju_coop_push_range(fused,&p,&r),"push range");++range_count;++range_status[r.update_disposition];
   if(r.filter_updated&&r.update_disposition==ZJU_COOP_UPDATE_ACCEPTED)++accepted;
   diagnostics<<row.t<<','<<row.from<<','<<row.to<<','<<row.rolling<<','<<row.distance<<','<<r.disposition<<','<<r.update_disposition<<','<<int(r.filter_updated)<<','<<r.innovation_m<<','<<r.nis<<'\n';
  }
  const bool last_at_same_time=event_index+1==events.size()||events[event_index+1].t!=e.t;
  if(e.t>=next&&last_at_same_time){
   std::array<zju_coop_localization_t,3> loc{};std::array<zju_coop_observation_t,3> obs{};
   for(auto& x:loc){check(zju_coop_localization_init(&x),"loc init");}
   for(auto& x:obs){check(zju_coop_observation_init(&x),"obs init");}
   zju_coop_network_t network{};check(zju_coop_network_init(&network),"net init");std::uint32_t lc{},oc{};
   check(zju_coop_step(fused,e.t,loc.data(),3,sizeof(loc[0]),&lc,obs.data(),3,sizeof(obs[0]),&oc,&network),"step");
   zju_coop_pose2d_snapshot_v2_t snapshot{};check(zju_coop_pose2d_snapshot_v2_init(&snapshot),"snapshot init");
   std::array<zju_coop_vehicle_pose2d_v2_t,3> poses{};for(auto& p:poses)check(zju_coop_vehicle_pose2d_v2_init(&p),"pose init");
   std::uint32_t count{};check(zju_coop_get_pose2d_v2(fused,&snapshot,poses.data(),3,sizeof(poses[0]),&count),"get poses");
   bool all_valid=count==3;
   for(int i=0;i<3;++i){
    zju_coop_node_state_t is{},fs{};check(zju_coop_node_state_init(&is),"state init");check(zju_coop_node_state_init(&fs),"state init");
    check(zju_coop_get_node_state(ins[i],i+1,&is),"get INS state");check(zju_coop_get_node_state(fused,i+1,&fs),"get fused state");
    const auto& p=poses[i];all_valid=all_valid&&p.position_valid;
    csv<<snapshot.timestamp_ns<<','<<(static_cast<double>(e.t-calend)/1e9)<<','<<i+1;
    for(double x:is.position_enu_m){csv<<','<<x;}
    for(double x:fs.position_enu_m){csv<<','<<x;}
    csv<<','<<p.x_m<<','<<p.y_m<<','<<int(p.position_valid)<<','<<int(p.yaw_valid)<<'\n';
   }
   ++frames;if(all_valid)++valid_frames;next=e.t+100000000ULL;
  }
  if(e.t-previous_progress>=10000000000ULL){
   const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
   std::cout<<"t="<<(e.t-calend)/1e9<<" wall="<<wall<<" imu="<<imu_count<<" range="<<range_count<<" accepted="<<accepted<<" valid="<<valid_frames<<'/'<<frames<<std::endl;
   previous_progress=e.t;
  }
 }
 for(auto* h:ins){check(zju_coop_destroy(h),"destroy INS");}
 check(zju_coop_destroy(fused),"destroy fused");
 auto wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
 std::ofstream summary(output/"summary.json");summary<<std::setprecision(17);
 summary<<"{\"ok\":true,\"rate\":\""<<rate<<"\",\"yaw_case\":\""<<yawcase<<"\",\"imu_count\":"<<imu_count<<",\"range_count\":"<<range_count<<",\"accepted_ranges\":"<<accepted<<",\"frames\":"<<frames<<",\"valid_frames\":"<<valid_frames<<",\"wall_s\":"<<wall<<",\"simulation_s\":"<<(end-calend)/1e9<<",\"imu_dispositions\":{";
 bool first=true;for(const auto& p:imu_status){if(!first)summary<<',';first=false;summary<<'\"'<<p.first<<"\":"<<p.second;}summary<<"},\"range_dispositions\":{";
 first=true;for(const auto& p:range_status){if(!first)summary<<',';first=false;summary<<'\"'<<p.first<<"\":"<<p.second;}summary<<"}}\n";
 std::cout<<"DONE "<<output<<" wall="<<wall<<std::endl;
 return 0;
 }catch(const std::exception& e){std::cerr<<"ERROR "<<e.what()<<std::endl;return 1;}}
