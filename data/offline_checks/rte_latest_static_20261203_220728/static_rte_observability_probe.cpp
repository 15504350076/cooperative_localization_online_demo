// Public-API control: stationary zero local positions contain no relative-yaw information.
#include "zju_coop/relative_transform_api.h"
#include <iostream>
#include <stdexcept>
void check(zju_coop_error_code_t rc){if(rc!=ZJU_COOP_OK)throw std::runtime_error("RTE API error");}
int main(){try{
 std::cout<<"[";
 for(int planar=0;planar<2;++planar){
  zju_coop_config_rte_t c{};check(zju_coop_config_init_rte(&c));
  c.host_node_id=1;c.target_node_id=2;
  zju_coop_rte_handle_t* h{};check(zju_coop_create_rte(&c,&h));
  for(int k=0;k<30;++k){
   zju_coop_sample_rte_t sample{};check(zju_coop_sample_init_rte(&sample));
   sample.timestamp_ns=1000000000ULL+static_cast<unsigned long long>(k)*100000000ULL;
   sample.range_m=4.75;sample.range_std_m=.1;check(zju_coop_push_sample_rte(h,&sample));
  }
  zju_coop_estimate_rte_t e{};check(zju_coop_estimate_init_rte(&e));
  check(planar?zju_coop_step_planar_rte(h,0.,&e):zju_coop_step_rte(h,&e));
  if(planar)std::cout<<",";
  std::cout<<"{\"planar\":"<<planar<<",\"status\":"<<e.status<<",\"samples\":"<<e.sample_count<<",\"covariance_valid\":"<<int(e.covariance_valid)<<"}";
  check(zju_coop_destroy_rte(h));
 }
 std::cout<<"]\n";return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
