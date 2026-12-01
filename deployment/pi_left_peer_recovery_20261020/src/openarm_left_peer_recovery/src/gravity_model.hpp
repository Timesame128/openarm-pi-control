#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include "peer_profile.hpp"
namespace openarm_left_peer_recovery {
class PeerGravity {
 public:
  void load(const std::string& path) {
    char error[1024]{};
    model_.reset(mj_loadXML(path.c_str(),nullptr,error,sizeof(error)));
    if (!model_) throw std::runtime_error(std::string("Gravity model: ")+error);
    data_.reset(mj_makeData(model_.get()));
    if (!data_) throw std::runtime_error("Cannot allocate gravity data");
    for (size_t i=0;i<7;++i) {
      int id=mj_name2id(model_.get(),mjOBJ_JOINT,("openarm_left_joint"+std::to_string(i+1)).c_str());
      if(id<0)throw std::runtime_error("Missing left gravity joint");
      qadr_[i]=model_->jnt_qposadr[id];dadr_[i]=model_->jnt_dofadr[id];
    }
    for(size_t i=0;i<2;++i){
      int id=mj_name2id(model_.get(),mjOBJ_JOINT,("openarm_left_finger_joint"+std::to_string(i+1)).c_str());
      if(id<0)throw std::runtime_error("Missing peer finger joint");
      finger_[i]=model_->jnt_qposadr[id];
    }
  }
  Pose evaluate(const Pose& q) {
    if(!model_||!data_)throw std::runtime_error("Gravity model not loaded");
    for(auto v:q)if(!std::isfinite(v))throw std::runtime_error("Invalid gravity pose");
    mju_zero(data_->qpos,model_->nq);mju_zero(data_->qvel,model_->nv);
    for(size_t i=0;i<7;++i)data_->qpos[qadr_[i]]=q[i];
    for(auto i:finger_)data_->qpos[i]=q[7];
    mj_forward(model_.get(),data_.get());
    Pose ff{};
    for(size_t i=0;i<7;++i){
      double g=data_->qfrc_bias[dadr_[i]];
      if(!std::isfinite(g))throw std::runtime_error("Nonfinite gravity result");
      raw_[i]=g;
      ff[i]=std::clamp(.65*g,-3.,3.);
    }
    return ff;
  }
  const Pose& raw()const{return raw_;}
 private:
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model_{nullptr,mj_deleteModel};
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data_{nullptr,mj_deleteData};
  std::array<int,7> qadr_{},dadr_{};
  std::array<int,2> finger_{};
  Pose raw_{};
};
}
