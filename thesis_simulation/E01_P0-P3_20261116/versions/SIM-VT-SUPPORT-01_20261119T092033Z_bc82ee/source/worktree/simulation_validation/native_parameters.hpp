// Process-local replacement for ROS parameter transport and injected RNG seed.
#pragma once
#include <boost/property_tree/ptree.hpp>
#include <random_numbers/random_numbers.h>
#include <vector>
#include <string>
namespace simulation_validation {
extern boost::property_tree::ptree parameters;
random_numbers::RandomNumberGenerator& rng();
template<class T> T value(const boost::property_tree::ptree& p) {return p.get_value<T>();}
template<class T> std::vector<T> value_vector(const boost::property_tree::ptree& p) {
  std::vector<T> a;for(auto& x:p)a.push_back(x.second.get_value<T>());return a;
}
template<> inline std::vector<double> value(const boost::property_tree::ptree& p) {return value_vector<double>(p);}
template<> inline std::vector<std::string> value(const boost::property_tree::ptree& p) {return value_vector<std::string>(p);}
template<class T> bool lookup(const std::string& group,const std::string& key,T& out,const T& fallback) {
  for(const std::string& prefix:std::vector<std::string>{"/move_group/"+group+"/","/move_group/",
       "/robot_description_kinematics/"+group+"/","/robot_description_kinematics/"}) {
    auto entry=parameters.find(prefix+key);
    if(entry!=parameters.not_found()){out=value<T>(entry->second);return true;}
  }
  out=fallback;return false;
}
}
