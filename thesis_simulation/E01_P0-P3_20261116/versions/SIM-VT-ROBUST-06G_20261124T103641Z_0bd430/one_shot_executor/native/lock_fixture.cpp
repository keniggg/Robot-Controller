// Standalone software substitute. No robot, FCL or MuJoCo headers, objects or symbols.
#include "edge_lock.hpp"
#include <iostream>
#include <string>
#include <stdexcept>
template<class F> bool refused(F f){
    try {f();return false;}catch(const std::logic_error&){return true;}
}
bool result(const char* label,bool ok){std::cout<<label<<","<<(ok?"PASS":"FAIL")<<"\n";return ok;}
int main(){
    bool ok=true;
    OneEdgeLock w;int n=0;
    w.invoke(1,[&]{++n;});
    ok&=result("N01_first_call",n==1&&w.entries()==1&&w.returns()==1&&w.latched());
    ok&=result("N02_second_call_denied",refused([&]{w.invoke(1,[&]{++n;});})&&n==1);
    w.stop();w.stop();
    ok&=result("N03_repeated_stop_keeps_lock",w.latched()&&w.entries()==1&&w.returns()==1);
    OneEdgeLock z;
    ok&=result("N04_zero_budget",refused([&]{z.invoke(0,[&]{++n;});})&&n==1&&z.entries()==0);
    ok&=result("N05_overbudget",refused([&]{z.invoke(2,[&]{++n;});})&&n==1&&z.entries()==0);
    OneEdgeLock failure;bool caught=false;
    try {failure.invoke(1,[]{throw std::runtime_error("SYNTHETIC_CRASH");});}
    catch(const std::runtime_error&){caught=true;}
    ok&=result("N06_throw_burns_budget",caught&&failure.latched()&&failure.entries()==1&&failure.returns()==0);
    ok&=result("N07_retry_after_throw_denied",refused([&]{failure.invoke(1,[&]{++n;});})&&n==1);
    OneEdgeLock closed;closed.stop();
    ok&=result("N08_closed_before_first",refused([&]{closed.invoke(1,[&]{++n;});})&&n==1&&closed.entries()==0);
    OneEdgeLock nested;bool inner_denied=false;
    nested.invoke(1,[&]{inner_denied=refused([&]{nested.invoke(1,[&]{++n;});});});
    ok&=result("N09_reentrant_call_denied",inner_denied&&nested.entries()==1&&nested.returns()==1&&n==1);
    OneEdgeLock inside;bool locked_on_entry=false;
    inside.invoke(1,[&]{locked_on_entry=inside.latched()&&inside.entries()==1&&inside.returns()==0;});
    ok&=result("N10_reserved_before_call",locked_on_entry&&inside.returns()==1);
    return ok?0:1;
}
