#pragma once
#include <stdexcept>

// The owner holds the transaction mutex. No hook can be installed through the C ABI.
class OneEdgeLock final {
    unsigned entries_=0, returns_=0;
    bool latched_=false;
public:
    bool latched() const noexcept{return latched_;}
    unsigned entries() const noexcept{return entries_;}
    unsigned returns() const noexcept{return returns_;}
    void stop() noexcept{latched_=true;}

    template<class Action> void invoke(unsigned budget,Action&& action){
        if(budget!=1)throw std::logic_error("ZERO_OR_INVALID_EDGE_BUDGET");
        if(latched_||entries_!=0||returns_!=0)throw std::logic_error("NO_REENTRY");
        ++entries_;latched_=true;
        action();
        ++returns_;
    }
};
