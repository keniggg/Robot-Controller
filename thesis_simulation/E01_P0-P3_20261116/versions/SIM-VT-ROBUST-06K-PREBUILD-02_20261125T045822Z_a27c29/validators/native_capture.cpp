// Source-only adapter for the future, separately admitted isolated process.
// All objects are supplied by its caller. No loader, integrator or control interface.
#include "basis/same_state.cpp"
#include <cstdint>
extern "C" int kpre_capture85(const mjModel* m, mjData* d, const double* expected108,
                               double* before108,double* after108,int* pairs_i_j_hit,
                               double* clearance85) noexcept {
    if (!m || !d || !expected108 || !before108 || !after108 || !pairs_i_j_hit || !clearance85
        || mj_version()!=323) return -1;
    try {
        std::array<double,108> expected;
        std::copy(expected108,expected108+108,expected.begin());
        const auto result=bench06k::observe(*m,*d,expected);
        std::copy(result.before.begin(),result.before.end(),before108);
        std::copy(result.after.begin(),result.after.end(),after108);
        for (std::size_t k=0;k<result.pairs.size();++k) {
            pairs_i_j_hit[3*k]=result.pairs[k].i;
            pairs_i_j_hit[3*k+1]=result.pairs[k].j;
            pairs_i_j_hit[3*k+2]=result.pairs[k].collision;
            clearance85[k]=result.pairs[k].clearance_m;
        }
        return result.all_clear ? 0 : 1;
    } catch (const std::exception&) { return -2; }
}
