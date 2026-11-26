// Stand-alone software fixture for installed FCL rigid translation.
#include <fcl/fcl.h>
#include <cmath>
#include <iomanip>
#include <iostream>

int main() {
    const fcl::Sphered moving(0.10);
    const fcl::Sphered obstacle(0.15);
    fcl::Transform3d start = fcl::Transform3d::Identity();
    fcl::Transform3d end = fcl::Transform3d::Identity();
    const fcl::Transform3d stationary = fcl::Transform3d::Identity();
    start.translation().x() = -1.0;
    end.translation().x() = 1.0;
    const fcl::ContinuousCollisionRequestd request(
        128, 1e-7, fcl::CCDM_TRANS, fcl::GST_LIBCCD,
        fcl::CCDC_CONSERVATIVE_ADVANCEMENT);
    fcl::ContinuousCollisionResultd result;
    const double return_code = fcl::continuousCollide(
        &moving, start, end, &obstacle, stationary, stationary, request, result);
    const double expected_first_contact = 0.375;
    std::cout << std::setprecision(12)
              << "{\"kind\":\"software_fixture\","
              << "\"fcl_version\":\"" << FCL_VERSION << "\","
              << "\"motion\":\"rigid_translation\","
              << "\"solver\":\"conservative_advancement\","
              << "\"collision\":" << (result.is_collide ? "true" : "false") << ","
              << "\"reported_first_contact\":" << result.time_of_contact << ","
              << "\"expected_first_contact\":" << expected_first_contact << ","
              << "\"native_return\":" << return_code << "}\n";
    return (result.is_collide &&
            std::abs(result.time_of_contact - expected_first_contact) <= 1e-4) ? 0 : 1;
}
