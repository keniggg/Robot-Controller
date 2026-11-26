#include "alicia_d_driver/sdk_position_codec.hpp"
#include <iomanip>
#include <iostream>
int main() {
  double q;
  std::cout << std::setprecision(17);
  while (std::cin >> q) {
    const auto count = sdk_joint_position_encode(q);
    std::cout << count << " " << sdk_joint_position_decode(count) << "\n";
  }
}
