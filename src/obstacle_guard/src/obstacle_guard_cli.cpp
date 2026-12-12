// Offline runner: reads an .xyz cloud and prints the detection result in the
// golden-file format. Used to (re)generate golden files deliberately:
//   ./obstacle_guard_cli test/data/near_box.xyz > test/data/near_box.golden
#include <iostream>

#include "obstacle_guard/detector.hpp"
#include "obstacle_guard/io.hpp"

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: obstacle_guard_cli <cloud.xyz>\n";
    return 2;
  }
  try {
    const obstacle_guard::Detector detector{obstacle_guard::DetectorConfig{}};
    const auto result = detector.process(obstacle_guard::readXyzFile(argv[1]));
    obstacle_guard::writeResult(std::cout, result);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
