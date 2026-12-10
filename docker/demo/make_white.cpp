// Recreates the "*_white*.png" SLAM images referenced by config/data/maps/{eiii-0,mic}_slam.yaml
// but missing from the upstream repository: unknown cells (grey 125) are painted free (255),
// which is what distinguishes the bundled demo_slam_white.png from demo_slam.png.
// Usage: make_white <in.png> <out.png>
#include <opencv2/imgcodecs.hpp>
#include <iostream>
int main(int argc, char** argv) {
  cv::Mat m = cv::imread(argv[1], cv::IMREAD_UNCHANGED);
  if (m.empty()) { std::cerr << "cannot read " << argv[1] << std::endl; return 1; }
  int ch = m.channels(), colour = (ch == 2 || ch == 4) ? ch - 1 : ch;  // keep alpha untouched
  long n = 0;
  for (int r = 0; r < m.rows; ++r) {
    uchar* p = m.ptr<uchar>(r);
    for (int c = 0; c < m.cols; ++c, p += ch) {
      bool unknown = true;
      for (int k = 0; k < colour; ++k) unknown &= (p[k] == 125);
      if (unknown) { for (int k = 0; k < colour; ++k) p[k] = 255; ++n; }
    }
  }
  cv::imwrite(argv[2], m);
  std::cout << "[make_white] " << argv[2] << ": " << n << " unknown pixels set to free" << std::endl;
  return 0;
}
