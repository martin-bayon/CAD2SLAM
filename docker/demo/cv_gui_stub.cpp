// LD_PRELOAD stub for the OpenCV HighGUI calls used by CAD2SLAM, so that the
// upstream apps never block on cv::waitKey(0) or need an X display.
#include <opencv2/highgui.hpp>
#include <cstdio>
namespace cv {
void imshow(const String& winname, InputArray) { std::fprintf(stderr, "[cv-stub] imshow(%s) suppressed\n", winname.c_str()); }
int waitKey(int) { return 27; }
int waitKeyEx(int) { return 27; }
void namedWindow(const String&, int) {}
void destroyAllWindows() {}
void destroyWindow(const String&) {}
void setMouseCallback(const String&, MouseCallback, void*) {}
}
