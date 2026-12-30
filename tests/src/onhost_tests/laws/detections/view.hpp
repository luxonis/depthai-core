#pragma once
#include <functional>
#include <mutex>

#include "../../../helpers/law_test.hpp"
using Mat = cv::Matx33d;
using Vec = cv::Vec3d;

const Mat K{120, 0, 71, 0, 90, 40, 0, 0, 1};
struct View {  // A picture of one camera and the matrix from the pixels of the camera to its pixels, calculated in the test
    dai::ImgTransformation t;
    Mat m = Mat::eye();
    double w, h;

    explicit View(int w = 150, int h = 100)
        : t(w,
            h,
            {{{120, 0, 71}, {0, 90, 40}, {0, 0, 1}}},
            dai::CameraModel::Perspective,
            {},
            dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A)),
          w(w),
          h(h) {}
    void crop(int x, int y, int cw, int ch) {
        t.addCrop(x, y, cw, ch), m = Mat(1, 0, -x, 0, 1, -y, 0, 0, 1) * m, w = cw, h = ch;
    }
    void scale(double x, double y) {
        t.addScale(x, y), m = Mat(x, 0, 0, 0, y, 0, 0, 0, 1) * m, std::tie(w, h) = t.getSize();
    }
    void flip() {
        t.addFlipHorizontal(), m = Mat(-1, 0, w, 0, 1, 0, 0, 0, 1) * m;
    }
    void shear(double s) {
        t.addTransformation({{{1, static_cast<float>(s), 0}, {0, 1, 0}, {0, 0, 1}}}), m = Mat(1, s, 0, 0, 1, 0, 0, 0, 1) * m;
    }
    void tilt(double f) {
        t.addTransformation({{{1, 0, 0}, {0, 1, 0}, {static_cast<float>(f), 0, 1}}}), m = Mat(1, 0, 0, 0, 1, 0, f, 0, 1) * m;
    }
    void turn(double degrees) {
        const double c = std::cos(degrees * CV_PI / 180), s = std::sin(degrees * CV_PI / 180), x = w / 2, y = h / 2;
        t.addRotation(degrees, dai::Point2f(x, y, false));
        m = Mat(c, -s, x - c * x + s * y, s, c, y - s * x - c * y, 0, 0, 1) * m;
    }
};
struct Outer {
    double x0, y0, x1, y1;
};
inline std::array<Vec, 4> corners(const Mat& m, double cx, double cy, double w, double h, double degrees) {  // Of a turned box, after the map m
    const double c = std::cos(degrees * CV_PI / 180), s = std::sin(degrees * CV_PI / 180);
    std::array<Vec, 4> q;
    for(int i = 0; i < 4; ++i) {
        const double a = (i == 1 || i == 2 ? w : -w) / 2, b = (i > 1 ? h : -h) / 2;
        q[i] = m * Vec(cx + c * a - s * b, cy + s * a + c * b, 1);
        q[i] /= q[i][2];
    }
    return q;
}
inline Outer outer(const std::array<Vec, 4>& q) {
    const auto x = std::minmax({q[0][0], q[1][0], q[2][0], q[3][0]}), y = std::minmax({q[0][1], q[1][1], q[2][1], q[3][1]});
    return {x.first, y.first, x.second, y.second};
}
inline Outer outer(const Mat& m, double cx, double cy, double w, double h, double degrees) {
    return outer(corners(m, cx, cy, w, h, degrees));
}
inline std::string errorOf(const std::function<void()>& call) {  // The call waits for a node that stops with an error: the text of this error from the log
    struct Log {
        std::mutex mutex;
        std::string text;
    };
    const auto log = std::make_shared<Log>();
    const auto text = [&] {
        std::lock_guard<std::mutex> lock(log->mutex);
        return log->text;
    };
    const int id = dai::addLogCallback([log](const dai::LogMessage& m) {
        std::lock_guard<std::mutex> lock(log->mutex);
        if(m.level >= dai::LogLevel::ERR) log->text += m.payload;
    });
    CHECK_THROWS_AS(call(), dai::MessageQueue::QueueException);
    soon([&] { return !text().empty(); });
    dai::removeLogCallback(id);
    return text();
}
