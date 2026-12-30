#include <cfloat>
#include <set>

#include "../../../helpers/law_test.hpp"
using Bytes = std::vector<uint8_t>;
using dai::SegmentationMask;

TEST_CASE("each question to a segmentation mask has the answer of a plain loop over its pixels") {
    Rand r(seeds(60));
    const int w = r.integer(1, 9), h = r.integer(1, 9);
    const bool empty = r.integer(0, 9) == 0;
    const std::vector<std::string> names{"zero", "one", "two"};
    Bytes pixels(empty ? 0 : w * h);
    for(auto& p : pixels) p = std::array{0, 1, 2, 254, 255}[r.integer(0, r.integer(0, 4))];
    SegmentationMask mask;
    mask.setSize(w, h);
    if(!empty) mask.setMask(pixels, w, h);
    CHECK(mask.getMaskByLabel("one").empty());
    mask.setLabels(names);
    CHECK(mask.hasValidMask() == !empty);
    CHECK(mask.getMaskData() == pixels);
    CHECK(mask.getUniqueIndices() == [&] {
        std::set<uint8_t> all(pixels.begin(), pixels.end());
        all.erase(255);
        return Bytes(all.begin(), all.end());
    }());
    CHECK(mask.getCvMask().empty() == empty);
    for(int index : {0, 1, 2, 3, 254, 255}) {
        double area = 0, x = 0, y = 0;
        Bytes one(pixels.size());
        for(size_t i = 0; i < pixels.size(); ++i)
            if(pixels[i] == index) one[i] = 1, ++area, x += i % w, y += static_cast<int>(i / w);
        CAPTURE(w, h, empty, index);
        CHECK(mask.getMaskByIndex(index) == one);
        CHECK(mask.getMaskByLabel(index < 3 ? names[index] : "other") == (index < 3 ? one : Bytes()));
        const auto cv = mask.getCvMaskByIndex(index);
        for(auto& p : one) p *= 255;
        CHECK((cv.empty() ? Bytes() : Bytes(cv.begin<uint8_t>(), cv.end<uint8_t>())) == one);
        const auto gotArea = mask.getArea(index);
        const auto centre = mask.getCentroid(index);
        REQUIRE((gotArea.has_value() == (area > 0) && centre.has_value() == (area > 0)));
        if(!centre) continue;
        CHECK(*gotArea == area);
        CHECK(centre->isNormalized());
        CHECK(std::hypot(centre->x - x / area / w, centre->y - y / area / h) < 4 * FLT_EPSILON);  // Two divisions below 1 for each axis
    }
}

TEST_CASE("the contours and the boxes of a mask are the rectangles that were drawn into it") {
    Rand r(seeds(40));
    const int columns = r.integer(1, 4), rows = r.integer(1, 3), W = 11 * columns, H = 8 * rows;
    cv::Mat picture(H, W, CV_8U, cv::Scalar(255));
    std::multiset<std::array<int, 4>> drawn;
    for(int cell = 0; cell < columns * rows; ++cell) {  // One free pixel between the cells
        const int index = r.integer(0, 2), w = r.integer(1, 10), h = r.integer(1, 7);
        const cv::Rect box(cell % columns * 11 + r.integer(0, 10 - w), cell / columns * 8 + r.integer(0, 7 - h), w, h);
        picture(box) = index;
        if(index == 1) drawn.insert({box.x, box.y, box.x + w, box.y + h});
    }
    SegmentationMask mask;
    CHECK((mask.getContour(1).empty() && mask.getBoundingBoxes(1).empty()));
    mask.setCvMask(picture);
    std::multiset<std::array<int, 4>> contours, boxes, turned;
    for(const auto& contour : mask.getContour(1)) {
        std::vector<cv::Point> points;
        for(const auto& p : contour) points.emplace_back(static_cast<int>(p.x), static_cast<int>(p.y));
        CHECK(std::none_of(contour.begin(), contour.end(), [](const auto& p) { return p.isNormalized(); }));
        const auto b = cv::boundingRect(points);
        contours.insert({b.x, b.y, b.br().x, b.br().y});
    }
    for(const bool rotation : {false, true})
        for(const auto& box : mask.getBoundingBoxes(1, rotation)) {
            REQUIRE(box.isNormalized());
            const auto b = box.denormalize(W, H).getOuterRect();  // A box with rotation goes through the centres of the border pixels
            const int more = rotation ? 1 : 0;
            for(const float side : b) CHECK_THAT(side, WithinAbs(std::round(side), 8 * 44 * FLT_EPSILON));  // Not more than 8 roundings of numbers up to 44
            (rotation ? turned : boxes).insert({cvRound(b[0]), cvRound(b[1]), cvRound(b[2]) + more, cvRound(b[3]) + more});
        }
    CHECK(contours == drawn);
    CHECK(boxes == drawn);
    CHECK(turned == drawn);
}

static std::shared_ptr<dai::ImgFrame> paddedFrame(Rand& r, const cv::Mat& picture, int stride) {  // The last row has no padding
    auto frame = std::make_shared<dai::ImgFrame>();
    Bytes data(stride * (picture.rows - 1) + picture.cols, 99);
    for(int y = 0; y < picture.rows; ++y) std::memcpy(&data[y * stride], picture.ptr(y), picture.cols);
    frame->setType(dai::ImgFrame::Type::GRAY8).setWidth(picture.cols).setHeight(picture.rows).setStride(stride).setData(data);
    frame->transformation = dai::ImgTransformation(r.integer(1, 99), r.integer(1, 99));
    frame->setSequenceNum(r.integer(1, 99));
    return frame;
}
TEST_CASE("each way into a segmentation mask gives the same mask, and a picture that does not fit changes nothing") {
    Rand r(seeds(40));
    const int w = r.integer(1, 9), h = r.integer(1, 9);
    const cv::Mat large = randomImage(r, w + 2, h + 2), picture = large({1, 1, w, h}).clone();
    const Bytes pixels(picture.begin<uint8_t>(), picture.end<uint8_t>());
    const auto check = [&](SegmentationMask& m) {
        CHECK((int(m.getWidth()) == w && int(m.getHeight()) == h && m.getMaskData() == pixels));
        CHECK(maxAbs(m.getCvMask(), picture) == 0);
    };
    SegmentationMask made(pixels, w, h), fromVector, fromSpan, prepared, fromCv, fromView, fromFrame, padded, read;
    fromVector.setMask(pixels, w, h);
    fromSpan.setMask(dai::span<const uint8_t>(pixels.data(), pixels.size()), w, h);
    std::copy(pixels.begin(), pixels.end(), prepared.prepareMask(w, h).begin());
    fromCv.setCvMask(picture);
    fromView.setCvMask(h > 1 ? large({1, 1, w, h}) : picture);
    const auto frame = paddedFrame(r, picture, w);
    fromFrame.setMask(*frame);
    read.deserializeProto(fromFrame.serializeProto());
    for(auto* m : {&made, &fromVector, &fromSpan, &prepared, &fromCv, &fromView, &fromFrame, &read}) check(*m);
    CHECK(read.getSequenceNum() == frame->getSequenceNum());

    const auto back = fromFrame.getFrame();
    CHECK((int(back.getWidth()) == w && int(back.getHeight()) == h && back.getType() == dai::ImgFrame::Type::GRAY8));
    CHECK(Bytes(back.getData().begin(), back.getData().end()) == pixels);
    CHECK(back.getSequenceNum() == frame->getSequenceNum());
    CHECK(dai::utility::serialize(back.transformation) == dai::utility::serialize(frame->transformation));
    const dai::ImgFrame nothing, none = SegmentationMask().getFrame();
    CHECK((none.getType() == nothing.getType() && none.getWidth() == 0 && none.getData().empty()));
    CHECK((SegmentationMask().getWidth() == 0 && SegmentationMask().getHeight() == 0));
    CHECK(dai::utility::serialize(made.getFrame().transformation) == dai::utility::serialize(nothing.transformation));

    const auto spaced = paddedFrame(r, picture, w + r.integer(1, 5));
    padded.setMask(*spaced);
    CHECK(padded.getMaskData() == pixels);  // The product does not set the size from a picture with padding
    CHECK(dai::utility::serialize(padded.transformation) == dai::utility::serialize(std::optional(spaced->transformation)));
    auto bad = paddedFrame(r, picture, w + 3);
    CHECK_THROWS_AS(fromCv.setMask(pixels, w + 1, h), std::runtime_error);
    CHECK_THROWS_AS(fromCv.setMask(dai::span<const uint8_t>(pixels.data(), pixels.size()), w, h + 1), std::runtime_error);
    CHECK_THROWS_AS(fromCv.setCvMask(cv::Mat(h, w, CV_8UC3)), std::runtime_error);
    CHECK_THROWS_AS(fromCv.setMask(bad->setType(dai::ImgFrame::Type::RAW8)), std::runtime_error);
    bad->setType(dai::ImgFrame::Type::GRAY8).setData(Bytes(bad->getData().begin(), bad->getData().end() - 1));
    if(h > 1) CHECK_THROWS_AS(fromCv.setMask(*bad), std::runtime_error);
    check(fromCv);
    made.setSize(w + 1, h);
    CHECK_FALSE(made.hasValidMask());
    CHECK_THROWS_AS(made.getCvMask(), std::runtime_error);
}

TEST_CASE("SegmentationMask contours and bounding boxes of one index", "[SegmentationMask][Segmentation]") {
    constexpr std::size_t width = 12;
    constexpr std::size_t height = 10;
    std::vector<uint8_t> data(width * height, 255);
    for(std::size_t y = 3; y <= 7; ++y) {
        for(std::size_t x = 2; x <= 6; ++x) data[y * width + x] = 3;
    }
    const auto mask = std::make_shared<dai::SegmentationMask>(data, width, height);

    const auto contours = mask->getContour(3);
    REQUIRE(contours.size() == 1);
    std::vector<std::pair<float, float>> corners;
    for(const auto& p : contours[0]) corners.emplace_back(p.x, p.y);
    std::sort(corners.begin(), corners.end());
    CHECK(corners == std::vector<std::pair<float, float>>{{2.f, 3.f}, {2.f, 7.f}, {6.f, 3.f}, {6.f, 7.f}});
    CHECK(mask->getContour(9).empty());

    const auto upright = mask->getBoundingBoxes(3, false);
    REQUIRE(upright.size() == 1);
    CHECK(upright[0].center.x == Catch::Approx(4.5f / width));
    CHECK(upright[0].center.y == Catch::Approx(5.5f / height));
    CHECK(upright[0].size.width == Catch::Approx(5.f / width));
    CHECK(upright[0].size.height == Catch::Approx(5.f / height));

    const auto rotated = mask->getBoundingBoxes(3, true);
    REQUIRE(rotated.size() == 1);
    CHECK(rotated[0].center.x == Catch::Approx(4.f / width));
    CHECK(rotated[0].center.y == Catch::Approx(5.f / height));
    CHECK(rotated[0].size.width == Catch::Approx(4.f / width));
    CHECK(rotated[0].size.height == Catch::Approx(4.f / height));

    CHECK(dai::SegmentationMask().getContour(3).empty());
}
